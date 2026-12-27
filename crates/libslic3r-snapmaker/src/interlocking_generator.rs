//! Feature/Interlocking/InterlockingGenerator.cpp: beams of two materials laid through each other where two regions with
//! different filaments touch. Feature/Interlocking/VoxelUtils.cpp is shared (`libslic3r::interlocking::voxel_utils`).

use crate::clipper_utils::{
    closing, closing_ex, diff_ex, intersection_ex, offset, offset_ex, opening_ex, union_, union_ex, ApplySafetyOffset,
};
use crate::config_access::ConfigAccess;
use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use crate::print::{object_config, region_config};
use crate::print_region;
use libslic3r::clipper_utils::cpp::XorEx;
use libslic3r::ex_polygon::{expolygons_rotate, get_extents};
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons, Polyline};
use libslic3r::interlocking::voxel_utils::{DilationKernel, DilationKernelType, GridPoint3, VoxelUtils};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{to_expolygons, Surface, SurfaceType};
use libslic3r::{Coord, Error, Result};
use std::cell::RefCell;
use std::collections::BTreeSet;

/// The cells of a `std::unordered_set<GridPoint3>`, in the order of their coordinates.
///
/// FIDELITY-NOTE: the C++ goes through them in the order of the hash table of its standard library, which is another one on
/// every system. The areas of the cells are united before anything is done with them.
type Cells = BTreeSet<GridPoint3>;

/// InterlockingGenerator.hpp:150: distance between models to be considered next to each other so that an interlocking
/// structure will be generated there.
const IGNORED_GAP: f32 = 100.;

/// VoxelUtils.cpp:145-155, the lines of `spreadDotsArea()`.
pub fn spread_dots_lines(polygons: &ExPolygon, spacing: f64) -> Result<Vec<Polyline>> {
    let mut filler = Fill::new_from_type(InfillPattern::AlignedRectilinear);
    filler.base.angle = std::f32::consts::PI * 90. / 180.;
    filler.base.spacing = spacing;
    filler.base.bounding_box = get_extents(std::slice::from_ref(polygons));

    let params = FillParams { density: 1., anchor_length_max: 0., ..Default::default() };

    let surface = Surface::new(SurfaceType::Internal, polygons.clone());
    filler.fill_surface(&surface, &params).map_err(|_| Error::Slicing("the fill of the interlocking structure failed".into()))
}

/// InterlockingGenerator.hpp:43-168 `class InterlockingGenerator`
struct InterlockingGenerator<'a> {
    print_object: &'a mut PrintObject,
    region_a_index: usize,
    region_b_index: usize,
    beam_width: Coord,
    boundary_avoidance: Coord,

    vu: VoxelUtils,

    rotation: f32,
    cell_size: [Coord; 3],
    beam_layer_count: usize,
    interface_dilation: &'a DilationKernel,
    air_dilation: &'a DilationKernel,
    /// Whether to fully remove all of the interlocking cells which would be visible on the outside. If no air filtering then
    /// those cells will be cut off midway in a beam.
    air_filtering: bool,
    /// The smaller one of the widths of an outer wall of the two regions, at a layer height of 0.1 mm.
    min_line: Coord,
}

/// InterlockingGenerator.cpp:26-60 `void InterlockingGenerator::generate_interlocking_structure(PrintObject* print_object)`
pub fn generate_interlocking_structure(print_object: &mut PrintObject) -> Result<()> {
    generate_interlocking_structure_with(print_object, &|print_config, config, region| {
        let role = FlowRole::ExternalPerimeter;
        let flow = print_region::flow_of(print_config, config, region, role, 0.1, false)?;
        Ok((print_region::extruder(region, role)?, flow.scaled_width()))
    })
}

/// `PrintRegion::extruder(frExternalPerimeter)` and the width of `PrintRegion::flow(object, frExternalPerimeter, 0.1)` for the
/// configurations of the print, the object and the region.
pub type OuterWallOfRegion = dyn Fn(&DynamicPrintConfig, &DynamicPrintConfig, &DynamicPrintConfig) -> std::result::Result<(u32, Coord), String>;

pub fn generate_interlocking_structure_with(print_object: &mut PrintObject, outer_wall_of_region: &OuterWallOfRegion) -> Result<()> {
    let config = object_config(print_object).clone();
    if !config.boolean("interlocking_beam") {
        return Ok(());
    }

    // `Geometry::deg2rad(double)`, kept in a float
    let rotation = (std::f64::consts::PI * config.float("interlocking_orientation") / 180.) as f32;
    let beam_layer_count = config.int("interlocking_beam_layer_count") as Coord;
    let interface_depth = config.int("interlocking_depth") as Coord;
    let boundary_avoidance = config.int("interlocking_boundary_avoidance") as Coord;
    let beam_width = (config.float("interlocking_beam_width") / scaling_factor()) as Coord;

    let interface_dilation = DilationKernel::new([interface_depth; 3], DilationKernelType::Prism);

    let air_filtering = boundary_avoidance > 0;
    let air_dilation = DilationKernel::new([boundary_avoidance; 3], DilationKernelType::Prism);

    let cell_width = beam_width + beam_width;
    let cell_size = [cell_width, cell_width, 2 * beam_layer_count];

    // The filament and the width of the outer wall of each region, the latter at a layer height of 0.1 mm.
    let walls = (0..print_object.num_printing_regions())
        .map(|region_id| {
            let region = region_config(print_object.printing_region(region_id).ok_or("the region is missing")?);
            outer_wall_of_region(print_object.print_config.engine_options.get(), &config, region)
        })
        .collect::<std::result::Result<Vec<_>, String>>()
        .map_err(Error::Config)?;

    for (region_a_index, (extruder_nr_a, width_a)) in walls.iter().enumerate() {
        for (region_b_index, (extruder_nr_b, width_b)) in walls.iter().enumerate().skip(region_a_index + 1) {
            if extruder_nr_a == extruder_nr_b {
                continue;
            }
            if beam_layer_count < 1 || beam_width < 1 {
                // The C++ divides by both once two regions print with different filaments.
                return Err(Error::Config("interlocking_beam needs an interlocking_beam_width and an interlocking_beam_layer_count above 0".into()));
            }

            InterlockingGenerator {
                print_object: &mut *print_object,
                region_a_index,
                region_b_index,
                beam_width,
                boundary_avoidance,
                vu: VoxelUtils::new(cell_size),
                rotation,
                cell_size,
                beam_layer_count: beam_layer_count as usize,
                interface_dilation: &interface_dilation,
                air_dilation: &air_dilation,
                air_filtering,
                min_line: *width_a.min(width_b),
            }
            .generate_interlocking_structure()?;
        }
    }
    Ok(())
}

impl InterlockingGenerator<'_> {
    /// `to_expolygons(print_object.get_layer(layer_nr)->get_region(region)->slices.surfaces)`
    fn slices(&self, layer_nr: usize, region: usize) -> ExPolygons {
        to_expolygons(&self.print_object.layers[layer_nr].regions()[region].slices.surfaces)
    }

    fn set_slices(&mut self, layer_nr: usize, region: usize, slices: &ExPolygons) {
        self.print_object.layers[layer_nr].regions_mut()[region].slices.set(slices, SurfaceType::Internal);
    }

    /// InterlockingGenerator.cpp:62-84. Given two polygons, return the parts that border on air, and grow 'perpendicular' up
    /// to 'detect' distance. (Not equal to offset, but a series of small offsets and differences).
    fn grow_border_areas_perpendicular(&self, a: &ExPolygons, b: &ExPolygons, detect: Coord) -> (ExPolygons, ExPolygons) {
        let min_line = self.min_line as f32;

        let total_shrunk = offset_ex(&union_ex2(&offset_ex(&a[..], min_line), &offset_ex(&b[..], min_line))[..], (2 * -self.min_line) as f32);

        let mut from_border_a = diff_ex(&a[..], &total_shrunk[..]);
        let mut from_border_b = diff_ex(&b[..], &total_shrunk[..]);

        for _ in 0..detect / self.min_line + 2 {
            let temp_a = offset_ex(&from_border_a[..], min_line);
            let temp_b = offset_ex(&from_border_b[..], min_line);
            from_border_a = diff_ex(&temp_a[..], &temp_b[..]);
            from_border_b = diff_ex(&temp_b[..], &temp_a[..]);
        }

        (from_border_a, from_border_b)
    }

    /// InterlockingGenerator.cpp:86-145. Special handling for thin strips of material: expand the meshes into each other
    /// where they need it, namely when a thin strip of material needs to be attached. Only do this special handling if
    /// there's actually microstructure nearby that needs to be adhered to.
    fn handle_thin_areas(&mut self, has_all_meshes: &Cells) -> Result<()> {
        let number_of_beams_detect = self.boundary_avoidance;
        let number_of_beams_expand = self.boundary_avoidance - 1;
        const ROUNDING_ERRORS: Coord = 5;

        let max_beam_width = self.beam_width;
        let detect = (max_beam_width * number_of_beams_detect + ROUNDING_ERRORS) as f32;
        let expand = (max_beam_width * number_of_beams_expand + ROUNDING_ERRORS) as f32;
        let close_gaps = (self.min_line / 4) as f32;
        let rounding_errors = ROUNDING_ERRORS as f32;
        let layer_count = self.print_object.layers.len();

        // Make an inclusionary polygon, to only actually handle thin areas near actual microstructures (so not in skin for example).
        let mut near_interlock_per_layer = vec![Polygons::new(); layer_count];
        for cell in has_all_meshes {
            let bottom = self.vu.to_lower_corner(*cell)[2] as usize;
            for near_interlock in near_interlock_per_layer.iter_mut().skip(bottom).take(self.cell_size[2] as usize) {
                near_interlock.push(self.vu.to_polygon(*cell));
            }
        }
        let (cos_angle, sin_angle) = ((self.rotation as f64).cos(), (self.rotation as f64).sin());

        // Only alter layers when they are present in both meshes, zip should take care if that.
        let this = &*self;
        let new_slices = PrintObject::parallel_for(layer_count, |layer_nr| {
            let mut near_interlock = offset(&union_(&closing(&near_interlock_per_layer[layer_nr][..], rounding_errors)[..])[..], detect);
            // FIDELITY-NOTE: the cells are turned by `rotation` a second time, where they should be turned back (the C++ of
            // Bambu Studio has `-rotation` here).
            for polygon in &mut near_interlock {
                libslic3r::multi_point::rotate(&mut polygon.points, cos_angle, sin_angle);
            }

            let polys_a = this.slices(layer_nr, this.region_a_index);
            let polys_b = this.slices(layer_nr, this.region_b_index);

            let (from_border_a, from_border_b) = this.grow_border_areas_perpendicular(&polys_a, &polys_b, max_beam_width * number_of_beams_detect + ROUNDING_ERRORS);

            // Get the areas of each mesh that are _not_ thin (large), by performing a morphological open.
            let large_a = opening_ex(&polys_a[..], detect);
            let large_b = opening_ex(&polys_b[..], detect);

            // Derive the area that the thin areas need to expand into (so the added areas to the thin strips) from the information we already have.
            let thin_expansion = |large_other: &ExPolygons, polys: &ExPolygons, large: &ExPolygons, from_border: &ExPolygons| {
                let thin = offset_ex(&diff_ex(&polys[..], &large[..])[..], expand);
                let near = intersection_ex(&intersection_ex(&large_other[..], &thin[..])[..], &near_interlock[..]);
                offset_ex(&intersection_ex(&near[..], &from_border[..])[..], rounding_errors)
            };
            let thin_expansion_a = thin_expansion(&large_b, &polys_a, &large_a, &from_border_a);
            let thin_expansion_b = thin_expansion(&large_a, &polys_b, &large_b, &from_border_b);

            // Expanded thin areas of the opposing polygon should 'eat into' the larger areas of the polygon,
            // and conversely, add the expansions to their own thin areas.
            let expanded = |polys: &ExPolygons, own: &ExPolygons, other: &ExPolygons| closing_ex(&diff_ex(&union_ex2(polys, own)[..], &other[..])[..], close_gaps);
            Ok((expanded(&polys_a, &thin_expansion_a, &thin_expansion_b), expanded(&polys_b, &thin_expansion_b, &thin_expansion_a)))
        })?;
        for (layer_nr, (slices_a, slices_b)) in new_slices.iter().enumerate() {
            self.set_slices(layer_nr, self.region_a_index, slices_a);
            self.set_slices(layer_nr, self.region_b_index, slices_b);
        }
        Ok(())
    }

    /// InterlockingGenerator.cpp:147-172
    fn generate_interlocking_structure(&mut self) -> Result<()> {
        let [voxels_a, voxels_b] = self.get_shell_voxels(self.interface_dilation)?;

        // perform union and intersection simultaneously: only the cells of both meshes are used
        let mut has_all_meshes: Cells = voxels_a.intersection(&voxels_b).copied().collect();

        if has_all_meshes.is_empty() {
            return Ok(());
        }

        let layer_regions = self.compute_unioned_volume_regions();

        if self.air_filtering {
            let air_cells = self.add_boundary_cells(&layer_regions, self.air_dilation)?;

            has_all_meshes.retain(|p| !air_cells.contains(p));

            self.handle_thin_areas(&has_all_meshes)?;
        }

        self.apply_microstructure_to_outlines(&has_all_meshes, &layer_regions)
    }

    /// InterlockingGenerator.cpp:174-196. Compute the voxels overlapping with the shell of both models. This includes the
    /// walls, but also top/bottom skin.
    fn get_shell_voxels(&self, kernel: &DilationKernel) -> Result<[Cells; 2]> {
        // mark all cells which contain some boundary
        let cells_of = |region: usize| {
            let rotated_polygons_per_layer: Vec<ExPolygons> = (0..self.print_object.layers.len())
                .map(|layer_nr| {
                    let mut rotated_polygons = self.slices(layer_nr, region);
                    expolygons_rotate(&mut rotated_polygons, self.rotation as f64);
                    rotated_polygons
                })
                .collect();
            self.add_boundary_cells(&rotated_polygons_per_layer, kernel)
        };
        Ok([cells_of(self.region_a_index)?, cells_of(self.region_b_index)?])
    }

    /// InterlockingGenerator.cpp:198-221. Compute the voxels overlapping with the shell of some layers. This includes the
    /// walls, but also top/bottom skin.
    fn add_boundary_cells(&self, layers: &[ExPolygons], kernel: &DilationKernel) -> Result<Cells> {
        let cells_per_layer = PrintObject::parallel_for(layers.len(), |layer_nr| {
            let cells = RefCell::new(Cells::new());
            let voxel_emplacer = |p: GridPoint3| {
                if p[2] >= 0 {
                    cells.borrow_mut().insert(p);
                }
                true
            };

            let z = layer_nr as Coord;
            self.vu.walk_dilated_polygons_multi(&layers[layer_nr], z, kernel, &voxel_emplacer);
            let mut skin = layers[layer_nr].clone();
            if layer_nr > 0 {
                skin = skin[..].xor_ex(&layers[layer_nr - 1][..], ApplySafetyOffset::No);
            }
            skin = opening_ex(&skin[..], self.cell_size[0] as f32 / 2.); // remove superfluous small areas, which would anyway be included because of walkPolygons
            self.vu.walk_dilated_areas_multi(&skin, z, kernel, &voxel_emplacer)?;
            Ok(cells.into_inner())
        })?;
        Ok(cells_per_layer.into_iter().flatten().collect())
    }

    /// InterlockingGenerator.cpp:223-240. Compute the regions occupied by both models. A morphological close is performed so
    /// that we don't register small gaps between the two models as being separate.
    fn compute_unioned_volume_regions(&self) -> Vec<ExPolygons> {
        let mut layer_regions: Vec<ExPolygons> = (0..self.print_object.layers.len())
            .map(|layer_nr| {
                let mut layer_region = self.slices(layer_nr, self.region_a_index);
                layer_region.extend(self.slices(layer_nr, self.region_b_index));
                layer_region = closing_ex(&layer_region[..], IGNORED_GAP); // Morphological close to merge meshes into single volume
                expolygons_rotate(&mut layer_region, self.rotation as f64);
                layer_region
            })
            .collect();
        layer_regions.push(ExPolygons::new()); // introduce ghost layer on top for correct skin computation of topmost layer.
        layer_regions
    }

    /// InterlockingGenerator.cpp:242-273. Generate the polygons for the beams of a single cell, the areas of each mesh of the
    /// even and of the odd layers.
    fn generate_microstructure(&self) -> [[Polygon; 2]; 2] {
        let [cell_x, cell_y, _] = self.cell_size;
        let beam_w_sum = self.beam_width + self.beam_width;
        let middle = cell_x * self.beam_width / beam_w_sum;
        let beam = |offset: Coord, width: Coord| {
            Polygon::from_points(vec![Point::new(offset, 0), Point::new(offset + width, 0), Point::new(offset + width, cell_y), Point::new(offset, cell_y)])
        };
        let even = [beam(0, middle), beam(middle, cell_x - middle)];
        let odd = even.clone().map(|mut polygon| {
            for p in &mut polygon.points {
                std::mem::swap(&mut p.x, &mut p.y);
            }
            polygon
        });
        [even, odd]
    }

    /// InterlockingGenerator.cpp:275-330. Change the outlines of the meshes with the computed interlocking structure.
    /// `layer_regions` is the total volume of the two meshes combined (and small gaps closed).
    fn apply_microstructure_to_outlines(&mut self, cells: &Cells, layer_regions: &[ExPolygons]) -> Result<()> {
        let cell_area_per_mesh_per_layer = self.generate_microstructure();

        let unapply_rotation = -self.rotation as f64;
        let max_layer_count = self.print_object.layers.len();

        // Every `beam_layer_count` number of layers are combined to an interlocking beam layer
        let num_interlocking_layers = max_layer_count.div_ceil(self.beam_layer_count);
        // for each mesh the structure on each layer
        let mut structure_per_layer = [vec![ExPolygons::new(); num_interlocking_layers], vec![ExPolygons::new(); num_interlocking_layers]];

        // Only compute cell structure for half the layers, because since our beams are two layers high, every odd layer of the structure will
        // be the same as the layer below.
        for grid_loc in cells {
            let bottom_corner = self.vu.to_lower_corner(*grid_loc);
            for (mesh_idx, structure) in structure_per_layer.iter_mut().enumerate() {
                let bottom = bottom_corner[2] as usize;
                for layer_nr in (bottom..(bottom + self.cell_size[2] as usize).min(max_layer_count)).step_by(self.beam_layer_count) {
                    let beam_layer = layer_nr / self.beam_layer_count;
                    let mut area_here = cell_area_per_mesh_per_layer[beam_layer % cell_area_per_mesh_per_layer.len()][mesh_idx].clone();
                    libslic3r::multi_point::translate(&mut area_here.points, Point::new(bottom_corner[0], bottom_corner[1]));
                    structure[beam_layer].push(ExPolygon::new(area_here));
                }
            }
        }

        for structure in &mut structure_per_layer {
            for layer_structure in structure {
                *layer_structure = union_ex(&layer_structure[..]);
                expolygons_rotate(layer_structure, unapply_rotation);
            }
        }

        let this = &*self;
        let new_slices = PrintObject::parallel_for(max_layer_count, |layer_nr| {
            let mut layer_outlines = layer_regions[layer_nr].clone();
            expolygons_rotate(&mut layer_outlines, unapply_rotation);
            let structure = |region_idx: usize| &structure_per_layer[region_idx][layer_nr / this.beam_layer_count];

            Ok([this.region_a_index, this.region_b_index].map(|region| {
                let region_idx = usize::from(region == this.region_b_index);
                let areas_here = intersection_ex(&structure(region_idx)[..], &layer_outlines[..]);
                let areas_other = structure(1 - region_idx);

                // reduce layer areas inward with beams from other mesh, extend layer areas outward with newly added beams
                union_ex2(&diff_ex(&this.slices(layer_nr, region)[..], &areas_other[..]), &areas_here)
            }))
        })?;
        for (layer_nr, [slices_a, slices_b]) in new_slices.iter().enumerate() {
            self.set_slices(layer_nr, self.region_a_index, slices_a);
            self.set_slices(layer_nr, self.region_b_index, slices_b);
        }
        Ok(())
    }
}

/// ClipperUtils.cpp:809-815 `union_ex(const ExPolygons &poly1, const ExPolygons &poly2, bool safety_offset_)`
fn union_ex2(poly1: &ExPolygons, poly2: &ExPolygons) -> ExPolygons {
    union_ex(&[&poly1[..], &poly2[..]].concat()[..])
}
