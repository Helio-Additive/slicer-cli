//! PelletWallRibs.cpp of the pellet printers' overlay (from GingerSlicer's PrintObject.cpp): the plan of the wall ribs of an
//! object.

use crate::clipper_utils::*;
use crate::pellet_single_path::{distance, is_single_path, vector};
use crate::wall_ribs::{middle, moved, plan_wall_ribs, rib_segment_conflicts, splice_wall_stub, wall_rib_link_supported, Link, WallRibParams, WallRibSupport};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionPath};
use libslic3r::geometry::{BoundingBox, Line, Point, Polygon, Polygons, Polyline};
use libslic3r::layer::{Layer, LayerRegion, WallRibMerge};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::Surface;
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use libslic3r_snapmaker::print_object::{printing_region_config, throw_if_canceled};

fn region_config(layerm: &LayerRegion) -> &DynamicPrintConfig {
    layerm.region().config().engine_options.get()
}

/// Walls of two filaments are printed apart, and walls that follow a sloped top have a height the plan does not know: neither can
/// be joined.
fn prints_wall_ribs(print_config: &DynamicPrintConfig, config: &DynamicPrintConfig) -> bool {
    is_single_path(print_config, config)
        && config.boolean("single_path_wall_ribs")
        && config.int("outer_wall_filament_id") == config.int("inner_wall_filament_id")
        && !config.boolean("zaa_enabled")
}

/// Whether the walls of this region can carry the stub of a rib: the plan of a region is printed only when the region has ribs on,
/// and the two beads of a stub touch only when they are as wide as the rib's.
fn can_carry_stub(print_config: &DynamicPrintConfig, config: &DynamicPrintConfig, rib_config: &DynamicPrintConfig) -> bool {
    prints_wall_ribs(print_config, config)
        && ["outer_wall_line_width", "inner_wall_line_width"].iter().all(|key| {
            let (a, b) = (config.float_or_percent(key), rib_config.float_or_percent(key));
            a.value == b.value && a.percent == b.percent
        })
}

/// The islands of the walls of a region.
fn islands(layerm: &LayerRegion) -> impl Iterator<Item = &[ExtrusionEntityType]> {
    layerm.perimeter_islands.iter().map(|(range, _)| &layerm.perimeters.entities[range.clone()])
}

fn loops(island: &[ExtrusionEntityType]) -> impl Iterator<Item = &ExtrusionLoop> {
    island.iter().filter_map(|ee| match ee {
        ExtrusionEntityType::Loop(extrusion_loop) => Some(extrusion_loop),
        _ => None,
    })
}

fn append_polyline(out: &mut Vec<Line>, polyline: Polyline) {
    out.extend(polyline.points.windows(2).map(|p| Line::new(p[0], p[1])));
}

/// The lines of an entity that is neither a loop nor a collection.
fn append_open_lines(out: &mut Vec<Line>, ee: &ExtrusionEntityType) {
    match ee {
        ExtrusionEntityType::Path(path) => append_polyline(out, path.as_polyline()),
        ExtrusionEntityType::MultiPath(multi_path) => append_polyline(out, multi_path.as_polyline()),
        ExtrusionEntityType::Loop(_) | ExtrusionEntityType::Collection(_) => {}
    }
}

/// The gap fill of a region, printed between its walls, as obstacles.
fn append_gap_lines(out: &mut Vec<Line>, layerm: &LayerRegion) {
    for ee in &layerm.thin_fills.flatten(false).entities {
        match ee {
            ExtrusionEntityType::Loop(extrusion_loop) => append_polyline(out, extrusion_loop.as_polyline()),
            ee => append_open_lines(out, ee),
        }
    }
}

/// The walls of a region as obstacles.
fn append_wall_lines(out: &mut Vec<Line>, layerm: &LayerRegion) {
    for ee in islands(layerm).flatten() {
        match ee {
            ExtrusionEntityType::Loop(extrusion_loop) => out.extend(extrusion_loop.polygon().lines()),
            ee => append_open_lines(out, ee),
        }
    }
}

/// What the layer offers the next one to stand on.
fn support_of_layer(layer: &Layer, prev_corridors: Polygons) -> WallRibSupport {
    let regions = || layer.regions().iter();
    WallRibSupport {
        first_layer: false,
        prev_corridors,
        prev_walls: regions().flat_map(islands).flat_map(loops).map(|extrusion_loop| extrusion_loop.polygon()).collect(),
        prev_solid: regions().flat_map(|layerm| &layerm.fill_surfaces.surfaces).filter(|s| s.is_solid()).map(|s| s.expolygon.clone()).collect(),
    }
}

/// Cuts `carve` out of the fill surfaces of every region of the layer.
fn carve_fill_surfaces(layer: &mut Layer, carve: &[Polygon]) {
    for layerm in layer.regions_mut() {
        let surfaces = std::mem::take(&mut layerm.fill_surfaces.surfaces);
        for surface in surfaces {
            for expolygon in diff_ex(&surface.expolygon, carve) {
                layerm.fill_surfaces.surfaces.push(Surface { expolygon, ..surface.clone() });
            }
        }
    }
}

/// The rib that needs a buttress: its layer, line width and the settings of its walls.
struct Rib<'a> {
    layer_idx: usize,
    width: f64,
    print_config: &'a DynamicPrintConfig,
    config: &'a DynamicPrintConfig,
}

/// The wall that a stub rides.
#[derive(Clone, Copy)]
enum Ride {
    /// a merge of the layer
    Merge(usize),
    /// a loop that no merge has taken, of this region
    Loop(usize),
}

/// The stub on one layer below a rib.
struct Stub {
    foot: Point,
    ride: Ride,
    /// the wall as it is, and with the stub
    wall: Polygon,
    spliced: Polygon,
    quad: Polygon,
    /// the stub rests on real material: nothing is needed below it
    grounded: bool,
}

impl Rib<'_> {
    fn stagger(&self) -> Coord {
        scale_(self.width) as Coord
    }

    /// The stub of length `len` on the layer, from the wall nearest to `base`. None when this wall cannot carry it.
    fn stub_on_layer(&self, layers: &[Layer], below_idx: usize, base: Point, dir: (f64, f64), len: f64) -> Option<Stub> {
        let below = &layers[below_idx];
        let stagger = self.stagger();
        let can_carry = |region_id: usize| can_carry_stub(self.print_config, region_config(&below.regions()[region_id]), self.config);

        // What this layer will EMIT: merged rib walks and the plain loops not consumed by any merge. These are both the ride
        // candidates and the obstacle field; the open printed beads join the field as foreign.
        let mut beads: Vec<(Polygon, Ride)> = Vec::new();
        let mut foreign: Vec<Line> = Vec::new();
        for (m, merge) in below.wall_ribs.iter().enumerate() {
            if can_carry(merge.region_id) {
                beads.push((merge.merged.clone(), Ride::Merge(m)));
            } else {
                foreign.extend(merge.merged.lines());
            }
        }
        for (region_id, layerm) in below.regions().iter().enumerate() {
            append_gap_lines(&mut foreign, layerm);
            for ee in islands(layerm).flatten() {
                let ExtrusionEntityType::Loop(extrusion_loop) = ee else {
                    append_open_lines(&mut foreign, ee);
                    continue;
                };
                let first_point = extrusion_loop.first_point();
                if below.wall_ribs.iter().any(|merge| merge.loop_keys.contains(&first_point)) {
                    continue; // represented by the walk that consumed it
                }
                if extrusion_loop.print_after_infill || !can_carry(region_id) {
                    foreign.extend(extrusion_loop.polygon().lines());
                } else {
                    beads.push((extrusion_loop.polygon(), Ride::Loop(region_id)));
                }
            }
        }

        // The stub rides the wall nearest to the base.
        let mut best = f64::MAX;
        let mut foot = base;
        let mut nearest = None;
        for (i, (bead, _)) in beads.iter().enumerate() {
            let projection = bead.point_projection(&base);
            let d = distance(base, projection);
            if d < best {
                (best, foot, nearest) = (d, projection, Some(i));
            }
        }
        if best > stagger as f64 {
            return None; // no wall continues under the base: this side cannot carry it
        }
        let (wall, ride) = beads.swap_remove(nearest?);
        foreign.extend(beads.iter().flat_map(|(bead, _)| bead.lines()));

        let tip = moved(foot, dir, len);
        if rib_segment_conflicts(foot, tip, stagger, &wall.lines(), &[], &foreign) {
            return None; // the stub would extrude across or along another bead down here
        }
        let grounded = below_idx == 0 || {
            let under = &layers[below_idx - 1];
            let corridors = under.wall_ribs.iter().flat_map(|merge| merge.corridors.iter().cloned()).collect();
            wall_rib_link_supported(foot, tip, stagger, &support_of_layer(under, corridors))
        };
        let (spliced, quad) = splice_wall_stub(&wall, foot, tip, stagger)?;
        Some(Stub { foot, ride, wall, spliced, quad, grounded })
    }

    fn grow(&self, below: &mut Layer, stub: Stub) {
        let corridors = offset(&stub.quad, scale_(0.5 * self.width) as f32);
        match stub.ride {
            Ride::Merge(m) => {
                let merge = &mut below.wall_ribs[m];
                merge.merged = stub.spliced;
                merge.corridors.extend(corridors);
            }
            Ride::Loop(region_id) => below.wall_ribs.push(WallRibMerge {
                loop_keys: vec![stub.wall.points[0]],
                merged: stub.spliced,
                corridors,
                region_id,
                ..WallRibMerge::default()
            }),
        }
        // A quarter bead less than the beads' true footprint, so the surrounding fill fuses into the stub flanks.
        carve_fill_surfaces(below, &offset(&stub.quad, scale_(0.25 * self.width) as f32));
    }

    /// Carries the rib down along the wall at `from`: on each layer below, the wall grows an out-and-back stub whose tip pulls
    /// back by the self-support step per layer. The chain ends when the stub melts back into its wall, rests on real material of
    /// the layer below it, or reaches the bed. `on_stub` gets each stub with its layer.
    fn try_side(&self, from: Point, toward: Point, layers: &mut dyn LayersBelow) -> bool {
        let stagger = self.stagger() as f64;
        let whole = vector(from, toward);
        let gap = distance(from, toward);
        if gap <= 2. * stagger {
            return true; // the loops nearly touch: the rib hangs off both walls as it is
        }
        let dir = (whole.0 / gap, whole.1 / gap);
        let mut len = gap;
        let mut base = from;
        for below_idx in (0..self.layer_idx).rev() {
            // A bead may overhang the one below it by about half its width.
            len -= 0.5 * stagger;
            if len <= stagger {
                return true; // melted back into the wall: the buttress rests on the wall itself
            }
            let Some(stub) = self.stub_on_layer(layers.layers(), below_idx, base, dir, len) else { return false };
            let grounded = stub.grounded;
            base = stub.foot;
            layers.on_stub(self, below_idx, stub);
            if grounded {
                return true;
            }
        }
        true // walked out at the bottom of the object: the last stub sat on the bed
    }

    /// One wall is enough to carry the buttress down (the walk side is tried first, then the spliced loop's side).
    fn can_found(&self, layers: &[Layer], (a, b): Link) -> bool {
        self.try_side(a, b, &mut DryRun(layers)) || self.try_side(b, a, &mut DryRun(layers))
    }

    /// Grows the buttress of a rib link. A side is fully dry-run before anything is changed on it.
    fn build(&self, layers: &mut [Layer], (a, b): Link) -> bool {
        for (from, toward) in [(a, b), (b, a)] {
            if self.try_side(from, toward, &mut DryRun(layers)) {
                return self.try_side(from, toward, &mut Materialize(layers));
            }
        }
        false
    }
}

/// The layers a buttress goes down through, and what is done with its stubs.
trait LayersBelow {
    fn layers(&self) -> &[Layer];
    fn on_stub(&mut self, rib: &Rib, layer_idx: usize, stub: Stub);
}

struct DryRun<'l>(&'l [Layer]);

impl LayersBelow for DryRun<'_> {
    fn layers(&self) -> &[Layer] {
        self.0
    }
    fn on_stub(&mut self, _rib: &Rib, _layer_idx: usize, _stub: Stub) {}
}

struct Materialize<'l>(&'l mut [Layer]);

impl LayersBelow for Materialize<'_> {
    fn layers(&self) -> &[Layer] {
        self.0
    }
    fn on_stub(&mut self, rib: &Rib, layer_idx: usize, stub: Stub) {
        rib.grow(&mut self.0[layer_idx], stub);
    }
}

/// Whether one of the points of the link is in the zone.
fn is_in_zone(zone: &BoundingBox, &(a, b): &Link) -> bool {
    zone.contains_point(&a) || zone.contains_point(&b) || zone.contains_point(&middle(a, b))
}

/// The walls of an island: the loops a rib can join, the other beads, and the longest path.
fn walls_of_island(island: &[ExtrusionEntityType]) -> (Polygons, Vec<Line>, Option<&ExtrusionPath>) {
    let mut polygons = Polygons::new();
    let mut obstacles = Vec::new();
    let mut dom: Option<(f64, &ExtrusionPath)> = None;
    for ee in island {
        let ExtrusionEntityType::Loop(extrusion_loop) = ee else {
            append_open_lines(&mut obstacles, ee);
            continue;
        };
        if extrusion_loop.paths.is_empty() {
            continue;
        }
        if extrusion_loop.print_after_infill {
            // OrcaSlicer prints this loop in a second pass, after the infill that holds it.
            obstacles.extend(extrusion_loop.polygon().lines());
            continue;
        }
        for path in &extrusion_loop.paths {
            let length = path.length();
            if dom.is_none_or(|(dom_len, _)| length > dom_len) {
                dom = Some((length, path));
            }
        }
        polygons.push(extrusion_loop.polygon());
    }
    (polygons, obstacles, dom.map(|(_, path)| path))
}

/// `PrintObject::generate_wall_ribs()`. For every layer (sequential, bottom-up), the closed wall loops of each island are planned
/// into ONE walk with rib connectors. The rib corridors are subtracted from the layer's fill surfaces, and each rib is anchored to
/// the PREVIOUS layer's rib position when the local geometry still allows it. The G-code export consumes the stored plan by
/// matching loop first points.
pub fn generate_wall_ribs(this: &mut PrintObject) -> Result<()> {
    this.layers.iter_mut().for_each(|layer| layer.wall_ribs.clear());
    let print_config = this.print().config().engine_options.get().clone();
    let enabled = (0..this.num_printing_regions()).any(|region_id| prints_wall_ribs(&print_config, printing_region_config(this, region_id)));
    if !enabled {
        return Ok(());
    }

    let mut prev_links: Vec<Link> = Vec::new();
    let mut support = WallRibSupport { first_layer: true, ..WallRibSupport::default() };
    for layer_idx in 0..this.layers.len() {
        throw_if_canceled(this)?;
        let mut layer_links: Vec<Link> = Vec::new();
        let mut claimed_zones: Vec<BoundingBox> = Vec::new();
        let mut corridors = Polygons::new();
        let mut carve = Polygons::new();
        // Collected for EVERY layer (also rib-less ones) so the next layer's support test always sees the real material below.
        let mut next_support = support_of_layer(&this.layers[layer_idx], Polygons::new());
        for region_id in 0..this.layers[layer_idx].regions().len() {
            let layer = &this.layers[layer_idx];
            let layerm = &layer.regions()[region_id];
            let config = region_config(layerm).clone();
            if !prints_wall_ribs(&print_config, &config) {
                continue;
            }
            let mut other_walls = Vec::new();
            for (other_id, other) in layer.regions().iter().enumerate() {
                append_gap_lines(&mut other_walls, other);
                if other_id != region_id {
                    append_wall_lines(&mut other_walls, other);
                }
            }
            for island_idx in 0..islands(&this.layers[layer_idx].regions()[region_id]).count() {
                let layer = &this.layers[layer_idx];
                let Some(island) = islands(&layer.regions()[region_id]).nth(island_idx) else { continue };
                let (loops, mut extra_obstacles, dom) = walls_of_island(island);
                let Some(width) = dom.map(|dom| dom.width).filter(|_| loops.len() >= 2) else { continue };
                extra_obstacles.extend_from_slice(&other_walls);

                // Column memory is PER ISLAND: only links near this island's loops feed the reuse / near-dead logic.
                let mut island_bb = BoundingBox::new();
                loops.iter().for_each(|polygon| island_bb.merge(&polygon.bounding_box()));
                island_bb.offset(8. * scale_(width));
                let island_prev: Vec<Link> = prev_links.iter().copied().filter(|link| is_in_zone(&island_bb, link)).collect();

                let rib = Rib { layer_idx, width, print_config: &print_config, config: &config };
                let half_bead = scale_(0.5 * width) as Coord;
                let params = WallRibParams {
                    stagger: rib.stagger(),
                    corridor_offset: half_bead,
                    max_link_length: scale_(config.float("single_path_wall_rib_max_length")) as Coord,
                    // About 45 deg of lean, whichever of half a bead / one layer height is smaller.
                    max_drift: half_bead.min(scale_(layer.height) as Coord),
                    extra_obstacles: &extra_obstacles,
                    support: &support,
                    can_found: &|a, b| rib.can_found(&this.layers, (a, b)),
                };
                let Some((mut merge, founded_links)) = plan_wall_ribs(&loops, &params, &island_prev) else { continue };
                // Grow the foundation buttresses FIRST: only a fully grounded plan may be accepted. Earlier links of this very
                // island change the lower layers between the dry-run and this, so a late failure is still possible.
                if !founded_links.into_iter().all(|link| rib.build(&mut this.layers, link)) {
                    continue; // its loops print unmerged this layer
                }
                claimed_zones.push(island_bb);
                corridors.extend(merge.corridors.iter().cloned());
                // The fill is carved a quarter bead LESS than the full corridor, so its lines fuse with the rib flanks.
                carve.extend(offset(merge.corridors.as_slice(), -(scale_(0.25 * width) as f32)));
                layer_links.extend_from_slice(&merge.links);
                merge.region_id = region_id;
                this.layers[layer_idx].wall_ribs.push(merge);
            }
        }
        if !carve.is_empty() {
            carve_fill_surfaces(&mut this.layers[layer_idx], &carve);
        }
        // Column memory: the new links supersede the old ones ZONE BY ZONE, never wholesale.
        layer_links.extend(prev_links.iter().copied().filter(|link| !claimed_zones.iter().any(|zone| is_in_zone(zone, link))));
        prev_links = layer_links;
        next_support.prev_corridors = corridors;
        support = next_support;
    }
    Ok(())
}
