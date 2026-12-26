//! OrcaSlicer's `Support/BeltFloorContext.cpp` and `.hpp`: the belt of a belt printer as the floor of the supports, and the
//! half-planes on either side of it at the height of a layer.

use libslic3r::geometry::{Point, Polygon, Polygons};
use libslic3r::libslic3r::{unscale, EPSILON};
use libslic3r::slicing::BeltFloorParams;
use libslic3r::support::support_material::material::SupportFloor;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;

/// BeltFloorContext.hpp:25-94 `class BeltFloorContext`; an inactive one is `None`.
#[derive(Debug, Clone, Copy)]
pub struct BeltFloorContext {
    pub shear_factor: f64,
    /// 0 = X, 1 = Y
    pub from_axis: usize,
    pub z_shift: f64,
    pub floor_offset: f64,
}

impl SupportFloor for BeltFloorContext {
    /// The belt side of the belt at `print_z`, where no support can stand.
    fn surface_polygon(&self, print_z: f64) -> Polygons {
        self.half_plane(print_z, true)
    }

    /// The other side, where support is allowed.
    fn valid_region_polygon(&self, print_z: f64) -> Polygons {
        self.half_plane(print_z, false)
    }
}

impl BeltFloorContext {
    /// BeltFloorContext.cpp:15-29 `init()`: in the coordinates of the layers' print_z.
    pub fn new<C: ConfigAccess + ?Sized>(floor: &BeltFloorParams, print_config: &C) -> Option<Self> {
        (floor.shear_factor.abs() >= EPSILON).then(|| BeltFloorContext {
            shear_factor: floor.shear_factor,
            from_axis: floor.from_axis,
            z_shift: floor.z_shift,
            floor_offset: print_config.float("belt_support_floor_offset"),
        })
    }

    /// BeltFloorContext.cpp:31-40 `init_local()`: in the coordinates of the object, `global_z_offset` below the layers'.
    pub fn new_local<C: ConfigAccess + ?Sized>(floor: &BeltFloorParams, print_config: &C, global_z_offset: f64) -> Option<Self> {
        Self::new(floor, print_config).map(|context| BeltFloorContext { z_shift: context.z_shift - global_z_offset, ..context })
    }

    /// The Z of the belt at a point of the slicing coordinates.
    pub fn floor_print_z(&self, pos_slicing: Point) -> f64 {
        let pos = unscale(if self.from_axis == 0 { pos_slicing.x } else { pos_slicing.y });
        self.shear_factor.mul_add(pos, self.floor_offset) + self.z_shift
    }

    /// The coordinate of `from_axis` (mm) where the belt crosses the plane at `print_z`.
    pub fn cutoff_u(&self, print_z: f64) -> f64 {
        (print_z - self.z_shift - self.floor_offset) / self.shear_factor
    }

    /// BeltFloorContext.cpp:75-136 `half_plane()`
    fn half_plane(&self, print_z: f64, belt_surface: bool) -> Polygons {
        let cutoff = scale_(self.cutoff_u(print_z)) as i64;
        let large = scale_(1e3) as i64;
        // For shear_factor > 0 the belt is on the side of the higher coordinates.
        let high_side = (self.shear_factor > 0.) == belt_surface;
        let (lo, hi) = if high_side { (cutoff, large) } else { (-large, cutoff) };
        let points = if self.from_axis == 0 {
            [(lo, -large), (hi, -large), (hi, large), (lo, large)]
        } else {
            [(-large, lo), (large, lo), (large, hi), (-large, hi)]
        };
        vec![Polygon::from_points(points.map(|(x, y)| Point::new(x, y)).to_vec())]
    }
}
