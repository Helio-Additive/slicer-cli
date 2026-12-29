//! Eigen/src/Geometry/AlignedBox.h: `AlignedBox<Scalar, Dim>` as AABBTreeIndirect.hpp uses it (AlignedBox<float, 3>
//! and AlignedBox<double, 3> of the mesh trees, AlignedBox<coord_t, 2> of BoundingBoxWrapper): the box from
//! (min, max), extend(point), extend(box), diagonal(), contains(point), contains(box), intersects(box) and
//! squaredExteriorDistance(point). extend is cwiseMin / cwiseMax, evaluated as the engine's clang build does on
//! AArch64 (plugins/matrix_cwise_binary_ops.rs).
use crate::core::arch::neon::packet_math::{maxi, mini, pmax_lane, pmin_lane, PacketLane};

/// The coefficient operations of the scalar types the trees use.
pub trait BoxScalar: Copy + PartialOrd + std::ops::Sub<Output = Self> + std::ops::Add<Output = Self> {
    /// `0`
    const ZERO: Self;
    /// `cwiseMin` of an N-vector of this scalar.
    fn cwise_min<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N];
    /// `cwiseMax` of an N-vector of this scalar.
    fn cwise_max<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N];
    /// `dist2 += aux * aux` (contracted for floats).
    fn add_square(dist2: Self, aux: Self) -> Self;
}

/// Packet lanes for coefficients 0-1, the scalar `numext` function for a third (a 2- or 3-vector of float / double).
fn cwise_float<T: PacketLane, const N: usize>(a: &[T; N], b: &[T; N], lane: fn(T, T) -> T, scalar: fn(T, T) -> T) -> [T; N] {
    assert!(N == 2 || N == 3, "AlignedBox<float/double, {N}> is not one the engine uses");
    std::array::from_fn(|k| if k < 2 { lane(a[k], b[k]) } else { scalar(a[k], b[k]) })
}

impl BoxScalar for f32 {
    const ZERO: Self = 0.0;
    fn cwise_min<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        cwise_float(a, b, pmin_lane, mini)
    }
    fn cwise_max<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        cwise_float(a, b, pmax_lane, maxi)
    }
    fn add_square(dist2: Self, aux: Self) -> Self {
        aux.mul_add(aux, dist2)
    }
}

impl BoxScalar for f64 {
    const ZERO: Self = 0.0;
    fn cwise_min<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        cwise_float(a, b, pmin_lane, mini)
    }
    fn cwise_max<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        cwise_float(a, b, pmax_lane, maxi)
    }
    fn add_square(dist2: Self, aux: Self) -> Self {
        aux.mul_add(aux, dist2)
    }
}

impl BoxScalar for i64 {
    const ZERO: Self = 0;
    fn cwise_min<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        std::array::from_fn(|k| mini(a[k], b[k]))
    }
    fn cwise_max<const N: usize>(a: &[Self; N], b: &[Self; N]) -> [Self; N] {
        std::array::from_fn(|k| maxi(a[k], b[k]))
    }
    fn add_square(dist2: Self, aux: Self) -> Self {
        dist2.wrapping_add(aux.wrapping_mul(aux))
    }
}

/// `AlignedBox<Scalar, Dim>`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AlignedBox<S: BoxScalar, const N: usize> {
    /// `m_min`
    pub min: [S; N],
    /// `m_max`
    pub max: [S; N],
}

impl<S: BoxScalar, const N: usize> AlignedBox<S, N> {
    /// `AlignedBox(min, max)`
    pub fn new(min: [S; N], max: [S; N]) -> Self {
        Self { min, max }
    }

    /// `AlignedBox(p)`: min = max = p.
    pub fn from_point(p: [S; N]) -> Self {
        Self { min: p, max: p }
    }

    /// `extend(p)`: `m_min = m_min.cwiseMin(p); m_max = m_max.cwiseMax(p);`
    pub fn extend_point(&mut self, p: &[S; N]) -> &mut Self {
        self.min = S::cwise_min(&self.min, p);
        self.max = S::cwise_max(&self.max, p);
        self
    }

    /// `extend(b)`: `m_min = m_min.cwiseMin(b.m_min); m_max = m_max.cwiseMax(b.m_max);`
    pub fn extend_box(&mut self, b: &Self) -> &mut Self {
        self.min = S::cwise_min(&self.min, &b.min);
        self.max = S::cwise_max(&self.max, &b.max);
        self
    }

    /// `diagonal()`: `max() - min()`.
    pub fn diagonal(&self) -> [S; N] {
        std::array::from_fn(|k| self.max[k] - self.min[k])
    }

    /// `contains(p)`: `(m_min.array() <= p.array()).all() && (p.array() <= m_max.array()).all()`.
    pub fn contains_point(&self, p: &[S; N]) -> bool {
        (0..N).all(|k| self.min[k] <= p[k]) && (0..N).all(|k| p[k] <= self.max[k])
    }

    /// `contains(b)`: `(m_min.array() <= b.min().array()).all() && (b.max().array() <= m_max.array()).all()`.
    pub fn contains_box(&self, b: &Self) -> bool {
        (0..N).all(|k| self.min[k] <= b.min[k]) && (0..N).all(|k| b.max[k] <= self.max[k])
    }

    /// `intersects(b)`: `(m_min.array() <= b.max().array()).all() && (b.min().array() <= m_max.array()).all()`.
    pub fn intersects(&self, b: &Self) -> bool {
        (0..N).all(|k| self.min[k] <= b.max[k]) && (0..N).all(|k| b.min[k] <= self.max[k])
    }

    /// `squaredExteriorDistance(p)` (AlignedBox.h 415-430): per coordinate below min or above max, `dist2 += aux * aux`.
    pub fn squared_exterior_distance(&self, p: &[S; N]) -> S {
        let mut dist2 = S::ZERO;
        for k in 0..N {
            if self.min[k] > p[k] {
                let aux = self.min[k] - p[k];
                dist2 = S::add_square(dist2, aux);
            } else if p[k] > self.max[k] {
                let aux = p[k] - self.max[k];
                dist2 = S::add_square(dist2, aux);
            }
        }
        dist2
    }
}
