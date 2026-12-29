//! libqhullcpp QhullPoint.h (qhull 2020.2): `orgQhull::QhullPoint`, the coordinates of a point of a Qhull run.

/// `orgQhull::QhullPoint`: `point_coordinates` with `point_dimension` (the hull dimension).
#[derive(Clone, Copy, Debug)]
pub struct QhullPoint<'a> {
    point_coordinates: &'a [f64],
}

impl<'a> QhullPoint<'a> {
    /// `QhullPoint(const qhT *qqh, coordT *c)` (QhullPoint.h): dimension qh.hull_dim.
    pub fn new(point_coordinates: &'a [f64]) -> Self {
        QhullPoint { point_coordinates }
    }

    /// `coordinates()` (QhullPoint.h).
    pub fn coordinates(&self) -> &'a [f64] {
        self.point_coordinates
    }

    /// `dimension()` (QhullPoint.h).
    pub fn dimension(&self) -> usize {
        self.point_coordinates.len()
    }
}

impl std::ops::Index<usize> for QhullPoint<'_> {
    type Output = f64;
    /// `operator[](int idx)` (QhullPoint.h).
    fn index(&self, idx: usize) -> &f64 {
        &self.point_coordinates[idx]
    }
}
