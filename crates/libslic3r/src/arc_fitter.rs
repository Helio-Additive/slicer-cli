//! Arc fitting algorithm for converting linear segments to G2/G3 arc moves
//!
//! C++ Reference:
//! - ArcFitter.hpp
//! - ArcFitter.cpp
//!
//! This module analyzes sequences of linear moves and attempts to fit them
//! as circular arcs where appropriate. This reduces G-code size and can
//! improve motion smoothness on printers with arc support.

use crate::circle::{
    ArcDirection, ArcSegment, default_scaled_max_radius, DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE,
};
use crate::geometry::{Point, Polyline};
use crate::libslic3r::scaled_epsilon;
use crate::multi_point;
use crate::Result;

/// Type of movement path
/// ArcFitter.hpp:11-17
/// C++: enum class EMovePathType : unsigned char
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EMovePathType {
    // No movement
    // ArcFitter.hpp:13
    // C++: Noop_move,
    NoopMove,

    // Linear movement (G0/G1)
    // ArcFitter.hpp:14
    // C++: Linear_move,
    LinearMove,

    // Arc movement clockwise (G2)
    // ArcFitter.hpp:15
    // C++: Arc_move_cw,
    ArcMoveCw,

    // Arc movement counter-clockwise (G3)
    // ArcFitter.hpp:16
    // C++: Arc_move_ccw,
    ArcMoveCcw,
}

/// Data describing a fitted path segment
/// ArcFitter.hpp:20-42
/// C++: struct PathFittingData
#[derive(Debug, Clone)]
pub struct PathFittingData {
    // Index of first point in segment
    // ArcFitter.hpp:21
    // C++: size_t start_point_index;
    pub start_point_index: usize,

    // Index of last point in segment
    // ArcFitter.hpp:22
    // C++: size_t end_point_index;
    pub end_point_index: usize,

    // Type of path (linear or arc)
    // ArcFitter.hpp:23
    // C++: EMovePathType path_type;
    pub path_type: EMovePathType,

    // Arc data (only valid for arc moves)
    // ArcFitter.hpp:25-26
    // C++: ArcSegment arc_data;
    pub arc_data: ArcSegment,
}

impl PathFittingData {
    // Create a new path fitting data entry
    pub fn new(
        start_point_index: usize,
        end_point_index: usize,
        path_type: EMovePathType,
        arc_data: ArcSegment,
    ) -> Self {
        PathFittingData {
            start_point_index,
            end_point_index,
            path_type,
            arc_data,
        }
    }

    // Check if this is a linear move
    // ArcFitter.hpp:28-30
    // C++: bool is_linear_move() { return (path_type == EMovePathType::Linear_move); }
    pub fn is_linear_move(&self) -> bool {
        self.path_type == EMovePathType::LinearMove
    }

    // Check if this is an arc move
    // ArcFitter.hpp:31-33
    // C++: bool is_arc_move() { return (path_type == EMovePathType::Arc_move_ccw || path_type == EMovePathType::Arc_move_cw); }
    pub fn is_arc_move(&self) -> bool {
        self.path_type == EMovePathType::ArcMoveCcw || self.path_type == EMovePathType::ArcMoveCw
    }

    // Reverse the arc direction
    // ArcFitter.hpp:34-39
    // C++: bool reverse_arc_path()
    pub fn reverse_arc_path(&mut self) -> bool {
        if !self.is_arc_move() || !self.arc_data.reverse() {
            return false;
        }

        // Update path type based on reversed direction
        // ArcFitter.hpp:37
        // C++: path_type = (arc_data.direction == ArcDirection::Arc_Dir_CCW) ? EMovePathType::Arc_move_ccw : EMovePathType::Arc_move_cw;
        self.path_type = match self.arc_data.direction {
            ArcDirection::CounterClockwise => EMovePathType::ArcMoveCcw,
            ArcDirection::Clockwise => EMovePathType::ArcMoveCw,
            ArcDirection::Unknown => self.path_type,
        };

        true
    }
}

/// Arc fitting algorithm
/// ArcFitter.hpp:44-50
/// C++: class ArcFitter
pub struct ArcFitter;

impl ArcFitter {
    // Analyze points and fit arcs where possible
    // ArcFitter.cpp:9-95
    // C++: void ArcFitter::do_arc_fitting(const Points& points, std::vector<PathFittingData>& result, double tolerance)
    pub fn do_arc_fitting(
        points: &[Point],
        result: &mut Vec<PathFittingData>,
        tolerance: f64,
    ) -> Result<()> {
        // Clear output and reserve space
        // ArcFitter.cpp:27-28
        // C++: result.clear();
        // C++: result.reserve(points.size() / 2);  //worst case size
        result.clear();
        result.reserve(points.len() / 2);

        // Handle trivial case of less than 3 points
        // ArcFitter.cpp:29-36
        // C++: if (points.size() < 3) {
        // C++:     PathFittingData data;
        // C++:     data.start_point_index = 0;
        // C++:     data.end_point_index = points.size() - 1;
        // C++:     data.path_type = EMovePathType::Linear_move;
        // C++:     result.push_back(data);
        // C++:     return;
        // C++: }
        if points.len() < 3 {
            result.push(PathFittingData::new(
                0,
                // `points.size() - 1` is size_t arithmetic: no points gives SIZE_MAX.
                points.len().wrapping_sub(1),
                EMovePathType::LinearMove,
                ArcSegment::new(),
            ));
            return Ok(());
        }

        // Initialize segment tracking variables
        // ArcFitter.cpp:38-44
        // C++: size_t front_index = 0;
        // C++: size_t back_index = 0;
        // C++: ArcSegment last_arc;
        // C++: bool can_fit = false;
        // C++: Points current_segment;
        // C++: current_segment.reserve(points.size());
        // C++: ArcSegment target_arc;
        let mut front_index = 0;
        let mut back_index = 0;
        let mut last_arc = ArcSegment::new();
        let mut current_segment = Vec::with_capacity(points.len());

        // Iterate through all points
        // ArcFitter.cpp:45
        // C++: for (size_t i = 0; i < points.size(); i++)
        for i in 0..points.len() {
            // Add point to current segment
            // ArcFitter.cpp:46-48
            // BBS: point in stack is not enough, build stack first
            // C++: back_index = i;
            // C++: current_segment.push_back(points[i]);
            back_index = i;
            current_segment.push(points[i]);

            // Need at least 3 points to fit an arc
            // ArcFitter.cpp:49-50
            // C++: if (back_index - front_index < 2)
            // C++:     continue;
            if back_index - front_index < 2 {
                continue;
            }

            // Calculate approximate segment length
            let approximate_length = Polyline::from_points(current_segment.clone()).length();

            // Try to fit current segment as an arc
            // ArcFitter.cpp:52-55
            // C++: can_fit = ArcSegment::try_create_arc(current_segment, target_arc, Polyline(current_segment).length(),
            // C++:                                       default_scaled_max_radius(),
            // C++:                                       tolerance,
            // C++:                                       DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE);
            let can_fit = ArcSegment::try_create_arc(
                &current_segment,
                approximate_length,
                default_scaled_max_radius(),
                tolerance,
                DEFAULT_ARC_LENGTH_PERCENT_TOLERANCE,
            );

            if let Some(target_arc) = can_fit {
                // Successfully fit as arc, save it temporarily
                // ArcFitter.cpp:56-58
                // BBS: can be fit as arc, then save arc data temperarily
                // C++: last_arc = target_arc;
                last_arc = target_arc;

                // If this is the last point, save the arc
                // ArcFitter.cpp:59-65
                // C++: if (back_index == points.size() - 1) {
                // C++:     result.emplace_back(std::move(PathFittingData{ front_index,
                // C++:                        back_index,
                // C++:                        last_arc.direction == ArcDirection::Arc_Dir_CCW ? EMovePathType::Arc_move_ccw : EMovePathType::Arc_move_cw,
                // C++:                        last_arc }));
                // C++:     front_index = back_index;
                // C++: }
                if back_index == points.len() - 1 {
                    // C++: last_arc.direction == ArcDirection::Arc_Dir_CCW ? Arc_move_ccw : Arc_move_cw
                    let path_type = if last_arc.direction == ArcDirection::CounterClockwise {
                        EMovePathType::ArcMoveCcw
                    } else {
                        EMovePathType::ArcMoveCw
                    };
                    result.push(PathFittingData::new(
                        front_index,
                        back_index,
                        path_type,
                        last_arc.clone(),
                    ));
                    front_index = back_index;
                }
            } else {
                // Cannot fit as arc
                if back_index - front_index > 2 {
                    // Previous segment (without current point) was a valid arc
                    // ArcFitter.cpp:67-73
                    // BBS: althought current point_stack can't be fit as arc,
                    // but previous must can be fit if removing the top in stack, so save last arc
                    // C++: result.emplace_back(std::move(PathFittingData{ front_index,
                    // C++:                    back_index - 1,
                    // C++:                    last_arc.direction == ArcDirection::Arc_Dir_CCW ? EMovePathType::Arc_move_ccw : EMovePathType::Arc_move_cw,
                    // C++:                    last_arc }));
                    // C++: last_arc.direction == ArcDirection::Arc_Dir_CCW ? Arc_move_ccw : Arc_move_cw
                    let path_type = if last_arc.direction == ArcDirection::CounterClockwise {
                        EMovePathType::ArcMoveCcw
                    } else {
                        EMovePathType::ArcMoveCw
                    };
                    result.push(PathFittingData::new(
                        front_index,
                        back_index - 1,
                        path_type,
                        last_arc.clone(),
                    ));
                } else {
                    // BBS: save the first segment as line move when 3 point-line can't be fit as arc move
                    // ArcFitter.cpp:75-79
                    // C++: if (result.empty() || result.back().path_type != EMovePathType::Linear_move)
                    // C++:     result.emplace_back(std::move(PathFittingData{front_index, front_index + 1, EMovePathType::Linear_move, ArcSegment()}));
                    // C++: else if(result.back().path_type == EMovePathType::Linear_move)
                    // C++:     result.back().end_point_index = front_index + 1;
                    if result.is_empty()
                        || result.last().unwrap().path_type != EMovePathType::LinearMove
                    {
                        result.push(PathFittingData::new(
                            front_index,
                            front_index + 1,
                            EMovePathType::LinearMove,
                            ArcSegment::new(),
                        ));
                    } else if result.last().unwrap().path_type == EMovePathType::LinearMove {
                        result.last_mut().unwrap().end_point_index = front_index + 1;
                    }
                }

                // Reset for next segment
                // ArcFitter.cpp:81-84
                // C++: front_index = back_index - 1;
                // C++: current_segment.clear();
                // C++: current_segment.push_back(points[front_index]);
                // C++: current_segment.push_back(points[front_index + 1]);
                front_index = back_index - 1;
                current_segment.clear();
                current_segment.push(points[front_index]);
                current_segment.push(points[front_index + 1]);
            }
        }

        // Handle remaining data
        // BBS: handle the remain data
        // ArcFitter.cpp:88-93
        // C++: if (front_index != back_index) {
        // C++:     if (result.empty() || result.back().path_type != EMovePathType::Linear_move)
        // C++:         result.emplace_back(std::move(PathFittingData{front_index, back_index, EMovePathType::Linear_move, ArcSegment()}));
        // C++:     else if (result.back().path_type == EMovePathType::Linear_move)
        // C++:         result.back().end_point_index = back_index;
        // C++: }
        if front_index != back_index {
            if result.is_empty() || result.last().unwrap().path_type != EMovePathType::LinearMove {
                result.push(PathFittingData::new(
                    front_index,
                    back_index,
                    EMovePathType::LinearMove,
                    ArcSegment::new(),
                ));
            } else if result.last().unwrap().path_type == EMovePathType::LinearMove {
                result.last_mut().unwrap().end_point_index = back_index;
            }
        }

        // Shrink result to actual size
        // ArcFitter.cpp:94
        // C++: result.shrink_to_fit();
        result.shrink_to_fit();

        Ok(())
    }

    // Perform arc fitting and simplify linear segments with Douglas-Peucker
    // ArcFitter.cpp:97-151
    // C++: void ArcFitter::do_arc_fitting_and_simplify(Points& points, std::vector<PathFittingData>& result, double tolerance)
    pub fn do_arc_fitting_and_simplify(
        points: &mut Vec<Point>,
        result: &mut Vec<PathFittingData>,
        tolerance: f64,
    ) -> Result<()> {
        // Step 1: Do arc fitting first
        // ArcFitter.cpp:99-102
        // C++: if (abs(tolerance) > SCALED_EPSILON)
        // C++:     ArcFitter::do_arc_fitting(points, result, tolerance);
        // C++: else
        // C++:     result.push_back(PathFittingData{ 0, points.size() - 1, EMovePathType::Linear_move, ArcSegment() });
        if tolerance.abs() > scaled_epsilon() {
            Self::do_arc_fitting(points, result, tolerance)?;
        } else {
            result.push(PathFittingData::new(
                0,
                points.len() - 1,
                EMovePathType::LinearMove,
                ArcSegment::new(),
            ));
        }

        // Step 2: Simplify linear segments with Douglas-Peucker
        // ArcFitter.cpp:107-111
        // C++: if (result.size() == 1 && result[0].path_type == EMovePathType::Linear_move) {
        // C++:     points = MultiPoint::_douglas_peucker(points, tolerance);
        // C++:     result[0].end_point_index = points.size() - 1;
        // C++:     return;
        // C++: }
        if result.len() == 1 && result[0].path_type == EMovePathType::LinearMove {
            *points = multi_point::douglas_peucker(points, tolerance);
            result[0].end_point_index = points.len() - 1;
            return Ok(());
        }

        // Mixed arc and linear segments - simplify each independently
        // BBS: has both arc part and straight part, we should spilit the straight part out and do DP simplify
        // ArcFitter.cpp:114-117
        // C++: Points simplified_points;
        // C++: simplified_points.reserve(points.size());
        // C++: simplified_points.push_back(points[0]);
        // C++: std::vector<size_t> reduce_count(result.size(), 0);
        let mut simplified_points = Vec::with_capacity(points.len());
        simplified_points.push(points[0]);
        let mut reduce_count = vec![0; result.len()];

        // Process each segment
        // ArcFitter.cpp:118
        // C++: for (size_t i = 0; i < result.size(); i++)
        for i in 0..result.len() {
            let start_index = result[i].start_point_index;
            let end_index = result[i].end_point_index;

            // Extract segment points
            // ArcFitter.cpp:127-130
            // C++: Points straight_or_arc_part;
            // C++: straight_or_arc_part.reserve(end_index - start_index + 1);
            // C++: for (size_t j = start_index; j <= end_index; j++)
            // C++:     straight_or_arc_part.push_back(points[j]);
            let mut segment_points = Vec::with_capacity(end_index - start_index + 1);
            for j in start_index..=end_index {
                segment_points.push(points[j]);
            }

            // Simplify segment with Douglas-Peucker
            // ArcFitter.cpp:131
            // C++: straight_or_arc_part = MultiPoint::_douglas_peucker(straight_or_arc_part, tolerance);
            let segment_points = multi_point::douglas_peucker(&segment_points, tolerance);

            // Track how many points were reduced
            // ArcFitter.cpp:133
            // C++: reduce_count[i] = end_index - start_index + 1 - straight_or_arc_part.size();
            reduce_count[i] = (end_index - start_index + 1) - segment_points.len();

            // Append simplified points (skip first to avoid duplication)
            // ArcFitter.cpp:135-137
            // C++: for (size_t j = 1; j < straight_or_arc_part.size(); j++) {
            // C++:     simplified_points.push_back(straight_or_arc_part[j]);
            // C++: }
            for j in 1..segment_points.len() {
                simplified_points.push(segment_points[j]);
            }
        }

        // Replace input points with simplified version
        // ArcFitter.cpp:140
        // C++: points = simplified_points;
        *points = simplified_points;

        // Update indices in result to match simplified points
        // ArcFitter.cpp:142-143
        // C++: for (size_t j = 1; j < reduce_count.size(); j++)
        // C++:     reduce_count[j] += reduce_count[j - 1];
        for j in 1..reduce_count.len() {
            reduce_count[j] += reduce_count[j - 1];
        }

        // Adjust segment indices
        // ArcFitter.cpp:144-149
        // C++: for (size_t j = 0; j < result.size(); j++) {
        // C++:     result[j].end_point_index -= reduce_count[j];
        // C++:     if (j != result.size() - 1)
        // C++:         result[j + 1].start_point_index = result[j].end_point_index;
        // C++: }
        for j in 0..result.len() {
            result[j].end_point_index -= reduce_count[j];
            if j != result.len() - 1 {
                result[j + 1].start_point_index = result[j].end_point_index;
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_path_fitting_data_is_linear() {
        let data = PathFittingData::new(0, 10, EMovePathType::LinearMove, ArcSegment::new());
        assert!(data.is_linear_move());
        assert!(!data.is_arc_move());
    }

    #[test]
    fn test_path_fitting_data_is_arc() {
        let data = PathFittingData::new(0, 10, EMovePathType::ArcMoveCcw, ArcSegment::new());
        assert!(!data.is_linear_move());
        assert!(data.is_arc_move());

        let data = PathFittingData::new(0, 10, EMovePathType::ArcMoveCw, ArcSegment::new());
        assert!(!data.is_linear_move());
        assert!(data.is_arc_move());
    }

    #[test]
    fn test_arc_fitting_empty() {
        let points = vec![];
        let mut result = Vec::new();

        // ArcFitter.cpp:29-36 takes the `points.size() < 3` branch: one linear move from 0 to
        // `points.size() - 1`, which wraps to SIZE_MAX. The pin gives n=1 start=0
        // end=18446744073709551615 type=Linear_move (a generator calling do_arc_fitting).
        ArcFitter::do_arc_fitting(&points, &mut result, 0.05).unwrap();
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].start_point_index, 0);
        assert_eq!(result[0].end_point_index, usize::MAX);
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);
    }

    #[test]
    fn test_arc_fitting_two_points() {
        let points = vec![Point::new(0, 0), Point::new(1000, 0)];
        let mut result = Vec::new();

        ArcFitter::do_arc_fitting(&points, &mut result, 0.05).unwrap();

        assert_eq!(result.len(), 1);
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);
        assert_eq!(result[0].start_point_index, 0);
        assert_eq!(result[0].end_point_index, 1);
    }

    #[test]
    fn test_arc_fitting_straight_line() {
        // Three collinear points - should result in linear move
        let points = vec![Point::new(0, 0), Point::new(500, 0), Point::new(1000, 0)];
        let mut result = Vec::new();

        ArcFitter::do_arc_fitting(&points, &mut result, 50_000.0).unwrap();

        assert_eq!(result.len(), 1);
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);
    }

    #[test]
    fn test_arc_fitting_quarter_circle() {
        // Points forming a 90-degree arc
        let quarter = |radius: f64| -> Vec<Point> {
            let steps = 10;
            (0..=steps)
                .map(|i| {
                    let angle = (i as f64) * std::f64::consts::PI / (2.0 * steps as f64);
                    Point::new((radius * angle.cos()).round() as i64, (radius * angle.sin()).round() as i64)
                })
                .collect()
        };

        // A radius of 1000 scaled units (10 um) is too small for an arc: the pin gives one linear
        // move [0-10] (a generator calling do_arc_fitting with tolerance 100000).
        let mut result = Vec::new();
        ArcFitter::do_arc_fitting(&quarter(1000.0), &mut result, 100_000.0).unwrap();
        assert_eq!(result.len(), 1);
        assert_eq!((result[0].start_point_index, result[0].end_point_index), (0, 10));
        assert_eq!(result[0].path_type, EMovePathType::LinearMove);

        // A radius of 10 mm with tolerance 5000: one counter-clockwise arc over all eleven points,
        // as the pin gives (the same generator).
        ArcFitter::do_arc_fitting(&quarter(1_000_000.0), &mut result, 5000.0).unwrap();
        assert_eq!(result.len(), 1);
        assert_eq!((result[0].start_point_index, result[0].end_point_index), (0, 10));
        assert_eq!(result[0].path_type, EMovePathType::ArcMoveCcw);
    }

    #[test]
    fn test_move_path_type_values() {
        assert_eq!(EMovePathType::NoopMove, EMovePathType::NoopMove);
        assert_ne!(EMovePathType::LinearMove, EMovePathType::ArcMoveCw);
        assert_ne!(EMovePathType::ArcMoveCw, EMovePathType::ArcMoveCcw);
    }
}
