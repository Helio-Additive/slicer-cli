//! CGAL/Polygon_mesh_processing/repair_polygon_soup.h (CGAL 5.4): `PMP::repair_polygon_soup(points,
//! polygons)` with the default named parameters, as TextureToColor/Repair.hpp:142 calls it on
//! `std::vector<Epick::Point_3>` and `std::vector<std::vector<std::size_t>>`.
//!
//! `Less_xyz_3` / `Equal_3` of `Epick` compare the double coordinates (lexicographically); the
//! `std::map<Point_3, std::size_t, Less_xyz_3>` containers are `BTreeMap`s keyed by the
//! coordinates with that order. `collect_duplicate_polygons`' `std::unordered_set` only answers
//! "is an equal canonical polygon there, and which one was inserted first", which a hash map keyed
//! by the canonical polygon answers the same; the `Duplicate_collector`'s
//! `std::unordered_map<P_ID, std::vector<P_ID>>` is iterated, so it is libc++'s
//! ([`crate::libcxx_unordered_map`]).

use std::cmp::Ordering;
use std::collections::{BTreeMap, HashMap};

use crate::libcxx_unordered_map::LibcxxUnorderedMap;
use crate::surface_mesh::Point_3;

type P_ID = usize;
type Polygon_3 = Vec<usize>;

/// `Epick::Less_xyz_3` as a total order on finite coordinates.
#[derive(Debug, Clone, Copy)]
struct Xyz(Point_3);

impl PartialEq for Xyz {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Xyz {}
impl PartialOrd for Xyz {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Xyz {
    fn cmp(&self, o: &Self) -> Ordering {
        // compare_lexicographically_xyzC3: x, then y, then z (`<` on doubles)
        for k in 0..3 {
            if self.0[k] < o.0[k] {
                return Ordering::Less;
            }
            if o.0[k] < self.0[k] {
                return Ordering::Greater;
            }
        }
        Ordering::Equal
    }
}

fn less_xyz_3(p: &Point_3, q: &Point_3) -> bool {
    Xyz(*p) < Xyz(*q)
}

fn equal_3(p: &Point_3, q: &Point_3) -> bool {
    p[0] == q[0] && p[1] == q[1] && p[2] == q[2]
}

/// repair_polygon_soup.h 114-140, `internal::simplify_polygon(points, polygon, traits)`.
pub fn simplify_polygon(points: &[Point_3], polygon: &mut Polygon_3) -> bool {
    let ini_polygon_size = polygon.len();

    let mut i: isize = 0;
    while (i as usize) < polygon.len() {
        let s = polygon.len();
        if s == 1 {
            break;
        }

        let iu = i as usize;
        let ni = (iu + 1) % s;
        if polygon[iu] == polygon[ni] || equal_3(&points[polygon[iu]], &points[polygon[ni]]) {
            // polygon.erase(polygon.begin() + i--);
            polygon.remove(iu);
            i -= 1;
        }
        i += 1;
    }

    let removed_points_n = ini_polygon_size - polygon.len();
    removed_points_n != 0
}

/// repair_polygon_soup.h 167-193, `internal::simplify_polygons_in_polygon_soup(points, polygons, traits)`.
pub fn simplify_polygons_in_polygon_soup(points: &[Point_3], polygons: &mut [Polygon_3]) -> usize {
    let mut simplified_polygons_n = 0;
    for polygon in polygons.iter_mut() {
        if polygon.len() <= 1 {
            continue;
        }
        if simplify_polygon(points, polygon) {
            simplified_polygons_n += 1;
        }
    }
    simplified_polygons_n
}

/// repair_polygon_soup.h 221-299, `internal::split_pinched_polygons_in_polygon_soup(points, polygons, traits)`.
pub fn split_pinched_polygons_in_polygon_soup(points: &[Point_3], polygons: &mut Vec<Polygon_3>) -> usize {
    let mut new_polygons_n = 0;

    let mut polygon_index: P_ID = 0;
    while polygon_index < polygons.len() {
        let ini_polygon_size = polygons[polygon_index].len();

        if ini_polygon_size <= 3 {
            polygon_index += 1;
            continue;
        }

        // std::map<Point_3, std::size_t, Less_xyz_3>
        let mut unique_points: BTreeMap<Xyz, usize> = BTreeMap::new();

        let polygon_size = polygons[polygon_index].len();
        for i in 0..polygon_size {
            let p = points[polygons[polygon_index][i]];

            if let Some(&prev_id) = unique_points.get(&Xyz(p)) {
                // the map keeps the first position of the point
                let polygon = &polygons[polygon_index];
                let split_polygon_1: Polygon_3 = polygon[prev_id..i].to_vec();

                // might be pinched too, but it'll be checked later
                let mut split_polygon_2: Polygon_3 = polygon[..prev_id].to_vec();
                split_polygon_2.extend_from_slice(&polygon[i..]);

                polygons[polygon_index] = split_polygon_1;
                polygons.push(split_polygon_2);

                new_polygons_n += 1;
                break;
            }
            unique_points.insert(Xyz(p), i);
        }
        polygon_index += 1;
    }

    new_polygons_n
}

/// repair_polygon_soup.h 315-342, `internal::remove_invalid_polygons_in_polygon_soup(points, polygons)`
/// (`std::remove_if`: the kept polygons keep their order).
pub fn remove_invalid_polygons_in_polygon_soup(polygons: &mut Vec<Polygon_3>) -> usize {
    let before = polygons.len();
    polygons.retain(|polygon| polygon.len() > 2);
    before - polygons.len()
}

/// repair_polygon_soup.h 362-446, `remove_isolated_points_in_polygon_soup(points, polygons)`.
pub fn remove_isolated_points_in_polygon_soup(points: &mut Vec<Point_3>, polygons: &mut [Polygon_3]) -> usize {
    if points.is_empty() {
        return 0;
    }

    // If a point is not used, it is an isolated point
    let ini_points_size = points.len();
    let mut visited = vec![false; ini_points_size];
    let mut id_remapping: Vec<usize> = (0..ini_points_size).collect();

    for polygon in polygons.iter() {
        for &v in polygon.iter() {
            visited[v] = true;
        }
    }

    // Move the unused points to the end of the point range
    let mut first_unused_pos = ini_points_size;
    let mut i = 0usize;
    while i < ini_points_size {
        if i >= first_unused_pos {
            break;
        }

        if !visited[i] {
            let swap_position = first_unused_pos - 1;
            points.swap(swap_position, i);
            visited.swap(swap_position, i);
            id_remapping[swap_position] = i;
            first_unused_pos -= 1;
        } else {
            i += 1;
        }
    }

    // Actually remove the unused points
    let removed_points_n = ini_points_size - first_unused_pos;
    if removed_points_n == 0 {
        return removed_points_n;
    }

    points.truncate(first_unused_pos);

    // Renumber the polygons
    for polygon in polygons.iter_mut() {
        for v in polygon.iter_mut() {
            *v = id_remapping[*v];
        }
    }

    removed_points_n
}

/// repair_polygon_soup.h 478-550, `merge_duplicate_points_in_polygon_soup(points, polygons, np)`.
pub fn merge_duplicate_points_in_polygon_soup(points: &mut Vec<Point_3>, polygons: &mut [Polygon_3]) -> usize {
    let ini_points_n = points.len();
    let mut point_index = vec![0usize; ini_points_n];

    // std::map<Point_3, std::size_t, Less_xyz_3>
    let mut point_to_id: BTreeMap<Xyz, usize> = BTreeMap::new();

    let mut unique_points: Vec<Point_3> = Vec::with_capacity(ini_points_n);

    for i in 0..ini_points_n {
        let id = *point_to_id.entry(Xyz(points[i])).or_insert(unique_points.len());

        if id == unique_points.len() {
            unique_points.push(points[i]);
        }
        point_index[i] = id;
    }

    if unique_points.len() != ini_points_n {
        for polygon in polygons.iter_mut() {
            for v in polygon.iter_mut() {
                *v = point_index[*v];
            }
        }
        std::mem::swap(points, &mut unique_points);
    }

    ini_points_n - points.len()
}

/// repair_polygon_soup.h 563-600, `internal::canonical_polygon_markers(points, polygon, first, reversed, traits)`.
fn canonical_polygon_markers(points: &[Point_3], polygon: &Polygon_3) -> (usize, bool) {
    // std::min_element with Vertex_ID_comparer: the first of the smallest
    let mut first = 0usize;
    for k in 1..polygon.len() {
        if less_xyz_3(&points[polygon[k]], &points[polygon[first]]) {
            first = k;
        }
    }

    let last = polygon.len() - 1;
    let pos_prev = if first == 0 { last } else { first - 1 };
    let pos_next = if first == last { 0 } else { first + 1 };

    let reversed = less_xyz_3(&points[polygon[pos_prev]], &points[polygon[pos_next]]);
    (first, reversed)
}

/// repair_polygon_soup.h 602-625, `internal::construct_canonical_polygon_with_markers(polygon, first, reversed)`.
fn construct_canonical_polygon_with_markers(polygon: &Polygon_3, first: usize, reversed: bool) -> Polygon_3 {
    let polygon_size = polygon.len();
    let mut canonical_polygon = Vec::with_capacity(polygon_size);

    if reversed {
        let rfirst = polygon_size - 1 - first;
        let r: Vec<usize> = polygon.iter().rev().copied().collect();
        canonical_polygon.extend_from_slice(&r[rfirst..]);
        canonical_polygon.extend_from_slice(&r[..rfirst]);
    } else {
        canonical_polygon.extend_from_slice(&polygon[first..]);
        canonical_polygon.extend_from_slice(&polygon[..first]);
    }
    canonical_polygon
}

/// repair_polygon_soup.h 628-656, `internal::construct_canonical_polygon(points, polygon, reversed, traits)`.
fn construct_canonical_polygon(points: &[Point_3], polygon: &Polygon_3) -> (Polygon_3, bool) {
    if polygon.len() < 2 {
        return (polygon.clone(), false);
    }
    let (first, reversed) = canonical_polygon_markers(points, polygon);
    (construct_canonical_polygon_with_markers(polygon, first, reversed), reversed)
}

/// repair_polygon_soup.h 781-835, `internal::collect_duplicate_polygons(points, polygons, out, traits,
/// same_orientation = false)`: the groups of duplicates in the iteration order of the collector's
/// `std::unordered_map`.
fn collect_duplicate_polygons(points: &[Point_3], polygons: &[Polygon_3]) -> Vec<Vec<P_ID>> {
    let polygons_n = polygons.len();

    // Collect the canonical polygons
    let mut canonical_polygons: Vec<Polygon_3> = Vec::with_capacity(polygons_n);
    for polygon in polygons {
        let (c, _reversed) = construct_canonical_polygon(points, polygon);
        canonical_polygons.push(c);
    }

    // std::unordered_set<P_ID, Hasher, Equality> (see the module comment)
    let mut unique_polygons: HashMap<&[usize], P_ID> = HashMap::with_capacity(polygons_n);
    // Duplicate_collector::collections
    let mut collections: LibcxxUnorderedMap<Vec<P_ID>> = LibcxxUnorderedMap::new();

    for polygon_index in 0..polygons_n {
        match unique_polygons.get(canonical_polygons[polygon_index].as_slice()) {
            None => {
                unique_polygons.insert(canonical_polygons[polygon_index].as_slice(), polygon_index);
            }
            Some(&other_polygon_id) => {
                // Duplicate_collector::collect_duplicates (737-743)
                let verts = collections.entry(other_polygon_id);
                if verts.is_empty() {
                    verts.push(other_polygon_id);
                }
                verts.push(polygon_index);
            }
        }
    }

    // Duplicate_collector::dump (745-750)
    collections.items().into_iter().map(|(_, v)| v).collect()
}

/// repair_polygon_soup.h 884-981, `merge_duplicate_polygons_in_polygon_soup(points, polygons, np)` with
/// `erase_all_duplicates = false` and `require_same_orientation = false`.
pub fn merge_duplicate_polygons_in_polygon_soup(points: &[Point_3], polygons: &mut Vec<Polygon_3>) -> usize {
    let erase_all_duplicates = false;

    // std::deque<std::vector<P_ID>> all_duplicate_polygons (filled by a back_inserter)
    let mut all_duplicate_polygons = collect_duplicate_polygons(points, polygons);

    if all_duplicate_polygons.is_empty() {
        return 0;
    }

    // Move the polygons to remove to the end of the range
    let init_polygons_n = polygons.len();
    let mut swap_position = init_polygons_n.wrapping_sub(1);

    let mut treated = vec![false; init_polygons_n];

    let mut pid_to_pos: Vec<usize> = (0..init_polygons_n).collect();
    let mut pos_to_pid: Vec<usize> = (0..init_polygons_n).collect();

    while let Some(duplicate_polygons) = all_duplicate_polygons.pop() {
        // all_duplicate_polygons.back(), then pop_back()
        let mut i = if erase_all_duplicates { 0 } else { 1 };
        while i < duplicate_polygons.len() {
            let polygon_to_remove_id = duplicate_polygons[i];
            if treated[polygon_to_remove_id] {
                i += 1;
                continue;
            }

            let polygon_to_remove_pos = pid_to_pos[polygon_to_remove_id];
            let polygon_at_swap_position_id = pos_to_pid[swap_position];

            // update the information for the swapped polygons
            pid_to_pos[polygon_at_swap_position_id] = polygon_to_remove_pos;
            pid_to_pos[polygon_to_remove_id] = swap_position;
            pos_to_pid[polygon_to_remove_pos] = polygon_at_swap_position_id;
            pos_to_pid[swap_position] = polygon_to_remove_id;

            polygons.swap(swap_position, polygon_to_remove_pos);
            swap_position = swap_position.wrapping_sub(1);

            treated[polygon_to_remove_id] = true;
            i += 1;
        }
    }

    // so that it points to the first removed polygon
    swap_position = swap_position.wrapping_add(1);
    let removed_polygons_n = init_polygons_n - swap_position;

    polygons.truncate(swap_position);

    removed_polygons_n
}

/// repair_polygon_soup.h 1047-1075, `repair_polygon_soup(points, polygons)`.
pub fn repair_polygon_soup(points: &mut Vec<Point_3>, polygons: &mut Vec<Polygon_3>) {
    merge_duplicate_points_in_polygon_soup(points, polygons);
    simplify_polygons_in_polygon_soup(points, polygons);
    split_pinched_polygons_in_polygon_soup(points, polygons);
    remove_invalid_polygons_in_polygon_soup(polygons);
    merge_duplicate_polygons_in_polygon_soup(points, polygons);
    remove_isolated_points_in_polygon_soup(points, polygons);
}
