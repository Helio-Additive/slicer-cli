//! ShortestPath.cpp and GCode/OrderingStrategies.cpp against the orders of the C++, data/shortest_path/gen.cpp: 36 sets of 1 to
//! 70 points, half of them with many equal distances, and 48 layers of 1 to 60 paths and loops.

use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::Point;
use libslic3r::shortest_path::entity_first_point;
use libslic3r_orca::gcode::ordering_strategies::{
    order_points_with_strategy, snake_core, tsp_2opt_improve, tsp_remove_crossings, tsp_rotate_minimize_closing,
};
use libslic3r_orca::print_config::enums::PrintOrder;
use libslic3r_orca::shortest_path::{chain_and_reorder_extrusion_entities, chain_points_with_postprocessing};

fn numbers<T: std::str::FromStr>(line: &str) -> Vec<T> {
    line.split_whitespace().filter_map(|word| word.parse().ok()).collect()
}

fn path(k: usize, v: &[i64]) -> ExtrusionEntityType {
    let mut path = ExtrusionPath::with_params(ExtrusionRole::ExternalPerimeter, 0.1, k as f64, 0.2, false);
    path.polyline.points = vec![Point::new(v[1], v[2]), Point::new(v[3], v[4])];
    path.can_reverse = v[0] != 1;
    if v[0] == 2 {
        path.polyline.points.push(Point::new(v[1], v[2]));
        return ExtrusionEntityType::Loop(ExtrusionLoop::new(vec![path], ExtrusionLoopRole::default()));
    }
    ExtrusionEntityType::Path(path)
}

#[test]
fn orders_of_the_cpp() {
    libslic3r_orca::install().expect("one engine in this process");
    let mut lines = include_str!("data/shortest_path/vectors.txt").lines();
    let (mut sets, mut layers) = (0, 0);
    while let Some(head) = lines.next() {
        let mut next = || lines.next().expect("a line of the case");
        let values: Vec<i64> = numbers(head);
        let start: Vec<i64> = numbers(next());
        let start = Point::new(start[0], start[1]);
        if head.starts_with("points") {
            let points: Vec<Point> = values.chunks_exact(2).map(|v| Point::new(v[0], v[1])).collect();
            let mut expected = || numbers::<usize>(next());
            assert_eq!(chain_points_with_postprocessing(&points, None), expected(), "set {sets}: no start");
            assert_eq!(chain_points_with_postprocessing(&points, Some(&start)), expected(), "set {sets}: start");
            assert_eq!(snake_core(&points), expected(), "set {sets}: snake_core");
            assert_eq!(order_points_with_strategy(&points, PrintOrder::Snake, Some(&start)), expected(), "set {sets}: snake");
            assert_eq!(order_points_with_strategy(&points, PrintOrder::BestOfStrategies, Some(&start)), expected(), "set {sets}: best");
            let mut order = expected();
            tsp_2opt_improve(&mut order, &points);
            tsp_remove_crossings(&mut order, &points);
            tsp_rotate_minimize_closing(&mut order, &points);
            assert_eq!(order, expected(), "set {sets}: from a random order");
            sets += 1;
        } else {
            let mut entities: Vec<ExtrusionEntityType> = values.chunks_exact(5).enumerate().map(|(k, v)| path(k, v)).collect();
            let first: Vec<Point> = entities.iter().map(entity_first_point).collect();
            chain_and_reorder_extrusion_entities(&mut entities, &start);
            let order: Vec<i64> = entities
                .iter()
                .map(|entity| {
                    let id = match entity {
                        ExtrusionEntityType::Loop(entity) => entity.paths[0].width as i64,
                        ExtrusionEntityType::Path(entity) => entity.width as i64,
                        _ => unreachable!("the test makes paths and loops"),
                    };
                    if entity_first_point(entity) == first[id as usize] { id } else { -1 - id }
                })
                .collect();
            assert_eq!(order, numbers::<i64>(next()), "layer {layers}");
            layers += 1;
        }
    }
    assert_eq!((sets, layers), (36, 48));
}
