//! mcut's CDT utilities (cdt/utils.h) and k-d tree (cdt/kdtree.h) against the engine's compiler
//! instantiating them for double (tests/data/cdt_kdtree/gen.cpp): the predicates, the edge hash,
//! the index helpers and their throws, the box, and for each k-d tree every nearest-point query and
//! the whole tree.

use std::io::Read;

use mcut_min::cdt::kdtree::*;
use mcut_min::cdt::utils::*;
use mcut_min::math::Vec2;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn h(x: f64) -> String {
    format!("{:x}", x.to_bits())
}

fn points(line: &str) -> Vec<Vec2> {
    let t: Vec<&str> = line.split(' ').collect();
    assert_eq!(t[0], "P");
    let n: usize = t[1].parse().unwrap();
    (0..n).map(|k| [hexf(t[2 + 2 * k]), hexf(t[3 + 2 * k])]).collect()
}

fn tree_lines<const L: usize, const I: usize, const S: usize>(t: &kdtree_t_<L, I, S>, stack_len: usize) -> Vec<String> {
    let (root, nodes, dir, mn, mx, init) = t.raw_state();
    let mut out = vec![format!("KT {} {} {} {} {} {} {} {} {}", root, dir as i32, h(mn[0]), h(mn[1]), h(mx[0]), h(mx[1]), init as i32, nodes.len(), stack_len)];
    for n in nodes {
        let mut s = format!("TN {} {} {}", n.children[0], n.children[1], n.data.len());
        for d in &n.data {
            s += &format!(" {}", d);
        }
        out.push(s);
    }
    out
}

fn r(x: Result<u32, &'static str>) -> String {
    match x {
        Ok(v) => format!(" {}", v),
        Err(_) => " E".to_string(),
    }
}

fn loc_from(i: u32) -> point_to_triangle_location_t {
    [
        point_to_triangle_location_t::INSIDE,
        point_to_triangle_location_t::OUTSIDE,
        point_to_triangle_location_t::ON_1ST_EDGE,
        point_to_triangle_location_t::ON_2ND_EDGE,
        point_to_triangle_location_t::ON_3RD_EDGE,
    ][i as usize]
}

#[test]
fn cdt_kdtree_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cdt_kdtree/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let lines: Vec<&str> = text.lines().collect();
    let (mut utils, mut trees, mut queries) = (0usize, 0usize, 0usize);
    let mut li = 0usize;
    while li < lines.len() {
        let line = lines[li];
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "U" => {
                let v = |k: usize| [hexf(t[1 + 2 * k]), hexf(t[2 + 2 * k])];
                let (p, a, b, d) = (v(0), v(1), v(2), v(3));
                let tol = hexf(t[9]);
                let got = format!(
                    "U {} {} {} {} {} {} {} {} {} {} {} {} {} {}",
                    t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8], t[9],
                    locate_point_wrt_triangle(&p, &a, &b, &d) as i32,
                    check_is_in_circumcircle(&p, &a, &b, &d) as i32,
                    locate_point_wrt_line(&p, &a, &b, tol) as i32,
                    h(get_square_distance(&p, &a)),
                    h(distance(&p, &b))
                );
                assert_eq!(got, line);
                utils += 1;
            }
            "H" => {
                let (v1, v2): (u32, u32) = (t[1].parse().unwrap(), t[2].parse().unwrap());
                let e = edge_t::new(v1, v2);
                assert_eq!(format!("H {} {} {} {} {}", v1, v2, e.v1(), e.v2(), hash_edge_t(&e)), line);
                utils += 1;
            }
            "T" => {
                let n: Vec<u32> = t[1..9].iter().map(|s| s.parse().unwrap()).collect();
                let tri = triangle_t::make([n[0], n[1], n[2]], [n[3], n[4], n[5]]);
                let (q, rr) = (n[6], n[7]);
                let mut got = t[..9].join(" ");
                got += &r(get_opposite_neighbour_from_vertex(q));
                got += &r(opposite_vertex_from_neighbour(q));
                got += &r(opposite_triangle_index(&tri, q));
                got += &r(opposite_triangle_index_edge(&tri, q, rr));
                got += &r(get_opposite_vertex_index(&tri, q));
                got += &r(get_neighbour_index(&tri, q));
                got += &r(get_vertex_index(&tri, q));
                got += &r(get_opposite_triangle_index(&tri, q));
                got += &r(get_opposed_vertex_index(&tri, q));
                let l = loc_from(q % 5);
                got += &format!(" {} {} {} {}", ccw(q), cw(q), check_on_edge(l) as i32, if q % 5 >= 2 { edge_neighbour(l) } else { 99 });
                assert_eq!(got, line);
                utils += 1;
            }
            "P" => {
                // expand_with_points / check_vertices_share_edge
                let pts = points(line);
                let b = expand_with_points(&pts);
                assert_eq!(format!("B {} {} {} {}", h(b.min[0]), h(b.min[1]), h(b.max[0]), h(b.max[1])), lines[li + 1]);
                let s: Vec<u32> = lines[li + 2].split(' ').skip(1).map(|x| x.parse().unwrap()).collect();
                let na = s[0] as usize;
                let at = &s[1..1 + na];
                let nb = s[1 + na] as usize;
                let bt = &s[2 + na..2 + na + nb];
                let got = format!("{} {}", &lines[li + 2][..lines[li + 2].rfind(' ').unwrap()], check_vertices_share_edge(at, bt) as i32);
                assert_eq!(got, lines[li + 2]);
                utils += 1;
                li += 3;
                continue;
            }
            "K" => {
                let kind: u32 = t[1].parse().unwrap();
                let n0: usize = t[2].parse().unwrap();
                let pts = points(lines[li + 1]);
                let qs = points(lines[li + 2]);
                let qline = lines[li + 3];
                let mut got_q = "Q".to_string();
                let tl: Vec<String>;
                if kind == 0 {
                    let mut loc = locator_kdtree_t::default();
                    loc.initialize(&pts[..n0]);
                    for k in n0..pts.len() {
                        loc.add_point(k as u32, &pts);
                    }
                    for q in &qs {
                        got_q += &format!(" {}", loc.near_point(q, &pts));
                    }
                    tl = tree_lines(loc.tree(), loc.tree().stack_len());
                } else if kind == 1 {
                    let mut loc = locator_kdtree_t::default();
                    for k in 0..pts.len() {
                        loc.add_point(k as u32, &pts);
                    }
                    for q in &qs {
                        got_q += &format!(" {}", loc.near_point(q, &pts));
                    }
                    tl = tree_lines(loc.tree(), loc.tree().stack_len());
                } else {
                    let mut tr: kdtree_t_<4, 2, 2> = kdtree_t_::default();
                    for k in 0..pts.len() {
                        tr.insert(k as u32, &pts);
                    }
                    for q in &qs {
                        let (p, i) = tr.nearest(q, &pts);
                        got_q += &format!(" {}:{}:{}", i, h(p[0]), h(p[1]));
                    }
                    // the stack's size after the queries is the library's last field
                    let want_stack: usize = lines[li + 4].split(' ').nth(9).unwrap().parse().unwrap();
                    tl = tree_lines(&tr, want_stack);
                    assert_eq!(tr.stack_len(), want_stack, "stack growth");
                }
                assert_eq!(got_q, qline, "tree case {trees}");
                for (j, w) in tl.iter().enumerate() {
                    assert_eq!(w.as_str(), lines[li + 4 + j], "tree case {trees} line {j}");
                }
                queries += qs.len();
                trees += 1;
                li += 4 + tl.len();
                continue;
            }
            other => panic!("unknown tag {other}"),
        }
        li += 1;
    }
    eprintln!("cdt_kdtree_native_parity: {utils} utility lines, {trees} trees, {queries} nearest-point queries, all equal");
    assert_eq!(trees, 240);
}
