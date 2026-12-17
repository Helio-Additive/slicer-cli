//! `cgal-min`: a faithful Rust port of exactly the CGAL that the Bambu Studio engine (`libslic3r`)
//! calls, at the pin's CGAL: version 5.4 with `references/BambuStudio/deps/CGAL/0001-clang19.patch`
//! (deps/CGAL/CGAL.cmake). Files are named after the CGAL headers in snake_case; every function
//! cites the header and line it ports. No unsafe code. What is not ported is not written: it is
//! listed under "Open" below.
//!
//! # Inventory: what libslic3r uses of CGAL
//!
//! Seven libslic3r files include CGAL (paths under `references/BambuStudio/src/libslic3r/`; no file
//! of the override layer `libslic3r/bambustudio/libslic3r/` replaces any of them). Headers are
//! relative to `include/CGAL/` of CGAL 5.4. "Here" names the module of this crate that ports the
//! entry; "open" means not ported yet.
//!
//! ## Triangulation.cpp (`Triangulation::triangulate`, 86-206)
//! | Use | Line | Header | Here |
//! |-|-|-|-|
//! | `Exact_predicates_inexact_constructions_kernel` (`Epick`) | 102 | Exact_predicates_inexact_constructions_kernel.h:29-39 | [`exact_predicates_inexact_constructions_kernel`] (the 2D predicates) |
//! | `Epick::Point_2` constructed from two doubles | 119 | Cartesian/Point_2.h | [`exact_predicates_inexact_constructions_kernel::Point_2`] |
//! | `Triangulation_vertex_base_with_info_2<uint32_t, K>`, `info()` | 103, 127, 144, 197 | Triangulation_vertex_base_with_info_2.h:25-54 | [`triangulation_data_structure_2::Vertex`] |
//! | `Constrained_triangulation_face_base_2<K>`: `is_constrained(i)`, `set_constraint(i, b)` | 104, 143, 151, 162-164, 181-187 | Constrained_triangulation_face_base_2.h:25-110 | [`triangulation_data_structure_2::Face`] |
//! | `Triangulation_data_structure_2<Vb, Fb>` | 105 | Triangulation_data_structure_2.h:45 | [`triangulation_data_structure_2`] |
//! | `Constrained_Delaunay_triangulation_2<K, Tds, Exact_predicates_tag>` | 106, 109 | Constrained_Delaunay_triangulation_2.h:93 | [`constrained_delaunay_triangulation_2`] (on [`constrained_triangulation_2`], [`triangulation_2`]) |
//! | `CDT::insert(const Point&, Face_handle)` | 126 | Constrained_Delaunay_triangulation_2.h (insert), Constrained_triangulation_2.h, Triangulation_2.h (locate, insert_in_face/edge, outside hull) | [`constrained_delaunay_triangulation_2`], [`triangulation_2`] |
//! | `Vertex_handle::face()` | 129 | Triangulation_ds_vertex_base_2.h | [`triangulation_data_structure_2::Vertex`] |
//! | `CDT::insert_constraint(Vertex_handle, Vertex_handle)` | 134 | Constrained_Delaunay_triangulation_2.h:252, Constrained_triangulation_2.h:781 (with `intersect`, Intersections_2/Segment_2_Segment_2.h) | [`constrained_triangulation_2`], [`intersections_2`], [`distance_2`], [`bbox_2`], [`triangulation_line_face_circulator_2`] |
//! | `finite_face_handles()` (iteration order of the face Compact_container) | 137 | Triangulation_2.h:469, 3179; Compact_container.h | [`triangulation_2`], [`compact_container`] |
//! | `Face_handle::vertex(i)`, `neighbor(i)`, `index(fh)` | 144, 161, 185 | Triangulation_ds_face_base_2.h | [`triangulation_data_structure_2::Face`] |
//! | `Spatial_sort_traits_adapter_2<K, First_of_pair_property_map<pair<Point,size_t>>>` | 113-114 | Spatial_sort_traits_adapter_2.h:26-62, property_map.h:269 | [`spatial_sort`] (generic key extraction) |
//! | `CGAL::spatial_sort(begin, end, traits)` | 123 | spatial_sort.h:28-51, 152-160; Multiscale_sort.h; Hilbert_sort_2.h; Hilbert_sort_median_2.h; Hilbert_sort_base.h:26-40; algorithm.h:296-309 (`cpp98::random_shuffle`); boost/random rand48 + random_number_generator | [`spatial_sort`] |
//!
//! ## Geometry/VoronoiUtilsCgal.cpp
//! | Use | Line | Header | Here |
//! |-|-|-|-|
//! | `Simple_cartesian<double>`, `Simple_cartesian<Interval_nt_advanced>`, `Simple_cartesian<MP_Float>` | 32-34 | Simple_cartesian.h, Interval_nt.h, MP_Float.h | [`interval_nt`] (the interval stage); the exact stage is [`mpzf`]; double is plain f64 |
//! | `Cartesian_converter<K, EK>`, `Cartesian_converter<K, FK>` | 35-36 | Cartesian_converter.h | implicit in [`exact_predicates_inexact_constructions_kernel`] (a double is exact in both) |
//! | `Filtered_kernel_adaptor<Type_equality_wrapper<...>, true>` (a local Epick) | 37 | Filtered_kernel.h | as Epick |
//! | `CGAL::scalar_product(Vector_2, Vector_2)` | 55-56 | Kernel/global_functions_2.h | in libslic3r's `voronoi_utils_cgal.rs` over the number trait |
//! | `CGAL::sign(FT)` | 86, 121 | number_utils.h | `enum.rs` `Sign` |
//! | `CGAL::Orientation::{LEFT_TURN, RIGHT_TURN, COLLINEAR}`, `CGAL::opposite` | 81, 115-116, 205-286 | enum.h | `enum.rs` |
//! | `CGAL::Filtered_predicate<EK-pred, FK-pred, C2E, C2F>` (two parabola-tangent predicates) | 125-126 | Filtered_predicate.h | libslic3r's `geometry/voronoi_utils_cgal.rs` runs them on [`interval_nt`] then [`mpzf`] (R1037) |
//! | `CGAL::orientation(Point_2, Point_2, Point_2)` of `impl::K::Point_2` = `Simple_cartesian<double>` (cpp 131), NOT Epick | 205, 224 | Kernel/global_functions_2.h; predicates/kernel_ftC2.h:403-408 in double | plain double in libslic3r's `voronoi_utils_cgal.rs` (no filter, as in C++) |
//! | `Exact_predicates_exact_constructions_kernel::Point_2` (`Epeck`, `Lazy_exact_nt<Gmpq>`) | 149, 151 | Exact_predicates_exact_constructions_kernel.h:41 | [`exact_predicates_exact_constructions_kernel`] (exact [`gmpq`] values; the interval approximation and `to_double` open) |
//! | `Arr_segment_traits_2<Epeck>::Curve_2` | 150, 156-172 | Arr_segment_traits_2.h | [`arr_segment_traits_2`] (the functors the sweep calls) |
//! | `CGAL::compute_intersection_points(begin, end, out)` | 176 | Surface_sweep_2_algorithms.h | [`surface_sweep_2_algorithms`] on [`surface_sweep_2`] and [`multiset`] (verified) |
//!
//! ## MeshBoolean.cpp
//! | Use | Line | Header | Here |
//! |-|-|-|-|
//! | `Epeck`, `Epick`, `Surface_mesh<Epick::Point_3>`, `Surface_mesh<Epeck::Point_3>` | 112-115 | Surface_mesh/Surface_mesh.h | `Surface_mesh<Epick::Point_3>`: [`surface_mesh`]; Epeck's lazy `Point_3`: [`exact_predicates_exact_constructions_kernel::lazy_3`] (R1041) |
//! | `PMP::orient_polygon_soup(points, indices)` | 148 | Polygon_mesh_processing/orient_polygon_soup.h | [`polygon_mesh_processing::orient_polygon_soup`] |
//! | `PMP::polygon_soup_to_polygon_mesh(points, indices, out)` | 149 | Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h | [`polygon_mesh_processing::polygon_soup_to_polygon_mesh`] |
//! | `SM_Face_index(index)` | 153 | Surface_mesh/Surface_mesh.h | [`surface_mesh`] |
//! | `CGAL::is_closed(mesh)` | 155, 471 | boost/graph/helpers.h | [`boost::graph::helpers`] |
//! | `PMP::orient_to_bound_a_volume(out)` | 156 | Polygon_mesh_processing/orientation.h; Side_of_triangle_mesh.h; Point_inside_vertical_ray_cast.h; Ray_3_Triangle_3_traversal_traits.h; Intersections_3/internal/Ray_3_Triangle_3_do_intersect.h; connected_components.h; Random.h; point_generators_3.h | [`polygon_mesh_processing::orientation`] on [`side_of_triangle_mesh`] (a walk over the triangles in place of the AABB tree, see its FIDELITY-NOTE), [`polygon_mesh_processing::connected_components`], [`intersections_3::ray_3_triangle_3_do_intersect`], [`random`], [`point_generators_3`] (R1042, verified) |
//! | `Cartesian_converter<Epeck, Epick>` | 188 | Cartesian_converter.h | [`cartesian_converter`] (R1041) |
//! | `PMP::corefine_and_compute_difference / _union / _intersection(A, B, R, np, np)` with `parameters::throw_on_self_intersection(true)` | 258-271 | Polygon_mesh_processing/corefinement.h; Named_function_parameters.h | done (R1044): [`polygon_mesh_processing::corefinement`] `corefine_and_compute_*` on `Face_graph_output_builder` ([`polygon_mesh_processing::internal::corefinement`]: R1041-R1043 the intersection, the visitor, the splits and the triangulation; R1044 the output builder, the out-of-place operations and the exact-kernel side test) |
//! | `PMP::does_self_intersect(mesh)` | 299, 464 | Polygon_mesh_processing/self_intersections.h; Intersections_3/internal/Triangle_3_Triangle_3_do_intersect.h, Segment_3_Triangle_3_do_intersect.h | [`polygon_mesh_processing::self_intersections`], [`intersections_3`] (the face pairs from [`box_intersection_d`] since R1041) |
//! | `Face_filtered_graph<_EpicMesh>` | 305 | boost/graph/Face_filtered_graph.h | [`boost::graph::face_filtered_graph`] (R1041; what MeshBoolean reaches) |
//! | `CGAL::sdf_values`, `CGAL::segmentation_from_sdf_values` | 312, 319 | mesh_segmentation.h | open; ported so far: `sdf_values_postprocessing` (the postprocess `sdf_values` ends with: missing values, `Bilateral_filtering`, normalisation), Disk_samplers.h (Vogel and polar exact; concentric not: `__sincos_stret`), Filters.h and SDF_calculation.h's `remove_outliers_and_calculate_sdf_value`, its constructor (the tree of the faces that are not collinear, `max_diagonal`) and the cone of segments of `calculate_sdf_value_of_facet` / `calculate_sdf_value_of_point` with the cast as a parameter, and the cast's traversal of the tree for a segment (`Tree::traversal_segment_sdf` with `AABB_traits_SDF`'s box test, [`intersections_3::bbox_3_segment_3_do_intersect`]); open: `cast_and_return_minimum` itself (the point of `intersection(Segment_3, Triangle_3)`, the minimum, the acute test), `ray_casting` and `sdf_values`; at a cone angle other than the default the sine of the pin's merged sincos can be one ulp from `sin`'s ([`mesh_segmentation`], [`surface_mesh_segmentation`]) |
//! | `CGAL::copy_face_graph` | 328 | boost/graph/copy_face_graph.h | [`boost::graph::copy_face_graph`] (R1041; a `Surface_mesh` source) |
//! | `PMP::extract_boundary_cycles` | 336 | Polygon_mesh_processing/border.h | [`polygon_mesh_processing::border`] |
//! | `PMP::triangulate_hole(mesh, h, out)` | 347 | Polygon_mesh_processing/triangulate_hole.h | [`polygon_mesh_processing::triangulate_hole`] (R1046: the default call, `Triangulate_hole_polyline_DT` over [`delaunay_triangulation_3`] then the search over all triangles of R1045) |
//! | `PMP::stitch_borders` | 389 | Polygon_mesh_processing/stitch_borders.h; Union_find.h | [`polygon_mesh_processing::stitch_borders`], [`union_find`] |
//! | `PMP::does_bound_a_volume` | 471 | Polygon_mesh_processing/orientation.h | [`polygon_mesh_processing::orientation`] (R1042, verified; the predicate arm of `volume_connected_components`) |
//!
//! ## CutSurface.cpp
//! | Use | Line | Header | Here |
//! |-|-|-|-|
//! | `Surface_mesh<Epick::Point_3>`, `SM_Vertex_index`, `SM_Halfedge_index`, `SM_Edge_index`, `SM_Face_index`, `Epick::Point_3` | 72-80 | Surface_mesh/Surface_mesh.h | [`surface_mesh`] |
//! | `Surface_mesh::add_property_map<I, T>(name, default)` | 1416, 3690, 3716 | Surface_mesh/Properties.h | [`surface_mesh`] (since R1040: the CutSurface port with its property containers moved here) |
//! | `PMP::Corefinement::Default_visitor<CutMesh>` (overridden callbacks) | 1105, 2565 | Polygon_mesh_processing/corefinement.h | the callbacks `corefine` makes: [`polygon_mesh_processing::internal::corefinement::visitor`] (`User_visitor`, `Default_visitor`); the copy callbacks of the output builders open |
//! | `CGAL::orientation(Point_3, Point_3, Point_3, Point_3)` (Epick) | 1352-1356, 2547 | Filtered_kernel/internal/Static_filters/Orientation_3.h:40-139 | [`exact_predicates_inexact_constructions_kernel::orientation_3`] |
//! | `PMP::corefine(tm, shape, np.visitor().edge_is_constrained_map().throw_on_self_intersection(false), np.do_not_modify(true))` | 1418-1422 | Polygon_mesh_processing/corefinement.h | [`polygon_mesh_processing::corefinement`] (R1043: `corefine` with the visitor, the edge-is-constrained maps, `do_not_modify`, `throw_on_self_intersection`; the allocator's orders as inputs); not yet behind cut_surface.rs's `PolygonMeshProcessing` trait (its visitor takes the meshes in its callbacks) |
//! | `PMP::clip(tm, clipper, np.visitor().throw_on_self_intersection(false), np.throw_on_self_intersection(false))` | 2577-2589 | Polygon_mesh_processing/clip.h | done (R1044): [`polygon_mesh_processing::clip`] (the in-place intersection clipping a surface; `do_not_modify` / `clip_volume` not ported) |
//! | `AABB_face_graph_triangle_primitive<CutMesh>`, `AABB_traits<Epick, Primitive>`, `AABB_tree<Traits>`, `Epick::Ray_3`, `tree.nodes()` | 2766-2769, 1920 | AABB_tree.h, AABB_traits.h, AABB_face_graph_triangle_primitive.h | [`aabb_tree::Tree`] (closest_point only) |
//! | `CGAL::IO::write_OFF`, `read_OFF`, `CGAL::Color` (debug output only) | 570, 3690-3728, 3836, 4059-4087 | IO/OFF.h, IO/Color.h | out of scope (debug) |
//!
//! ## TextureToColor/CgalUtils.hpp, ColorUtils.cpp, Repair.hpp
//! | Use | Line | Header | Here |
//! |-|-|-|-|
//! | `Surface_mesh<Epick::Point_3>`: `add_vertex`, `add_face`, `vertices()`, `faces()`, `halfedge`, `next`, `opposite`, `source`, `target`, `edge`, `point`, `null_face`, `is_valid`, `is_removed` | CgalUtils.hpp 17-173; ColorUtils.cpp 167-331, 708-900, 1347-1600 | Surface_mesh/Surface_mesh.h; boost/graph/Euler_operations.h | [`surface_mesh`] |
//! | `CGAL::squared_distance(Point_3, Point_3)` | ColorUtils 69 | Kernel/global_functions_3.h | [`kernel::function_objects`] |
//! | `Aff_transformation_3<Epick>` | ColorUtils 76 | Aff_transformation_3.h | open (typedef only, unused in the ported bodies) |
//! | `PMP::compute_face_normal(f, mesh)` | ColorUtils 220-221 | Polygon_mesh_processing/compute_normal.h | [`polygon_mesh_processing::compute_normal`] |
//! | `PMP::does_self_intersect`, `PMP::experimental::remove_self_intersections` | ColorUtils 129-134, 786-787 | Polygon_mesh_processing/self_intersections.h, repair_self_intersections.h | does_self_intersect: [`polygon_mesh_processing::self_intersections`]; remove_self_intersections open |
//! | `AABB_tree(faces, mesh)`, `accelerate_distance_queries()`, `closest_point(p)` | ColorUtils 308-346 | AABB_tree.h | [`aabb_tree::Tree`] |
//! | `CGAL::centroid(begin, end)`, `CGAL::ORIGIN`, Point - ORIGIN, Vector * double | ColorUtils 320-331 | centroid.h, Origin.h | [`centroid`] |
//! | `PMP::isotropic_remeshing(faces, len, mesh, np.number_of_iterations().protect_constraints(true).edge_is_constrained_map().vertex_is_constrained_map().collapse_constraints(true))` | ColorUtils 777-782 | Polygon_mesh_processing/remesh.h | open |
//! | `PMP::face_area(f, mesh)` | ColorUtils 1470 | Polygon_mesh_processing/measure.h | open |
//! | `PMP::extract_boundary_cycles` | Repair 63, 93 | Polygon_mesh_processing/border.h | [`polygon_mesh_processing::border`] |
//! | `PMP::stitch_borders`, `PMP::duplicate_non_manifold_vertices`, `PMP::triangulate_hole`, `PMP::remove_degenerate_faces` | Repair 89-101, 178-198 | stitch_borders.h, manifoldness.h, triangulate_hole.h, repair_degeneracies.h | duplicate_non_manifold_vertices: [`polygon_mesh_processing::manifoldness`]; stitch_borders: [`polygon_mesh_processing::stitch_borders`]; remove_degenerate_faces: [`polygon_mesh_processing::repair_degeneracies`] (R1045); triangulate_hole: [`polygon_mesh_processing::triangulate_hole`] (R1046) |
//! | `PMP::repair_polygon_soup`, `PMP::orient_polygon_soup`, `PMP::polygon_soup_to_polygon_mesh` | Repair 142-171 | repair_polygon_soup.h, orient_polygon_soup.h, polygon_soup_to_polygon_mesh.h | the last two ported; repair_polygon_soup open |
//!
//! # What this crate ports (R1037)
//!
//! * `enum.rs` (module `r#enum`): `Sign`, `Orientation`, `Oriented_side`, `Comparison_result`, `opposite` (enum.h).
//! * [`interval_nt`]: the interval stage of `Filtered_predicate` (Interval_nt.h), with outward
//!   rounding done by stepping one ulp out (Rust cannot set the FPU rounding mode without unsafe
//!   code); an interval that is certain gives the exact sign, so the result is CGAL's.
//! * [`mpzf`]: the exact stage, CGAL's `Mpzf` number model (Mpzf.h: an integer times a power of
//!   two, exact under `+ - *`) on 32-bit limbs instead of GMP's `mpn`. Any exact evaluation gives
//!   the same sign, so the answer is CGAL's for every finite double input.
//! * [`kernel_ft_c2`], [`kernel_ft_c3`]: `orientationC2`, `side_of_oriented_circleC2`, `orientationC3`
//!   generic over the number type (predicates/kernel_ftC2.h, kernel_ftC3.h).
//! * [`static_filters`]: the semi-static filters of Epick (Static_filters/Orientation_2.h,
//!   Orientation_3.h, Side_of_oriented_circle_2.h).
//! * [`exact_predicates_inexact_constructions_kernel`]: `Point_2`, `Point_3`, `orientation_2`,
//!   `orientation_3`, `side_of_oriented_circle_2`, `less_x_2`, `less_y_2`, `compare_x_2`,
//!   `compare_y_2`, `compare_xy_2` with the filter chain static -> interval -> exact.
//! * The constrained Delaunay triangulation of Triangulation.cpp (R1038): [`compact_container`],
//!   [`triangulation_data_structure_2`] (with the vertex and face bases), [`triangulation_2`]
//!   (structurally filtered locate, zig-zag walk, insertion in a face, an edge, outside the hull and
//!   the affine hull), [`triangulation_line_face_circulator_2`], [`constrained_triangulation_2`]
//!   (`insert_constraint` with `intersect` for `Exact_predicates_tag`, the half-hole
//!   triangulation), [`constrained_delaunay_triangulation_2`] (flips, `propagating_flip` over a
//!   `flat_set` ordered by `Cdt_2_less_edge`), [`intersections_2::segment_2_segment_2`],
//!   [`distance_2::point_2_line_2`], [`bbox_2`]. Verified face by face against CGAL 5.4
//!   (tests/constrained_delaunay_triangulation_2_native_parity.rs).
//! * Moved from libslic3r's `texture_to_color/cgal_utils.rs` (written from CGAL 6.1.1's source;
//!   re-checked against 5.4 in R1038, see the file): [`surface_mesh`], [`kernel::function_objects`] (the 3D constructions
//!   and exact predicates the TextureToColor units and the AABB tree use), [`aabb_tree`],
//!   [`centroid`], [`polygon_mesh_processing::compute_normal`], [`polygon_mesh_processing::border`],
//!   [`boost::graph::helpers`] (`is_closed`).
//! * [`polygon_mesh_processing::orient_polygon_soup`] and
//!   [`polygon_mesh_processing::polygon_soup_to_polygon_mesh`] (MeshBoolean.cpp:148-149,
//!   Repair.hpp:156, 171), [`polygon_mesh_processing::manifoldness`]
//!   (`duplicate_non_manifold_vertices`, Repair.hpp:90, 101, 198), [`polygon_mesh_processing::measure`]
//!   (`face_area`, moved from color_utils.rs).
//! * [`compact_container`]: `Compact_container` (block sizes 14 + 16k, LIFO free list, block-order
//!   iteration), the storage of the CDT's data structure, verified on its own.
//! * [`spatial_sort`]: `CGAL::spatial_sort` for 2D points with the median Hilbert policy:
//!   boost's `rand48` shuffle, `Multiscale_sort`, `Hilbert_sort_median_2` over libc++'s
//!   `std::nth_element` ([`libcxx_nth_element`]).
//!
//! # Open (not written)
//!
//! The corefinement's in-place operations other than `PMP::clip`'s (tm2 in place, TM2_MINUS_TM1
//! in place), `PMP::clip` with `do_not_modify` or `clip_volume`,
//! `Projected_intersect_3` (crossing constraints of the corefinement's CDT: a self-intersecting
//! mesh), and every `Polygon_mesh_processing`
//! function marked open above (`remove_self_intersections`, `isotropic_remeshing`, ...); in R1046
//! `Triangulation_3` / `Delaunay_triangulation_3` as the hole filling uses them
//! ([`triangulation_data_structure_3`], [`triangulation_3`], [`delaunay_triangulation_3`]) and
//! `triangulate_hole`'s default call. Done since R1040: one `Surface_mesh`
//! ([`surface_mesh`]), `stitch_borders`, `does_self_intersect`, [`lazy_exact_nt`],
//! `do_curves_intersect` ([`surface_sweep_2_algorithms`]); in R1041 [`box_intersection_d`] (with
//! `self_intersections` on it), Epeck's lazy `Point_3` and its predicates
//! ([`exact_predicates_exact_constructions_kernel::lazy_3`]), [`cartesian_converter`],
//! [`boost::graph::copy_face_graph`], [`polygon_mesh_processing::internal::corefinement`]; in R1042
//! [`boost::unordered`] (Boost's table order), the whole `Intersection_of_triangle_meshes` and the
//! corefinement visitor up to the edge splits ([`boost::graph::euler_operations`]),
//! `orient_to_bound_a_volume` and `does_bound_a_volume` ([`polygon_mesh_processing::orientation`],
//! [`side_of_triangle_mesh`]); in R1043 the constrained Delaunay triangulation generic over its
//! traits ([`triangulation_2::Triangulation_traits_2`], Epick by default) with
//! `Projection_traits_3<Epeck>` ([`projection_traits_3`]), the triangulation of the corefinement's
//! intersected faces, and `PMP::corefine` ([`polygon_mesh_processing::corefinement`]); the
//! output builder's patches (`Patch_container`, `extract_patch_simplices`, `Border_edge_map` in
//! [`polygon_mesh_processing::internal::corefinement::face_graph_utils`]) and
//! `connected_components` with an edge constraint.

#![forbid(unsafe_code)]
#![allow(non_camel_case_types, non_snake_case, clippy::too_many_arguments, clippy::many_single_char_names)]

pub mod aabb_tree;
pub mod arr_segment_traits_2;
pub mod bbox_2;
pub mod box_intersection_d;
pub mod cartesian_converter;
pub mod boost;
pub mod centroid;
pub mod compact_container;
pub mod distance_2;
pub mod constrained_delaunay_triangulation_2;
pub mod constrained_triangulation_2;
pub mod r#enum;
pub mod exact_predicates_exact_constructions_kernel;
pub mod exact_predicates_inexact_constructions_kernel;
pub mod gmpq;
pub mod interval_nt;
pub mod intersections_2;
pub mod intersections_3;
pub mod kernel;
pub mod kernel_ft_c2;
pub mod kernel_ft_c3;
pub mod lazy_exact_nt;
pub mod libcxx_nth_element;
pub mod libcxx_partition;
pub mod libcxx_unordered_map;
pub mod mesh_segmentation;
pub mod mpzf;
pub mod multiset;
pub mod origin;
pub mod point_generators_3;
pub mod polygon_mesh_processing;
pub mod projection_traits_3;
pub mod random;
pub mod side_of_triangle_mesh;
pub mod spatial_sort;
pub mod static_filters;
pub mod surface_mesh;
pub mod surface_mesh_segmentation;
pub mod surface_sweep_2;
pub mod surface_sweep_2_algorithms;
pub mod triangulation_2;
pub mod triangulation_3;
pub mod delaunay_triangulation_3;
pub mod triangulation_data_structure_2;
pub mod triangulation_data_structure_3;
pub mod triangulation_line_face_circulator_2;
pub mod union_find;
