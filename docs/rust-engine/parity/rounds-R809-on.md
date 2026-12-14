# Rounds from R809: against this repository's `slicer_cli`

From R809 the oracle is this repository's `slicer_cli` (Bambu Studio
02.09.01.70, `references/BambuStudio` at `56a57d0`), not the 02.06.00.51 engine
the earlier rounds were scored against. Scores are in-order matched lines from
`scripts/parity/seq_parity.py`, on the job configs in
`tests/rust-engine/configs/` (`benchy-016`, `benchy-016-arachne`, `nu3mf` for
Majora), with both programs built on the same machine against the same Eigen
(5.0.1) and Boost (1.90) headers.

## How the scores are taken

`slicer_cli` is not reproducible run to run (about 900 lines on Majora), so from
R810 each fixture's oracle G-code is sliced once and kept, and every round's Rust
G-code is scored against that same file. The earlier state of the Rust engine is
re-measured against it through the gates (`NAME=0`), which is where the "before"
numbers come from. From R810 the STL jobs' settings bundle also keeps
`printer_model`, so `slicer_cli` treats the printer as the Bambu Lab printer it
is (main.cpp 11010-11023); without it the oracle left out the Bambu-only lines.
From R1049, at the owner's decision, Majora's and the H2D job's kept G-code is
that of a `slicer_cli` limited to one worker, which gives the same bytes on
every run; the Majora column names its reference from R1049 on, with the kept
multi-threaded run scored beside it.

## Baseline

The Rust engine as it came from R808, against the kept oracle files:

| Fixture | In order | Content |
|-|-|-|
| Benchy classic | 30,486 (15.72%) | 41,423 (21.36%) |
| Benchy arachne | 32,769 (13.68%) | 55,458 (23.15%) |
| Majora | 1,512,438 (55.88%) | 1,745,378 (64.49%) |
| Majora, prime tower | 83.5% | |

## Rounds

| Round | What | Gates | Benchy classic | Benchy arachne | Majora |
|-|-|-|-|-|-|
| R809 | STL placed on the plate as `slicer_cli` does (`desktop_place_on_bed`, cli_model_load.cpp 280-378): mesh stored minus its bounding-box centre in f32, volume offset re-centred twice in f64, instance at the bed centre with a truncating `new_scale` shift (160 mm scales to 15999999), sliced through the exact composed f32 transform | `STL_DESKTOP_PLACE` (on) | 30,486 → 50,316 (25.91%) | 32,769 → 67,675 (28.27%) | unchanged (3MF path) |
| R810 | (1) Perimeter simplification read `enable_arc_fitting` as always on; the 02.09.01.70 H2D process profiles turn it off, and walls and gap fills are then simplified at the full `resolution` (PerimeterGenerator.cpp 924, 1521). (2) The 02.09.01.70 machine G-code placeholders `initial_no_support_hotend`, `current_hotend`, `initial_nozzle_id`, `nozzle_diameter_at_nozzle_id`, `long_retraction_when_ec`, `retraction_distance_when_ec` (GCode.cpp 2918-2937). (3) `slicer_cli`'s alias of `initial_no_support_filament_id` (main.cpp 486-580). (4) What `_do_export` writes after the last layer: power-loss line, final retract with a spiral lift, fans off, `M981 S0`, the role tag, `filament_end_gcode` through `writeln` (GCode.cpp 3548-3627). (5) `is_BBL_Printer` by `slicer_cli`'s rule. (6) Probe `PP=1`: per-layer checksums at the step boundaries, with a C++ twin kept out of the repository | `PG_ARC_FITTING_CFG`, `START_GCODE_2091`, `GCODE_TOKEN_ALIAS`, `END_SEQUENCE_CPP`, `BBL_PRINTER_RULE` (all on) | 50,316 → 124,330 (66.46%) | 67,675 → 126,359 (53.35%) | 1,512,438 → 1,512,509 |
| R811 | (1) The seam placer's occlusion mesh is built from the volume's own f32 mesh, through the volume matrix before the decimation and `trafo_centered()` after it (SeamPlacer.cpp 577-604); rounding the plate-frame mesh lost the low bits and flipped the seam between symmetric candidates. (2) In a wipe the pending acceleration comes after the wipe's speed line (GCode.cpp 496-510) | `SEAM_OCCL_LOCAL`, `WIPE_ACCEL_AFTER_SPEED` (on) | 124,330 → 137,832 (73.77%) | 126,359 → 136,442 (57.48%) | 1,512,509 → 1,512,563 |
| R812 | Farthest-point timelapse, new in 02.09: `compute_farthest_point` (GCode.cpp 4582-4733), the inline photo block of `generate_timelapse_gcode` (4735-4840), `check_and_insert_timelapse` after each extruded segment (7946-7973), no timelapse at the layer change (5604). `process_text`: template processing that keeps the whitespace around `{if}` tags as the C++ parser does | `FARTHEST_TIMELAPSE` (on) | 137,832 → 140,456 (76.41%) | 136,442 → 139,009 (59.31%) | unchanged (the X1C settings do not turn it on) |
| R813 | `;VT0 H-1`: the hotend id GCode.cpp 3235-3236 writes after the filament start G-code | `VT_HOTEND` (on) | 140,456 → 140,457 | 139,009 → 139,010 | 1,512,563 → 1,512,564 |
| R814 | Fills, Benchy first. (1) A fill's non-extruding connectors (`ExtrusionPath` with `no_extrusion`, the hops of a monotonic-line top surface) are E-less moves on the linear branch of `_extrude` too (GCode.cpp 7993-7996); they were extruded. (2) `_extrude` does not simplify: with arc fitting off the one simplification is `simplify_path`'s at the print resolution (LayerRegion.cpp 1053-1069), also for sparse infill. (3) Top-one-wall: `fill_clip` is offset on the scaled value through the `float` parameter, and `top_polygons = diff_ex(fill_clip, inner_polygons, ApplySafetyOffset::Yes)` runs on the ClipperLib grid with the safety offset (PerimeterGenerator.cpp 1152, 1176, 1187). (4) `discover_sub_top_surfaces` and `stSubTop` with `sub_top_surface_pattern` (PrintObject.cpp 5839-5920, Fill.cpp 273-274, 556-558, 600). (5) Bridges of one overlap group that run 10 degrees or more apart become separate surfaces and share out their anchors: `separate_bridge_directions`, `partition_bridge_anchors`, the new `merge_bridges` (LayerRegion.cpp 372-637). (6) `polygons_covered_by_width` takes its delta in `float` (ExtrusionEntity.cpp); the fill boundary runs `simplify_polygons` after the Douglas-Peucker pass (`ExPolygon::simplify_p`); `Point::new_scale` truncation at the seam (SeamPlacer.cpp); the `float` radii of `discover_vertical_shells`; `FillGrid` reverses its polylines on odd layers (FillRectilinear.cpp 3127-3129); `intersection_ex(…, ApplySafetyOffset::Yes)` for a fill's no-overlap area (Fill.cpp 837). (7) Four arms that were parked because they lowered the score against the 02.06 oracle now raise it and are on | new, on: `NO_EXTRUSION_LINEAR`, `EXPORT_NO_RESIMPLIFY`, `TOPFILL_CLIP_FAITHFUL`, `SUB_TOP_SURFACES`, `BRIDGE_DIR_SPLIT`, `COVERED_WIDTH_F32`, `TAIL_SIMPLIFY_POLYGONS`, `SEAM_NEW_SCALE_TRUNC`, `GRID_ODD_REVERSE`; turned on: `VSHELL_REG_QUANT`, `FILL_NOOVERLAP_SAFETY`, `ARACHNE_SIMPLIFY_FAITHFUL`, `WIPE_TOWER_FORCE_TAGS`, `LINEWIDTH_BEFORE_SPEED`, `NO_COLLECTION_PRESPEED` | 140,457 → 148,085 (79.65%) | 139,010 → 143,944 (60.82%) | 1,512,564 → 1,524,497 (56.18%) |
| R815 | Bridges, from the probes of `expand_bridges_detect_orientations` on Benchy layer 2 until every stage agrees. (1) The floating edges of a bridge: closed polylines, the anchors grown as raw polygons with the miter join, one open-path ClipperLib difference (LayerRegion.cpp 353; ClipperUtils.cpp 841-849, 911). (2) `Line::normal()` is `(dy, -dx)` (Line.hpp 180), and the direction candidates are walked in the order of the `std::unordered_map` C++ keeps them in (BridgeDetector.hpp 89-113): two edges with opposite normals cost the same, and the order picks the sign. (3) `compute_principal_components` with the fused multiply-adds clang emits for its scalar `float` expressions on arm64 (PrincipalComponents2D.cpp). (4) `RegionExpansionParameters::build` in its own `float` scaled values, handed to the ClipperLib calls as they are (RegionExpansion.cpp 32-79). (5) `polylines_merge` swaps instead of reversing both and keeps the merge point twice (Polyline.hpp 236-246). (6) `closing_ex(Polygons)` over the raw polygons (ClipperUtils.cpp 598-602). (7) `diff_ex`, `intersection_ex` and `offset_ex(ExPolygons)` rebuild their expolygons with one union into a PolyTree (ClipperUtils.cpp 552-557, 641-654); the port ran `union_ex`, two unions, behind every one of them. (8) The pattern of a solid surface in the order of Fill.cpp 268-281: a bridge is rectilinear unless the top pattern is monotonic; it took the bottom pattern | new, on: `BRIDGE_FLOATING_CLIB`, `BRIDGE_DIR_HASH_ORDER`, `PCA_FP_CONTRACT`, `REGION_EXPANSION_PARAMS_F32`, `POLYLINES_MERGE_FAITHFUL`, `BRIDGE_CLOSING_FAITHFUL`, `CLIB_POLYTREE_ONE_PASS`, `FILL_PATTERN_CHAIN`; turned on: `BRIDGE_NORMAL_CPP` | 148,085 → 148,122 (79.66%) | 143,944 → 143,955 (60.81%) | 1,524,497 → 1,525,490 (56.27%) |
| R816 | `bridge_over_infill`, which did not change between 02.06 and 02.09 but ran on the 1 um geo backend. (1) The `Polygons` overloads it is written in — `diff`, `diff_ex`, `intersection`, `intersection_ex`, `expand`, `shrink`, `opening`, `closing`, `union_` — on ClipperLib over the raw paths (ClipperUtils.cpp 413-415, 592-613, 669-680, 741-742, 802). (2) Every delta from the truncated `scaled_spacing()`, as PrintObject.cpp 2794 and 3376 take it; `0.3 * flow.spacing()` stays the unscaled number C++ passes (3458). (3) `to_polylines(Polygons)` as closed rings for the boundary lines (3456-3460); `closing_ex` and raw `diff` in `gather_areas_w_depth` (3073-3077); the apply step's `diff_ex` and `intersection_ex` (3560-3587). (4) The anchoring lines come from the filler `make_fills` uses (Fill.cpp 912-971): a grid goes through both sweeps and one `connect_infill`. (5) The grid's sweep angles are formed in `float` and sit at +90 and +180 degrees on every layer: `FillGrid::_layer_angle` is 0 (FillBase.cpp 204-244; FillRectilinear.hpp 75; FillRectilinear.cpp 3050-3054). (6) `bridge_extrusion_spacing` adds the double 0.05 to a `float` and rounds back (Flow.cpp 229-232): 0.45000002 for a 0.4 nozzle, 45000 scaled where the port had 44999 | new, on: `POLYGONS_OPS_CLIB`, `ANCHOR_GRID_FAITHFUL`, `GRID_ANGLE_F32`, `BRIDGE_SPACING_F32` | 148,122 → 149,309 (80.28%) | 143,955 → 145,799 (61.61%) | 1,525,490 → 1,527,592 (56.34%) |
| R817 | Fills whose input surfaces already agree. Merged `origin/main` `a1a1fc5` (a test script). (1) `make_fill_lines` takes the bounding box of the rotated source polygon and drops the lines within the scaled spacing plus `SCALED_EPSILON` of its left and right side (FillRectilinear.cpp 2993-3030); the grid kept them. (2) Rectilinear and monotonic fills form their angle in `float`, bridge angle included (FillBase.cpp 204-244), so a rotated end point no longer lands one unit off | new, on: `GRID_FILL_LINES_FAITHFUL`, `RECT_ANGLE_F32` | 149,309 → 149,451 (80.36%) | 145,799 → 145,850 (61.64%) | 1,527,592 → 1,527,621 (56.34%) |
| R818 | Arachne, from a probe on both sides of every `WallToolPaths` call (`WTP`): only 21 of 2,721 calls on Benchy arachne received the outline the oracle's call received. (1) The wall inset is `-float(ext_perimeter_width / 2 - ext_perimeter_spacing / 2)`, two coord_t divisions (PerimeterGenerator.cpp 1506-1508); halving in double moved every outline by half a unit: 1,466 calls agree. (2) `add_infill_contour_for_arachne` in coord_t: integer halves through `float`, `insert` truncated after the overlap percentage, each expolygon simplified once and the rings united once (1463-1484): 2,695 calls agree, the rest are the fills of layers that differ before. (3) `fixSelfIntersections` calls `ClipperLib::SimplifyPolygons` and drops its result (WallToolPaths.cpp 225, 265; clipper.hpp 559-566), and `union_()` is one raw union (ClipperUtils.cpp 721-722); neither moved a line here | new, on: `ARACHNE_INSET_INT`, `ARACHNE_TAIL_SCALED`, `ARACHNE_FIXSELF_DISCARD`, `ARACHNE_UNION_FLAT` | unchanged (149,451) | 145,850 → 158,538 (67.00%) | 1,527,621 → 1,796,767 (66.27%) |
| R819 | The order the islands of a layer are printed in. `process_layer` puts every perimeter and fill collection into `islands[i]`, `i` being the lslice its first point lies in, and prints that vector front to back (GCode.cpp 5437-5527, 5922). The port printed the islands in the order they first appeared among the perimeter entities, which is the order the perimeter generator visited its surfaces in | new, on: `ISLAND_LSLICE_ORDER` | 149,451 → 164,807 (88.62%) | 158,538 → 204,849 (86.58%) | 1,796,767 → 1,847,143 (68.13%) |
| R820 | The order of the fills inside an island. (1) `Region::append` takes the entities out of every sortable fill collection (GCode.cpp 9125-9133), so `extrude_infill` chains the single paths of a region, not its collections (6983-7009). The port had this parked as `ISLAND_FLATTEN` because it scored far below zero: a path taken out of its collection was printed without its feature tag, width and speed. (2) Each thin fill sits in `fills` in a collection of its own (end of `make_fills`), so gap fills are chained with the other fills instead of following them. (3) The paths of a grid may not be reversed by the chain (`params.can_reverse = false`, Fill.cpp 832-833; FillBase.cpp 172-175) | on: `ISLAND_FLATTEN` (was parked), `FILL_GRID_NO_REVERSE` (new) | 164,807 → 171,768 (92.33%) | 204,849 → 212,289 (89.65%) | 1,847,143 → 1,847,625 (68.24%) |
| R821 | No engine change. The source map: `scripts/parity/file_map.py` writes `docs/rust-engine/FILE_MAP.md`, every libslic3r unit against the Rust file of the same name, function by function. It replaces the hand-kept counts of `PORT_LEDGER.md` | none | unchanged (171,768) | unchanged (212,289) | unchanged (1,847,625) |
| R822 | From the map: `GCode/CoolingBuffer` had no Rust file; its five functions (`calculate_layer_slowdown`, `new_feedrate_to_reach_time_stretch` and the three `extruder_range_slow_down_*`) move out of `gcode/cooling.rs` into `gcode/cooling_buffer.rs` under their C++ names, output unchanged. From the G-code: wipe into infill. `WipingExtrusions::mark_wiping_extrusions` and `ensure_perimeters_infills_order` (ToolOrdering.cpp 3906-4117), driven as `Print::_make_wipe_tower` drives them (Print.cpp 4266-4329): the sparse infill marked for a tool change is taken off the volume purged on the tower, a region asks for its filament only for what cannot be overridden (ToolOrdering.cpp 939-1017), and the overridden fills print first after the change, closed by `; PURGING FINISHED` (GCode.cpp 5826-5828, 9046-9101) | on: `WIPE_INTO_INFILL` (new) | unchanged (171,768) | unchanged (212,289) | 1,847,625 → 1,954,872 (71.90%) |
| R823 | The Elephant foot compensation of a first layer with several regions. `slice_volumes` compensates after `apply_mm_segmentation` (PrintObjectSlice.cpp 2202), so a painted first layer takes the multi-region branch (2331-2378): the merged layer, closed by 1.5 × `slice_closing_radius`, is compensated once, every region is cut by the result, and the layer keeps the uncompensated outline as its `lslices`, chained by `chain_points` (2391-2408). The port compensated each region's slices by themselves in `make_perimeters`, after the untyped slices were backed up | on: `L0_EFC_MULTI_REGION` (new) | unchanged (171,768) | unchanged (212,289) | 1,954,872 → 1,959,722 (72.07%) |
| R824 | From the map: the exporter the engine writes G-code with moves from `gcode/exporter.rs` into `g_code.rs`, the file named after GCode.cpp (`crate::gcode::exporter` stays as a name for it); output unchanged. From the G-code: (1) `unscale<float>(v)` is `float(v) * float(SCALING_FACTOR)` (libslic3r.h 112), and the float nearest 1e-5 is 2.5e-8 below it, so the width of a variable-width path (VariableWidth.cpp 66, 136, 203; FillFloatingConcentric.cpp 72) is one float step lower than a division by 1e5 gives on about a third of the paths, which moves the volumetric speed cap by 0.001 mm/min. (2) The vertical-shell cache over all regions of a multi-material print (PrintObject.cpp 2351-2386) computes its offsets in `float` over the scaled integer widths, and the perimeter shadow is one `offset2` of the lslices. (3) `apply_mm_segmentation` intersects the region's slices (subject) with the segmentation (clip), PrintObjectSlice.cpp 1921; the other way round Clipper rounds the crossings differently | on: `UNSCALE_FLOAT`, `VSHELL_ALL_REGIONS_F32`, `MMSEG_STOLEN_SUBJECT` (new) | 171,768 → 171,788 (92.34%) | 212,289 → 213,070 (89.98%) | 1,959,722 → 1,994,413 (73.35%) |
| R825 | From the map: `gcode/generator.rs` (the G-code text, its header and config block) moves into `g_code.rs`; output unchanged. From the G-code: (1) the nearest seam is picked from the nozzle position, `pick_nearest_seam_point_index(.., unscaled<float>(last_pos))` (SeamPlacer.cpp 1591); the port took the loop's first vertex. (2) The end of `append_tcr` (GCode.cpp 1355-1373): the position after a tower visit is the tower's end position, the wipe path is the tower's own, and the retract there wipes along it and lifts at once at `prime_tower_lift_speed`; the port kept the last object position and wiped toward the object. (3) `extrude_loop` handed the seam placer the position times 1e6 instead of scaled | on: `SEAM_NEAREST_LAST_POS`, `TOWER_LEAVE_CPP`, `SEAM_LAST_POS_SCALED` (new) | unchanged (171,788) | unchanged (213,070) | 1,994,413 → 2,066,495 (75.89%) |
| R826 | The floating vertical shell. `slicer_cli` compiles the override layer's `Fill/FillFloatingConcentric.cpp`, not the engine's file. The override keeps the points of the self-intersection grid alive, so `detect_floating_line` runs; the port forced the detection off (`FVS_FORCE_NO_DETECT`, R801) to mirror the engine's file reading freed memory. With the override followed: `rebase_at` writes the closure flag at index n-1, and a finished path is flagged cfFloatingVerticalShell by the run it closes. In the exporter a flagged path takes the bridge speed and is bracketed by `; Slow Down Start` / `; Slow Down End` (`extrude_path` and `_extrude`, GCode.cpp 6930-6931, 7738-7741, 7874-7875, 8083-8085). From the map: `file_map.py` reads the override layer's checked-in files in place of the engine's | on: `FFC_OVERRIDE`, `FVS_SEPARATE_SPEED` (new) | 171,788 → 174,014 (93.36%) | 213,070 → 218,088 (91.87%) | 2,066,495 → 2,251,712 (81.17%) |
| R827 | The gyroid sparse infill. (1) `params.density = float(0.01 * surface_fill.params.density)` (Fill.cpp 944): the product is taken in double and rounded to float once; multiplied in float, 10 % gives 0.099999994 where C++ has 0.1f. (2) `FillGyroid::_fill_surface_single` (FillGyroid.cpp 169, 175-176): the grid module `Point(2*M_PI*distance, ..)` is rounded by `lrint` (Point.hpp 179), and `ceil(bb.size()(0) / distance) + 1.` divides two `coord_t`, so the `ceil` does nothing; the port truncated the module and divided in double, which made one wave more per axis on a grid shifted by a few units. From the map: `gcode/smooth_speed.rs` (the smooth-speed helpers of GCode.cpp) moves into `g_code.rs`, output unchanged | on: `FILL_DENSITY_DOUBLE`, `GYROID_BBOX_CPP` (new) | unchanged (174,014) | unchanged (218,088) | 2,251,712 → 2,308,349 (83.21%) |
| R828 | The cooling markers of a path in a slow-down block. (1) `GCodeEditor` removes `;_EXTRUDE_SET_SPEED`, `;_EXTERNAL_PERIMETER` and `;_WIPE` only from a line of type ADJUSTABLE, EXTERNAL_PERIMETER or WIPE (GCodeEditor.cpp 672-684); any other line with an F word keeps the rest of the source line. Between `; Slow Down Start` and `; Slow Down End` a line is not adjustable (216, 298-301), so its marker stays, with the F word when the feedrate changes and alone when it does not. (2) `GCodeWriter::set_speed` puts the marker right after the F word. (3) `; Slow Down Start` precedes the role tag of the path (GCode.cpp 7874-7875) | on: `EDITOR_KEEP_FOREIGN_COMMENT`, `SET_SPEED_MARKER_NOSPACE`, `SLOW_DOWN_BEFORE_ROLE_TAG` (new) | 174,014 → 174,107 (93.40%) | 218,088 → 218,262 (91.92%) | 2,308,349 → 2,329,271 (83.42%) |
| R829 | The tower wall under smooth timelapse. `generate_new` draws the outer wall as a result of its own, `only_generate_out_wall(true)` (WipeTower.cpp 7818, 7854-7856, 8215-8280), puts it in front of the layer's results (8072-8073), and the finish of the layer draws no wall (7821); `WipeTowerIntegration::tool_change` prints it before anything else of the layer (GCode.cpp 1508-1512). The wipe path of that block is taken from the wall (`add_wipe_path`, WipeTower.cpp 1368-1379). After a tower block the nominal Z is the tower layer's, so the lift on leaving targets the right height. From the map: `WipeTower::only_generate_out_wall` now exists in `gcode/wipe_tower.rs` | on: `TOWER_TIMELAPSE_WALL` (new) | unchanged (174,107) | unchanged (218,262) | 2,329,271 → 2,343,292 (83.63%) |
| R830 | The seam placer's occlusion mesh. `compute_global_occlusion` (SeamPlacer.cpp 577-606) puts every MODEL_PART and NEGATIVE_VOLUME through its own matrix (`its_transform`, admesh/stl.h 372-380), merges parts and negative volumes into two sets, decimates each (`its_short_edge_collpase`), appends the negative set and applies `trafo_centered()`, whose Z is `trafo()`'s own. The port decimated the placed mesh of the parts in bed coordinates and had no negative volumes in it. The 3MF loader now hands the volumes over one by one | on: `SEAM_OCCL_VOLUMES` (new) | unchanged (174,107) | unchanged (218,262) | 2,343,292 → 2,361,380 (84.28%) |
| R831 | Painted seams. The 3MF loader reads `paint_seam` (bbs_3mf.cpp 296) into the same storage as `ModelVolume::seam_facets`. `gather_enforcers_blockers` (SeamPlacer.cpp 645-668): the ENFORCER and BLOCKER facets of the volume, taken from the triangle selector in the volume's own coordinates, go through `trafo_centered() * get_matrix()` and into two AABB trees. `GlobalModelInfo::is_enforced` and `is_blocked` (287-299) ask `is_any_triangle_in_radius`; they returned false before. `process_perimeter_polygon` (467-485) and `SeamComparator` were already written against them. From the map: the two placeholders of `gcode/seam_placer.rs` are real functions and `gather_enforcers_blockers` exists | on: `SEAM_PAINTING` (new) | unchanged (174,107) | unchanged (218,262) | 2,361,380 → 2,558,898 (91.21%) |
| R832 | (1) `WipingExtrusions::ensure_perimeters_infills_order` (ToolOrdering.cpp 4093-4094) calls `lt.is_extruder_order(lt.wall_filament(region), last_nonsoluble_extruder \|\| ! lt.has_extruder(..))`: the `\|\|` stands inside the argument list, so the second argument is 0 or 1. An infill of the last tool's own region is thereby overridden to that tool and prints before its walls. The port had the two conditions apart, as the comments beside them read. (2) `generateLocalMaximaSingleBeads` (SkeletalTrapezoidation.cpp 2131-2132): the six points of the circle go through `Point(double, double)`, which rounds (Point.hpp 179); the port truncated | on: `WIPE_ORDER_PAREN_CPP`, `SINGLE_BEAD_CIRCLE_LRINT` (new) | 174,107 → 174,109 (93.41%) | 218,262 → 218,276 (91.92%) | 2,558,898 → 2,564,965 (91.38%) |
| R833 | Lines the in-order score does not count. (1) `sprintf(buf, "; Z_HEIGHT: %g\n", print_z)` (GCode.cpp 5002): six significant digits; the port printed the double in full (`20.840000000000014`). (2) The tool-change block: the placeholder parser removes an `{if}` tag and nothing else, so a line that held only a tag stays as an empty line; the result gets `check_add_eol` and the `; FilamentChangeGCodeStart` / `; FilamentChangeGCodeEnd` markers (GCode.cpp 1122-1128); the filament-end text keeps its trailing blank and its empty lines. New: `scripts/parity/exact_lines.py`, every body line as written | on: `Z_HEIGHT_G6`, `TOOLCHANGE_TEMPLATE_TEXT` (new) | unchanged (174,109) | unchanged (218,276) | 2,564,965 → 2,570,411 (91.39%) |
| R834 | (1) Retraction inside infill. `GCode::needs_retraction` (GCode.cpp 8465-8486) skips the retraction of a travel only when `travel_inside_internal_regions_no_wall_crossing` holds, and that function has a third condition (RetractWhenCrossingPerimeters.cpp 113-198): the travel must not run within `wall_proximity_distance` (the inner wall's line width, or the nozzle diameter) of a wall for `retraction_minimum_travel` or longer. The port had the first two conditions only, so travels along a wall went without retraction and wipe. From the map: `travel_near_perimeters_too_long` was the one function missing in `gcode/retract_when_crossing_perimeters.rs`. (2) `; OBJECT_ID` is written for every instance in every extruder pass (GCode.cpp 5843), before the wipe pass and again after `; PURGING FINISHED`; the port wrote it once a layer. (3) `m_writer.reset_last_acceleration()` before and after a tower block (GCode.cpp 743, 1377), so the acceleration is written again after the tower. (4) The id of the instance of a job loaded from one STL is 28 in the oracle, 13 in the port. 28 is read off the oracle's output and not derived: the id is a process-wide counter of created objects, which the port does not keep | on: `RETRACT_NEAR_WALL`, `OBJECT_ID_PER_PASS`, `TOWER_RESET_ACCEL`, `STL_OBJECT_ID_28` (new) | 174,109 → 180,394 (94.27%) | 218,276 → 226,152 (92.95%) | 2,570,411 → 2,593,339 (91.42%) |
| R835 | The travel to the prime tower after the change-filament template. `append_tcr` (GCode.cpp:1131-1144, 1177-1253, 1294): the template leaves the position unknown and its last Z current; with `prime_tower_skip_points` the travel goes from the template's last position along `generate_path_to_wipe_tower` (623-739, ported to `g_code.rs`) around the tower box grown by 2 mm, each point a `GCode::travel_to` with its lift; every point but the last ends the change-filament text, the last one and `GCode::unretract()` follow the filament-start text as parsed; both texts end with a newline before their line's own. The port travelled once, to the tower start without the extruder offset (2 mm off in Y on Majora), and unretracted by a written-out length. `Extruder::unretract` gives back what was retracted, the tool-change length after `retract_for_toolchange`. The tower box is `WipeTower::get_bbx` (the first layer's wall and brim), so the brim is drawn as `finish_layer_new` draws it (4333-4371): `prime_tower_brim_width` (3, a key the port did not read), loops offset by the extrusion spacing from the aligned wall box, one loop less on every layer above the first (the chamfer, layers 2-6), each loop recorded with the wall. From the map: `generate_path_to_wipe_tower`, `get_bbx`, `align_perimeter`, `brim_chamfer_loops_num`, `extrusion_spacing_for`, `is_first_layer_for_slab`, `first_printed_layer_idx`, both `calc_tower_feedrate` | on: `TOWER_TRAVEL_PATH_CPP`, `TOWER_BRIM_CHAMFER_CPP`, `UNRETRACT_RETRACTED_LENGTH` (new) | unchanged (180,394) | unchanged (226,152) | 2,593,339 → 2,605,718 (91.54%) |
| R836 | The layer structure of the prime tower as `generate_new` makes it (WipeTower.cpp:7760-8106). The wall filament of the tower (`get_wall_filament_for_all_layer`) and of each layer (`get_wall_filament_for_layer`) decide where the finish of a layer with tool changes goes: `finish_layer_new` without fill, before the layer's first tool change when the layer starts with the wall filament, else after the tool change that loads it. What the tool changes left of each block is filled by `finish_block` with the block's filament (`get_block_fill_filament`) and merged into that filament's tool change (`merge_tcr`: a travel at the tower's maximum speed unless the second part starts where its tool change starts, then the second writer's analyzer lines and G-code). Only a layer without tool changes keeps a finish of its own, with its rectangle and grid. The finish and fill begin at the fill box's right or left upper corner, write `; layer #N` with the grid, and end with a wipe to the next corner or along the last grid line. On the G-code side a result that begins with the finish is reached as `append_tcr` reaches one with `is_finish_first` (GCode.cpp:787-795: retract with a lazy spiral lift, travel, unretract), and the tool change's retract goes after the `; WIPE_TOWER_START` of the tool change, not of the finish. The port finished every layer at its end, after the objects, with fill, wall and brim | on: `TOWER_GENERATE_NEW_CPP` (new) | unchanged (180,394) | unchanged (226,152) | 2,605,718 → 2,610,010 (91.81%) |
| R837 | The head of every Majora layer. (1) The timelapse template: the placeholder parser writes a double through an ostringstream, six significant digits (PlaceholderParser.cpp:271-283), so `{layer_z}` is `15`, not `15.000000000000014`; and when the template leaves the head at another Z, `G1 Z%.3f` with the Z from before it follows, the writer's position left alone (GCode.cpp:4783-4806). Its own feedrate is current after it, as the cooling buffer reads the text. (2) A tower result that is not a tool change (the timelapse wall, the finish of a layer without tool changes) is reached as `append_tcr` reaches any `is_finish_first` result (GCode.cpp:787-795): lazy spiral retract, `GCode::travel_to` (extruder offset), unretract; the port wrote a raw move to it. (3) `only_generate_out_wall` (WipeTower.cpp:8215-8280) starts at the fill box's upper corner of the layer depth as C++ reads it, uses `calc_tower_feedrate` and writes no feedrate line of its own; `generate_path` writes the feedrate on each extrusion (WipeTower.cpp:1295, 1307), not on a `G1 F` line | on: `TIMELAPSE_LAYER_Z_G6`, `TIMELAPSE_Z_RESTORE`, `TIMELAPSE_F_NOTED`, `TOWER_FINISH_FIRST_TRAVEL_CPP`, `TOWER_OUT_WALL_CPP`, `TOWER_PATH_F_INLINE` (new) | unchanged (180,394) | unchanged (226,152) | 2,610,010 → 2,614,706 (91.95%) |
| R838 | The prime tower's wall gaps and flow. (1) `scaled(const Vec2f&)` divides the float coordinate by the scaling factor as a float (35.0f / 1e-5f rounds to exactly 3500000 in float; corrected in R842, this row first said 1e-6f); the port divided in double and truncated, which put the wall's right edge at 34.99999 and every skip point at x = 35 to the right of it, so the ray of `remove_points_from_polygon` met no edge and that side of the wall had no gaps (layers with `layer_id % 4` of 1 or 2). (2) `generate_path` simplifies the polylines first, arc fitting when `enable_arc_fitting` (WipeTower.cpp:1265-1272), which drops the collinear points `add_extra_point` inserts; the port had it as a diagnostic switch, measured before the gaps worked. (3) The tower's flow divides by `filament_area` as the print fills it, `float((M_PI/4.f) * pow(d, 2))` (WipeTower.cpp:2047); the port's `PI * 0.875 * 0.875` in float is one unit in the last place above, which makes a 35 mm wall line E1.9016 against E1.9017. (4) `post_process_wipe_tower_moves` reads one more, empty line after a text that ends with a newline and writes it: every tower block ends with one empty line more (3,443 on Majora) | on: `TOWER_SCALED_VEC2F`, `TOWER_ARC_FITTING_CPP` (was a probe), `TOWER_FILAMENT_AREA_CPP`, `TOWER_XFORM_TRAILING_BLANK` (new) | unchanged (180,394) | unchanged (226,152) | 2,614,706 → 2,621,490 (92.06%) |
| R839 | (1) The tower's grid. `WipeTowerInfo::extruder_fill` defaults to true (WipeTower.hpp:916); under smooth timelapse the print clears it on the layers whose `wipe_tower_partitions` is 0 (Print.cpp:4331-4335), and the partitions are propagated down from the layers above (ToolOrdering.cpp:1213-1228), so only the layers above the last tool change lose it. The port's default was false, which left every `finish_block` without its grid (209 on Majora). (2) The layer head. The processed layer-change template is followed by "\n" (GCode.cpp:5094-5096): an empty line only when the template ends with a newline (Benchy's does, Majora's does not; the port always wrote one). Then, before `change_layer` lifts: on the second layer the power-loss recovery and, with `scan_first_layer` (a key the loader did not read), the scan between a retract and an unretract; from then on the nozzle temperature of the loaded filament when it is not its first-layer one, `M104 M S200 ; set nozzle temperature` (GCode.cpp:5138-5202, GCodeWriter.cpp:136-171) | on: `TOWER_EXTRUDER_FILL_CPP`, `LAYER_CHANGE_TEMPLATE_TEXT`, `SECOND_LAYER_THINGS_CPP` (new) | 180,394 → 180,395 (94.27%) | 226,152 → 226,153 (92.95%) | 2,621,490 → 2,626,178 (92.10%) |
| R840 | (1) The wipe of a tool change's retraction (`Wipe::wipe` with `toolchange`, GCode.cpp:450-453, 469-472) runs at `prime_tower_wipe_speed`, or `prime_tower_max_speed` when that is 0 (F5400 on Majora), over `prime_tower_wipe_distance` when set; `set_speed` makes that the writer's current speed (GCodeWriter.cpp:450), which the wipe when leaving the tower then takes (`role_base_wipe_speed`). The port wiped at the current extrusion speed both times. Two keys the loader did not read. (2) `generate_new` calls `set_layer` with `is_first_layer` false on every layer (WipeTower.cpp:7787), so the counter of the grid's `; layer #N` is 1 on the first layer | on: `TOOLCHANGE_WIPE_SPEED`, `TOWER_LAYER_COUNT_CPP` (new) | unchanged (180,395) | unchanged (226,153) | 2,626,178 → 2,631,613 (92.21%) |
| R841 | (1) The flush lengths of the change-filament template are float in C++ (GCode.cpp:985-987, 1104-1108: `float purge_volume`, `float new_filament_area`, `float purge_length`, `float flush_unit`, rounding with float constants) and the template reads them as doubles; the port computed in double, which moved the sixth digit of about 2,700 flush lines (`G1 E5.41813` against `E5.41814`). (2) From the map, a structural move with no change in output: `WipeTowerIntegration::append_tcr` (the port's `emit_tower_tcr` in `print.rs`) and `post_process_wipe_tower_moves` (`transform_gcode` in `gcode/wipe_tower_integration.rs`) now live in `g_code.rs`, the file named after GCode.cpp, under those names; `gcode/wipe_tower_integration.rs` is gone. Also: a citation in `writer.rs` corrected (`GCode::needs_retraction` is GCode.cpp:8363-8496) | on: `FLUSH_LENGTH_FLOAT` (new) | unchanged (180,395) | unchanged (226,153) | 2,631,613 → 2,631,617 (92.21%) |
| R842 | The wipe on the scaled polyline. `Wipe::wipe` (GCode.cpp:474-505) clips `[last_pos] + path[1..]` with `clip_end(length() - scale_(wipe_distance))`, which puts the new end at `(last + v * (d / |v|)).cast<coord_t>()`, truncated (Polyline.cpp:52-72); each segment's dE is `length * (line.length() / wipe_dist) * 0.95` in scaled units; and the retraction after the wipe is `length - m_retracted`, the sum of those dE (Extruder.cpp:71-130). The port clipped in floating millimetres and took the rest as `0.05 * length`, so a one-unit shorter or longer end never showed: the oracle's tool-change wipes summing to 1.90001 and the `G1 E-.09999` after them. Also: two statements of R838 and R841 corrected (see the findings) | on: `WIPE_CLIP_SCALED` (new) | 180,395 → 180,416 (94.28%) | 226,153 → 226,166 (92.95%) | 2,631,617 → 2,631,744 (92.21%) |
| R843 | (1) E per move. `_extrude` gives each linear move `e_per_mm * line_length` with `line_length = line.length() * SCALING_FACTOR` in double (GCode.cpp:7987, 8021); the port truncated the distance to whole units before scaling, so its E was one unit short in the last digit on 3% of Benchy's moves and 3% of Majora's, nearly always on the low side. (2) Floating-point contraction. The oracle's libslic3r is built with Apple clang -O3, whose default `-ffp-contract=on` fuses `p*q + r` inside an expression; a twin probe of `Circle::try_create_circle` (Circle.cpp:15-55) built the same way shows LLVM fusing the left product of an addition with the right product as addend and each further product onto that. With those fusions the port's a, b, c, centre and radius equal the C++ bit for bit on 3,988 of 3,988 triples (62 centres without). The centre is rounded to an integer point before use, so no byte of the fixtures changes | on: `LINE_LENGTH_DOUBLE`, `CIRCLE_FMA` (new) | 180,416 → 180,427 (94.28%) | 226,166 → 226,193 (92.96%) | 2,631,744 → 2,631,876 (92.21%) |
| R844 | The layer change as 02.09 writes it. (1) `GCode::change_layer` (GCode.cpp:6473-6503), called right after the layer head (:5066): with `retract_when_changing_layer` and a Z change it retracts, wiping, and asks for a lazy lift (SpiralLift when `z_hop_types` is Auto), then sets `m_need_change_layer_lift_z`, so the layer's first travel lifts with a spiral pointed along the travel and a `G1 X Y Z` at the lifted Z (:7611-7618; GCodeWriter.cpp `travel_to_xyz`). The port retracted at the end of the previous layer, before the head, and lifted with a static spiral (`I1.217 J0`) after the layer-change G-code. `change_layer` in `g_code.rs` is now that function and the one `export_gcode` calls; nothing sets the travel acceleration at the layer start any more, the travel does. (2) Before the timelapse block at the layer start, `retract(false, false, auto_lift_type, true)` (:5604-5607), an eager lift: the static spiral Majora's layers have, or, where the head's position is unknown, a plain `G1 Z` after `set_travel_acceleration()` (`_travel_to_z`). (3) With a prime tower `_do_export` moves to max(first layer height + z_hop, 0.4) before the first layer (:3482-3490). (4) A retraction without a wipe leaves its F as the current feedrate (`G1 Z1.1 F30000` after `G1 E-.8 F1800`). (5) `extrude_perimeters` writes `; COOLING_NODE` before the entity's travel (:6968-6976); the port wrote it after the bucket's first travel | on: `CHANGE_LAYER_RETRACT_CPP`, `FIRST_LAYER_Z_MOVE_CPP`, `RETRACT_F_NOTED`, `EAGER_LIFT_TRAVEL_ACCEL`, `COOLING_NODE_BEFORE_TRAVEL` (new) | 180,427 → 183,712 (95.96%) | 226,193 → 229,892 (94.44%) | 2,631,876 → 2,635,432 (92.32%) |
| R845 | (1) The cooling editor parses an F-only line with the position before it, E included, and resets only the current E in relative mode (GCodeEditor.cpp:180, 233-258), so after any extrusion such a line has a length; at the current feedrate and not adjustable it goes the remove-F way, where the bare `G1` is not kept but the rest of the line, its newline, is (:618-664): an empty line. The port dropped the line. (2) `thick_polyline_to_multi_path` gives every finished path the overhang degree (VariableWidth.cpp:86), not only the last (:94); an arachne overhang wall split by width printed its earlier paths at the bridge speed (F3000) where the oracle has the overhang speed (F600). (3) `extrude_loop` hands every path to `_extrude`, which sets that path's acceleration (GCode.cpp:7638-7666; an overhang wall takes the outer wall's, the inner wall after it the default): `M204 S5000` before an overhang wall inside an inner-wall loop and `M204 S10000` after it. From the map: `GCode::to_lift_type` (GCode.cpp:8348-8361) in `g_code.rs` with the C++ `LiftType` names; the writer's copy calls it | on: `EDITOR_BARE_F_LINE`, `MULTI_PATH_OVERHANG_DEGREE`, `LOOP_PATH_ACCEL` (new) | 183,712 → 183,736 (95.96%) | 229,892 → 230,206 (94.55%) | 2,635,432 → 2,637,145 (92.38%) |
| R846 | The processor's time, from the map. (1) `process_tags` (GCodeProcessor.cpp:3381-3632) was a stub: roles, `; Z_HEIGHT`, wipe and wipe-tower tags, skippable blocks, flush tags, width and height tags and the layer change now reach the processor; the role tag `Custom` before the machine start G-code opens the prepare stage (:3393), whose blocks are the prepare time. (2) `process_G4` (:5304-5312) dwells; `process_G29` (:5315-5324) takes `machine_prepare_compensation_time` (260 s) inside an `M622 J1` block, which `process_M622` / `process_M623` (:5776-5791) open and close; the config key now reaches `PrintConfig`. (3) `get_time` / `get_prepare_time` (:2888-2896) and the header of 02.09: `; BambuStudio 02.09.01.70` (`header_slic3r_generated`, version.inc:16) and, on a Bambu Lab printer, `; model printing time: ..; total estimated time: ..` (:711-716). From the G-code: `_spiral_travel_to_z` writes `set_travel_acceleration()` before `G17` (GCodeWriter.cpp:800) | on: `PROCESS_TAGS`, `PROCESS_G4_G29`, `HEADER_0209`, `SPIRAL_LIFT_ACCEL` (new) | 183,736 → 183,738 (95.96%) | 230,206 → 230,208 (94.55%) | 2,637,145 → 2,637,152 (92.38%) |
| R847 | The time of a tool change, from the map. `process_T` and `process_M1020` were no-ops (GCodeProcessor.cpp:5909-5984); they now hand the filament to `process_filament_change` (:6054-6125), which takes the target nozzle from the nozzle group result and the nozzle status recorder, adds the extruder change, unload and load times (`get_extruder_change_time`, `get_filament_unload_time`, `get_filament_load_time`, :6357-6373) to a `Tool_change` block and synchronises. The port's print has no nozzle group result, so the processor builds C++'s fallback, one nozzle per extruder of `filament_map` (`ensure_nozzle_group_result`, :5993-6052), which for these single-nozzle jobs is the same. `apply_config` now reads the filament count, the per-filament vectors, `nozzle_volume`, `handle_hotend_as_extruder`, the legacy load and unload times through `resolve_ams_load_unload` (MultiNozzleUtils.cpp:1152-1176, `default_ams_type` -1), `machine_switch_extruder_time` and `filament_map` (:1964-2079). The start G-code's `T0` costs one filament load, as in the oracle | on: `PROCESS_FILAMENT_CHANGE` (new) | 183,738, unchanged | 230,208, unchanged | 2,637,152, unchanged |
| R848 | The processor's machine envelope, from the map. C++ copies the machine limits from the config (GCodeProcessor.cpp:2030-2036); the port's `PrintConfig::set_deserialize` did not read `machine_max_speed_*`, `machine_max_jerk_*`, the per-axis accelerations or the minimum rates, so the processor ran with defaults (Benchy: 500 mm/s on X and Y against 1000). And `process_M201`, `process_M203`, `process_M205` and `process_M566` (:5600-5649, 5680-5708, 5857-5872) were empty, so the start G-code's `M203 X1000 Y1000 Z30 E50` did nothing; they now set the Normal mode's limits | on: `MACHINE_LIMITS` (new) | 183,738, unchanged | 230,208, unchanged | 2,637,152, unchanged |
| R849 | The split points of an arachne wall's overhang degrees, localized with the `PP` probe (perimeters differed on 577 of the 618 Majora layers whose slices agree; `WallToolPaths` agreed on 99.8% of its 40,760 calls) and a twin probe of `detect_overhang_degree` (`OVD`). (1) `get_split_points` places a split at `pa + (pb - pa) * t` (OverhangDetector.cpp:216-228): `pb - pa` is an Eigen expression, not a `Point`, so the member `Point::operator*(const double&)`, which rounds through `Point(double, double)`, does not bind; the free `operator*(const Point&, const double&)` does, through the converting constructor, and truncates (Point.hpp:200, 255-258). The port rounded, so every split point with a negative fraction moved one unit and the walls' smooth speeds, arc centres and wipes moved with it. (2) `coord_t offset_width = scale_(nozzle_diameter) / 2` (:236): the nozzle diameter is a float (PrintConfig.hpp:2292), 0.4f scales to 20000.0003 and `coord_t` truncates it to 20000; the port kept the fraction in every degree | on: `SPLIT_POINT_TRUNC`, `OVERHANG_OFFSET_COORD` (new) | 183,738, unchanged | 230,208 → 236,621 (97.18%) | 2,637,152 → 2,698,052 (94.51%) |
| R850 | (1) The G-code origin of a 3MF object. `process_layer` sets `m_origin = unscale(shift)` (GCode.cpp:5873), where an instance's `shift` is its translation `Point::new_scale`d (PrintApply.cpp:150) plus `m_center_offset` (PrintObject.cpp:114), two truncations added as integers. The port took the truncated centre of the placed mesh, one truncation of the sum, which on Majora sat one unit off in X: every X moved by 1e-5 mm and about 1% of them printed a thousandth higher. The 3MF loader now records the instance's integer shift and the export uses it. (2) `traverse_extrusions` clips each grown lower polygon to the bounding box of the extrusion's junctions before the overhang clip and the distancer (PerimeterGenerator.cpp:675-692, `clip_clipper_polygon_with_subject_bbox(.., true)`); the box is not inflated, the `inflated()` at :684 returns a copy that is dropped. (3) `point_to_gcode` evaluates `unscale(point) + m_origin - extruder_offset` left to right (GCode.cpp:9029-9033); the port subtracted their sum. No byte of the fixtures moves with (3) | on: `GCODE_ORIGIN_INSTANCE_SHIFT`, `ARACHNE_CLIP_BBOX`, `POINT_TO_GCODE_ORDER` (new) | 183,738, unchanged | 236,621, unchanged | 2,698,052 → 2,712,617 (95.02%) |
| R851 | The anchor lines of the floating vertical shell, localized with the `PP` probe (on a Majora layer every stage of `prepare_infill` agreed and the fills did not) and a twin probe of the floating filler's inputs (`FFC`): every call received other `lower_sparse_polys` than the oracle's (22 polygons of 5.3e11 where the oracle has 9 of 8.7e11). `Layer::generate_sparse_infill_polylines_for_anchoring` runs the real filler, `f->fill_surface(&surface, params)` (Fill.cpp:869-977): `Fill::fill_surface` shrinks the surface by half a spacing and `FillGyroid::_fill_surface_single` generates, clips and connects the waves in the rotated frame. The port's anchoring arm for gyroid connected unshrunk, unrotated waves with default anchor lengths, a path `make_fills` left in R473 and R791. It now takes the path `make_fills` takes | on: `FVS_ANCHOR_GYROID_FSS` (new) | 183,738, unchanged | 236,621, unchanged | 2,712,617 → 2,747,529 (96.25%) |
| R852 | The `M73 P.. R..` progress lines, from the map (`TimeProcessor::post_process` was missing). Before every G1, G2, G3 and `;VG1` line of the finished G-code `process_line_move` writes the pair <percent, remaining minutes> when it changed (GCodeProcessor.cpp:816-885, 1019-1032), from the planner's `g1_times_cache`; its ids follow `m_g1_line_id`, which G0 and G28 advance too, while the text counter counts G1/G2/G3 lines only, as in C++. The first line's `M73 P0 R..` takes `time_in_minutes(machine.time)` (:589-592, 683-688); the port wrote the writer's crude time there (R15 for a 48-minute print). Ported: the M73 part of the function, the stop-time branch included; not the placeholders, the filament and extruder blocks or the pre-heating injection | on: `M73_LINES` (new) | 183,738 → 183,740 | 236,621 → 236,625 | 2,747,529 → 2,747,545 |
| R853 | (1) The Width tag after a prime tower visit. GCode.cpp:7886 writes it once per `_extrude`, `if (last_was_wipe_tower \|\| m_last_width != path.width)`; the port evaluates that statement at two places and after a tower visit wrote the tag at both, 3,339 times on Majora (the oracle has the same tag twice within four lines 2 times, the port had 3,341 and now has 2). (2) The time estimator, localized by running the port's processor over the oracle's Benchy G-code (`TIMEPROC_REPLAY`) and a twin dump of every planner block (`TIMEDBG_BLOCKS`): of 131,695 blocks 4,042 differed in acceleration, 2,549 in move type and 27 were missing or extra. Three causes, each fixed behind an opt-in gate. `gcode_flavor` was not read: "marlin" is gcfMarlinLegacy (PrintConfig.cpp:545-559), for which the travel limit is the extruding one (GCodeProcessor.cpp:2032-2035), so travels plan at 10000 mm/s2, not 9000. The `absolute_position` lambda of `process_G2_G3` returns a double (:4912-4935); returning f32 gave the E of a spiral lift a delta, and the arc was typed Extrude. `process_G28` asks `line.has('X')`, the `char` overload that finds a letter without a value (:5365-5376; GCodeReader.cpp:225-245): `G28 Z P0 T250` homed X and Y too. With the three on, the replay's total is the oracle's (2851.220 s against 2851.21997), every per-line elapsed time is within 0.0006 s, and all blocks agree but 251 in the cruise feedrate and the last in its exit feedrate. They are opt-in: on the port's own G-code every combination of the three moves `M73` lines and takes 1 to 3 in-order lines off one Benchy fixture (all on: 183,741 / 236,623 / 2,747,551) | on: `WIDTH_TAG_FORCE_ONCE` (new); opt-in: `GCODE_FLAVOR_KEY`, `ARC_ABS_POS_DOUBLE`, `G28_HAS_CHAR` (new) | 183,740, unchanged | 236,625, unchanged | 2,747,545, unchanged (96.06% → 96.17%: 3,339 lines fewer in the port's body) |
| R854 | The time estimator, finished against the Benchy replay of R853, with the planner blocks now compared bit for bit. (1) The centripetal limit of `process_G1`, `float sin_theta_2 = sqrt((1.0f - cos(angle)) * 0.5f)` (GCodeProcessor.cpp:4339): `angle` is a float and libc++ declares `float cos(float)` in the global namespace, so the subtraction cancels in single precision; the port took the cosine in double. That was the 251 blocks. (2) The arc branch (`process_G2_G3`) never assigns `curr.axis_feedrate[E]`, it multiplies what the last move left (:5135), and never resets `curr.safe_feedrate`, it only lowers it (:5173-5179): a spiral lift after `G1 E-.02 F1800` inherits the retract's E feedrate and safe feedrate 2.5. That was the last block's exit. (3) Single against double: `AxisCoords` is `std::array<double, 4>` (GCodeProcessor.hpp:548) and both `delta_pos` and `State::axis_feedrate` are of it (:639-640), so `curr.feedrate * delta_pos[a] * inv_distance`, the feedrate factor `std::min<float>(f, max / abs)` and the axis acceleration limits (:4347-4376, :5131-5165) are evaluated in double and rounded once; `2 * PI * norm` of a `P1` arc (:4999), `sqrt(sqr(arc_length) + sqr(delta_pos[Z]))` (:5023) and `2 * M_PI + radian` (Circle.cpp:496-498) likewise. (4) clang on arm64 contracts `a * b + c` written in one expression: `speed_from_distance`, `max_allowable_speed`, `intersection_distance` (:126-143) and the dot and cross product of the centripetal angle (:4336-4337) are fused multiply-adds. With the five opt-in gates on (`GCODE_FLAVOR_KEY`, `ARC_ABS_POS_DOUBLE`, `G28_HAS_CHAR` of R853, `TIME_FLOAT_MODEL`, `TIME_ARC_STALE_STATE`) every field of all 131,695 Benchy blocks and every elapsed time is the same float as in C++, and the replay over each kept oracle writes every `M73` line of the oracle at its place with its values: Benchy 133 of 133, arachne 132 of 132, Majora 5,804 of 5,804 (total 345,347 s, the oracle's 3d 23h 55m 47s). The lines the replay cannot write are the first `M73 P0`, which is the G-code writer's placeholder, and the `M73 P100 R0` of the machine end G-code. Gates off the output is R853's byte for byte on all three; with the five on the bodies without `M73` lines are still those, and the in-order counts are 183,741 / 236,623 / 2,747,551, so they stay opt-in for the two arachne lines. Suite: front end 28 pass; engine 1980 pass, the same 84 fail. | opt-in: `TIME_FLOAT_MODEL`, `TIME_ARC_STALE_STATE` (new) | 183,740, unchanged | 236,625, unchanged | 2,747,545, unchanged |
| R855 | The inputs of the floating concentric fill, from the Majora diff (Floating vertical shell was the largest loss, 27,692 lines over 610 of 629 layers). The `FFC` twin probe of R851 showed Arachne's output equal on all 5,157 calls and both lower-layer inputs different on all of them, so `resplit_order_loops` split the loops at other points. (1) `lower_layer_unsupport_areas` (Fill.cpp:734-745): per region of the lower layer `union_ex` of its stInternal and stInternalVoid fill surfaces, accumulated with `union_ex(acc, region)` (ClipperUtils.cpp:825-831), then `shrink_ex(acc, SCALED_EPSILON)`, which offsets each expolygon on its own and unites the paths through a PolyTree (ClipperUtils.hpp:392, ClipperUtils.cpp:552-571). The port united all regions at once and shrank with the geo-clipper offset, whose grid is 1 um. Equal to C++ on 4,659 calls after (0 before); the rest sit on layers whose fill surfaces differ upstream. (2) `lower_sparse_polys` (Fill.cpp:756-762): `float internal_infill_width`, `offset(Polylines, width / 2)` as one ClipperOffset per path and one `clipper_union<Paths>` (ClipperUtils.cpp:420-421, :273-300), then `union_` (:721-722). The port used the geo-clipper polyline offset. Equal on 2,959 calls after (0 before). The fill's output is the same on 4,339 calls (1,770 before). Also measured this round: the oracle's multi-material segmentation differs between runs on 80 of Majora's 656 layers (layer 0 gave 4 results in 5 runs), and the port differs from it on 21 layers where 5 runs agree (175, 211-235, 250, 259, 459, 460, 493). Suite: front end 28 pass; engine 1980 pass, the same 84 fail. | on: `FFC_LOWER_UNSUPPORT`, `FFC_LOWER_SPARSE_CLIB` (new) | 183,740 → 184,212 (95.89% → 96.14%) | 236,625 → 237,255 (97.13% → 97.39%) | 2,747,545 → 2,782,052 (96.17% → 97.37%); Floating vertical shell 90.3% → 99.3% |
| R856 | The helpers that still computed on the geo-clipper grid (1 um, where C++ computes at coord_t, 10 nm), found with a new census: `GEOCALLS=1` counts, per call site, the calls that reach one of them and prints the table at the end of the export. After the routing gates of earlier rounds (`CLIPPER_INT`, `CLIPPER_DIFF_GEO`, `CLIPPER_UNION_GEO`) seven call sites were left on the three fixtures. (1) Six in the Arachne branch's top-one-wall detection: the upper and lower slices are now clipped to the bounding box of the one-wall infill contour before the three `diff_ex` (PerimeterGenerator.cpp:1618-1634), `should_enable_top_one_wall` takes `perimeter_width` and `ext_perimeter_spacing` as coord_t and offsets with a float delta at coord_t (:1853-1864), and `last`, the united infill contour and its intersection (:1640-1656) go through ClipperLib. (2) One in `group_fills`: `offset_ex(expoly, SCALED_EPSILON)` of the floating-shell test (Fill.cpp:570) is ten coord_t units, a tenth of the geo grid step. The census is empty on all three fixtures after the round. Suite: front end 28 pass; engine 1980 pass, the same 84 fail. | on: `ARACHNE_TOP_ONE_WALL_CLIB`, `FVS_DETECT_OFFSET_CLIB` (new) | 184,212, unchanged | 237,255 → 238,663 (97.39% → 97.97%) | 2,782,052 → 2,782,529 (97.37% → 97.39%) |
| R857 | The five estimator gates turned on by default: `GCODE_FLAVOR_KEY`, `ARC_ABS_POS_DOUBLE`, `G28_HAS_CHAR` (R853), `TIME_FLOAT_MODEL`, `TIME_ARC_STALE_STATE` (R854) go from `opt_in_gate` to `faithful_gate`. No code changes besides. The estimator is exact over each oracle's own G-code (R854); over the port's G-code the times differ because the moves do, and the `M73` lines that move take 2 in-order lines off Benchy arachne. Accepted by the maintainer as an exception to the no-lowering rule; the lines return when that fixture's moves agree. All five `=0` reproduce the R856 files byte for byte. `M73 P` lines, port against oracle: Benchy 136/136, arachne 137/135, Majora 5,808/5,806. | `GCODE_FLAVOR_KEY`, `ARC_ABS_POS_DOUBLE`, `G28_HAS_CHAR`, `TIME_FLOAT_MODEL`, `TIME_ARC_STALE_STATE` (now on) | 184,212 → 184,213 (96.14% → 96.15%) | 238,663 → 238,661 (97.97%) | 2,782,529 → 2,782,538 (97.39%) |
| R858 | Closed gap fills, from the Benchy diff (Gap infill was its largest loss, 1,917 lines; the chimney layers 244 to 290 lost a whole ring each). (1) `variable_width` (VariableWidth.cpp:220-230) keeps the paths of one thick polyline together and appends them as one `ExtrusionLoop` when the first point of the first equals the last point of the last; `LayerRegion`'s gap fill appended every path on its own. (2) `GCode::extrude_loop` (GCode.cpp:6679-6684) gives only loops with the description "perimeter" to the seam placer and splits every other loop at the point nearest the nozzle, `loop.split_at(last_pos, false)`; the port sent every loop to the seam placer. The port does not carry the description, so the role decides: anything but the three perimeter roles. With both, a closed gap fill starts next to where the wall before it ended, without a retraction, runs counter-clockwise and is clipped at its end, as in the oracle. Benchy gap infill lines missing 1,917 → 401. No effect on arachne or Majora (no closed gap fill there). Seen and left: `G1 F1166` where the oracle has `F1165` on the same layers. | `GAPFILL_LOOP`, `LOOP_SPLIT_NONPERIMETER` | 184,213 → 185,972 (96.15% → 97.35%) | 238,661, unchanged | 2,782,538, unchanged |
| R859 | Two findings from the Benchy queue. (1) `G1 F1166` where the oracle has `F1165` (one line): GCodeEditor.cpp:620 writes a slowed line's feedrate as `int(floor(60. * line->feedrate + 0.5))`, in double; the port multiplied in f32. (2) Internal solid infill of Benchy layers 48 and 51 (564 of its 863 missing lines): the same scan lines, linked differently, with retractions where the oracle follows the contour. Stage checksums (`PP=1`) agree up to the fill's input, so a twin probe went into `fill_surface_by_lines` (`RECT=1`: sums after `slice_region_by_vertical_lines`, after `connect_segment_intersections_by_contours`, and of the polylines). The intersections agreed; the link qualities did not: C++ ran with `link_max_length` 0, the port with three spacings. Fill.cpp:772-784 computes `3. * f->spacing` for a density above 80%, but `f` is the object `Fill::new_from_type` made at Fill.cpp:699 and its `spacing` is still the constructor's 0 (FillBase.hpp:194); the assignment is at Fill.cpp:844 (the same at 931 and 968). So in `make_fills` no link is ever too long. Only ironing (Fill.cpp:1191-1193) sets the spacing first. `RECT` stays as a probe. The C++ probe also showed 48 calls of this function against the port's 123: the port sends fills through its rectilinear filler that C++ gives to other classes; not looked at yet. | `COOLING_F_DOUBLE`, `LINK_MAX_LENGTH_FRESH_FILL` | 185,972 → 187,118 (97.35% → 98.02%) | 238,661 → 240,025 (97.97% → 98.59%) | 2,782,538 → 2,786,069 (97.39% → 97.54%) |
| R860 | Majora walls (Outer wall 19,357 and Inner wall 11,101 lines missing, spread over 575 layers). Layer 64 showed short wall pieces the oracle prints as `Overhang wall` at `F600` and the port as `Outer wall` at the wall speed. A twin probe at PerimeterGenerator.cpp:690 (`ARBB`, removed again) printed, for every extrusion of at most 8 junctions, the lower polygons left by the bounding-box clip: the same polygon on both sides, but 8,650 events in C++ against the port's 3,437, the difference being every open extrusion. (1) The guard of PerimeterGenerator.cpp:667-668 is `detect_overhang_wall && layer_id > raft_layers && !starts_at_object_base`; the port added `&& line.is_closed`, so an open Arachne extrusion never met the lower slices: no overhang pieces, no overhang degrees. With it goes the start point of PerimeterGenerator.cpp:728-757: an end of the chain, a non-overhang one if there is one, found by walking a `std::unordered_map<Point, PointInfo, PointHash>`; the libc++ container's iteration order is emulated as `region_expansion.rs` does for `double` keys. (2) `calc_speed_by_role` of `_extrude` (GCode.cpp:7702-7732) for a path on its own: a wall path takes the speed of its overhang degree, an overhang wall of degree 5 `overhang_totally_speed`, any other overhang wall the bridge speed; the port's single-path branch gave all three the wall speed. Majora after: Outer wall 9,786, Inner wall 7,358 lines missing. Seen and left for R861: C++ appends an open extrusion as one `ExtrusionMultiPath` (PerimeterGenerator.cpp:807-823), the port as separate paths, so the wipe after it covers only the last piece (`extrude_multi_path`, GCode.cpp:6884-6903). | `ARACHNE_OVERHANG_OPEN`, `PATH_OVERHANG_SPEED` | 187,118, unchanged | 240,025 → 240,150 (98.59% → 98.64%) | 2,786,069 → 2,817,342 (97.54% → 98.41%) |
| R861 | `ExtrusionMultiPath` as an entity. C++ appends an open Arachne extrusion as one multi-path, starting a new one where two consecutive paths do not meet (PerimeterGenerator.cpp:807-823), and `GCode::extrude_multi_path` (GCode.cpp:6884-6903) sends every path through `_extrude` and then installs one wipe path for the whole of it: the paths' points in order, a joint written once, reversed. The port's `ExtrusionEntityType` had `Path`, `Loop` and `Collection` only (the struct was ported, unused), so an open extrusion was a run of separate paths and the wipe after it covered the last piece. The enum gains `MultiPath`; its 33 match sites follow the C++ dispatch of each (`ConflictChecker.cpp:154-155`, `LayerRegion.cpp:1044-1045` `simplify_multi_path`, `PrintExtents.cpp:91-93`, `ShortestPath.cpp` through `first_point`/`last_point`/`can_reverse`/`reverse`). The gate is at the one place that builds them. Left on Majora layer 64: an empty line the oracle has after some `; LINE_WIDTH:` tags of overhang walls (a feedrate line the cooling pass emptied), speed-only `G1 F` lines the port has in the middle of a path, arc centres one unit off in the third decimal, the start of some tiny loops. | `ARACHNE_MULTIPATH` | 187,118, unchanged | 240,150 → 240,269 (98.64% → 98.70%) | 2,817,342 → 2,830,440 (98.41% → 98.60%) |
| R862 | No code. A tracked list of what is not ported, `parity/not-ported.md`: the 28 + 6 + 16 functions of the shim crates with their call sites (ClipperLib and the boost Voronoi medial axis through `clipper-z-sys`, Clipper2 through `clipper2-z-sys`, Eigen transforms, Douglas-Peucker, edge collapse, sampling and the seam placer's rays through `eigen-transform-sys`; `boost-voronoi-sys` is called by one example only), the child processes, the places where the port's structure differs from the C++ on the fixtures' path (found in R858 to R861), and the library units a slicing job can reach that have no Rust file or are `partial`. Rounds that close an item move it to the list's last section. | none | 187,118, unchanged | 240,269, unchanged | 2,830,440, unchanged |
| R863 | Tests only. Eight of the 84 failing engine tests had expectations of an older engine and not of the C++: the 1e6 scaling (`tests::test_scaling`; libslic3r.h:58 has `SCALING_FACTOR = 0.00001`), rounded where C++ truncates (`flow::tests::test_scaled_values`, Flow.hpp:62 and :68 `coord_t(scale_(float))`; `test_meshfix_constants`, WallToolPaths.hpp:19-21 `scaled<coord_t>(0.5)` is 49,999 and `scaled<coord_t>(2.)` 199,999), untrimmed numbers (`gcode::tests::{test_linear_move, test_rapid_move}`, `gcode::writer::tests::test_writer_travel`), and the third argument of `extrude_to` read as a target where it is dE (`test_writer_extrude_{relative,absolute}_e`; Extruder.cpp:71-88). Corrected to what the C++ computes. Engine tests: 1,988 pass, 76 fail (were 1,980 and 84); no test newly fails. `arc_fitter::tests::test_arc_fitting_empty` looked at and left: C++ returns one segment ending at `size() - 1` of an empty vector, the test wants an error or nothing. | none | 187,118, unchanged | 240,269, unchanged | 2,830,440, unchanged |
| R864 | Arc centres. The missing wall lines of Majora, sorted by kind (`G1` or arc, with or without a port line ending at the same XY): 2,653 arcs whose I or J differ by one in the third decimal, 2,008 moves whose E differs by one in the fifth. GCode.cpp:8041 computes the offset as `point_to_gcode(arc.center) - point_to_gcode(arc.start_point)`, and `point_to_gcode` (9029-9033) adds the origin and subtracts the extruder offset in each term; the port subtracted the unscaled coordinates, on the grounds that the origin cancels. It does not in double, and one arc in a hundred sits on a half of the third decimal. A twin probe (`ARCP=1`, kept: start, end, centre and radius of every arc written) then showed the arcs themselves agree: 421,971 of Majora's 426,993 are identical, and only 167 have the same ends and another centre. The I/J differences left belong to arcs that start somewhere else, and the E differences (215 on Benchy with both ends equal to three decimals) to points that differ below a micron, most on layer 0; neither is a rounding rule. | `ARC_CENTER_OFFSET_ORDER` | 187,118, unchanged | 240,269, unchanged | 2,830,440 → 2,832,110 (98.60% → 98.66%) |
| R865 | Nothing landed; logged so it is not chased again. Majora's Top surface (3,387 lines missing over 298 layers, about ten a layer): the same fill, with line ends and the arcs fitted over the connecting pieces a micron apart (`Y117.041` for `Y117.04`, `I2.036 J2.568` for `I2.03 J2.562`). The stage checksums against the kept C++ dump say the filler's input is the same and its output is not: `prep_top` agrees on 305 of 306 layers, `fills` on 222 of 650. Tried: clang for arm64 contracts `cos * x - sin * y` of `Point::rotate` (Point.hpp:226-231) and `MultiPoint::rotate` (MultiPoint.cpp:27-35) into a fused multiply-add of the left product; with `mul_add` in both the three G-code files are byte-identical to R864's, so the rotation is not where a coordinate goes the other way, and the change was taken out again. Next to look at: the fill of the top surface itself (the monotonic-line filler and what it does at the ends of its lines), with a `RECT`-style twin probe on Majora layer 464. | none | 187,118, unchanged | 240,269, unchanged | 2,832,110, unchanged |
| R866 | No engine code. The port checklist, `docs/parity/PORT_CHECKLIST.md`, from `scripts/parity/port_checklist.py`: all 310 C++ units of `libslic3r`, each with its classes and its 9,052 named functions, the Rust file each maps to and a status. It uses the file map's parser, pairing and estimate; *ported* is a function in the paired Rust file whose body is estimated faithful, *partial* one that is elsewhere, of another overload, or estimated partial, divergent or a stub. *Verified* needs evidence kept by hand in `scripts/parity/port_checklist_verified.json`; it starts with the 13 estimator functions the R854 replay proved bit for bit and `ArcFitter::do_arc_fitting` (R864). At the start: 34.5% ported or verified (3,123 functions; 23.3% by body size), 30.4% partial, 35.1% not started; 43 units fully ported, 33 without a Rust file; 36 shim functions called by the engine. Work is chosen from this list from here on (AGENTS.md). | none | 187,118, unchanged | 240,269, unchanged | 2,832,110, unchanged |
| R867 | First round chosen from the checklist: a shim function off the engine's path. `eigen-transform-sys::douglas_peucker_keep` stood for `MultiPoint::_douglas_peucker` (MultiPoint.cpp:179-230) over `line_alg::distance_to_squared` (Line.hpp:43-68); R806 routed `geometry::simplify::douglas_peucker` to it on the belief that clang's fused multiply-add ranked two near-duplicate vertices the other way. A search over 54 ways to evaluate the distance (the squared norm, the dot product, `t * v - va` and the last norm, each plain or fused) against the shim, on inputs where rounding decides, left nine, all with the last two steps unfused; the nine agree with each other because the products of scaled coordinates are exact in double. So the plain formula is the C++, and it was already ported as `multi_point::douglas_peucker_faithful`; what had differed from the shim was the other algorithm in `simplify.rs` (a stack over index pairs with the rounded projection of `Line::distance_to_squared`). `simplify::douglas_peucker` now calls the port; `tests/douglas_peucker_native_parity.rs` holds it equal to the C++ on 400,000 polylines (families of points at exactly the same distance from the line, near-duplicates one unit apart, degenerate inputs). The three G-code files are byte-identical with the gate on and off. Left: three Douglas-Peucker functions in the port (`multi_point::douglas_peucker`, `douglas_peucker_faithful`, `simplify::douglas_peucker`) where C++ has one; to fold into `multi_point::douglas_peucker` behind a gate, since the first uses the rounded distance and has callers of its own. | `DP_RUST` | 187,118, unchanged | 240,269, unchanged | 2,832,110, unchanged |
| R868 | From the checklist, `MultiPoint::_douglas_peucker` (partial): the function of that name in the port, `multi_point::douglas_peucker`, measured each point against `Line::distance_to_squared`, the distance to the projection rounded to integer coordinates, where `line_alg::distance_to_squared` (Line.hpp:43-68) returns the squared distance to the segment in double. Up to a unit off, enough to keep or drop a point at the tolerance. It has the callers C++ gives to `_douglas_peucker`: the arc fitter, `Polygon::douglas_peucker`, `Polyline::simplify`. It now uses the distance verified in R867, and `tests/douglas_peucker_native_parity.rs` checks it against the C++ as well. With the gate on, `douglas_peucker` and `douglas_peucker_faithful` are the same function; the second goes when the gate is retired. | `DP_TRUE_DISTANCE` | 187,118 → 187,343 (98.02% → 98.14%) | 240,269 → 240,533 (98.70% → 98.85%) | 2,832,110 → 2,832,318 (98.66% → 98.67%) |
| R869 | From the checklist, unit `Line` (partial; `distance_to_squared` and `distance_to_infinite_squared` read as divergent). The port's `Line::distance_to_squared` measured to the projection rounded to integer coordinates, and `distance_to_infinite_squared` divided the squared cross product, taken in exact integers, by the squared length; `line_alg::distance_to_squared` (Line.hpp:43-68) and `line_alg::distance_to_infinite_squared` (Line.hpp:87-104) compute `(t * v - va).squaredNorm()` in double. Both are ported as written, with no fused step (R867). The three G-code files are byte-identical with the gate on and off: the callers on the fixtures' path (Arachne's graph and tool paths, `simplify`) do not sit on a value where the two differ. The checklist script now lets recorded evidence outrank the mechanical estimate, so the three estimator and Douglas-Peucker functions whose bodies carry both gate arms count as verified. Checklist: 3,126 of 9,052 ported or verified (34.5%), 17 of them verified. The two functions of this round still read as partial or divergent to the estimate, which judges a gated body with both arms in it: a port made behind a gate moves the percentage only when the gate is retired and the old arm removed. | `LINE_ALG_DOUBLE` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R870 | One Douglas-Peucker, as in C++, and the gates of R867 to R869 retired. `multi_point::douglas_peucker` (`MultiPoint::_douglas_peucker`) calls `Line::distance_to_squared`, which is `line_alg::distance_to_squared` without an older arm; `douglas_peucker_faithful` and its private distance are gone, their callers in `geometry/expolygon.rs` use the one function; `geometry::simplify::douglas_peucker` is a call to it with the tolerance scaled, without the shim arm and without its own index-pair algorithm. `eigen-transform-sys::douglas_peucker_keep` is called by the test only. `DP_SHIM`, `DP_RUST`, `DP_TRUE_DISTANCE` and `LINE_ALG_DOUBLE` no longer exist: the three G-code files are byte-identical to R869's, which is the check a retirement has in place of a gates-off run. Shim functions on the engine's path: 36 → 35. | none (four retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R871 | From the checklist, the Arachne units one function short. `toString` of the beading strategies (BeadingStrategy.cpp:51-54 and the five overrides: `"LimitedBeadingStrategy+"`, `"OuterWallContourStrategy+"`, `"OuterWallOfsetBeadingStrategy+"`, `"RedistributeBeadingStrategy+"`, `"Widening+"` before the parent's) existed in the port as `name()`; it is `to_string()` now, the trait method and its seven implementations, so the name is the C++ one. No output changes. The checklist gains a second hand-kept list, `scripts/parity/port_checklist_reviewed.json`: functions the mechanical estimate calls partial or divergent that a round has read side by side with the C++ and found to be the same logic under other identifiers (`upgrade()` for `use_count()`/`lock()`, scalars for an Eigen vector). They count as ported and say so in their note. First entries: `hasTransitions`, `hasTransitionEnds`, `hasExtrusionJunctions` of `SkeletalTrapezoidationEdge` (hpp:74-103) and `line_alg::distance_to_infinite_squared`. Checklist: 3,126 → 3,135 (34.6%). | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R872 | From the checklist, unit `Line`, read function by function against Line.cpp and Line.hpp. Three differed. `Line::normal` (Line.hpp:180) is `(b.y - a.y, -(b.x - a.x))`, the vector turned clockwise; the port turned it counter-clockwise, the opposite sign. `Line::extend` (Line.cpp:121-126) scales `vector().normalized()` by the offset, so the division by the norm comes first; the port multiplied first. `line_alg::intersection` (Line.hpp:123-148) works in double and casts the point to `coord_t`, which truncates; the port took the cross products in exact integers and rounded the point. All three are ported as written behind one gate. `intersection_infinite`, `perp_distance_to`, `parallel_to(Line)`, `perpendicular_to(Line)` and `clip_with_bbox` were found to be the same logic and go on the reviewed list. The three G-code files are byte-identical with the gate on and off: none of the three sits on the fixtures' path with a value that differs. Left in the unit: C++ `Line::direction()` is the angle and `Line::vector()` the difference, where the port's `direction()` is the difference and `direction_angle()` the angle, a rename with many callers; the `Linef3` and `Line3` members (`intersect_plane`, `unit_vector`); the overloads taking an angle, which are `parallel_to_angle` and `perpendicular_to_angle` here. | `LINE_CPP_METHODS` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R873 | From the checklist's shim list: `eigen-transform-sys::project_line_on_line`, which stood for `project_line_on_line` (MultiMaterialSegmentation.cpp:493-514). R806 routed the port to it on the belief that clang fused the dot products. Nine ways to evaluate it (the squared norm and the two dot products, each plain or fused either way) all equal the shim on 900,000 line pairs at three magnitudes, because the products of coordinate differences are exact in double; the endpoints are `a + (t * v1)` truncated. The port's function now computes that in plain double, written out in scalars, and `tests/project_line_on_line_native_parity.rs` holds it equal to the C++. The three G-code files, Majora with its painted model among them, are byte-identical with the gate on and off. Not found: what made the earlier Rust arm differ on 6 of 625 painted lines in R806; it went through `PointF` helpers, which this version does not use. | `MMS_PROJECT_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R874 | From the checklist's shim list: the three vertex transforms of `eigen-transform-sys` the engine calls (`transform_verts_unified`, `transform_verts_for_slicing`, `transform_verts_affine_f32_pair`), which stood for `make_trafo_for_slicing` (TriangleMeshSlicer.cpp:1945-1951), the `tf * p` it is used for (:2007-2008) and the f32 product of MultiMaterialSegmentation.cpp:2303. Unlike the 2D double code of R867 and R873, this single-precision code is fused, so the order had to be found: of 16 ways to evaluate a row of `Transform3f * Vec3f` exactly one equals the shim bit for bit, `fma(m2, v2, fma(m1, v1, m0 * v0)) + t` (the columns of the linear part accumulated with fused multiply-adds, the translation added last); of 53 ways to sum the four products of an element of `Transform3f * Transform3f`, the unfused `((p1 + p2) + p0) + p3`. `prescale` multiplies the rows in double before the cast. The port has `make_trafo_for_slicing`, `transform3f_mul_vec3f`, `transform3f_mul_transform3f` and the three transforms in `triangle_mesh_slicer.rs`; `tests/vertex_transform_native_parity.rs` holds them equal to the C++ bit for bit on 60,000 transforms of 20 vertices each. The three G-code files are byte-identical with the gate on and off. Shim functions on the engine's path with default gates: 7 of `eigen-transform-sys` → 3 (`short_edge_collapse`, `sample_uniform`, `raycast_visibility_native`). | `XF_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R875 | The gates of R872 to R874 retired, each shown byte-identical on the three fixtures with it on and off: `LINE_CPP_METHODS` (`Line::normal`, `Line::extend` and `Line::intersection` are the C++ only), `MMS_PROJECT_RUST` (`project_line_on_line` has no shim arm) and `XF_RUST` (the engine calls `transform_verts_unified`, `transform_verts_for_slicing` and `transform_verts_affine_f32_pair` of `triangle_mesh_slicer.rs` directly). The three G-code files are byte-identical to R874's, the check a retirement has in place of a gates-off run. `eigen-transform-sys` functions called by the engine: `short_edge_collapse`, `sample_uniform` and `raycast_visibility_native`; the other five are called by their tests only, as the reference. | none (three retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R876 | From the checklist's shim list: `eigen-transform-sys::sample_uniform`, which stood for `sample_its_uniform_parallel` (TriangleSetSampling.cpp:9-70, the seam placer's surface samples). The port had the whole function in Rust already, with the engine's `mt19937_64` and `uniform_real_distribution`; R188 sent it to the shim because nalgebra's `cross` and `norm` were an ulp off Eigen's. A search against the shim, each quantity on its own, leaves one way for each: a component of `Vec3f::cross` is `fma(a, b, -(c * d))` (one expression, contracted), `squaredNorm` is `(x * x + y * y) + z * z` unfused, `normalized()` divides by the square root, and the position blend is `(a * w0 + b * w1) + c * w2` unfused with the weights cast to float. The port's function uses those (`eigen_cross3f`, `eigen_squared_norm3f`); `tests/triangle_set_sampling_native_parity.rs` holds the total area, every sample's triangle, position and normal equal to the C++ bit for bit on 400 random meshes of 300 samples. The three G-code files are byte-identical with the gate on and off. | `SAMPLE_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R877 | From the checklist's shim list: `eigen-transform-sys::short_edge_collapse`, which stands for `its_short_edge_collpase` (ShortEdgeCollapse.cpp:11-185, the seam placer's decimated mesh). Not finished. The port has the whole function in Rust; R188 sent it to the shim. Its float operations, and those of `NormalUtils` it calls (NormalUtils.cpp:12-13, 60-63, 110-112), now follow the C++ build as found in R876: `eigen_cross3f`, `eigen_squared_norm3f`, and two more next to them, `eigen_normalized3f` (divide by the square root of the squared norm when positive) and `eigen_dot3f` (`(x + y) + z`, unfused, assumed from the squared norm and not searched on its own). With that `tests/short_edge_collapse_native_parity.rs` holds the Rust arm equal to the C++, vertices bit for bit and faces, on 40 bumpy spheres decimated to a half to a fifth. On the fixtures it is not equal: with the Rust arm the scores fall to 175,533 / 225,436 / 2,803,285, the seams moving with the other mesh. So the arm is opt-in (`SEC_RUST=1`) and the shim stays; the default output is byte-identical to R876's. Next for this item: put the Benchy mesh into the test and compare stage by stage (the shim also exports the per-vertex dot products, `min_vertex_dots`), starting with `eigen_dot3f` and the `acos` of `indice_angle`. | `SEC_RUST` (opt-in) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R878 | `SAMPLE_RUST` retired: `sample_its_uniform_parallel` has no shim arm, R876 having shown the three G-code files byte-identical with the gate on and off. They are byte-identical to R877's. `eigen-transform-sys` functions called by the engine: `short_edge_collapse` (its Rust arm is opt-in, R877) and `raycast_visibility_native`; `sample_uniform` is called by its test only. Shim functions the engine calls: 30. | none (one retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R879 | From the checklist, a unit with no Rust file: `GCode/BedExcludeChecker` (.cpp 198 lines, .hpp 21). `gcode/bed_exclude_checker.rs` ports it line for line: `scaled_point`, `is_valid_extrusion_move`, `visit_extrusion_segments` (the arc's interpolation points included), `clip_segment_to_bbox` (Liang-Barsky, the clipped ends truncated), `segment_intersects_exclude_grid` (an `EdgeGrid` of the exclude polygons at 2 mm, visited with `need_consider_eps`), `toolpath_intersects_bed_exclude_area_2d` and `toolpath_exceeds_boundary_2d` (the `#if 1` arm; the brute-force arm kept for timing in the C++ is not ported). `MoveVertex` gains `is_arc_move_with_interpolation_points` (GCodeProcessor.hpp:239-241). The open-path difference of the concave case goes through `diff_pl_clib`, so through the ClipperLib shim. Its callers in C++ are in the GUI (`PartPlate.cpp`, `BaseRenderer.cpp`), not in `libslic3r`, so nothing in the engine calls it and no output changes; two unit tests cover a path through an exclude area and a path leaving a boundary. Units without a Rust file: 33 → 32. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R880 | The short-edge collapse of R877, finished. The Rust arm equalled the C++ on spheres of up to 120,000 faces and on dirty ones (faces repeated, turned over, degenerate, three on an edge) and still left the Benchy with 15,981 faces for the C++'s 15,983. With the fixture's STL in the test, the stage before the collapse was compared on its own: the per-vertex dot products of ShortEdgeCollapse.cpp:43-55, which the shim also exports. Seven ways to evaluate `Vec3f::dot`; the unfused `(x + y) + z` assumed in R877 from the squared norm is wrong on 17,080 of the Benchy's 112,662 vertices, and exactly one is right on all of them: `fma(a.z, b.z, a.x * b.x + a.y * b.y)`. (A sphere's normals do not put a dot product next to a rounding boundary often enough to show it.) With that in `eigen_dot3f`, `tests/short_edge_collapse_native_parity.rs` holds `its_short_edge_collpase` equal to the C++, vertices bit for bit, on the Benchy to 16,000 and to 2,000 faces as well as on the 106 synthetic meshes, and the three G-code files are byte-identical with the Rust arm on and off. It is the default now. `eigen-transform-sys` functions the engine calls with default gates: `raycast_visibility_native` only. | `SEC_RUST` (now on) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R881 | `SEC_RUST` retired: `its_short_edge_collpase` has no shim arm, R880 having shown the three G-code files byte-identical with the gate on and off. They are byte-identical to R880's. `eigen-transform-sys::short_edge_collapse` and `min_vertex_dots` are called by tests only. One function of that crate is left on the engine's path, `raycast_visibility_native` (the seam placer's visibility rays over the AABB tree). Shim functions the engine calls: 29. | none (one retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R882 | From the checklist's shim list, the last function of `eigen-transform-sys` on the engine's path: `raycast_visibility_native`, which stood for `raycast_visibility` (SeamPlacer.cpp:135-214) over `AABBTreeIndirect`. On the Benchy decimated as the seam placer has it, with its 30,000 samples of 25 rays, the port's own arm differed on 94 samples by a ray or two. Float orders moved that little (96, then 85 with `Vec3d::cross` and `dot` in the orders found for `Vec3f`), and seven orders of `Frame::to_world` with two of the ray origin all stayed near 85, so the difference was not rounding. Two things in `AABBTreeIndirect.hpp` were: (1) a hit is an `igl::Hit`, whose `t`, `u` and `v` are floats (:417), and it is the float `t` that `intersect_ray_recursive_first_hit` compares with `min_t` and copies into it; the port kept doubles, which ranks two hits a float apart the other way (85 → 40). (2) the seam placer's tree is a `Tree3f`: the centroid `(1./3.) * (v1 + v2 + v3)` (:707) is a float sum times `float(1./3.)`, where the port's double tree divided a double sum by three, so the partition, and with it which of two hits at the same float `t` is met first, differed (40 → 0). Also on the way: `Frame::set_from_z`, `to_local` and `its_face_normal` use the Eigen helpers; `sample_hemisphere_uniform` contracts `y - y * y` and `1 - 2 * y`; the sample grid adds `step_size / 2.0` in double. `tests/raycast_visibility_native_parity.rs` holds all 30,000 visibilities equal to the C++. The three G-code files are byte-identical with both gates on and off. | `RAYCAST_RUST`, `AABB_EIGEN_FLOAT` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R883 | `eigen-transform-sys` is out of the engine. `RAYCAST_RUST` and `AABB_EIGEN_FLOAT` retired (R882 showed the three G-code files byte-identical with them on and off): `raycast_visibility` has no shim arm, and in `aabb_tree_indirect.rs` the float hit, the float centroid of a float triangle, and `Vec3d` cross and dot in the build's orders are the only arms. No file under `crates/libslic3r-rs/src` or `crates/slicer-cli-rust/src` names the crate; it moved from the engine's dependencies to its dev-dependencies, where the six `*_native_parity` tests use it as the C++ reference (`cargo tree -e normal` of `slicer-cli-rust` does not list it). The three G-code files are byte-identical to R882's. Shim functions the engine calls: 28 (`clipper-z-sys` 23, `clipper2-z-sys` 5). | none (two retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R884 | `boost-voronoi-sys` is out of the engine's dependencies too: no engine source calls it (the boost Voronoi the medial axis uses is compiled inside `clipper-z-sys`), and one example, `examples/voronoi_ab.rs`, does; it is a dev-dependency of `libslic3r-rs` now. Two of the four shim crates are gone from the engine: `cargo tree -e normal` of `slicer-cli-rust` lists `clipper-z-sys` and `clipper2-z-sys`. It also lists two C++ libraries that come in through published crates and were not on the list: `clipper-sys` (the Clipper of the `geo-clipper` crate, behind the helpers of `clipper_utils.rs` without `_clib` in the name, none of them on the fixtures' path since R856) and `clipper2c-sys` (Clipper2, of the `clipper2` crate). Both are added to `not-ported.md`; an engine without C++ has to lose them as well. The three G-code files are byte-identical to R883's. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R885 | ClipperLib, begun. `src/clipper/clipper.cpp` (4,166 lines) is what `clipper-z-sys` wraps and has no Rust file. `clipper.rs` starts with the library's free functions: `Area`, `Orientation`, `PointInPolygon(pt, path)`, `ReversePath(s)`, `DistanceSqrd`, `DistanceFromLineSqrd`, `SlopesNearCollinear`, `PointsAreClose`, `ExcludeOp`, `CleanPolygon`, `CleanPolygons`, with `cInt` as the 32-bit integer the engine builds the library with (`CLIPPERLIB_INT32`). Their float expressions were found against the library, through three reference exports added to the shim (`cz_ref_area`, `cz_ref_point_in_polygon`, `cz_ref_clean_polygon`, called by tests only): `Area` accumulates `fma(sum, diff, a)`; the determinant of `PointInPolygon` is `fma(a, b, -(c * d))`; in `DistanceFromLineSqrd` both `A * x + B * y` are `fma(A, x, B * y)`. The denominator `A * A + B * B` and the sum of squares of `PointsAreClose` could not be told apart by the test (nine combinations agree) and take the same rule. `tests/clipper_native_parity.rs` holds area (bit for bit), point-in-polygon and clean-polygon equal to the library on 120,000 polygons at four magnitudes up to 1e9, with points on and beside edges. Nothing in the engine calls the port yet; no output changes. The checklist now lists ClipperLib as a unit (`clipper/clipper`, 152 named functions: 8 verified, 4 ported, 4 partial, 136 not started), which lowers the overall percentage from 34.8% to 34.4% by widening what is counted: 3,164 of 9,204. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R886 | ClipperLib, second slice: what the sweep is built on. `clipper.rs` gains the enums (`ClipType`, `PolyType`, `PolyFillType`, `JoinType`, `EndType`, `EdgeSide`, `Direction`), the constants (`HORIZONTAL`, `TOLERANCE`, `Unassigned`, `Skip`, the arc tolerance), `TEdge` (clipper.hpp:220-248; the C++ pointers are indices into the vector that owns the edges, a null pointer `None`), and the helpers of clipper.cpp:117-120 and :316-474: `Round`, the four `SlopesEqual` (the `CLIPPERLIB_INT32` arm, 64-bit products of 32-bit differences), `IsHorizontal`, `GetDx`, `TopX`, `IntersectPoint`, `ReversePolyPtLinks`, `InitEdge`, `InitEdge2`. In `IntersectPoint`, `x - y * Dx` and `Dx * q + b` are single expressions and are written fused, by the rule R885 found for the functions that could be tested. These helpers are `static` or `inline` in the C++, so the library cannot be asked for them one at a time; they have five unit tests of their own and will be checked against the library through the sweep. Nothing in the engine calls them; no output changes. ClipperLib in the checklist: 8 verified, 13 ported, 8 partial of 152 (the overloads of `SlopesEqual` have names of their own here, `slopes_equal_3` and so on, and read as partial). Overall 3,173 of 9,204 (34.5%). | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R887 | ClipperLib, third slice: edge setup, clipper.cpp:479-971. The helpers `RemoveEdge`, `ReverseHorizontal`, `GetOverlapSegment`, `FirstIsBottomPt`, `GetBottomPt`, `Pt2IsBetweenPt1AndPt3`, `HorzSegmentsOverlap`, `FindNextLocMin`; `LocalMinimum`; and a `ClipperBase` with `AddPath`, `AddPathInternal`, `ProcessBound` and `Clear`. The C++ keeps a vector of edges per path and links them by pointer; the port keeps all edges in one vector and links them by index, and a path that `AddPathInternal` refuses has its edges cut off again, as the C++ drops the vector it did not keep (every refusal comes before a local minimum is pushed). `use_lines` is defined in the engine's build, so an open subject path is accepted and an open clip path is the C++'s exception, a panic here. Ten unit tests (a square has one local minimum with a left and a right bound of opposite winding, an M has two, duplicate and collinear vertices go, a flat closed path is refused). Not yet checked against the library: nothing it exports shows the local minima list, so this is checked through the sweep. Seen for the next slice: `ClipperBase::Reset` sorts the local minima by Y with `std::sort`, which is not stable, so the order of minima at the same Y is libc++'s and has to be reproduced. Nothing in the engine calls the port; no output changes. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R888 | ClipperLib, fourth slice: `ClipperBase::Reset` and `ClipperBase::GetBounds` (clipper.cpp:976-1043) and `IntRect`. `Reset` sorts the local minima by Y and sets `Curr`, `Side` and `OutIdx` of each bound; `GetBounds` walks both bounds of every local minimum. `Reset` carries a `FIDELITY-NOTE` and reads as partial in the checklist on purpose: the C++ calls `std::sort`, which is not stable, and the port sorts stably, so two minima at the same Y may come in another order than libc++ gives; to be settled against the library when the sweep is compared with it. One more unit test (eleven in the file). ClipperBase is now complete up to where `Clipper` begins (clipper.cpp:1048); the sweep itself (`Clipper::Execute`, lines 1048 to about 3400) is the next slice and the first that can be compared with the library. Nothing in the engine calls the port; no output changes. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R889 | ClipperLib, the sweep. The `Clipper` class of clipper.cpp:1048-3313 with `DoSimplePolygons` (:3762-3826) is in `clipper.rs`: `Reset`, `Execute` into `Paths`, `ExecuteInternal`, the scanbeam, `InsertLocalMinimaIntoAEL`, the active and sorted edge lists, `SetWindingCount`, `IsContributing`, `IntersectEdges`, `AddLocalMinPoly`, `AddLocalMaxPoly`, `AddOutPt`, `AppendPolygon`, `ProcessHorizontal(s)`, `ProcessIntersections`, `BuildIntersectList`, `FixupIntersectionOrder`, `DoMaxima`, `ProcessEdgesAtTopOfScanbeam`, the joins (`JoinHorz`, `JoinPoints`, `JoinCommonEdges`), `FixupOutPolygon`, `BuildResult` and their static helpers, with `OutRec`, `IntersectNode` and `Join`. The block was ported by a delegated agent to a written brief and checked here again. A new reference export of the shim, `cz_ref_execute` (tests only), runs the library's `Clipper::Execute`; `tests/clipper_execute_native_parity.rs` holds the port equal to it on 95,432 cases: the same return value, the same paths in the same order from the same start vertex, over all four clip types, all four fill types of subject and clip, and `StrictlySimple`, `PreserveCollinear` and `ReverseSolution` on and off, on random, convex, star, rectilinear, comb, touching, shifted and sliver polygons from 8 to 9e8 units, and on degenerate inputs. The sort order of R888 is settled: a stable sort was not enough (with it 83 of 80,000 random cases and 352 of 3,000 comb cases differed), so libc++'s `std::sort` is reproduced as `libcxx_sort` (introsort with its small-range networks, insertion sorts, partitions, ninther and heap-sort fallback) and used for the local minima in `ClipperBase::Reset` and for the intersection list; libc++ keeps equal elements in place below 24 elements, which is why only larger lists showed it. The order is that of the libc++ the oracle is built with. This also checks, through the sweep, the edge setup and helpers of R886 to R888. Two exceptions that `ExecuteInternal` catches travel as `Err` to that catch, so `Execute` returns false as in C++. Not covered by the test and so ported by reading: the open-path arms (`Execute` into `Paths` refuses open paths), the `m_UsingPolyTree` arms, and the failure path. One `FIDELITY-NOTE`: in `ProcessHorizontal` the C++ reads an iterator it did not initialise when consecutive horizontals of an open path change direction, which is undefined; the port starts it at the beginning. Not ported: `BuildResult2` and the `PolyTree`, `ClipperOffset`. Nothing in the engine calls the port yet; no output changes. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R890 | ClipperLib, the polygon tree and the offsetter (ported by a delegated agent to a written brief, checked here again). Tree: `PolyNode`, `PolyTree` and their methods (clipper.hpp:136-189, clipper.cpp:126-171), `Clipper::Execute` into a `PolyTree` (:1098-1110), `BuildResult2` (:2791-2843), `ClipperBase::AddPaths`, `SimplifyPolygon(s)`, `PolyTreeToPaths`, `ClosedPathsFromPolyTree`, `OpenPathsFromPolyTree`; a node is an index into the tree's vector. Offsetter: `ClipperOffset` (clipper.cpp:3319-3751) with `AddPath`, `FixOrientations`, both `Execute`, `DoOffset`, `OffsetPoint`, `DoSquare`, `DoMiter`, `DoRound`, `GetUnitNormal`, `DoublePoint`, as this engine's copy has it (`ShortestEdgeLength` included). Three more reference exports in the shim, tests only. `tests/clipper_polytree_native_parity.rs`: 112,288 cases, the tree node for node (contour, parent, hole, open, children) and the tree-to-paths functions, with nested rings and open subject paths, which also reaches the open-path and `m_UsingPolyTree` arms of the sweep that R889 could not; `tests/clipper_offset_native_parity.rs`: 112,506 cases over all three joins, all five end types, both signs of delta from 1e-25 to twice the shape, miter limits and arc tolerances on both sides of their clamps. Zero differ in either. The fused-multiply rule held at every float expression, confirmed where the tests can tell the variants apart (`m_sinA` unfused differs on 1,449 cases, `cosA` on 1,017) and by the library's disassembly elsewhere. One thing was not as assumed: the C++ build computes `m_sin` and `m_cos` with one call of the system's `__sincos_stret`, whose sine differs from `sin()` in the last place for about 0.2% of arguments; the port calls it explicitly on Apple targets (a `FIDELITY-NOTE` for the others) and six inputs where it shows are a test. Found in the library: an open path that turns back along a horizontal line crashes it in `ProcessHorizontal` (the uninitialised iterator noted in R889), so there is nothing to compare with and the test's generator leaves such paths out; the port returns a result. Not ported: the Minkowski functions. Nothing in the engine calls the port yet; no output changes. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R891 | The engine's polygon operations run on the Rust clipper. Every routine of `clipper-z-sys` that uses only the 2D library is ported to Rust on top of `clipper.rs`, statement for statement from the shim (which follows ClipperUtils.cpp), and the engine calls the Rust one under a single gate (routed by a delegated agent to a written brief, checked here again). Nineteen shim functions: the unions (`cz_union_flat`, `_polytree`, `_ex`, `_ex_safety`), closed difference and intersection with and without the safety offset, the open-path `cz_intersection_pl` and `cz_diff_pl`, the offsets (`cz_offset_paths`, `_ex_paths`, `_expolygon`, `cz_offset2_ex`, `cz_offset_polyline`), `cz_simplify_polygons`, and two that were expected to need more and do not: `cz_variable_offset_inner_ex` (double arithmetic and 2D Clipper; `mittered_offset_path_scaled` of ClipperUtils.cpp:1120-1258) and `cz_propagate_wave` (RegionExpansion.cpp:391-467, in `region_expansion.rs`). The Rust routines are named after the ClipperUtils.cpp functions they are (`clipper_do`, `clipper_do_polytree`, `clipper_union`, `offset_paths`, `expolygon_offset`, `_clipper_pl_open`, `PolyTreeToExPolygons`, ...). `tests/clipper_utils_native_parity.rs`: each routine against its shim function on 20,000 to 40,000 cases, and the engine's wrappers on 8,000 scenes, all exact. The three G-code files are byte-identical to R890's with the gate on and with it off. Left on the shim, for what is not ported: `cz_clip_extrusion` and `cz_detect_floating` (ClipperLib_Z with Z callbacks), `medial_axis_native` (boost Voronoi), `cz_smooth_compensation_banded` (the elephant-foot solver, no Clipper in it). Found in the shim: `cz_union_ex_safety` unions twice where `union_safety_offset_ex` of ClipperUtils.cpp is one `offset_ex`; the Rust follows the shim, so that the output does not change, with a `FIDELITY-NOTE`. `cz_propagate_wave` leaves out the trim to the seed's bounding box, and so does the Rust. Cost: the fixtures take 4 to 7% longer with the Rust clipper (not optimised). The checklist's count of shim functions reads the source, where the shim arms are still there behind the gate, so it stays at 28 until the gate is retired; with default gates the engine calls four. | `CLIPPER_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R892 | `CLIPPER_RUST` retired, R891 having shown the three G-code files byte-identical with it on and off: the shim arms of the nineteen routed routines are deleted from `clipper_utils.rs`, `extrusion_entity.rs` and `region_expansion.rs` with the decoding helpers only they used (911 lines out, 136 in; the Rust arms are unchanged but for their indentation). The engine's source now names four functions of `clipper-z-sys` and its free: `cz_clip_extrusion`, `cz_detect_floating`, `medial_axis_native`, `cz_smooth_compensation_banded`. The shim keeps the other functions, as the C++ reference of `tests/clipper_utils_native_parity.rs`. The three G-code files are byte-identical to R891's. Shim functions the engine calls, as the checklist counts them: 28 → 10 (`clipper-z-sys` 5 with the free, `clipper2-z-sys` 5). Left: older comments in `clipper_utils.rs` that still describe wrappers as going through the shim. | none (one retired) | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R893 | `ClipperLib_Z`, the build of clipper.cpp with `CLIPPERLIB_USE_XYZ`, and the two engine routines that still went through it (ported by a delegated agent to a written brief, checked here again). One body of code compiled twice, as the C++ does it: `clipper_lib_z.rs` includes `clipper.rs` a second time, and two small files, `clipper_build_xy.rs` and `clipper_build_xyz.rs`, give each build its `IntPoint`, its Z-fill callback and the constant the `#ifdef` arms test; the 2D point gains no Z and the 2D results are unchanged (the five existing test files pass as they were). All seven XYZ arms of clipper.cpp and four of clipper.hpp: `IntPoint2d`, `ZFillFunction`, `Clipper::SetZ` (:1624-1634) and its two calls, the Z of `IntersectPoint` and `ReverseHorizontal`. In the Z build a point is an Eigen vector of three, so `==` compares Z too: a point repeated with another Z is not a duplicate. `clip_extrusion` and `detect_floating` of `clipper_z.rs` are ported from the shim with their Z-fill callbacks and run under a gate. `tests/clipper_z_native_parity.rs`: 118,136 clipper cases and 20,000 offset cases against `ClipperLib_Z` with Z of every output point, six ways of assigning input Z and a hashing callback; `tests/clipper_z_engine_native_parity.rs`: 96,000 `clip_extrusion` and 29,999 `detect_floating` comparisons. Zero differ. The three G-code files are byte-identical to R892's with the gate on and off; the fixtures reach both ports. Found: (1) the shim's `clip_extrusion` post-pass is not the engine's C++: it projects onto the infinite line and keeps doubles where OverhangDetector.cpp:68-98 uses `Point::projection_onto(Line)`, which clamps to the segment and truncates; the port follows the shim so that the output does not change (`FIDELITY-NOTE`), and following the C++ instead is a candidate for the overhang differences of the Arachne fixtures. (2) In the Z build the library's `GetBottomPt` can loop for ever and `ProcessHorizontal` crashes more easily; the reference exports run under a signal guard and such cases are skipped (about 0.1%). (3) `ClipperOffset`'s `m_lowest(-1, 0)` is uninitialised in the Z build (Eigen reads it as a size); the engine never builds that class. Still on the shim: `medial_axis_native` and `cz_smooth_compensation_banded`. | `CLIPPER_Z_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R894 | The pass of `clip_extrusion` over the vertices the clip left with Z == 0, as the engine has it (OverhangDetector.cpp:68-98) and not as the shim has it: `clip_extrusion_cpp` in `clipper_z.rs`, with `Point::projection_onto(Line)` (Point.cpp:157-180) on `coord_t` coordinates: the projection stays on the segment (the nearer end when it falls outside) and is truncated to integers, where the shim projects onto the infinite line and keeps doubles; a subject segment of no length gives 0 / 0, converted to 0, where the shim gives the Z of its first point. The shim's pass stays as `clip_extrusion_port` for `CLIP_EXTRUSION_CPP=0` and for the test against the shim. Result: the three G-code files are byte-identical to R893's with the gate on and off, so this difference is not what separates the overhang lines of the Arachne fixtures from the oracle's; that lead is closed. Not compared with C++ output (no reference export of the engine's pass), so the function counts as ported, not verified. | `CLIP_EXTRUSION_CPP` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R895 | Gate `CLIPPER_Z_RUST` retired: `clip_extrusion_shim` and `detect_floating_shim` deleted from `clipper_z.rs`, so the engine source calls two functions of `clipper-z-sys` and no more: `medial_axis_native` (boost Voronoi) and `cz_smooth_compensation_banded` (the elephant-foot solver). The shim keeps `cz_clip_extrusion` and `cz_detect_floating` as the reference of `tests/clipper_z_engine_native_parity.rs`. No behaviour change: the three G-code files are byte-identical to R894's. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R896 | `smooth_compensation_banded` (ElephantFootCompensation.cpp:465-532) runs in Rust. The body was already in `elephant_foot_compensation.rs` behind an unconditional call of the shim; with the arm64 build's contraction written out (a sum of two squares is `fma(dx, dx, dy*dy)`, `lerp` is `fma(1-t, a, t*b)`, the laplacian as before) it equals `cz_smooth_compensation_banded` bit for bit on 40,000 contours (`tests/smooth_compensation_banded_native_parity.rs`; the test fails with `lerp` unfused). `EFC_SMOOTH_RUST=0` runs the shim. The three G-code files are byte-identical to R895's with the gate on and off. The engine source now calls one function of `clipper-z-sys` by default: `medial_axis_native`. | `EFC_SMOOTH_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R897 | `boost::polygon`'s Voronoi builder in Rust: `boost_polygon_voronoi.rs` (4,493 lines; begun by one delegated agent, finished by a second to a written brief, tests rerun here). All of what `construct_voronoi` runs for points and segments, from the Boost 1.90 headers: `voronoi_ctypes.hpp` (`ulp_comparison`, `extended_exponent_fpt`, `extended_int`), `voronoi_robust_fpt.hpp` (`robust_fpt`, `robust_dif`, `robust_sqrt_expr`), `voronoi_structures.hpp`, `voronoi_predicates.hpp` (every predicate, the lazy circle functors and the exact `mp_circle_formation_functor` they fall back to), `voronoi_builder.hpp` and `voronoi_diagram.hpp` (`_build` with every clean-up pass). The containers are libc++'s: the beach line is its red-black tree (`__tree`, hinted insert included), both priority queues its heap (ties pop in heap order), the site sort its unstable `std::sort`. `tests/boost_polygon_voronoi_native_parity.rs`: 110,546 diagrams in 13 kinds (convex, stars, rectangles and grids, regular and lattice circles, collinear runs, slivers, holes, open chains, combs, smooth contours of 50-2000 vertices, real Benchy slices; magnitudes 1e2 to 1e8) equal to boost's in every vertex bit, edge link, flag and cell, and 440,000 single predicate calls equal to the C++ call. Zero differ. Found: the exact fallback is the usual path, not the rare one (about 10.7 million calls in the test), because the lazy error bound exceeds 64 ULPs far from the origin; a diagram test alone is weak on rounding (one fused multiply removed left 20,000 diagrams equal), which is why the predicates are compared one by one. Nothing in the engine calls the module yet, so no byte changes; `MedialAxis` on top of it is the next step. `FIDELITY-NOTE`: the order of equal elements is libc++'s; crossing segments panic where the C++ is undefined. | none | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R898 | The medial axis runs in Rust on the Voronoi builder of R897 (ported by a delegated agent to a written brief, checked here again): `annotate_inside_outside` with its vertex, edge and cell categories (VoronoiOffset.cpp:204-246, :640-967, VoronoiOffset.hpp:16-97) in `geometry/voronoi_offset.rs`; class `MedialAxis` (`build`, `process_edge_neighbors`, `validate_edge`, `retrieve_segment`, `retrieve_endpoint`, MedialAxis.cpp:445-690) in `geometry/medial_axis.rs` beside the older code other callers use; `ExPolygon::medial_axis` with its post-processing (ExPolygon.cpp:263-371) in `geometry/expolygon.rs`. `tests/medial_axis_native_parity.rs`: 54,580 generated ExPolygons in eight kinds (thin rectangles, wedges, rings, curved bands, junctions, combs, polygons with holes, strip chains) and 687 thin regions of Benchy slices against `medial_axis_native` of the shim: every point, width bit and endpoint flag. Zero differ. The fixtures reach it (Benchy classic 1,696 calls, Benchy arachne 155, Majora none) and their G-code is byte-identical to R897's with the gate on and off. With this the engine source calls nothing of `clipper-z-sys` by default. Found, where the shim (followed here, each a `FIDELITY-NOTE`) is not the engine's C++: (1) `ThickPolyline::clear()` (Polyline.hpp:265-268) does not reset `endpoints`, and `MedialAxis::build` reuses one `reverse_polyline` for every seed, so once a backward walk ends at a true endpoint every later open polyline of that build has `endpoints.first` set; the shim resets the flags. It changes which ends are extended and which short polylines are dropped: a parity lead for the thin walls of Benchy classic. (2) The engine builds the diagram with `Geometry::VoronoiDiagram::construct_voronoi` (Voronoi.cpp:25-60), which detects degenerate diagrams and repairs them by rotating the input; the shim calls boost alone. (3) The seed fill of VoronoiOffset.cpp:946 merges (`annotate_cell`) where the shim overwrites. (4) The engine's Eigen expressions are not contracted where the shim's scalar ones are. | `MEDIAL_AXIS_RUST` | 187,343, unchanged | 240,533, unchanged | 2,832,318, unchanged |
| R899 | The first difference R898 recorded between the shim and the engine's C++, measured: `ThickPolyline::clear()` (Polyline.hpp:265-268) leaves `endpoints` set, and `MedialAxis::build` (MedialAxis.cpp:485-507) clears one `reverse_polyline` per seed, so a flag set by one backward walk stays for the later polylines of the build. Ported behind `MEDIAL_AXIS_CLEAR_CPP`, opt-in. With it on, Benchy classic: of the 150 lines that change, 39 were the oracle's before and 118 of the 157 after; verbatim 193,363 -> 193,437 (+74), content 187,693 -> 187,738 (+45); recorded in-order 187,343 -> 187,306 (-37). Benchy arachne: verbatim +2, in order unchanged. Majora does not reach it. The loss is the instrument's, not the G-code's: `seq_parity.py` counts difflib's matching blocks, a lower bound, and on two groups of one layer (its layer 118: solid infill 80 -> 20, gap infill 141 -> 119) the heuristic anchors on another block although the extrusions map to the oracle's in the same order before and after. By a true longest common subsequence over the 29 groups that change, the gate gains 50 (20,986 -> 21,036): solid infill 80 -> 80, gap infill 143 -> 145, and gains on layers 2, 5, 73 (+18) and 197 (+21). The gate stays opt-in only because the recorded score may not go down; turning it on is a decision about the instrument (accept -37 recorded, or score the changed groups by LCS). Default output byte-identical to R898's. | `MEDIAL_AXIS_CLEAR_CPP` (opt-in) | 187,343, unchanged (187,306 recorded with the gate; +50 by LCS) | 240,533, unchanged | 2,832,318, unchanged |
| R900 | `MEDIAL_AXIS_CLEAR_CPP` on by default (decided by the maintainer on R899's measurements): `ThickPolyline::clear()` leaves the endpoint flags as Polyline.hpp:265-268 does. Benchy classic: verbatim 193,363 -> 193,437 (+74), content 187,693 -> 187,738 (+45), in order by a true longest common subsequence over the changed groups +50; the recorded in-order score goes 187,343 -> 187,306 (-37). That loss is the instrument's: `seq_parity.py` counts difflib's matching blocks, a lower bound, and on two groups of one layer (solid infill 80 -> 20, gap infill 141 -> 119) it anchors on another block while the extrusions keep the oracle's order (LCS 80 -> 80 and 143 -> 145). This is the second documented exception to "do not lower a score", after R857. Benchy arachne: verbatim 246,031 -> 246,033, in order unchanged. Majora unchanged. `MEDIAL_AXIS_CLEAR_CPP=0` reproduces R899's bytes. | `MEDIAL_AXIS_CLEAR_CPP` | 187,343 -> 187,306 (scorer artifact; +50 by LCS, +74 verbatim) | 240,533, unchanged | 2,832,318, unchanged |
| R901 | Arachne's skeletal trapezoidation and the multi-material segmentation build their diagrams with the Voronoi builder of R897 and not the `boostvoronoi` crate (ported by a delegated agent to a written brief, checked here again). `Geometry::VoronoiDiagram` (Voronoi.cpp:20-361: `construct_voronoi`, `detect_known_issues`, `detect_known_voronoi_cell_issues`, `has_finite_edge_with_non_finite_vertex`, the repair by rotation) is ported over it in `geometry/voronoi_diagram.rs` (`boost_polygon`); the walks (`transfer_edge`, `discretize`, `compute_point_cell_range`, `compute_segment_cell_range`, `get_source_segment`, `get_source_point`, the cell loop of `constructFromPolygons`; `build_graph`, `append_voronoi_vertices`, `mark_processed`, `clip_infinite_edge`) are one body generic over a trait both diagram types implement. Arachne: 44,421 diagrams over the three fixtures, none needs repair, G-code byte-identical (every vertex goes through `llround`; the two builders give the same container order). Multi-material: Majora builds 592 diagrams and one (1,047 segments, a missing vertex) is repaired by rotation, which the old path never did: Majora in order 2,832,318 -> 2,833,393 (+1,075), content +1,065, verbatim 3,002,839 -> 3,004,382 (+1,543). Found: (1) Arachne does call the repairing wrapper (SkeletalTrapezoidation.cpp:423-424); the old Rust passed `false`. (2) In `try_to_repair_degenerated_voronoi_diagram_by_rotation` (Voronoi.cpp:303-304) the issue check of the first angle runs before `m_is_modified` is set, so PI/6 is checked on the unrotated diagram; on Majora's diagram PI/6 is rejected and PI/5 used. Kept as the C++ has it: without it Majora reads 2,832,317. (3) The maps keyed by diagram pointers are only looked up, never iterated. Left as it was and noted: `discretize_parabola` uses `hypot` and an unfused rotation where the C++ has `sqrt` and a contracted one (tried both ways: no byte changes). `tests/skeletal_trapezoidation_voronoi_parity.rs`: the wrapper's diagram equals boost's, the graph is the same over both builders on 300 polygon sets, the repair's first-angle behaviour. | `ARACHNE_VORONOI_PORT`, `MMSEG_VORONOI_PORT` | 187,306, unchanged | 240,533, unchanged | 2,832,318 -> 2,833,393 |
| R902 | `MedialAxis::build` builds its diagram as MedialAxis.cpp:451 does, through `Geometry::VoronoiDiagram::construct_voronoi` with the issue detection and the repair by rotation (the wrapper of R901), where the shim, followed until now, called boost's builder alone: the second of the four differences R898 recorded is closed. No diagram of the fixtures' medial axes (Benchy classic 1,696 calls, Benchy arachne 155) needs the repair: G-code byte-identical to R901's with the gate on and off. `tests/medial_axis_native_parity.rs` compares with the shim with this gate off as well. | `MEDIAL_AXIS_VD_REPAIR` | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R903 | Gates `EFC_SMOOTH_RUST` and `MEDIAL_AXIS_RUST` retired and their shim arms deleted: no engine source calls `clipper-z-sys`, and the crate moves from the engine's dependencies to its dev-dependencies, where it is the reference of the `*_native_parity` tests. `cargo tree -e normal -p slicer-cli-rust` no longer lists it. What it stood for now runs in Rust: ClipperLib (R889-R892), ClipperLib_Z (R893-R895), the elephant-foot solver (R896), boost's Voronoi builder and the medial axis (R897-R898). C++ still in the engine's tree: `clipper2-z-sys`, and the published crates `clipper2` (clipper2c-sys) and `geo-clipper` (clipper-sys). No behaviour change: the three G-code files are byte-identical to R902's. | none | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R904 | Clipper2's core in Rust: `clipper2/clipper_core.rs` (clipper.core.h) and `clipper2/clipper_engine.rs` (clipper.engine.h, clipper.engine.cpp:14-3046: everything `Clipper64::Execute` runs, closed and open subjects, paths and `PolyTree64`), one body of code compiled twice as the C++ is: plain, and with `USINGZ` (`clipper2/clipper2_z.rs`; `Point64::z`, `SetZ`, the Z callback). Written by one delegated agent, read against the C++ and proven by a second, tests rerun here. The reference of the tests is built from the pin's own sources (`references/BambuStudio/src/clipper2/Clipper2Lib`, version 1.5.2), twice, under renamed namespaces. `tests/clipper2_engine_native_parity.rs` and `clipper2_engine_z_native_parity.rs`: 111,888 `Execute` cases per build in ten kinds (magnitudes to 2^61, coincident and collinear vertices, horizontals, touching, self-intersecting, open subjects, nesting, dense and nearly parallel edges), all 128 combinations of clip type, fill rule, PreserveCollinear, ReverseSolution and output kind; paths, start vertices, trees, open paths, Z and the calls of the callback. Zero differ, and zero on a soak of 3.36 million per build. The clipper.core.h helpers are compared bit for bit on 400,000 inputs; 15 mutations (a fused multiply removed, a tie-break flipped, a sort made stable) are each detected. Found: (1) the vendored copy in `clipper2-z-sys` is 1.5.2 like the pin, not 1.5.4 as its comments and one test said (corrected); the published crate `clipper2c-sys` the engine also uses is 1.5.4, so those calls run another version than the oracle's. (2) `TopX` (clipper.engine.cpp:134-141), called by `DoHorizontal` with a y outside the edge, overflows `int64_t` on full-range coordinates: undefined in the C++, saturate-and-wrap on arm64, which the port reproduces (`FIDELITY-NOTE`). (3) `CheckSplitOwner` walks a vector `DoSplitOp` may grow (`FIDELITY-NOTE`). Not ported yet: clipper.offset.cpp, clipper.rectclip.cpp, `ClipperD`. Nothing in the engine calls the module yet: no byte changes. The checklist gains the four Clipper2 units. | none | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R905 | The rest of Clipper2 the engine reaches, and the engine's callers on it (ported by a delegated agent to a written brief, checked here again). `clipper2/clipper_offset.rs` (clipper.offset.h, clipper.offset.cpp:19-656, complete, both builds) and `clipper2/clipper_h.rs` (the `Path64` side of clipper.h: `BooleanOp`, `Union`, `Intersect`, `Difference`, `Xor`, `InflatePaths`, `PolyTreeToPaths64`, `TrimCollinear`, `SimplifyPath(s)`, `RamerDouglasPeucker`, `Ellipse`). `tests/clipper2_offset_native_parity.rs` and `clipper2_offset_z_native_parity.rs`: 134,000 and 138,000 offsets (every join and end type, paths and trees, delta callbacks, degenerate and huge inputs), 354,867 helper calls and 12,000 boolean calls per build against the pin's Clipper2 1.5.2: zero differ. The three doors the engine reaches Clipper2 through (`clipper2_utils.rs` over `clipper2c-sys`, `clipper2_z.rs` over `clipper2-z-sys`, two functions of `clipper_utils.rs` over the `clipper2` crate) run on the port under `CLIPPER2_RUST` (with `CLIPPER2_RUST_UTILS`, `_Z`, `_CRATE` to switch them one by one). The fixtures' calls (Benchy classic 3,590 `intersection_pl_2` and as many `diff_pl_2`; `offset_z` and `intersect_open_z`: 185 and 94, 135 and 65, 2,422 and 1,414) already ran on 1.5.2 through `clipper2-z-sys`: G-code byte-identical to R904's with the gate on and off. Found: `clipper2c-sys` is Clipper2 1.5.4 where the oracle's is 1.5.2, with ten behavioural changes between them (`Path2ContainsPath1`, `CrossProductSign` in `IsValidAelOrder` and `PointInOpPolygon`, `FixSelfIntersects`, `AdjustCurrXAndCopyToSEL`, `GetLowestClosedPathInfo`, ...), and the old FFI arm also made two calls otherwise than Clipper2Utils.cpp (offset to paths then a second union for the tree; contours simplified as open paths). So `union_ex_2`, `offset_ex_2` and `offset2_ex_2` (concentric, lightning and rectilinear fill) gave results the C++ does not on some inputs: 804, 3,763 and 5,428 of 16,000 generated cases. `tests/clipper2_utils_native_parity.rs` holds the Rust arm equal to the Clipper2Utils.cpp sequence run in C++ on the pin (0 differ of 16,000 per function) and accepts a difference from the FFI arm only when the port, switched by a test-only probe to the 1.5.4 behaviours and the FFI sequence, reproduces the FFI result exactly (unexplained: 0). No fixture reaches those paths. The two `clipper_utils.rs` functions over the `clipper2` crate have no caller. | `CLIPPER2_RUST` (`CLIPPER2_RUST_UTILS`, `CLIPPER2_RUST_Z`, `CLIPPER2_RUST_CRATE`) | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R906 | Gates `CLIPPER2_RUST`, `CLIPPER2_RUST_UTILS`, `CLIPPER2_RUST_Z`, `CLIPPER2_RUST_CRATE` retired and the FFI arms deleted (by a delegated agent, checked here again): about 1,800 lines out of `clipper2_utils.rs`, `clipper2_z.rs` and `clipper_utils.rs` (the two functions over the `clipper2` crate had no caller and are gone), and the test-only 1.5.4 probe out of the port, whose files are the pin's code alone again. `clipper2c-sys` and `clipper2` leave the engine's dependencies; `clipper2-z-sys` becomes a dev-dependency, the reference of the tests. `cargo tree -e normal -p slicer-cli-rust` lists one C++ library now: `clipper-sys` (stock Clipper 6.4.2) through `geo-clipper`. What 1.5.4 does otherwise than the pin's 1.5.2 is written down in `not-ported.md` before the test that measured it went. The gate `ZSMOOTH_FAITHFUL` around `cz2_pl_open` chose between two FFI arms and went with them. Survey of `geo-clipper`: sixteen functions of `clipper_utils.rs` call it, none on the fixtures (0 calls); three only with their gate off; the others unconditionally on supports, SLA, interlocking and some fill branches, on a 1 um grid through f64 with truncation, with an extra even-odd pass before offsets and an unscaled arc tolerance, where the engine's ClipperLib works on the integers. Every one has a `_clib` twin or needs a thin wrapper on the Rust ClipperLib. Also found: the `variable_offset_*` of `clipper2_utils.rs` run on Clipper2 where ClipperUtils.cpp:1077-1440 uses ClipperLib; the faithful ones exist in `clipper_utils.rs`. No behaviour change: G-code byte-identical to R905's. | none | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R907 | Coverage round, two delegated ports checked here again. **Clipper2, the rest**: `clipper.rectclip.cpp` (`clipper2/clipper_rectclip.rs`), `clipper.minkowski.h` (`clipper2/clipper_minkowski.rs`), `ClipperD`, `PolyPathD`, `ReuseableDataContainer64` and `AddReuseableData` of clipper.engine, the PathsD overloads of clipper.h and the double instances, `RectD`, scaling and the precision check of clipper.core.h, in both builds. New tests against Clipper2 built from the pin (`cz2_ref_xy_ext`, `cz2_ref_z_ext`): 176,000 rectangle clips and 80,000 cases on doubles per build, equal by bits; mutation checks differ. Not ported, with the reason in the code: `clipper.export.h` (nothing includes it), the `CLIPPER2_HI_PRECISION` arm of `GetSegmentIntersectPt` (not compiled), `PolyPath::Parent()`, the stream operators. **Three fill units that had no Rust file**: `Fill/FillConformalChart`, `Fill/FillConformal`, `Fill/FillRadialZigZag` (6,488 lines), wired as Fill.cpp:240-250, 805-811 and 952 do, with the seven `conformal_*` options of PrintConfig.cpp:4514-4594. Off by default (`conformal_infill` false), so the fixtures do not run them. Checked against `slicer_cli` on the 25.6 mm cube with `conformal_infill` on: sparse infill verbatim on all 120 layers in five variants (plain, `conformal_stagger=alternate`, `conformal_pole=axis`, `bezier`, ray count 12 with hub radius 3 and link layers 2/1). Open, found by the same jobs: on Benchy with conformal infill 12 of 113 sparse layers differ; `ipCrossZag` does not shift (`infill_shift_step` is not carried by the live fill driver, Fill.cpp:258, 817-821; cube 66 % in order with or without conformal); plain `zig-zag` sparse infill on Benchy differs on 101 of 112 layers (3,960 of 4,639 lines in common), a pattern no fixture uses. `clipper.minkowski` joins the checklist's units. Checklist 37.1 % to 39.1 %. G-code of the fixtures byte-identical to R906's. | none | 187,306, unchanged | 240,533, unchanged | 2,833,393, unchanged |
| R908 | Coverage round, three delegated ports checked here again. **Twelve units that had no Rust file**, each compared with the pin's own source built standalone (generator and vectors under `tests/data/<unit>/`): `AdaptiveLayerMerge`, `SupportMergePlan`, `SupportRecommendedParams`, `MeshDiagnostics` with `MeshRaycast`, `Desensitize` (with nlohmann's dump and Grisu2), `Format/ResourcePathUtils`, `NozzleInventory` (255 cases, 2,224 operations, state hashed after each), `ColorDecomposeRecipe` (3,983 calls; `blend_color_multi` of FilamentMixer.cpp:116-162 with it), `Log`, `LogKeys` and the override layer's `LogSink` (370 records through the file sink, same files and lines as Boost.Log). None is on the slicing path; where a unit reads a type the crate lacks (`PrintObject` members, `DynamicPrintConfig`, `PresetCollection`) it takes a stand-in and says so in a FIDELITY-NOTE. **The live fill driver, rectilinear family** (jobs with other sparse patterns than the fixtures', against `slicer_cli`): `RECT_OFFSET_FAITHFUL`: the two offsets of `ExPolygonWithOffset` as FillRectilinear.cpp:453-483 builds them (truncated `coord_t` offsets, the raw offset paths, `shrink` over the same paths; the port rounded, went through mm and unioned in between), which is what put the inner contour one unit off on slanted edges; `RECT_HORIZ_MOVE` (FillRectilinear.cpp:2885-2891), `FILL_ZAG_CONSISTENT` (`has_consistent_pattern`, 2815-2859, 2948), `FILL_CROSSZAG_SHIFT` (Fill.cpp:257-258, 817-821), `FILL_ZIGZAG_ROTATE` (Fill.cpp:259-260, 704-709), `FILL_ZAG_SYMMETRIC` (Fill.cpp:823-841), `FILL_LOCKED_ZAG` (Fill.cpp:371-402, 661-676, 812-815; FillRectilinear.cpp:3875-4050), `RECT_FILL_NO_RECONNECT` (FillRectilinear.cpp:3074-3092; no byte changed). Jobs, in order before to after: Benchy zig-zag 95.58 to 96.12 % (sparse layers differing 101 to 7 of 112); cube zigzag 71.83 to 99.33 %, crosszag 70.77 to 99.39 %, lockedzag 70.39 to 99.54 % (0 sparse layers differ on each); Benchy zigzag 92.46 to 96.43 %, crosszag 90.99 to 96.39 %, lockedzag 89.93 to 96.42 %. Only `RECT_OFFSET_FAITHFUL` moves the fixtures (the same constructor serves monotonic, bridge and solid fills): Majora top surface 88.7 to 99.8 %, bridge 93.4 to 97.0 %. Open: the remaining Benchy layers (the sparse region differs before the fill on layers 187-195; a few islands a few units off on zag patterns), crosszag with conformal infill (6 cube layers), LockedZag's nested fillers other than the rectilinear family, the object bounding box without the instance rotation (PrintObject.cpp:85-91). Checklist 39.1 % to 40.8 %, verified 423 to 582. | `RECT_OFFSET_FAITHFUL`, `RECT_HORIZ_MOVE`, `RECT_FILL_NO_RECONNECT`, `FILL_ZAG_CONSISTENT`, `FILL_CROSSZAG_SHIFT`, `FILL_ZIGZAG_ROTATE`, `FILL_ZAG_SYMMETRIC`, `FILL_LOCKED_ZAG` | 187,306 to 187,312 | 240,533, unchanged (bytes differ) | 2,833,393 to 2,835,738 |
| R909 | Coverage round: the work three cut-off sub-agents left, checked here, kept where it builds and agrees with the C++, and finished. **Compared with the pin's own source built standalone** (generator and vectors under `tests/data/<unit>/`): `Format/AssemblyStepsJson` (104 documents and 6 models; `save` now takes boost's `parent_path` for a path ending in a separator), `Format/AssemblyTreeJson` (40 trees written, 194 documents read, the `type_error` texts equal), `format.hpp` (4,161 calls, 3,609 results and 552 exceptions byte-equal; the former `slic3r_format.rs` forwarded to Rust's `format!` with `{}` templates, an invention, and is gone: `format/format.rs` ports the wrapper and the Boost.Format it wraps), `PerfTrace` (21 records), and three of the seven files of `TextureToColor/`: `CgalUtils` (meshes compared with `CGAL::Surface_mesh` index by index, the AABB tree a port of CGAL's), `ColorUtils` (conversions, CIEDE2000, clustering, mesh queries, 48 `smooth_region` cases bit for bit; `sort_colors_by_pca`, an Eigen eigen-solver, not ported) and `Repair` (`ComputeBoundaryEdgeStats`; `RepairMesh` and `CloseBoundariesAndRepairManifoldness` are CGAL algorithm chains the crate lacks, taken as a trait, their call order read off the C++). **Ported, not yet compared**: `Debounce`, `TextureToColor/TextureToColor` (a generator with OpenCV written), `TriMesh`, `Callbacks`, and `Config.hpp`/`Config.cpp` as the C++ has it (the `ConfigOption` family as traits and structs, `ConfigOptionDef`, `ConfigDef`, `ConfigBase`, `DynamicConfig`, `StaticConfig`, the number parsing and hashing helpers; 7,400 lines; its generator is written, its vectors not yet). `escape_string_cstyle` now escapes the double quote as Config.cpp:74-76 does; nothing on the slicing path calls it. None of this is on the slicing path; the three fixtures' G-code is byte-identical to R908. Found on the way: `geometry.rs` `compute_rotation_scaling` uses nalgebra's SVD and does not give Eigen's bits (an axis scale of 1.0000000000000002). The kept oracles of Benchy arachne and Majora had been removed with the temporary directory; Majora's was found again (a copy that reproduces the R908 score to the line) and Benchy arachne's regenerated one scores the same to the line. Engine tests 2,297 to 2,323 passing, 76 failing, the same set. Checklist 40.8 % to 44.5 %, verified 582 to 651. | none | 187,312, unchanged (same bytes) | 240,533, unchanged (same bytes) | 2,835,738, unchanged (same bytes) |
| R910 | Coverage round with three delegated ports, checked here again, and the last C++ library off the engine's default path. **`Config.hpp`/`Config.cpp` compared with the pin** (the generator R909 left, made to build against the engine's own libslic3r): 23,250 cases, every option class's deserialize/serialize/hash, the option and vector operations, `ConfigBase` set/apply/diff/load/save, INI, G-code and JSON loading, `read_cli`, `ConfigDef`; the fixes it took are Apple-libc number texts (NaN payloads, hexadecimal subnormals), `ConfigOptionPoint::operator<`, a byte-wise `setenv_`, and nlohmann 3.10.4's lexer and parser for `load_from_json` (serde_json differed on error texts, a BOM, trailing text and overflow); six inputs on which the pin crashes, hangs or reads uninitialized memory are left out, each said in the generator. **`TextureToColor/TextureToColor`** equal to the pin with no change (960 pixel and 480 face samples, 32 `TextureToColor` and 24 `ClusterAndSmooth` runs with their progress reports); **`TexturePainting`**, a new file, every function, compared (applying paint to a real `ModelVolume` included); **`PaintReproject`**, a new file, its planar and annotation helpers compared, the reprojectors not yet (they need `TriangleSelector::set_facets_with_subdivision`, `paint_region`, `fill_unpainted` and a float AABB tree). **geo-clipper off the default path** (`GEO_CLIPPER_CLIB`): the sixteen helpers of `clipper_utils.rs` that still ran on Clipper 6 through geo-clipper now follow ClipperUtils.cpp on the Rust ClipperLib (`offset_ex` 415-416 and 567-571, `offset` of a polyline 418-419, `union_ex`/`xor_ex`/`intersection_ex`/`diff_ex` 737-838), equal to the pin's ClipperUtils.cpp on 12,000 random and degenerate cases per helper (new shim exports `cz_ref_cu_*`); geo and geo-clipper are now used by the gate-off arms only, to go next round. No fixture reaches them (`GEOCALLS=1` empty). Nine tree-support tests pass since. `InternalBridgeDetector` handed its scaled deltas (`float(spacing)`, `10.f`, InternalBridgeDetector.cpp:21-22, 55) to a millimetre helper; with ClipperLib that was a 100 mm offset that overflowed, and that was why `test_detect_angle_no_anchors` hung and was skipped by the suite; fixed (no engine caller). Found: the crate's `EnforcerBlockerType::EXTRUDER_MAX` is 32, the pin's `ExtruderMax` is `MAX_FILAMENT_COUNT` (Model.hpp:763); on the painting path, left for a gated round. Engine tests 2,323 to 2,362 passing, 76 to 67 failing (none new; the hang no longer skipped). Checklist 44.5 % to 45.3 %, verified 651 to 943. | `GEO_CLIPPER_CLIB` | 187,312, unchanged (same bytes) | 240,533, unchanged (same bytes) | 2,835,738, unchanged (same bytes) |
| R911 | **No C++ library left in the engine's dependency tree**: `GEO_CLIPPER_CLIB` (R910, fixtures byte-identical on and off) retired; the geo arms, the geo conversions, the `GEOCALLS` probe and the crates `geo` and `geo-clipper` (with `clipper-sys`, Clipper 6) are gone, and at the sites where `CLIPPER_UNION_GEO`, `CLIPPER_INT`, `CLIPPER_DIFF_GEO` or `F1_UNION` chose geo the ClipperLib arm is unconditional (`clipper_utils.rs` 5,072 to 4,395 lines). `cargo tree -e normal -p slicer-cli-rust` lists no C++; the four `*-sys` crates are dev-dependencies, the C++ reference of their tests. **`PrintConfig.cpp` reflection side** on R910's Config port, additive to `print_config.rs`: every C++ enum and its 49 key maps (`print_config::enums`), `PrintConfigDef` (`init_common_params`, `init_fff_params`, `init_sla_params`, the extruder and filament key lists, `handle_legacy`; 704 `add` statements, 733 keys), `DynamicPrintConfig` and about 70 free functions (multi-nozzle, nozzle-volume, AMS, bed temperature, override helpers), compared with the pin on every definition field and default, 944 `handle_legacy` cases and 2,497 function lines. Found on the live path and left as is: `FILAMENT_EXTRUDER_OVERRIDE_KEYS` has 15 keys (the pin 17), the nozzle volume types lack TPU285 and E3D High Flow. **`TriangleSelector`**: the functions the crate lacked (`set_facets_with_subdivision`, `paint_region`, `fill_unpainted`, `replace_state`, `neighbor_child`, `triangle_midpoint`, the cursor factories, ...) and a comparison of the whole class with the pin (subdivision, region painting, paint streams, 102 brush strokes through every cursor, seed and bucket fill). Four faithful gates for what differed: `EXTRUDER_MAX_PIN` (`ExtruderMax` = `MAX_FILAMENT_COUNT`, Model.hpp:763, in `get_facets` and `deserialize`; the crate had 32), `TS_PAINT_STREAM_GUARD` (bounds-checked stream reads and `clamp_paint_state`), `TS_FLOAT_ANGLE_LIMITS` (`deg2rad<float>`, `cosf`), `TS_EIGEN_FP` (the build's float order in the point, line, sphere and cylinder tests). The pin's own `set_facets_with_subdivision` trips its debug asserts (stale neighbours of a queued candidate); release builds are deterministic, and the port follows them. **`PaintReproject`** complete (the reprojectors, `reproject_paint`, `reproject_paint_geometric`, `reproject_paint_from_volumes` with its boolean-operand ranking) on a float `Tree3f` added to `aabb_tree_indirect.rs`, compared with the pin. Engine tests 2,362 to 2,376 passing, 67 failing (the same set). Checklist 45.3 % to 46.8 % (by body 32.6 % to 37.6 %), verified 943 to 1,089. | `EXTRUDER_MAX_PIN`, `TS_PAINT_STREAM_GUARD`, `TS_FLOAT_ANGLE_LIMITS`, `TS_EIGEN_FP` | 187,312, unchanged (same bytes) | 240,533, unchanged (same bytes) | 2,835,738, unchanged (same bytes) |
| R912 | Coverage round, two delegated ports checked here again. **`Preset.cpp`/`Preset.hpp`**, rewritten on the Config and PrintConfig ports (R909-R911): `VendorProfile`, `PrinterModel`, `Preset`, the nine key lists (the old ones were stale; nothing called them), the compatibility functions, `PresetCollection` with every method, `PrinterPresetCollection`, `PhysicalPrinter` and its collection, boost's `read_ini`; compared with the pin on a scenario of system, user, custom and broken presets in a scratch directory (inherits chains, `.info` files, nil values, two extruders) loaded, selected, edited, saved, checked, cloned, deleted and merged: 729 lines equal. `PlaceholderParser::evaluate_boolean_expression` is not ported yet, so compatibility conditions go through a hook (FIDELITY-NOTE). Nothing on the slicing path calls `preset.rs`. **`GCode/WipeTower`**: the 122 functions the port lacked, so every named function now has a Rust body (the free and geometry helpers, the `WipeTowerWriter` methods, the tool-change, ramming, side-scrape, layer-finish, rib-wall, Z-ladder and merged-slab paths, `plan_toolchange`, `plan_tower_new`, `generate_new`, the tail slowdown); a tower built from a `DynamicPrintConfig` runs the C++ functions under their own names and equals the pin on 16 whole towers (112 tool-change results byte for byte) and 36 writer programs over six G-code flavors. The engine's own tower still runs the reduced driver (its functions renamed `*_reduced`); moving `print.rs` onto `generate_new` is the next step for it. Six faithful gates for float details the reduced driver shared with the C++ functions: `TOWER_RAY_CROSS2_CPP`, `TOWER_LIMIT_DEPTH_FMA_CPP`, `TOWER_FLOW_FMA_CPP`, `TOWER_TPU_EXACT_CPP`, `TOWER_BBX_UNSCALE_CPP`, `TOWER_UNSCALE_MUL_CPP`; Majora's prime tower unchanged with them on or off. Found: clang folds `sin` and `cos` of one value into one `sincos` call whose last bit can differ from separate calls; the port computes the pair where LLVM makes the same fold. Engine tests 2,376 to 2,380 passing, 67 failing (the same set). Checklist 46.8 % to 49.3 % (by body 37.6 % to 40.9 %), verified 1,089 to 1,258. | `TOWER_RAY_CROSS2_CPP`, `TOWER_LIMIT_DEPTH_FMA_CPP`, `TOWER_FLOW_FMA_CPP`, `TOWER_TPU_EXACT_CPP`, `TOWER_BBX_UNSCALE_CPP`, `TOWER_UNSCALE_MUL_CPP` | 187,312, unchanged (same bytes) | 240,533, unchanged (same bytes) | 2,835,738, unchanged (same bytes) |
| R913 | **Every engine test passes** (2,458, none failing; only `test_tree_support_many_layers` skipped): the 67 that failed were settled one by one against the pin with a standalone generator. Most expected the values of an older, invented API and now expect the C++ result, with a comment saying where it comes from (wipe tower points scaled before halving, the placeholder parser's six significant digits, SCALING_FACTOR 1e-5, relative E, role names, an empty print returning before anything runs, Arachne's corner and angle conventions, cereal's archive layout, ...). The rest were engine code that departed from the C++, now fixed: `Flow`'s float arithmetic and contractions (`FLOW_FMA`; about 2,700 of 30,000 generated cases differed), the ray-circle intersection (`RAY_CIRCLE_FMA`), the 2D line AABB tree's quickselect and truncated centroids (`AABB_LINES_PARTITION`, `AABB_LINES_CENTROID_TRUNC`), the started-cancel checks of `PrintObject::ironing` and `generate_support_material` (`PRINT_OBJECT_STARTED_CANCEL`), thin fills cloned into `fills` as Fill.cpp:851-860 does (`THIN_FILLS_CLONE`), `TreeModelVolumes`' offsets in millimetres (`TREE_MODEL_VOLUMES_OFFSET`), and, off the slicing path, PNG reading by chunk, cereal-shaped ExPolygon archives, `ExtrusionLine::area`, the cooling layer time. The silent single-extruder tool change of GCode.cpp:8664 waits under the opt-in `SET_EXTRUDER_SINGLE_SILENT` until the writer's `multiple_extruders` is wired (it is a stub returning false, and the no-tower multi-tool path needs the T line). **Ported and compared**: `PresetBundle.cpp` (rewritten, every function; 850 lines against the pin over a vendor bundle with three printers), `PlaceholderParser.cpp` (a hand-written parser following the Spirit grammar rule by rule; 45,873 templates, 2,274 boolean expressions and the 107 BBL custom G-code templates byte-equal, errors and columns included; `evaluate_boolean_expression` now evaluates preset compatibility, `PRESET_PLACEHOLDER_BOOLEAN_EXPRESSION`), and with the tests `Flow` (12,157 cases), `linearAlg2D` (9,000), `Circle` (2,200), `IntersectionPoints` (2,200), `utils` (path sanitizing, splitting, MD5). Found: the live G-code templates do not go through `placeholder_parser.rs` but through `gcode_template.rs`, which differs from the C++ (bools, `{if}` on an int); moving them onto the port is next. Benchy classic: two E values now equal the oracle's (`FLOW_FMA`), verbatim 193,465 to 193,467, in order unchanged. Checklist 49.3 % to 51.6 % (by body 40.9 % to 44.3 %), verified 1,258 to 1,491. | `FLOW_FMA`, `RAY_CIRCLE_FMA`, `AABB_LINES_PARTITION`, `AABB_LINES_CENTROID_TRUNC`, `PRINT_OBJECT_STARTED_CANCEL`, `THIN_FILLS_CLONE`, `TREE_MODEL_VOLUMES_OFFSET`, `PRESET_PLACEHOLDER_BOOLEAN_EXPRESSION`; opt-in `SET_EXTRUDER_SINGLE_SILENT` | 187,312, unchanged (2 lines now verbatim) | 240,533, unchanged (same bytes) | 2,835,738, unchanged (same bytes) |
| R914 | Four delegated pieces (three cut off by the usage limit, their work checked and kept here), all gated, gates off byte-identical to R913. **The engine's prime tower on the C++ WipeTower code** (`WIPE_TOWER_CPP_DRIVER`): `print.rs` builds the tower as Print.cpp `_make_wipe_tower` does (the constructor from the full print config, `set_extruder` per filament, the nozzle group result, `plan_toolchange` per change, `generate_new`) and prints the non-tool-change results before the objects of the layer's last extruder (GCode.cpp:5698-5726, 1514-1519); Majora 2,835,738 to 2,839,058 in order, prime tower 99.6 % to 99.8 % of its lines, verbatim +679. Left: M73 timing, the purge volume of some changes (the flush length after `mark_wiping_extrusions`), travel after the tower, `M620.1` travel points. **The live G-code templates on the PlaceholderParser port** (`PLACEHOLDER_PARSER_LIVE`): GCode.cpp's placeholder set (2765-3182, 4110-4127) typed as the C++ types it and `placeholder_parser_process` calling `PlaceholderParser::process`, tool-change templates included (991-1121); Benchy's start block now equals the oracle's (whitespace lines, `F623.623`, `G29 X145`), Benchy classic and arachne +1 line each, Majora's `G29` line and a blank line toward the oracle. `GCodeWriter::multiple_extruders` and `GCode::set_extruders` (GCodeWriter.cpp, GCode.cpp:6433-6444) are in (`WRITER_MULTIPLE_EXTRUDERS`), not yet called from print.rs. **`Model.cpp`/`Model.hpp`** rewritten after the C++ (ModelObject, ModelVolume, ModelInstance with its `Transformation`, ModelMaterial, ModelConfigObject, ModelWipeTower, the facet annotations, ids), the loaders filling the new members, compared with the pin by a generator linking Model.cpp; byte-neutral for the fixtures. Lines that depend on `Transformation`'s decomposition differ (nalgebra's SVD, not Eigen's JacobiSVD: up to 125 ulps, sign flips) and are reported, not asserted; also found: BuildVolume's type for an octagonal bed (C++ Circle = 2, the crate 3). **`GCode/ToolOrdering`** (46 functions not started to 10; the rest wait for FilamentGroup and MultiNozzleUtils members behind the pin) and **`PrintBase`** (all), compared with the pin on 6,200 and 1,000 cases; `TOOL_ORDERING_CPP` for three LayerTools filament getters, `initialize_layers` and `clear` (no live caller yet). Engine tests 2,458 to 2,468, none failing. Checklist 51.6 % to 55.9 % (by body 44.3 % to 46.8 %), verified 1,491 to 1,719. | `WIPE_TOWER_CPP_DRIVER`, `PLACEHOLDER_PARSER_LIVE`, `WRITER_MULTIPLE_EXTRUDERS`, `TOOL_ORDERING_CPP` | 187,312 to 187,313 | 240,533 to 240,534 | 2,835,738 to 2,839,058 |
| R915 | Coverage round, four delegated ports checked here again; every fixture byte-identical to R914 with the new gates on and off. **`Print.cpp`** (145 functions not started to 49): the Print.hpp classes in the C++ shape (`print::faithful`: Print, PrintObject, PrintRegion, PrintInstance, PrintObjectRegions, PrintStatistics, WipeTowerData, FakeWipeTower) with the extruder queries, flags, config indices, filament maps, invalidation (the key lists generated from the source, adjacent literals and all); **`PrintApply.cpp`** (27 to 0) except the `Print::apply` orchestrator; compared with the pin on four scenarios built by `Print::apply` (274 lines). The export now tells the writer its extruders (`EXPORT_SET_EXTRUDERS`, GCode.cpp `m_writer.set_extruders`), so the silent single-extruder tool change applies exactly when the C++'s `multiple_extruders` is false. **`GCode.cpp`** (91 to 27; a `gcode_class::GCode` with about 50 methods, `OozePrevention`, `Wipe`, `WipeTowerIntegration`, `GCodeOutputStream`, the skirt helpers) and **`GCodeProcessor.cpp`** (62 to 16; producer tags, per-mode machine limits with the C++ defaults, M106/M107/M108/M135/M400-402, VG1, seams), compared with the pin on 318 GCode lines and 102 whole G-code programs over nine flavors; ten faithful `PROCESSOR_*` gates, none moving the fixtures. **`Format/bbs_3mf`** (108 to 0): the whole `_BBS_3MF_Importer` and `_BBS_3MF_Exporter`, `load_bbs_3mf`, `store_bbs_3mf`, equal to the pin on 9 archives read and 2 written (3,401 lines); the Majora 3MF read the same as the pin's reader, 97 of 97 lines (run locally, the file is not committed). The slicing path still loads 3MFs through `app_slice::load_3mf`. **The geometry divergences found in R909-R914**: `Transformation` now follows Eigen 5.0.1 (JacobiSVD, computeRotationScaling, eulerAngles, setFromTwoVectors, the build's fused and unfused orders; `TRANSFORMATION_EIGEN`), equal on 2,350 matrices, so the `svd_` lines of the Model test are asserted now; `BoundingBoxf3::transformed` (`BBOX_TRANSFORMED_EIGEN`); `its_make_frustum_dowel`, `its_make_snap`, `its_make_sphere` step angles in float (`ITS_MAKE_FLOAT_STEP`); BuildVolume's type enum values (-1 to 3, as the C++). Calib's pressure-advance pattern geometry compared; its G-code writers wait for `GCodeWriter::apply_print_config`. A rotfinder test expected nalgebra's Euler branch; the C++ returns the other one and the test says so. Engine tests 2,468 to 2,478, none failing. Checklist 55.9 % to 61.3 % (by body 46.8 % to 52.6 %), verified 1,719 to 2,019. | `EXPORT_SET_EXTRUDERS`, `TRANSFORMATION_EIGEN`, `BBOX_TRANSFORMED_EIGEN`, `ITS_MAKE_FLOAT_STEP`, `PROCESSOR_MOVE_TIME_INT`, `PROCESSOR_FIRST_LAYER_HEIGHT`, `PROCESSOR_SEAMS`, `PROCESSOR_PARSE_NUMBER`, `PROCESSOR_HELIO_COMMENT`, `PROCESSOR_ARC_DOUBLE`, `KLIPPER_SVL_CPP`, `MACHINE_LIMITS_DEFAULTS`, `PROCESSOR_AUX_FAN`, `PROCESSOR_M400_CPP` | 187,313, unchanged (same bytes) | 240,534, unchanged (same bytes) | 2,839,058, unchanged (same bytes) |
| R916 | Coverage round finishing what R914 left and going on; its workers were cut off twice (the usage limit, then a dropped connection), their work checked and kept here, a checkpoint commit between. Every fixture byte-identical to R915 with `EXTRUDER_PIN` on and off. **`FilamentGroup.cpp`** rewritten after the pin (the crate had an older algorithm: integer costs, KMediods2; the pin has double costs, enumeration with FNV deduplication, k-medoids, full evaluation with change-time simulation, nozzle match, capacities) and **`MultiNozzleUtils.cpp`** brought to the pin (`NozzleInfo::installed`, `simulate_filament_change_time`, nozzles handled as extruders, a libc++ `unordered_map` emulation for the iteration orders the results depend on), both compared with the pin (15,319 grouping lines and the nozzle-group results). The ToolOrdering grouping chain is ported on them (`build_manual_nozzle_map`, `build_filament_group_context`, `refine_groups_by_Nozzle_State`, `plan_filament_mapping_and_order_by_combo_ranges`, `sort_and_build_data`, `get_recommended_filament_maps`, `calculate_and_store_statistics`, `reorder_extruders_for_minimum_flush_volume`), not yet compared. **`GCodeWriter.cpp`** brought to the pin (the crate's was an older file) with `apply_print_config` on the Config port, and `Extruder.cpp` (`EXTRUDER_PIN`): writer programs equal to the pin's after configurations applied; on it, Calib's pressure-advance G-code (`move_to`, digits, numbers, lines, boxes, `generate_test`, `generate_custom_gcodes`), compared. **`ObjColorUtils.cpp`** rewritten after the pin with the parts of OpenCV 4.13 it calls (RNG, kmeans++, colour conversions), compared; **`MeshBoolean.cpp`** every function (the MCUT branch the pin builds), the CGAL, libigl and mcut cores taken as traits (third-party, not ported); **`Model.cpp`** no function left not started (`read_from_archive` on the bbs_3mf reader, `setPrintSpeedTable` with `get_bed_shape`, the obj colour functions, `make_boolean`, the cut functions with `cut_mesh` from TriangleMeshSlicer.cpp). **`Print.cpp`** 49 not started to 15 (flows, printed filaments, the wipe tower mesh, compared), **`PrintObject.cpp`** 43 to 12 (`SlicingParameters` members and helpers, zero-gap contact, `combine_infill`, `clip_fill_surfaces`, `discover_shell_for_perimeters`, ...), **`GCode.cpp`** 27 to 18. Found: `tool_order_utils.rs` `reorder_filaments_for_minimum_flush_volume_base` has `use_forcast = filament_used.len() <= 5 && next <= 5`, an older source; the pin (ToolOrderUtils.cpp:1100) has `use_forcast = false`, and the function is live through print.rs; to try behind a gate. Engine tests 2,478 to 2,485, none failing. Checklist 61.3 % to 63.7 % (by body 52.6 % to 56.2 %), verified 2,019 to 2,234. | `EXTRUDER_PIN` | 187,313, unchanged (same bytes) | 240,534, unchanged (same bytes) | 2,839,058, unchanged (same bytes) |
| R917 | Coverage round; its four workers were cut off by the usage limit twice, their work checked and kept here (a checkpoint commit between). Every fixture byte-identical to R916 with the new gates on and off. **`ToolOrderUtils.cpp`** at the pin (`TOOL_ORDER_UTILS_PIN`): `use_forcast = false` (1100), the `int += float` cost, the multi-nozzle guards; Majora is the same in both arms, its printer does not reach the base function, so that lead is closed. **`Emboss.cpp`** rewritten after the pin with the part of stb_truetype it calls: shape healing, spikes, glyphs and text shapes, line metrics, projections, equal to the pin (an OFL font from the pin's resources, its licence beside it; the cap triangulation of `polygons2model` waits for the CDT of Triangulation.cpp). **`TriangleMesh.cpp`** 22 not started to 3 (groove plane, writers, merges, splits, projections, mesh methods; `TRIANGLE_MESH_STATS_PIN`, `TRIANGLE_MESH_FLOAT_PIN`, `TRIANGLE_MESH_EDGE_SORT_PIN`), compared; left: STL reading and repair (admesh) and the 3D convex hull (qhull). **`Arrange.cpp`** helpers at the pin and compared (a right isosceles triangle is a circle bed, 1117-1190); the nester, placer and optimizer of libnest2d are not in the crate, so `arrange` itself stays blocked. **`Brim.cpp`**: the brim areas over the faithful Print (29-557) and `compSecondMoment` compared (`BRIM_SECOND_MOMENT_PIN`). **`GCode/TimelapsePosPicker`** all 20 functions, `pick_pos_internal` compared; **`GCode/AvoidCrossingPerimeters`** 18 not started to 0 (boundaries, the travel planner; not called live, a generator written, no vectors yet); **`MultiMaterialSegmentation`** 21 to 1 (the Voronoi-diagram helpers on the ported diagram); **`Layer.cpp`** 17 to 0 (`LAYER_CONTINUITY_PIN`). **`Support/TreeSupport`** 49 not started to 15: `TreeSupportData`, the constructor, radii, top gaps, layers equal to the pin on four scenarios built with the pin's `Print::apply`; **not equal yet**: `drop_nodes`, `smooth_nodes`, `insert_dropped_node`, the node disk and four lines of contact points in one scenario (3,493 of 6,098 lines); the test reports them and asserts the rest (`TREE_SUPPORT_PARITY_STRICT=1` asserts all). Not reached this round: CutSurface (77 not started), TreeSupport3D (44), SupportMaterial (34), SupportCommon (19), PrintObjectSlice (20), PerimeterGenerator (17). Found: `Polygon::centroid` truncates where the C++ `Point(Vec2d)` rounds (Point.hpp:181); `layer_region.rs` scales `resolution` by multiplying where the C++ divides by SCALING_FACTOR. Engine tests 2,485 to 2,496, none failing. Checklist 63.7 % to 66.4 % (by body 56.2 % to 59.2 %), verified 2,234 to 2,416. | `TOOL_ORDER_UTILS_PIN`, `TRIANGLE_MESH_STATS_PIN`, `TRIANGLE_MESH_FLOAT_PIN`, `TRIANGLE_MESH_EDGE_SORT_PIN`, `BRIM_SECOND_MOMENT_PIN`, `LAYER_CONTINUITY_PIN` | 187,313, unchanged (same bytes) | 240,534, unchanged (same bytes) | 2,839,058, unchanged (same bytes) |
| R918 | Coverage round; its workers were cut off three times (a network error, the usage limit twice), their work checked and kept here (a checkpoint commit between). Every fixture byte-identical to R917, no new gate. **`Support/TreeSupport`**: the stages R917 left unequal are equal to the pin now (`drop_nodes`, `smooth_nodes`, `insert_dropped_node`, the node disk, the contact points). Causes: the projection onto a polygon missed the closing edge (`MultiPoint::lines()` is virtual, `Polygon::lines()` closes) and its numerator was not fused; `is_inside_ex_poly` is `ExPolygon::contains(pt, true)`; `safe_union` and `safe_offset_inc` (SupportCommon.hpp 218-256); `offset_ex` of one ExPolygon is the single-ExPolygon overload (ClipperUtils.cpp 567); the strong style needs the pin's `MinimumSpanningTree` distance (the crate's `vsize2_with_unscale` is unfused and divides by 1e5, so equal grid distances tie differently; a faithful local one). `draw_circles` ported and compared. The generator now runs 45 scenarios (branches landing on the object, build plate only, strong, hybrid, lightning, square supports, raft, enforcers, 117 layers, 30 random ones): 16,184 lines, none differ; the test asserts every stage. Left there: `generate_toolpaths`, `detect_overhangs`, `generate`, the multi-diameter folds, `prune_floating_supports`, `get_trim_support_regions`. **`Support/SupportParameters.hpp`** at the pin (members, the constructor over the faithful Print, the flows for a nozzle), every function compared on 9 configurations. **`Support/SupportCommon.cpp`** 19 not started to 0: interface, raft and support layers, the path helpers, `LoopInterfaceProcessor`, `SupportGeneratorLayerExtruded`, the overlap modulation, `generate_support_toolpaths`, compared on 14 scenarios with a recording filler on both sides (2,838 lines); `merge_support_layers_multi_diameter` ported, not compared. Found: a `return` in the body of the pin's `tbb::parallel_for` there leaves a sub-range, which oneTBB cuts down to one layer, so it skips a layer and does not end the loop (SupportCommon.cpp 253); the fillers of `generate_support_toolpaths` depend on the sub-range in the same way. **`CutSurface.cpp`** 77 not started to 13 (the debug `store` writers): a `surface_mesh` module after CGAL's Surface_mesh (its numbering, `add_face` of Euler_operations.h, property maps, garbage collection), every function of the unit; CGAL's `corefine` and `clip` are taken through a trait. Compared on 13 cases stage by stage with the pin's CutSurface.cpp compiled into the generator and CGAL's results replayed (409 records, and `cut_surface` itself 13 of 13). Found in the pin: `set_skip_for_out_of_aoi` writes a `std::vector<bool>` from a parallel loop (812-818), and CGAL's corefinement does not number its output the same in every run; the generator runs on one thread and keeps one variant. `slicer_cli` does not compile CutSurface.cpp (CMakeLists.txt 573-584). **`GCode/ToolOrderUtils`** compared on 9,700 cases (`solve_extruder_order` writes `min_cost` only on an improving order, 943; the base function is not reached by the fixtures, same bytes). **`GCode/AvoidCrossingPerimeters`**: the generator of R917 fixed and run, 3,360 cases, no change needed. **`GCode/ToolOrdering`**: the filament grouping chain compared (1,447 cases), no change needed; the pin's chain reads past the end unless `filament_printable` has one entry per filament, `first_extruder` is 0-based and `max_layer_height` has one entry per extruder. **`PrintObjectSlice.cpp`** 20 not started to 0, over the faithful Print (not called live, not compared yet: its worker was cut off before the test). `Layer.hpp` 388-407: SupportLayer's roof, floor and gap areas and `AreaGroup`. Not reached: SupportMaterial (34 not started), the rest of Brim (8), PerimeterGenerator (17), TreeSupport3D (44). Engine tests 2,496 to 2,523, none failing. Checklist 66.4 % to 67.7 % (by body 59.2 % to 62.6 %), verified 2,416 to 2,517. | none | 187,313, unchanged (same bytes) | 240,534, unchanged (same bytes) | 2,839,058, unchanged (same bytes) |
| R919 | Coverage round; its workers were cut off twice by the usage limit, their work checked and kept here (two checkpoint commits between). Every fixture byte-identical to R918. **`PrintObjectSlice`**: the R918 draft read side by side with the C++ and compared: 26 scenarios through the helpers and `PrintObject::slice()` plus direct calls on synthetic inputs, 5,712 lines, none differ; `normalize_mm_segmentation_to_layer_bands` ported (1173-1849). Found on the way: `lerp` (libslic3r.h 284) is one fused expression, the layer heights of a variable profile were one ulp off (gate `SLICING_LERP_FMA`, on; the fixtures do not move); the live `elephant_foot_compensation` simplifies with `ExPolygon::simplified` where the pin calls `ExPolygon::simplify` and drops a near-collinear hole point the pin keeps, and sums width and spacing in double (a faithful wrapper lives in `print_object_slice.rs`, the live one is left alone); `DynamicPrintConfig::set_num_filaments` does not resize `filament_diameter`, so `Print::apply` clamps filaments above 1 to 1 unless the diameters are set. **`Support/TreeModelVolumes`, `TreeSupportCommon`** at the pin: constructor, `precalculate`, every cache and getter over the vendored ClipperLib (gates `TREE_MODEL_VOLUMES_CLIPPER`, `TREE_MODEL_VOLUMES_OFFSET`, on); 16 scenarios, 11,155 lines, none differ. `geometry/polygon.rs` `clipper_simplify_polygons_single_path` hands back degenerate paths and unions instead of `SimplifyPolygons` (left alone, a local faithful copy is used). **`Support/TreeSupport3D`**: the earlier generator moved into `mod legacy`; the types of TreeSupport3D.hpp and two batches of functions ported under the C++ names (`validate_range` to `move_inside_if_outside`, `RichInterfacePlacer`, `generate_raft_contact`, `sample_overhang_area`, `generate_initial_areas`), not yet compared. **`Support/TreeSupport`**: `generate_toolpaths` and its helpers (`_make_loops`, `make_perimeter_and_inner_brim`, `make_perimeter_and_infill`, the two fill functions) through a recording filler on both sides, `detect_overhangs` with the overhang clusters, `get_trim_support_regions`, `prune_floating_supports`: 49 scenarios, 22,356 lines, none differ. The lightning infill of supports is counted and not compared: the lightning generator has no support constructor (Generator.cpp 100-143). **`Brim`**: the rest of Brim.cpp (`outer_inner_brim_area`, `connect_brim_lines`, the inner island and hole brims, `tryExPolygonOffset`, `makeBrimInfill`, both `make_brim`) equal to the pin on 15 Prints, every stage. **`Support/SupportCommon`**: `merge_support_layers_multi_diameter` and `merged_band_footprint` with the pin's arguments, compared on 8 two-diameter Prints, and the path helpers called directly: 3,277 lines, none differ. **Started, not compared**: `Support/SupportMaterial` (module `grid`: `rasterize_polygons`, `contours_simplified`, `SupportGridParams`, `SupportGridPattern`), `PerimeterGenerator` (`lowpass_filter_by_paths_overhang_degree`, `to_polygons_with_flag`, `dist_boundary`, `effective_wall_loops`, `generate_lower_polygons_series`, the `PerimeterRegion` helpers; the pin's `fuzzy_polygon` and `fuzzy_extrusion_line` there are inside `#if 0`). Engine tests 2,523 to 2,526, none failing. Checklist 67.7 % to 68.5 % (by body 62.6 % to 65.0 %), verified 2,517 to 2,608. | `SLICING_LERP_FMA`, `TREE_MODEL_VOLUMES_CLIPPER`, `TREE_MODEL_VOLUMES_OFFSET` (all on) | 187,313, unchanged (same bytes) | 240,534, unchanged (same bytes) | 2,839,058, unchanged (same bytes) |
| R920 | Coverage round, cut off twice by the usage limit (a checkpoint commit between); in the first half its four workers shared one cargo target directory and mostly waited on its lock, since then each has its own. **`PerimeterGenerator`** (on the path of every fixture): `lowpass_filter_by_paths_overhang_degree`, `smooth_overhang_level`, `to_polygons_with_flag`, `dist_boundary`, `effective_wall_loops`, `generate_lower_polygons_series`, the `PerimeterRegion` helpers, `detect_brigde_wall_arachne` and `traverse_extrusions` under the C++ names and compared: 2,154 lines, none differ. `generate()` now dispatches to `process_arachne` / `process_classic`, the `*mm3_per_mm` members and `lower_slices_polygons()` exist under the pin's names (byte-neutral). Three live differences found by the comparison, each behind a gate that is on: `spacing_to_width` is one fused expression (VariableWidth.cpp 66; `VARIABLE_WIDTH_FMA`), the sampling points and the degree map of the overhang detector are fused (OverhangDetector.cpp 130-132, 267; `OVERHANG_ARACHNE_FMA`), `smooth_overhang_level` (`PG_SMOOTH_FMA`). Benchy arachne gains 5 lines in order, Benchy classic 1 verbatim line; with the three gates off every fixture is byte-identical to R919. Not ported: `process_no_bridge` needs `BridgeDetector::coverage(precise)` and `get_trapezoids3_half`. **`Support/SupportMaterial`**: `PrintObjectSupportMaterial` from the constructor to `generate()` with the free helpers (bridging helpers, `detect_overhangs`, `detect_contacts`, `new_contact_layer`, `fill_contact_layer`, `detect_bottom_contacts`, `project_support_to_grid`, the grid pattern), compared stage by stage on 17 objects: 3,176 lines, none differ. **`Support/TreeSupport3D`**: helpers, `generate_initial_areas`, the influence-area chain (`increase_single_area` to `create_layer_pathing`), `set_points_on_areas` to `create_nodes_from_area`, `generate_branch_areas`, `smooth_branch_areas` equal to the pin on 18 scenarios. The pin's `coord_t` is `int32_t`: a double stored into one saturates (`ensure_maximum_distance_polyline` keeps the last pair further apart than the limit, not the furthest), the unset `result_on_layer` is `INT32_MAX`. `draw_areas` is reported, not asserted (47 of 501 lines): `smooth_outward` of `mutable_polygon.rs` differs from the pin on the same input (two discriminants not fused, MutablePolygon.cpp asserts kept as debug assertions, one more difference open). The organic part (from 3438) is started, not compared. **`Support/TreeSupport`**: `fold_nodes_multi_diameter`, `smooth_line_width_multi_diameter`, the merge plan and `generate()` as a whole, on 86 scenarios (37 with two nozzle diameters): 46,814 lines, none differ. Open: in one random scenario `drop_nodes` rounds a neighbour pull differently (65 lines of that scenario's generate pass, reported); the lightning infill of supports (235 lines, no support constructor in the lightning generator). Found: `clipper_utils::difference_clib` returns the subject untouched for an empty clip where the pin always runs Clipper (polygon start points differ); `Polygon::centroid` truncates where the pin rounds, so `split_expoly_with_holes` cuts one unit off (local faithful copies used, the shared ones left alone). **`Layer`**: `ContinuitiousDistancer::distance_from_perimeter`, `calculate_perimeter_continuity` (600 lines). **`MultiMaterialSegmentation`**: the six Voronoi helpers on 200 diagrams (dead at the pin: their caller is inside `#if 0`). Engine tests 2,526 to 2,531, none failing. Checklist 68.5 % to 69.2 % (by body 65.0 % to 67.5 %), verified 2,608 to 2,707. | `VARIABLE_WIDTH_FMA`, `OVERHANG_ARACHNE_FMA`, `PG_SMOOTH_FMA` (all on) | 187,313, unchanged in order (1 more verbatim line) | 240,534 to 240,539 | 2,839,058, unchanged (same bytes) |
| R921 | Coverage round that reached the live path; cut off once by the usage limit. **`PerimeterGenerator::process_classic`**: the pin's `LayerRegion::make_perimeters` run on a real Print over 21 configurations x 12 layers and compared with the live classic path: it differed from the first case on (the live body worked in millimetres and scaled by `* 1e5`, so a 0.5 mm width was 50000 where the pin has 49999, half of it 25000 for 24999.5). A faithful `process_classic` (PerimeterGenerator.cpp 859-1452) and `traverse_loops` (293-501) in scaled coordinates over the ClipperLib port replace it behind `PG_CLASSIC_PIN` (on): all 252 classic cases equal on flows, loops, gap fill, `fill_surfaces`, `fill_no_overlap` and the loop nodes; the earlier bodies stay as `process_classic_legacy` / `traverse_loops_legacy`. With it `variable_width.rs`: `Polyline::append` skips a repeated point (`VARIABLE_WIDTH_APPEND`), the length sum is fused (`VARIABLE_WIDTH_SUM_FMA`). `region_config.rs` did not know the pin's `wall_sequence` values "outer wall/inner wall" and "inner-outer-inner wall" (PrintConfig.cpp 2790-2792; `WALL_SEQUENCE_KEYS`). The Arachne path on 168 cases is reported, not asserted (loops 52, `fill_surfaces` 22, `fill_no_overlap` 21, loop nodes 30 differ); `traverse_extrusions` is being wired for a faithful `process_arachne`. **`Fill/FillBase`**: `connect_infill` (both), `connect_base_support`, `_adjust_solid_spacing`, `_infill_direction`, `multiline_fill` compared, 688 lines, none differ, behind `FILL_BASE_PIN` (on): `scale_` as a division, libc++'s order of arcs of equal length, the marking grid built from closed contours (the closing segment never trimmed), `perp` of the doubles, one fused product. The pin's `connect_base_support` keeps its three costs in `static const` locals: the first call of the process decides them. **`MutablePolygon`** rewritten in the pin's shape and equal on 10,116 lines (`MUTABLE_POLYGON_PIN`, on): the duplicate epsilon is `0.01/SCALING_FACTOR` as a double (999.99..., the port truncated to 999), two fused discriminants, 32-bit coordinates. With it **`Support/TreeSupport3D`** `draw_areas` and `finalize_interface_and_support_areas` are equal and asserted; the mesh helpers of the organic part (`extrude_branch`, `extrude_branch_tube`, `discretize_circle`, the triangulators) compared; `organic_smooth_branches_avoid_collisions` and `draw_branches` started. **`BridgeDetector`** rewritten over the ClipperLib port and equal on 126 bridges, 1,924 lines (`coverage` with `precise`, `get_trapezoids3_half`, `detect_angle`, `unsupported_edges`, `detect_bridging_direction`); nothing live calls the file (the live direction is `region_expansion.rs`). **`Support/TreeSupport`**: the open `drop_nodes` case closed: the pin's `coord_t` is `int32_t`, and `Point(coord_t(std::round(x)), ...)` of a sum weighted with 1e10 wraps to the low 32 bits (TreeSupport.cpp 5771-5773); 86 scenarios all asserted. **Lightning infill of supports**: `Generator::generateTreesforSupport` added, Darwin's `rand()` and libc++'s `stable_sort` (the comparator of DistanceField.cpp 74 is inconsistent) ported; the trees and the lines of five scenarios equal; `Layer::convertToLines` clips with ClipperLib, not Clipper2. Open: `shortest_path::chain_polylines` on polylines that share end points (151 lines reported). **`Support/SupportMaterial`**: `layers_append`, `collect_region_slices_by_type`, `collect_slices_outer`, `OverhangCluster` compared; the grid's `serialize`/`deserialize` ported (not compiled at the pin). Engine tests 2,531 to 2,537, none failing. Checklist 69.2 % to 69.6 % (by body 67.5 % to 68.5 %), verified 2,707 to 2,807. | `PG_CLASSIC_PIN`, `FILL_BASE_PIN`, `MUTABLE_POLYGON_PIN`, `VARIABLE_WIDTH_APPEND`, `VARIABLE_WIDTH_SUM_FMA`, `WALL_SEQUENCE_KEYS` (all on) | 187,313 to 187,394 | 240,539, unchanged (same bytes) | 2,839,058 to 2,839,163 |
| R922 | Live-path round; cut off once by the usage limit, then closed by hand. **`PerimeterGenerator::process_arachne`**: a faithful port (PerimeterGenerator.cpp 1489-1848) with `add_infill_contour_for_arachne`, `should_enable_top_one_wall` and `process_no_bridge` (1953-2115, over the `BridgeDetector` of R921) in scaled coordinates replaces the earlier body behind `PG_ARACHNE_PIN` (on; the earlier bodies stay as `*_legacy`). The process test now asserts all 492 cases (252 classic, 168 Arachne, 72 with counterbore hole bridging) on flows, loops, gap fill, `fill_surfaces`, `fill_no_overlap` and loop nodes. Found on the way: `scaled<coord_t>(float)` of the `WallToolPathsParams` members is a division of floats (WallToolPaths.cpp 34-37, 495): 0.24f gives 24000, the port gave 23999 (`ARACHNE_SCALED_FLOAT`); a `debug_assert` kept from VariableWidth.cpp 13 stopped the debug binary where the release oracle goes on. Benchy arachne +58, Majora +591 in order. **`Fill/FillRectilinear`**: the C++-shaped classes (`ExPolygonWithOffset`, `make_fill_lines`, `fill_surface_by_lines`, `fill_surface_by_multilines`, `fill_surface` of eleven fillers, `FillMonotonicLineWGapFill` with the global monotonic sweep) written and compared: 1,352 lines, none differ. The live entries (`generate_fill_rectilinear`, `generate_fill_rectilinear_monotonic`, the grid lines) go through them behind `FILL_RECTILINEAR_PIN` (on): rotation with one `sincos` and fused products, the angle summed in float, duplicate points removed after rotating back, scaling by division, and the length of a monotonic region is `total * 0.00001f`, not `total / 100000f` (FillRectilinear.cpp 2148; it feeds the ant colony). The monotonic solid fill has its own gate `FILL_MONOTONIC_PIN` (on): measured against its off arm it adds 2, 3 and 2 lines in order (Benchy classic, Benchy arachne, Majora) and 11 and 14 verbatim lines on the Benchys; one verbatim Majora line fewer (3,010,108 against 3,010,109), and three bottom-surface points of Benchy's first layer leave the oracle in the last digit. **`ShortestPath`** compared, 4,543 lines, none differ, behind `SHORTEST_PATH_PIN` (on; the fixtures do not move): the pin's `improve_ordering_by_two_exchanges_with_segment_flipping` builds its result and never writes it back (ShortestPath.cpp 1882-1931), so the 2-opt of `chain_polylines` is a no-op there, and the port wrote it back; `std::sort` on equal connection lengths (1575) is not stable; the second greedy chain with a start point returns fewer segments than given (its loop is capped at 16 rounds, 750). The pin's `chain_lines` reads a freed map node (2053-2055). With it the lightning toolpaths of the tree supports are asserted (151 lines were reported). **`ClipperUtils`**: `pub mod cpp` with every C++ overload under its name over the ClipperLib port (223 functions now ported by name; its test is in the tree, ignored: the generator calls two `diff_ex` overloads the header declares and the .cpp never defines). `CLIPPER_DIFF_EMPTY_CLIP` (the seven empty-clip shortcuts run Clipper as the pin does) and `POLYGON_CENTROID_PIN` (fused cross product, `lrint`) are on; the fixtures do not move with either. **`Support/TreeSupport3D`**: `organic_smooth_branches_avoid_collisions`, `draw_branches` and `organic_draw_branches` with its helpers equal on 18 scenarios (11,494 lines). The pin's `slice_mesh` multiplies x, y by `float(1/SCALING_FACTOR)` for more than one z and divides by `float(SCALING_FACTOR)` for one; the live `slice_mesh_its` divides in both (left alone, two additive identity-transform functions beside it). `slice_branches` reported (2 of 433 lines, from the closing in `make_expolygons`). **`LayerRegion`**: generator and test written; they report, not assert: `clip`, `trim` and the elephant foot step equal, `prepare_fill_surfaces` 140 of 140 and `process_external_surfaces` 249 of 280 lines differ from the pin, `flow` 3 of 42: the next live-path work. Engine tests 2,537 to 2,540, none failing. Checklist 69.6 % to 72.1 % (by body 68.5 % to 70.5 %), verified 2,807 to 2,849. | `PG_ARACHNE_PIN`, `ARACHNE_SCALED_FLOAT`, `FILL_RECTILINEAR_PIN`, `FILL_MONOTONIC_PIN`, `SHORTEST_PATH_PIN`, `CLIPPER_DIFF_EMPTY_CLIP`, `POLYGON_CENTROID_PIN` (all on) | 187,394 to 187,408 | 240,539 to 240,601 | 2,839,163 to 2,839,756 |
| R923 | Short round with a deadline for its four workers (17 minutes of work each), so that it could be checked and closed inside one usage window; none was cut off. **`ClipperUtils`**: the module `cpp` of R922 is equal to the pin as written: 40 function names (144 overloads) called by their C++ names on 48 cases, 9,840 calls, the same paths in the same order with the same start vertex; the four `variable_offset_*` added to the test. Its generator had failed to link because ClipperUtils.cpp defines two `diff_ex` overloads `inline` (770-786), so the library has no symbol of them. **`LayerRegion`**: `bridging_flow` of a thick bridge multiplies floats (`float(sqrt(bridge_flow)) * float nozzle`, LayerRegion.cpp 40-42; `LAYER_REGION_FLOW_PIN`); `prepare_fill_surfaces` does not clip (the clip is the last step of `detect_surfaces_type`) and keeps `min_area = scale_(scale_(v))` a double (913-955; `LAYER_REGION_PREPARE_PIN`). The test asserts `flow`, the clip, `prepare_fill_surfaces`, `trim_surfaces` and the elephant foot step (602 lines); `process_external_surfaces` stays reported (249 of 280 lines differ). Neither gate moves a fixture. **`TriangleMeshSlicer`**: `make_expolygons` lacked `remove_short_backtracks` (TriangleMeshSlicer.cpp 1789-1850, called before the closing at 1934): ported behind `SLICER_CLOSING_PIN` (on); the 438 `slice_mesh_ex` slices and the 433 `slice_branches` layers of the 3D tree support test are equal and asserted now. One Benchy classic line more verbatim, in order unchanged. `SLICER_SCALE_MUL`: the identity arm multiplies by `float(1/SCALING_FACTOR)` for more than one z as the pin does (not reached by the default path). **`Fill/FillRectilinear`**: the `SegmentIntersection` accessors under the pin's names and `distance_of_segmens`, 784 cases; `validate_segment_intersection_connectivity` ported (debug-only at the pin). Not started: the infill assembly of Fill.cpp against the pin (the live `group_fills` is `fill/mod.rs`, a line-by-line port in `fill/fill.rs` is not called), `generate_support_areas` of TreeSupport3D, `process_external_surfaces`, the geometry basics. Engine tests 2,540 to 2,541, none failing. Checklist 72.1 % to 72.2 % (by body 70.5 % to 70.6 %), verified 2,849 to 3,008. | `LAYER_REGION_FLOW_PIN`, `LAYER_REGION_PREPARE_PIN`, `SLICER_CLOSING_PIN`, `SLICER_SCALE_MUL` (all on) | 187,408, unchanged in order (1 more verbatim line) | 240,601, unchanged (same bytes) | 2,839,756, unchanged (same bytes) |
| R924 | Second deadline round of the day (about 20 minutes of work per worker), closed inside the usage window. **`LayerRegion::process_external_surfaces`** compared with the pin (280 lines; 249 differed) and brought to 3: the solid and sparse surfaces it makes carry the layer thickness (LayerRegion.cpp 212-219, 820-823, 891-898; the port left -1), and the minimum expansion is `float(SCALED_EPSILON)` as it is, not floored at half a step (804-805, 824): both behind `LAYER_REGION_EXTERNAL_PIN` (on; no fixture byte moves). The pin has no early exit when shells, sparse and top areas are all empty (821-862): the port skipped such a layer, so its bottoms and bridges never went through the closing and the template (762, 768-773): `LAYER_REGION_EXTERNAL_EMPTY_ZONES` (on): Benchy classic +11, Benchy arachne +50, Majora +163 in order; no vector covers that case yet, the fixtures are its evidence. Three lines stay unequal (a few points of one expanded contour, inside the waves of `region_expansion.rs`); the test holds that count. **`Point`**: 12 function names compared on 4,000 cases (104,000 results, none differ): the rotations, `nearest_point(_index)`, `ccw`, `ccw_angle`, `projection_onto` a line and a multipoint with the closing edge, `is_in_lines` (it measured to the integer foot point; `POINT_IS_IN_LINES_PIN`, on, no caller), the comparisons, the duplicate checks. `Point::new_scale` rounds where the pin truncates `v / SCALING_FACTOR` to 32 bits (Point.hpp 183; 2,996 of 4,000 differ): `POINT_NEW_SCALE_PIN` is opt-in (off), because three in-file tests assert the rounding and its callers were not checked. `Line::distance_to_point` is not the pin's `Line::distance_to` (left, the C++-named method added beside it). **`Support/TreeSupport3D`**: `generate_overhangs` (226-345) equal on 18 scenarios (654 lines). **`Fill/Fill`**: the pin's `group_fills` dumped on a real Print (20 configurations x 12 layers, 240 lines) and compared with BOTH Rust versions; the test reports with floors, asserts no equality: the unused line-by-line port (`fill/fill.rs`) is equal on 218, the live one (`fill/mod.rs`) on 200 with overlap and angle units aside (212 as a set). The differences sit at bridge surfaces with a set thickness (the pin's flow has the merged height, Fill.cpp 310-328) and at surfaces that start at the object base (227-231). Neither is routed or fixed yet. Engine tests 2,541 to 2,543, none failing. Checklist 72.2 % to 72.3 % (by body 70.6 %, unchanged), verified 3,008 to 3,021. | `LAYER_REGION_EXTERNAL_PIN`, `LAYER_REGION_EXTERNAL_EMPTY_ZONES`, `POINT_IS_IN_LINES_PIN` (on); `POINT_NEW_SCALE_PIN` (opt-in, off) | 187,408 to 187,419 | 240,601 to 240,651 | 2,839,756 to 2,839,919 |
| R925 | Third deadline round of the day, two workers. **`LayerRegion::process_external_surfaces`** is equal to the pin on every vector now (1,050 lines, every kind asserted). The three lines R924 left: the pin trims the boundary to the seed's box inflated by the maximum inflation before it clips the wave (RegionExpansion.cpp 459, `clip_clipper_polygons_with_subject_bbox`), the port clipped with the whole boundary: `REGION_EXPANSION_BBOX_TRIM` (on). The rest of the driver behind `LAYER_REGION_EXTERNAL_DRIVER_PIN` (on): the fill surfaces are cleared (LayerRegion.cpp 885; 42 new lines with other surface types beside tell it apart), no exit on the top expansion (809), `min_area` by two divisions, signed (866-877; no vector tells these two apart). `LAYER_REGION_EXTERNAL_EMPTY_ZONES` of R924 has its vectors now: 126 lines on all-bottom, all-bridge and bridge-in-bottom layers, all differing with the gate off. Neither new gate moves a fixture byte. The driver is still the millimetre-domain `process_external_surfaces_wave`, not yet under the C++ names of LayerRegion.cpp. **`Fill/Fill`**: the line-by-line `group_fills` of `fill/fill.rs` brought to the current pin and equal on all 240 lines: `starts_at_object_base` and the surface height (Fill.cpp 227-231), the flow of a region with the first-layer and thick-bridge arms and the merged height (303-329), the sub-top pattern (273-274). It is not live yet: the live grouping (`fill/mod.rs`, 201 of 240 with overlap and angle units aside) keeps its parameters in other units and meanings (overlap ratio, degrees, bridge flag, speeds, the conformal fields), and the routing behind a gate with its fixture score is the next step. Engine tests 2,543, none failing. Checklist 72.3 % (by body 70.6 %), verified 3,021 to 3,022. | `LAYER_REGION_EXTERNAL_DRIVER_PIN`, `REGION_EXPANSION_BBOX_TRIM` (on) | 187,419, unchanged (same bytes) | 240,651, unchanged (same bytes) | 2,839,919, unchanged (same bytes) |
| R926 | Deadline round, two workers. **`Fill/Fill` on the live path**: `Layer::make_fills` and `generate_sparse_infill_polylines_for_anchoring` take their fills from the line-by-line `group_fills` of `fill/fill.rs` (equal to the pin on 240 lines since R925) behind `FILL_GROUP_PIN` (on), through `group_fills_for_consumers`, which converts each fill for the consumers (the angle in degrees, the sparse pattern, the pattern enums; overlap and the conformal fields are still computed the earlier way). The first routing lowered all three fixtures (187,265 / 240,611 / 2,839,128 in order) and stayed opt-in; dumping the fills of both arms showed one fill per Benchy differing, in its pattern only, both sub-top surfaces: the port lacked the sub-top arm of the narrow-area detection (Fill.cpp 556-558) and offset in millimetres where the pin offsets the scaled float (570). With those two lines the gate's on arm gives every fixture the bytes of its off arm, so it is on. `print_object.rs` hands over the object's base z (Fill.cpp 228-229). The grouping of `fill/mod.rs` is reached only with the gate off now. The sub-top arm is proven by the fixtures only; the vectors hold no narrow sub-top area and the test compares the pattern by name. **`Support/TreeSupport3D`**: `organic_lightning_infill` (4388-4792) equal on 18 scenarios (63 lines). `generate_support_areas` (4794-5147), `generate_tree_support_3d` (6054-6069) and an implementation of `TreeSupport3DGenerator` ported, never run, not compared: the 'final' stage of the generator is the next step, then a live caller. Engine tests 2,543, none failing. Checklist 72.3 % (by body 70.6 % to 70.8 %), verified 3,022 to 3,023. | `FILL_GROUP_PIN` (on) | 187,419, unchanged (same bytes) | 240,651, unchanged (same bytes) | 2,839,919, unchanged (same bytes) |
| R927 | Its two workers were cut off by the usage limit eleven minutes in; what one of them had finished and measured is kept here, the other's draft is parked. **`Layer::make_fills` against the pin**: the generator of `tests/data/fill` now runs the pin's `Layer::make_fills` after its `group_fills` (21 configurations x 12 layers, 252 lines; a configuration with narrow and wide sub-top areas added) and dumps the fills of every region; a second test calls the live `Layer::make_fills` on the same layers and reports with floors, asserting no equality yet: 103 of 252 lines were equal. Localized: 96 bridge entities differed in their height only: the pin gives a fill's paths `params.flow.height()`, the height of the flow BEFORE `with_spacing` (FillBase.cpp 167-170), beside the adjusted flow's width; for a bridge `with_spacing` sets both to the new diameter, and the port took that height. Fixed behind `FILL_PATH_HEIGHT_PIN` (on): Benchy classic +14, Benchy arachne +13, Majora +327 in order; 144 of 252 lines equal. Left: the sparse infill differs in its points nearly everywhere (the live `make_fills` hands the fillers an empty bounding box where the pin hands `object()->bounding_box()`, Fill.cpp 689, 700; a setter for it is added, not yet used live), a few entities missing. **`group_fills`**: a narrow area split off a sub-top fill keeps the type `stSubTop` (Fill.cpp 602; `FILL_NARROW_SPLIT_TYPE`, on, no fixture byte moves); the port is equal on all 252 lines with the new configuration. **`Support/TreeSupport3D`**: a first run of the whole pipeline against the pin's `generate_tree_support_3D` (the Rust returns the pin's number of layers in 18 of 18 scenarios; 266 of 442 layer lines differ, partly because only TreeSupport3D.cpp was compiled with the recording filler) was not finished; the draft of that stage is kept outside the repository. Engine tests 2,543 to 2,544, none failing. Checklist 72.3 % (by body 70.8 %), verified 3,023. | `FILL_PATH_HEIGHT_PIN`, `FILL_NARROW_SPLIT_TYPE` (on) | 187,419 to 187,433 | 240,651 to 240,664 | 2,839,919 to 2,840,246 |
| R928 | Deadline round, four workers, none cut off. **`Layer::make_fills`** against the pin: 144 to 223 of 252 lines equal (706 of 758 entities). The object's bounding box was not the cause R927 suspected (the fillers take the same centre either way); the cause: the live path mapped the sparse patterns Cubic, Triangles and Stars to the grid and laid two sweeps where the pin's `fill_surface_by_multilines` lays three (FillRectilinear.cpp 3133-3165, density / 3 at 3041): `generate_multilines_raw_lines` behind `FILL_MULTILINES_PIN` (on; no fixture has such a region, the test proves it). And a fill of one line alone is appended as it is, not handed to `connect_infill` (3064-3069): `FILL_MULTILINES_ONE_LINE` (on): Benchy classic +14, Benchy arachne +5 in order. 14 of the 21 configurations are required fully equal now. Still unequal: concentric as the pattern of a solid surface (the pin emits no-sort collections of variable-width paths the live code does not), `ipLine` (the pin runs FillLine), honeycomb, gyroid, extra entities with monotonic lines on top. **`Support/TreeSupport3D`**: the whole pipeline compared: `generate_tree_support_3D` of the pin against `generate_tree_support_3d` on 18 scenarios as a second pass: print_z, height and the islands of all 442 support layers equal and asserted, the overhang types of 593 object layers too. The first run differed in six scenarios because `merge_influence_areas` sizes its buckets by `tbb::this_task_arena::max_concurrency()`: the pin's organic support depends on the machine's thread count (an input line of the vectors now). The number of fill entities per layer differs on 76 layers (reported): the pin's `generate_support_toolpaths` runs the engine's fillers, the test hands a recording factory. **Geometry**: `Line` (23 names, 128,000 results), the 2D `BoundingBox` (11 names, 144,332 results) and `Polygon` (16 names, 60,000 results) compared, none differ in what is listed. Not equal: `BoundingBox::size` and `contains` ask for a defined box where the pin does not (reported); `BoundingBox::scale` rounds where the pin truncates (`BOUNDING_BOX_SCALE_PIN`, opt-in, off). The 81 call sites of `Point::new_scale` are listed by kind in the notes (seven live sites where the pin's file calls it too); its gate stays off. **`Layer`**: `make_slices`, `merged` (a faithful float version; the earlier body differed on 154 of 200 cases, nothing live calls it), the backup and restore of untyped slices, `get_extents`: 600 new lines, none differ. `has_compatible_layer_regions` lacked the bridge speed (Layer.cpp 181; `LAYER_COMPATIBLE_BRIDGE_SPEED`, on, no fixture byte moves, no vector). The grouping of `make_perimeters` read, not compared: several conditions of the pin are missing. Engine tests 2,544 to 2,547, none failing. Checklist 72.3 % (by body 70.8 % to 70.9 %), verified 3,023 to 3,072. | `FILL_MULTILINES_PIN`, `FILL_MULTILINES_ONE_LINE`, `LAYER_COMPATIBLE_BRIDGE_SPEED` (on); `BOUNDING_BOX_SCALE_PIN` (opt-in, off) | 187,433 to 187,447 | 240,664 to 240,669 | 2,840,246, unchanged (same bytes) |
| R929 | Deadline round, four workers, none cut off; before it the build directories were cleaned of stale artifacts. **`Layer::make_fills`** against the pin: 223 to 241 of 252 lines equal, 18 of 21 configurations required. Concentric as the configured pattern of a solid surface laid nothing: the live grouping folded `ipConcentric` and `ipConcentricInternal` into one variant and handed both to the internal filler, which iterates the no-overlap areas (empty for a configured pattern). `FillConcentric::fill_surface`, `fill_surface_arachne` and `fill_surface_extrusion` (FillBase.cpp 99-176) are ported and reached behind `FILL_CONCENTRIC_PIN` (on); its Arachne input is the ClipperLib miter offset, not a Clipper2 round one (FillConcentric.cpp 82). `FillMonotonicLineWGapFill` iterates the no-overlap areas only (FillRectilinear.cpp 3657-3668): with none the pin lays nothing, the port filled the surface (`FILL_MONOLINE_NO_OVERLAP`, on). No fixture has either case; the vectors prove both. Left: `ipLine` (4 lines; the pin runs FillLine), honeycomb (5), gyroid (2). **`Support/TreeSupport3D`** verified to the toolpaths: with the engine's rectilinear fillers in `generate_support_toolpaths` and the recording filler in the tree's own calls, as the pin's generator has them, the entities of all 442 support layers (4,899) are equal; every line of the test is asserted (15,404). A live caller is not written: the slicer maps tree supports to normal ones before `support/mod.rs` (`print_object.rs` 5333-5362), and `TreeSupport::generate` needs the faithful Print and PrintObject, an engine fill factory in `src` and the way back into the live support layers. **`ExPolygon`**: 29 names compared (80,000 results, 38 families), none differ; `contains` of a polyline and of polylines now go through the pin's `diff_pl` (774 / 578 / 870 of 3,000 had differed; no live caller). Not equal, reported: `ExPolygon::scale` rounds where the pin truncates (live, needs a gate), `projection_onto` of expolygons (126 of 2,000). All seven live sites of `Point::new_scale` were checked line by line: the pin calls `Point::new_scale` at each, so the rounding default is not the pin there; the gate stays off until that is scored. **`Layer`**: `has_compatible_layer_regions` compared key by key on a real Print (162 lines): `LAYER_COMPATIBLE_INITIAL_FLOW_RATIO` (Layer.cpp 197; a new region option `initial_layer_flow_ratio`) and `LAYER_PERIMETERS_SAME_MERGE_PATCHES` (208-230, 266-268; read side by side, no vector) are on, no fixture byte moves. The merge of a group's slices and the split back of the fill surfaces in `make_perimeters` are equal (400 lines). The grouping on a real Print with several regions is still not compared. Engine tests 2,547 to 2,548, none failing. Checklist 72.3 % to 72.4 % (by body 70.9 % to 71.5 %), verified 3,072 to 3,089. | `FILL_CONCENTRIC_PIN`, `FILL_MONOLINE_NO_OVERLAP`, `LAYER_COMPATIBLE_INITIAL_FLOW_RATIO`, `LAYER_PERIMETERS_SAME_MERGE_PATCHES` (all on) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,246, unchanged (same bytes) |
| R930 | Coordinator-only round (the workers' model hit its weekly usage limit). **`Point::new_scale`** truncates as the pin does (Point.hpp 183-187): `POINT_NEW_SCALE_PIN` is now a `faithful_gate`. All seven live call sites call `Point::new_scale` at the pin too (checked line by line in R929), and no fixture byte moves with it. **`BoundingBox::scale`** truncates likewise (`BOUNDING_BOX_SCALE_PIN`, now on; no fixture byte moves). Three in-file tests that asserted the old rounding now assert the pin's behaviour for the arm that is on (`geometry::point::tests::test_point_new_scale`; `gcode::print_extents` `test_extrusionentity_extents_path` and `g_code` `test_extrude_path_single_segment` now take the scaled point's own length). Left, in this order: the last 11 `make_fills` lines (`ipLine`, honeycomb, gyroid) and `make_ironing`; `ExPolygon::scale` truncation and `BoundingBox` size / contains on empty boxes, gated and scored; `make_perimeters` grouping on a multi-region Print; a live caller for organic TreeSupport3D. Engine tests 2,548, none failing. | `POINT_NEW_SCALE_PIN`, `BOUNDING_BOX_SCALE_PIN` (both now on) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,246, unchanged (same bytes) |
| R931 | Deadline round, four workers, none cut off (from this round the session runs on another model; the workers inherit it). **`Layer::make_fills`** equals the pin on all 252 lines and 758 entities of the 21 configurations, all required. `ipLine` runs FillLine through `Fill::fill_surface` (FillBase.cpp 99-113, FillLine.cpp 10-120) behind `FILL_LINE_PIN`; the port mapped it to the rectilinear filler, and its old FillLine body used millimetres where the pin offsets scaled units, a 1000 `SCALED_EPSILON` and rounding where the pin truncates. Gyroid takes `surface_fill.params.spacing` (Fill.cpp 844), the flow spacing at the object's layer height, not the surface's own flow (`FILL_GYROID_SPACING_PIN`; 3.8 % apart at 0.5 x 0.32). Honeycomb runs `FillHoneycomb` through `Fill::fill_surface` with the FillParams of Fill.cpp 789-797 (`FILL_HONEYCOMB_PIN`); the port used a helper with density 0.2 and no connection. No fixture prints any of the three. **Geometry**: `MultiPoint::scale` / `ExPolygon::scale` truncate as the pin (MultiPoint.cpp 6-19; `EXPOLYGON_SCALE_PIN`, no live caller); `BoundingBox` size and contains read min and max of an undefined box as the pin does (BoundingBox.cpp 176-180, BoundingBox.hpp 51-57; `BOUNDING_BOX_DEFINED_PIN`, with zero corners for an empty box, BoundingBox.hpp 20 and 37), and the two-point and points constructors define a box only with a positive area (BoundingBox.hpp 21-22, 88-102; `BOUNDING_BOX_FROM_POINTS_PIN`). `projection_onto` of expolygons is equal (2,000 of 2,000; each ring's closing edge). `remove_collinear` measures with `Line::distance_to` in double (89 of 3,000 had differed); `Polygon::point_projection` fuses `pt0 + t*v1` (`POLYGON_POINT_PROJECTION_FMA`, live, 1 of 3,000 had differed). **`Layer::make_perimeters`** grouping compared on a real Print with modifier volumes (8 cases, 80 layers, 500 regions, 190 merged into a shared pass): which regions share a pass, the walls, thin fills, fill_expolygons and fill_no_overlap are equal in every region; the number of top-level entities differs in 188 (the live path flattens the per-island collections of PerimeterGenerator.cpp 1342, 1838; reported). `gradient_volume_id` is on `PrintRegion` and compared in the grouping (Layer.cpp 264-265, `LAYER_PERIMETERS_GRADIENT_VOLUME_ID`; nothing sets it yet). The live app path skips modifier volumes (app_slice.rs), and `wall_filament` is not read by `PrintRegionConfig::set_deserialize`. **TreeSupport3D**: an engine `SupportFillFactory` in `src`, the live layers into the faithful PrintObject and the support layers back into live layers, all checked by the 15,404-line test; the live caller waits on a faithful `Print::apply` (PrintApply.cpp is unported). `merge_influence_areas` uses `tbb::this_task_arena::max_concurrency()` (TreeSupport3D.cpp 2380): 16 here, as the Rust default. Engine tests 2,548 to 2,549, none failing. Checklist 72.4 %, unchanged (by body 71.5 % to 71.6 %), verified 3,089 to 3,098. | `FILL_LINE_PIN`, `FILL_GYROID_SPACING_PIN`, `FILL_HONEYCOMB_PIN`, `EXPOLYGON_SCALE_PIN`, `BOUNDING_BOX_DEFINED_PIN`, `BOUNDING_BOX_FROM_POINTS_PIN`, `POLYGON_POINT_PROJECTION_FMA`, `LAYER_PERIMETERS_GRADIENT_VOLUME_ID` (all on) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,246, unchanged (same bytes) |
| R932 | Deadline round, four workers, none cut off. **Majora +140 in order**: `FillHoneycomb`'s `min_spacing` and the gyroid shrink delta take `scale_` as the pin does, a division by `SCALING_FACTOR` in float (FillHoneycomb.cpp 22, FillBase.cpp 102), not a multiplication by 1e5 (`FILL_SCALE_DIV_PIN`). **`Layer::make_ironing`** ported under its C++ name in `fill/fill.rs` (Fill.cpp 983-1250: `IroningParams` and its order, the region selection, the libc++ sort, the filler swap, the ironing areas through ClipperLib, the flow) and verified: 88 of 88 lines, 92 entities, 11 configurations; the live ironing does not go through it yet (`PrintObject::ironing` uses `gcode/ironing.rs`; no fixture irons). The polylines arm of `FillConcentric` (FillConcentric.cpp 22-39: float division, ClipperLib miter `offset2_ex`, `union_pt_chained_outside_in`; the Clipper2 round offset stopped after one loop) behind `FILL_CONCENTRIC_LOOPS_PIN`. **Geometry**: `BoundingBox3Base` verified (165,002 calls; `radius` as clang fuses the sum of squares, `BOUNDING_BOX3_PIN`); the rest of Polygon verified (54,000 calls; `densify` rounds with lrint and `get_extents_rotated` follows MultiPoint.cpp 441-465, `POLYGON_REST_PIN`); `Polygon::simplify` still differs in the final `SimplifyPolygons` (reported). **Perimeters**: one collection of walls per island as the pin keeps them (PerimeterGenerator.cpp 1340-1342, 1837-1838), recorded beside the flat list the export reads (`LAYER_REGION_PERIMETER_ISLANDS`): 492 process cases and 500 regions of the grouping test equal (471 and 188 had differed); the export does not place them by the collection's first point yet (GCode.cpp 5469-5527). `wall_filament` is read by `PrintRegionConfig::set_deserialize` behind `REGION_CONFIG_WALL_FILAMENT` (opt-in: Majora's `wall_filament 0` is filled from the object's extruder by `Print::apply` at the pin, which the live path does not run). **TreeSupport3D**: `assemble_faithful_print` (PrintApply.cpp 1290-2331 cut down to a fresh Print; moved from the tests' helper, so every support test checks it), `get_bed_shape_with_excluded_area` (PrintConfig.cpp 11529-11558), `generate_live_tree_support` and a gated live caller (`TREE_SUPPORT_ORGANIC_PIN`, opt-in) with an engine test (a T-shape, 49 support layers with toolpaths). The slicer does not reach it yet: the live Print's Model is empty (app_slice.rs builds objects from the mesh). Engine tests 2,549 to 2,553, none failing. Checklist 72.4 %, unchanged (by body 71.6 % to 71.7 %), verified 3,098 to 3,132. | `FILL_SCALE_DIV_PIN`, `FILL_CONCENTRIC_LOOPS_PIN`, `BOUNDING_BOX3_PIN`, `POLYGON_REST_PIN`, `LAYER_REGION_PERIMETER_ISLANDS` (on); `REGION_CONFIG_WALL_FILAMENT`, `TREE_SUPPORT_ORGANIC_PIN` (opt-in, off) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,246 to 2,840,386 (+140) |
| R933 | Deadline round, four workers, none cut off. **Ironing on the live path through the pin's `Layer::make_ironing`** (PrintObject.cpp 1251-1265, `FILL_IRONING_LIVE_PIN`): on a 25.6 mm cube with top-surface ironing (`slicer-parity compare`, not a fixture) the in-order score goes from 14,402 to 14,751 lines (98.98 % to 99.03 %) and every G1 move of the pin's ironing section is equal; what is left there is the export (the `M1031` ironing markers, one feed rate in the wipe). No fixture irons. **`Polygon::simplify` / `polygons_simplify`** end in ClipperLib's `SimplifyPolygons` as the pin (`POLYGON_SIMPLIFY_CLIPPER_PIN`; the home-made union kept self-intersecting outputs): verified, with `is_approx_circle` on 475 true cases. **MultiPoint** verified (88,000 calls; `bounding_box` follows `construct<false>`, `concave_hull_2d` truncates Eigen's int norm, `area` is fused only past the 16-wide reduction clang vectorizes) and `MultiPoint3` ported and verified. `FillLine` connects lines parallel to an axis (its overlap test needed defined boxes) with the pin's tolerance (FillLine.hpp 41): 48 of 48 cases; the `dont_connect` arm of `fill_surface_by_multilines` was already equal (96 of 96). **Walls go to the lslice of their island collection's first point** as GCode.cpp 5469-5527 places them (`GCODE_PERIMETER_ISLAND_PLACEMENT`; no fixture wall lies elsewhere). **`wall_filament` 0** is clamped to the default extruder as `region_config_from_model_volume` does (PrintObject.cpp 3617-3625, 3803-3806; `REGION_CONFIG_FILAMENT_CLAMP`), so `REGION_CONFIG_WALL_FILAMENT` is now on with no byte moved. **Organic TreeSupport3D** now runs inside the live slicer behind the opt-in gate: a Model of the placed STL (Model.cpp 605-621, 1870, 1883, 3513) is handed to the Print and the pin's support step gives 61 support layers with toolpaths on a T-shaped test model, in the live frame; they do not reach the G-code yet, because the live export schedules object layers only (GCode.cpp `collect_layers_to_print` is not ported there). Engine tests 2,553 to 2,562, none failing. Checklist 72.4 % to 72.5 % (by body 71.7 % to 71.8 %), verified 3,132 to 3,155. | `FILL_IRONING_LIVE_PIN`, `POLYGON_SIMPLIFY_CLIPPER_PIN`, `GCODE_PERIMETER_ISLAND_PLACEMENT`, `REGION_CONFIG_FILAMENT_CLAMP`, `REGION_CONFIG_WALL_FILAMENT` (on); `TREE_SUPPORT_ORGANIC_PIN` (opt-in, off) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,386, unchanged (same bytes) |
| R934 | Deadline round, four workers, none cut off. **Support layers reach the live G-code** for objects whose support step leaves toolpaths (today the opt-in organic path): `collect_layers_to_print` pairs object and support layers by print_z (GCode.cpp 1576-1766) and the export extrudes the paired support layer (GCode.cpp 5262; `GCODE_SUPPORT_LAYERS_PIN`; the Normal support step leaves `support_fills` empty and is scheduled as before). On a T-shaped organic job against `slicer_cli` 141 more lines match in order (6,787 to 6,928); what differs first is `extrude_support` (role labels, support filament, `M204 S500`, entity order). **Ironing export**: the `M1031 S1/S0` markers (GCode.cpp 7877-7878, 8060-8061; `GCODE_IRONING_MARKERS_PIN`) and the ironing speeds (7748-7751; `GCODE_IRONING_SPEED_PIN`; `ironing_speed` was not read by `PrintObjectConfig::set_deserialize`): the ironing cube goes from 14,751 to 14,820 of 14,900 lines in order, 357 of 359 ironing lines equal. **Tool ordering** reads the island collections as the pin casts them (ToolOrdering.cpp 943-951, 3985-3992; `TOOL_ORDERING_PERIMETER_ISLANDS`; no live job reaches it). **Point and Line** under their C++ names, verified: `cross2`, `perp`, `angle`, `unscale`, `has_reflection` (Eigen's 4x4 determinant), `get_base`, `is_approx`, `int128::orient` / `cross` (280,000 + 112,000 calls); `line_alg`, `Line3`, `Linef3`, `Line3float`, `transform` (78,000 calls). `LayerRegion::make_perimeters` overload (LayerRegion.cpp 131-206), `generate_region_perimeters` (Layer.cpp 284-361) and `has_first_band_source` ported, not yet verified or live. `generate_sparse_infill_polylines_for_anchoring` takes the multiline path for Triangles / Stars / Cubic and keeps a single line as is (Fill.cpp 869-967; `FILL_ANCHOR_MULTILINES_PIN`, `FILL_ANCHOR_ONE_LINE_PIN`; no vector yet). `its_convex_hull` drops dead faces as it goes (same output, 60 cases); the hull is still not robust on a Benchy-size mesh, so a Model of a large mesh cannot be built yet. Engine tests 2,562 to 2,570, none failing. Checklist 72.5 % to 73.0 % (by body 71.8 %, unchanged), verified 3,155 to 3,207. | `GCODE_SUPPORT_LAYERS_PIN`, `GCODE_IRONING_MARKERS_PIN`, `GCODE_IRONING_SPEED_PIN`, `TOOL_ORDERING_PERIMETER_ISLANDS`, `FILL_ANCHOR_MULTILINES_PIN`, `FILL_ANCHOR_ONE_LINE_PIN` (all on) | 187,447, unchanged (same bytes) | 240,669, unchanged (same bytes) | 2,840,386, unchanged (same bytes) |
| R935 | Deadline round, four workers, none cut off. **All three fixtures up in order** (+1, +2, +10): the last retraction's wipe writes its feed rate without the `;_WIPE` marker and the end sequence goes to the file after the last layer has been through cooling (GCode.cpp 497-498, 3548-3598, 8498-8530; `GCODE_LAST_WIPE_PIN`), and the first layer takes no short-travel acceleration (GCode.cpp 8272-8283; `GCODE_SHORT_TRAVEL_FIRST_LAYER_PIN`). Verbatim lines go down by 1 and 2 on the Benchys: the last layer's cooling no longer counts the end wipe, so its feed rate moves (F1570 to F1564) and neither value is the oracle's F1497 (a layer-time difference). **`GCode::extrude_support`** as the pin (GCode.cpp 7011-7083: role names on a role change, `_extrude`'s acceleration, the support speeds, chaining from the pin's last position; `GCODE_EXTRUDE_SUPPORT_PIN`): on the organic T-shape job against `slicer_cli` (opt-in path) the in-order score goes from 6,928 to 19,507 of 23,552 lines, the Support and interface feature counts equal (59 / 2). **`ExtrusionPath::total_volume`** multiplies by `SCALING_FACTOR` as `unscale` does (ExtrusionEntity.hpp 348; `EXTRUSION_ENTITY_PIN`; an ulp in 45 % of cases). **Verified**: ExtrusionEntity and ExtrusionEntityCollection (20,138 calls), the ExPolygon free functions (9,375 calls), `Layer::simplify_*` (support collections and wall / infill paths, arc fitting included), `Layer::make_perimeters` with adaptive merge patches (`generate_region_perimeters`, `has_first_band_source`, 600 regions; wired behind `LAYER_GENERATE_REGION_PERIMETERS` and `LAYER_FIRST_BAND_SOURCE`, unreachable until `compute_adaptive_merge_groups` is ported: no fixture uses several nozzle diameters), `generate_sparse_infill_polylines_for_anchoring` (56 of 56 layers). Findings: the port pushes flat paths where `extrusion_entities_append_paths_with_wipe` builds multipaths (the wipe before ironing is 1 move where the pin has 3); the convex hull still needs a tolerance. Engine tests 2,570 to 2,581, none failing. Checklist 73.0 % to 73.3 % (by body 71.8 % to 72.1 %), verified 3,207 to 3,274. | `GCODE_LAST_WIPE_PIN`, `GCODE_SHORT_TRAVEL_FIRST_LAYER_PIN`, `GCODE_EXTRUDE_SUPPORT_PIN`, `EXTRUSION_ENTITY_PIN`, `LAYER_GENERATE_REGION_PERIMETERS`, `LAYER_FIRST_BAND_SOURCE` (all on) | 187,447 to 187,448 (+1) | 240,669 to 240,671 (+2) | 2,840,386 to 2,840,396 (+10) |
| R936 | Deadline round on the fixture difference itself, four workers, none cut off. **Seams: Eigen's `normalized()` leaves a zero vector unchanged; nalgebra's `normalize()` returns NaN** (SeamPlacer.cpp 881, 1608-1610; `SEAM_EIGEN_NORMALIZED`). Where a seam candidate's previous candidate sits at the same position, the port's concave-corner test gave NaN, the seam point fell to the frame origin and `split_at` started the loop at the far vertex (Benchy classic's cabin, layers 143-163; the same class in Benchy arachne and Majora). Benchy classic +668, arachne +158, Majora +7,852. **The wipe after a multipath**: `extrusion_entities_append_paths_with_wipe` builds one ExtrusionMultiPath per run of lines joined by connectors (ExtrusionEntity.hpp 671-724; `EXTRUSION_PATHS_WITH_WIPE_PIN`, verified on 400 cases), so the wipe follows the connectors back as `extrude_multi_path` does (GCode.cpp 6884-6909): Benchy classic +164, arachne +36. Support travels inside a support island do not retract (GCode.cpp 8453-8462; `GCODE_SUPPORT_ISLANDS_PIN`, opt-in organic path). The cooling buffer's sort, sums, G4 parse and move lengths as the pin (`COOLING_LAYER_TIME_PIN`, `COOLING_LENGTH_PIN`; no byte moved); the estimator and M73 reproduce the oracle's file from its own G-code, so those lines differ only where the geometry does. `plan_monotonic_route` ported and verified (200 cases). Classes left, with counts, in the workers' notes: the top surface's gap fills not interleaved with its lines (Benchy classic about 413 lines), a loop's first path labelled Overhang wall (about 600 lines over the three), the cooling buffer's input markers, a 1 um fill boundary (the safety offset of Fill.cpp 837). Engine tests 2,581 to 2,587, none failing. Checklist 73.3 % to 73.4 % (by body 72.1 %), verified 3,274 to 3,275. | `SEAM_EIGEN_NORMALIZED`, `EXTRUSION_PATHS_WITH_WIPE_PIN`, `PATHS_WITH_WIPE_SCALED_PIN`, `GCODE_SUPPORT_ISLANDS_PIN`, `COOLING_LAYER_TIME_PIN`, `COOLING_LENGTH_PIN` (all on) | 187,448 to 188,261 (+813) | 240,671 to 240,865 (+194) | 2,840,396 to 2,848,248 (+7,852) |
| R937 | Deadline round on the fixture difference, four workers, none cut off. **The top surface's gap fills go through the monotonic route** (FillRectilinear.cpp 3641-3753: lines per no-overlap island, the gaps of each surface, `plan_monotonic_route` and `append_monotonic_route` into one no-sort collection per surface; `FILL_MONOTONIC_ROUTE_PIN`; `append_monotonic_route` verified on 200 cases, its width tolerance was 5e-7 where the pin's `float(scale_(0.05))` is 5,000) and the no-overlap area is intersected per surface with the safety offset (Fill.cpp 837; `FILL_NO_OVERLAP_SAFETY_PIN`): Benchy classic +1,820, arachne +687; Gap infill 96.6 % to 99.8 %, Top surface 94.1 % to 99.8 %. **A loop's seam is chosen from where the nozzle was before the travel** (GCode.cpp 6667-6680; `GCODE_LOOP_SEAM_PRE_TRAVEL`): Majora +7,403. **The feature tag is written per path against one persistent last role** after the seam split (GCode.cpp 6667-6684, 7880-7884; `GCODE_LOOP_ROLE_PIN`): a loop's first path is no longer labelled Overhang wall (+8, +211, +581). **Cooling**: the cooling node ids are recorded per island collection (Layer.cpp 551-571; `COOLING_NODE_ISLAND_PIN`, +38 / +3) and a path on its own writes the overhang fan markers (GCode.cpp 7914-7922, 8071-8080; `GCODE_COOLING_MARKERS_PIN`, +72 / +92). **Seam placer and curves**: the fused products of the penalties, the gauss denominator, the visibility sum and the curve fit (SeamPlacer.cpp 60, 321, 708-709, 745-746, 1050-1094, 1335; Curves.hpp 79, 148, 153), float `tan` at 45 degrees, `unscale` as a multiplication, the region filter of `find_next_seam_in_layer` (SeamPlacer.cpp 1135); verbatim moves by a few lines, in order not lower. Engine tests 2,587 to 2,593, none failing. Checklist 73.4 %, verified 3,275 (`append_monotonic_route` is a static function the checklist does not list). | `FILL_MONOTONIC_ROUTE_PIN`, `FILL_NO_OVERLAP_SAFETY_PIN`, `GCODE_LOOP_SEAM_PRE_TRAVEL`, `GCODE_LOOP_ROLE_PIN`, `COOLING_NODE_ISLAND_PIN`, `GCODE_COOLING_MARKERS_PIN`, `SEAM_PENALTY_FMA`, `SEAM_OVERHANG_FMA`, `SEAM_VISIBILITY_FMA`, `SEAM_UNSCALE_MUL`, `SEAM_REGION_ID`, `CURVES_FMA` (all on) | 188,261 to 190,197 (+1,936) | 240,865 to 241,857 (+992) | 2,848,248 to 2,856,232 (+7,984) |
| R938 | Deadline round on the fixture difference, four workers, none cut off. **Elephant-foot compensation of layer 0 as the pin calls it**: the ExPolygons overload, which simplifies first (`ExPolygon::simplify(SCALED_EPSILON)`: Douglas-Peucker, `simplify_polygons` with pftNonZero, `union_ex`), with `unscale<double>(float(scale_(efc)))` (PrintObjectSlice.cpp 2276-2279, 2309-2312; ElephantFootCompensation.cpp 623-640; `L0_EFC_EXPOLYGONS`, `EFC_SIMPLIFY_PIN`, `EFC_WIDTH_F32`): Benchy classic's layer-1 walls and layer-0 bottom surface now equal the pin's, Benchy arachne Outer wall 77 to 26 unmatched lines; +19 / +73 / +461 in order. The tower's post-processor restarts from the tool change's start position (GCode.cpp 1457-1459; `TOWER_XFORM_TC_START_POS`): Majora's prime-tower moves now equal the pin's as a multiset. The expoly whose islands lay no line routes its gaps as the pin (`FILL_ROUTE_NO_LINES_PIN`; no fixture reaches it); `ThickPolyline::reverse` reverses the widths (`THICK_POLYLINE_REVERSE_PIN`). **Verified**: arc fitting and Circle / ArcSegment (`do_arc_fitting_and_simplify` on 1,500 polylines, 1,169 arcs; the I/J last-digit lines of Majora come from polyline geometry upstream, not from the fitter); the curve kernels in float (9,000 cases; `CURVES_KERNEL_F32` stays opt-in: arachne -2). The fit's `fullPivHouseholderQr` is what still differs (200 of 200 fits). **`split_and_mapping_speed` breaks where the port returned** (GCode.cpp 7254-7258, so the paths pushed back get `final_v`, 7352-7355): Benchy classic +115, arachne +870, Majora -3 in order, so `SPLIT_MAPPING_SPEED_BREAK_PIN` is opt-in until the counterpart of Majora's three lines is found. Engine tests 2,593 to 2,597, none failing. Checklist 73.4 % (by body 72.1 %), verified 3,275 to 3,287. | `L0_EFC_EXPOLYGONS`, `EFC_SIMPLIFY_PIN`, `EFC_WIDTH_F32`, `TOWER_XFORM_TC_START_POS`, `FILL_ROUTE_NO_LINES_PIN`, `THICK_POLYLINE_REVERSE_PIN` (on); `SPLIT_MAPPING_SPEED_BREAK_PIN`, `CURVES_KERNEL_F32` (opt-in, off) | 190,197 to 190,216 (+19) | 241,857 to 241,930 (+73) | 2,856,232 to 2,856,694 (+462) |
| R939 | Deadline round on the fixture difference, four workers (one lost its connection after finishing its work; its notes and tree were complete). **The seam of a bucket's first loop is placed once**, from the position before the bucket-start travel (GCode.cpp 5512-5530, 6667-6680; `GCODE_BUCKET_SEAM_ONCE`): the 17 Majora purges followed by a second retract, travel and lift before the inner wall now equal the pin's, +810 on Majora. With it Majora no longer drops under `SPLIT_MAPPING_SPEED_BREAK_PIN` (R938's -3 was one M73 line placed by 48 s of time estimate), so that gate is now on: Benchy classic +115, arachne +870. **The config block as GCode.cpp writes it** (GCode.cpp 2686-2723, 6410-6430: every key of the full config, sorted, banned host keys and nil options left out, the flush matrix times its multiplier) and the header's Legal Notice, `support_material_on_wipe_tower` and filament arrays (2628-2681; `GCODE_CONFIG_BLOCK_PIN`): +94 / +94 / +99; what is left there comes from the front end (bed temperatures, `master_extruder_id`, the variant resizes). The anchoring gyroid uses the fill's spacing and `float(scale_())` (Fill.cpp 968, FillBase.cpp 102; `FILL_ANCHOR_GYROID_SPACING_PIN`): Majora +20. Layer 0's merged elephant-foot step through the verified `Layer::merged` (PrintObjectSlice.cpp 2360-2362; `L0_EFC_MERGED_PIN`, same bytes). Findings: Majora's remaining wall groups lie in the colour-penetration bands (`mmu_segmentation_top_and_bottom_layers`), its L187 bridge angle in `determine_bridging_angle`, its L7 floating shell in `discover_vertical_shells`; the wipe's last E digit is upstream geometry. Engine tests 2,597 to 2,598, none failing. Checklist unchanged at 73.4 % (by body 72.1 %), verified 3,287. | `GCODE_BUCKET_SEAM_ONCE`, `SPLIT_MAPPING_SPEED_BREAK_PIN` (now on), `GCODE_CONFIG_BLOCK_PIN`, `FILL_ANCHOR_GYROID_SPACING_PIN`, `L0_EFC_MERGED_PIN` (on) | 190,216 to 190,425 (+209) | 241,930 to 242,894 (+964) | 2,856,694 to 2,857,623 (+929) |
| R940 | Deadline round on the fixture difference, four workers. **Majora's segmentation by painting compared stage by stage with the pin's own Print** (a twin tool that loads the 3MF with its paint and the oracle's config): input slices, painted submeshes and transformed vertices bit-identical, the segmentation equal on layers 0-75, so the bottom band's walls (layers 1-3) differ downstream of it, in the live tier-1 `apply_mm_segmentation`; the first segmentation difference (layer 76) comes from the slab loops' chaining. The minimum area as the pin computes it, `sqr(scale_(0.1f))` (MultiMaterialSegmentation.cpp 1436-1437, 2195; `MMS_MIN_AREA_PIN`, same bytes). **The first tool change's `travel_point_1..3`** from `get_path_of_change_filament` over the objects' bounding boxes (GCode.cpp 172-174, 1037-1042, 3266-3274; `GCODE_TRAVEL_POINTS_PIN`): Majora +3. The time estimate replayed over the oracle's G-code gives its header and every M73 line, so the 44 s left are slicing differences in layers 200-480. **The bridging angle as PrintObject.cpp 3081-3160 computes it** (`scaled<coord_t>(2.0)`, float steps, truncated sample points, exact angle keys, inclusive windows, fused accumulation; `BRIDGING_ANGLE_PIN`): Majora +2, verified on 400 synthetic cases and Majora's two L187 cases (the L187 angle comes from its inputs). The anchoring gyroid verified (80 of 80 lines against Fill.cpp). The config block takes the front end's values (main.cpp 1355-1366, 9807-9814, 9944-9950; Config.cpp 40-48, 1114-1123; `GCODE_CONFIG_FRONT_END_PIN`, `FRONT_END_MASTER_EXTRUDER_CLAMP_PIN`, `PROFILE_AUX_FAN_FALLBACK_PIN`): +4 / +4 / +2, and one `append_full_config` is left. Engine tests 2,598 to 2,603, front end 9 to 11, none failing. Checklist unchanged at 73.4 % (by body 72.1 %), verified 3,287. | `GCODE_TRAVEL_POINTS_PIN`, `BRIDGING_ANGLE_PIN`, `MMS_MIN_AREA_PIN`, `GCODE_CONFIG_FRONT_END_PIN`, `FRONT_END_MASTER_EXTRUDER_CLAMP_PIN`, `PROFILE_AUX_FAN_FALLBACK_PIN` (on) | 190,425 to 190,429 (+4) | 242,894 to 242,898 (+4) | 2,857,623 to 2,857,630 (+7) |
| R941 | Deadline round on the fixture difference, four workers; two lost their connection (one at its start with nothing in the tree, one after its fix, which the round check scored). **Majora L7's narrow Floating vertical shell now equals the pin's**: `discover_vertical_shells` compares counts of Polygons, contours and holes (PrintObject.cpp 2603-2628; `VSHELL_REG_RING_COUNT`), found with a twin tool that runs the pin's own Print on Majora step by step through `prepare_infill`. **The tower exit's wipe as the pin writes it**: `append_tcr` sets the extrude acceleration before leaving the tower (GCode.cpp 1353, 3818-3825; `GCODE_TCR_EXTRUDE_ACCEL_PIN`) and the wipe speed is the current or `travel_speed x wipe_speed` (GCode.cpp 447-449, 498; `GCODE_WIPE_SPEED_PIN`): every wipe's speed and acceleration lines now match the oracle's counts. Majora +83 in all. Majora's region slices after `slice()` equal the pin's on layers 0-12 (52 of 4,031 layer-regions differ, first at 92), so the bottom band's walls come from Arachne on equal slices; the L187 bridge angle traces to that layer's region slices. The slab loops chain as libc++'s `std::sort` orders ties (TriangleMeshSlicer.cpp 1079-1080, 1174, 1202; `TMS_CHAIN_LIBCXX_SORT`, opt-in: Majora -104 until the segmentation agrees from layer 92). **Verified**: `slice_mesh_slabs`, `make_slab_loops`, `chain_lines_by_triangle_connectivity` (48 meshes, 2,320 layers) and `Wipe::wipe`. Engine tests 2,603 to 2,605, none failing. Checklist 73.4 % (by body 72.1 to 72.3 %), verified 3,287 to 3,291. | `VSHELL_REG_RING_COUNT`, `GCODE_TCR_EXTRUDE_ACCEL_PIN`, `GCODE_WIPE_SPEED_PIN` (on); `TMS_CHAIN_LIBCXX_SORT` (opt-in, off) | 190,429 (same bytes) | 242,898 (same bytes) | 2,857,630 to 2,857,713 (+83) |
| R942 | Deadline round on the fixture difference, four workers, none cut off. **Majora's segmentation by painting and its region slices now equal the pin's on every layer** against a single-thread twin of the pin's Print, with the slab tie order of `TMS_CHAIN_LIBCXX_SORT` (still opt-in: -104 against the multi-threaded oracle). Four causes: painted lines sorted with libc++'s `std::sort` tie order (MultiMaterialSegmentation.cpp 704; `MMS_PAINTED_LIBCXX_SORT`), their end points rounded as `Point(double, double)` (lrint, 2360; `MMS_PAINT_LRINT`), the negative volumes sliced by the segmentation itself with default parameters (2226-2241; `MMS_NEG_SLICES_PIN`), the layer-range keys in float (2328-2331; `MMS_LAYER_RANGE_F32`): Majora +912. `discover_vertical_shells` takes Clipper's raw paths for `diff(polygonsInternal, holes)` and the regularization deltas in float (PrintObject.cpp 2574-2600; `VSHELL_DIH_PATHS`, `VSHELL_REG_DELTA_F32`, same bytes; Majora L23 equal at every `prepare_infill` stage). **The config block from the settings before the filament patch, with short vectors padded to the extruder count and Print::apply's reduction to the printer's extruders** (GCode.cpp 2686-2720; main.cpp 1620-1667, 9807-9935; PrintApply.cpp 1437-1453; `CONFIG_BLOCK_UNPATCHED_SETTINGS`, `GCODE_CONFIG_FRONT_END_PAD_PIN`, `GCODE_CONFIG_PRINT_APPLY_EXTRUDERS_PIN`): every Benchy block key now equals the pin's, Majora 16 left (per-filament); +4 / +4 / +81. Island, object and extruder order is not a class (every differing layer differs in geometry). `GCode`'s constructor starts from `FullPrintConfig`'s defaults (GCode.hpp 544). **Verified**: `GCode::apply_print_config`, the constructor's defaults and the wipe with retraction. Engine tests 2,605 to 2,607, none failing. Checklist 73.4 % (by body 72.3 %), verified 3,291 to 3,292. | `MMS_PAINTED_LIBCXX_SORT`, `MMS_PAINT_LRINT`, `MMS_NEG_SLICES_PIN`, `MMS_LAYER_RANGE_F32`, `VSHELL_DIH_PATHS`, `VSHELL_REG_DELTA_F32`, `CONFIG_BLOCK_UNPATCHED_SETTINGS`, `GCODE_CONFIG_FRONT_END_PAD_PIN`, `GCODE_CONFIG_PRINT_APPLY_EXTRUDERS_PIN` (on) | 190,429 to 190,433 (+4) | 242,898 to 242,902 (+4) | 2,857,713 to 2,858,706 (+993) |
| R943 | Deadline round on the fixture difference, four workers, none cut off. **Majora's config block now equals the pin's line for line, and its header lists the used filaments** (`; filament: 1,2,...,8`): the per-filament resize and alignment of the front end (main.cpp 974-985, 1685-1808), Print::apply's filament reduction (PrintApply.cpp 1455-1483; PrintConfig.cpp 9996-10191), `filament_map_2` (Print.cpp 3266-3285), the nozzle map (Print.cpp 3258-3261) and `get_slice_used_filaments` (GCode.cpp 2646-2655); `GCODE_CONFIG_FRONT_END_ALIGN_PIN`, `GCODE_CONFIG_PRINT_APPLY_FILAMENTS_PIN`, `GCODE_CONFIG_FILAMENT_MAP_2_PIN`, `GCODE_CONFIG_NOZZLE_MAP_PIN`, `HEADER_USED_FILAMENTS_PIN`: Majora +17. **The oracle is not deterministic**: two runs of `slicer_cli` on Majora differ by 11,452 diff lines from layer 0, because the segmentation's slab lines are appended in thread-arrival order (TriangleMeshSlicer.cpp 943-976, 621-622); `TMS_CHAIN_LIBCXX_SORT` stays opt-in for that reason. The seam's `angle()` with the fused cross product and the points-tree query in float (SeamPlacer.hpp 32-39, SeamPlacer.cpp 1580; `SEAM_ANGLE_CROSS_FMA`, `SEAM_QUERY_UNSCALED_F32`) and the Arachne inner contour unioned even-odd (WallToolPaths.cpp 767-768; `ARACHNE_INNER_CONTOUR_EVENODD`), all same bytes; the remaining seam starts trace to Arachne geometry, L110's infill area to SkeletalTrapezoidation nodes 1 unit off. **Verified**: `post_process_painted_lines`, `filter_painted_lines`, `colorize_contours`, `colorize_contour`, `colorize_line`, `filter_colorized_polygon` (2,000 cases, 32,091 painted lines), `update_values_to_printer_extruders` and `update_values_to_printer_extruders_for_multiple_filaments`. Engine tests 2,607 to 2,613, none failing. Checklist 73.4 % (by body 72.3 %), verified 3,292 to 3,300. | `GCODE_CONFIG_FRONT_END_ALIGN_PIN`, `GCODE_CONFIG_PRINT_APPLY_FILAMENTS_PIN`, `GCODE_CONFIG_FILAMENT_MAP_2_PIN`, `GCODE_CONFIG_NOZZLE_MAP_PIN`, `HEADER_USED_FILAMENTS_PIN`, `SEAM_ANGLE_CROSS_FMA`, `SEAM_QUERY_UNSCALED_F32`, `ARACHNE_INNER_CONTOUR_EVENODD` (on) | 190,433 (same bytes) | 242,902 (same bytes) | 2,858,706 to 2,858,723 (+17) |
| R944 | Deadline round, four workers; workers B and D were stopped mid-run by the user, their work was complete (B) or left compiling with probes (D). **The H2D job (Majora on two nozzles) now groups and orders filaments as the pin does**: the filament map equals the C++ (`1,2,2,1,2,2,2,1`) and the per-layer tool changes differ on 0 of 983 layers (was 863), through ToolOrdering.cpp 3510-3548 and 2844-2873 on the live config (`H2D_GROUP_ORDER`): H2D 63.61 % to 94.47 % in order against the C++ (the regular fixtures have one nozzle and are unchanged). `Line::intersection` wraps as the pin's int64 math and fuses its cross products (Line.hpp 127-137, Point.hpp 86-89; `LINE_INTERSECTION_WRAP_PIN`, `LINE_INTERSECTION_FMA_PIN`); the segmentation's asserts are off as in the pin's release build (`MMS_NDEBUG_ASSERTS_PIN`) and `clip_finite_voronoi_edge` keeps the low 32 bits of an out-of-range coordinate (coord_t is int32 at the pin, libslic3r.h 38-40; `MMS_CLIP_EDGE_I32_PIN`). The engine reads the front end's padded, clamped, aligned and reduced settings (main.cpp 9807-9950, 11128, 1740-1946; PrintApply.cpp 1437-1483; five `ENGINE_*` gates), the flush matrix is reshaped as main.cpp 1809-1946 (`GCODE_CONFIG_FRONT_END_FLUSH_RESHAPE_PIN`), and Arachne's beading interpolation is fused as the pin (SkeletalTrapezoidation.cpp 1766-1768; `ARACHNE_INTERPOLATE_FMA`): all same bytes. The reversed open Arachne paths are oracle noise (two runs of `slicer_cli` differ by exactly those paths); L110's infill area traced to 2 Voronoi nodes per call right after `constructFromPolygons`. **Verified**: `build_graph`, `remove_multiple_edges_in_vertices`, `MMU_Graph::remove_nodes_with_one_arc`, `extract_colored_segments` (1,704 graphs), `merge_segmented_layers` (600 cases), `update_filament_config_values_for_multiple_extruders`. Engine tests 2,613 to 2,618, none failing. Checklist 73.4 % to 73.5 % (by body 72.3 % to 72.6 %), verified 3,300 to 3,306. | `H2D_GROUP_ORDER`, `LINE_INTERSECTION_WRAP_PIN`, `LINE_INTERSECTION_FMA_PIN`, `MMS_NDEBUG_ASSERTS_PIN`, `MMS_CLIP_EDGE_I32_PIN`, `ENGINE_FRONT_END_PAD_PIN`, `ENGINE_FRONT_END_CLAMP_PIN`, `ENGINE_FRONT_END_ALIGN_PIN`, `ENGINE_PRINT_APPLY_EXTRUDERS_PIN`, `ENGINE_PRINT_APPLY_FILAMENTS_PIN`, `GCODE_CONFIG_FRONT_END_FLUSH_RESHAPE_PIN`, `ARACHNE_INTERPOLATE_FMA` (on) | 190,433 (same bytes) | 242,902 (same bytes) | 2,858,723 (same bytes) |
| R945 | Deadline round, four workers; all four lost their connection at 15:45 and were resumed to finish. **Majora layer 110 solved**: `wall_transition_angle` is a float, so the pin converts it with the float `deg2rad` (WallToolPaths.hpp 29, WallToolPaths.cpp 455, Geometry.hpp 295), which moved one parabola's marking end by a unit; with it and the float bound of a straight edge's discretization (SkeletalTrapezoidation.cpp 267-269) layer 110's Arachne dumps equal the pin twin (`ARACHNE_TRANSITION_ANGLE_F32`, `ARACHNE_DISCRETIZE_BOUND_F32`, `ARACHNE_PARABOLA_EIGEN`): Majora +18. **The H2D job (Majora on two nozzles) goes from 94.47 % to 97.50 % in order**: the timelapse template variables (GCode.cpp 4773-4778), the filament maps written back into the config as ToolOrdering.cpp 3601-3614 does, the retracted length per extruder slot (GCode.cpp 982, GCodeWriter.cpp 957-969, Extruder.cpp), and the pin's tower driver for two extruders (Print.cpp 4213-4214; prime tower 84.6 % to 98.6 %) (`TIMELAPSE_INLINE_PHOTO_VAR`, `H2D_FILAMENT_MAPS_TO_CONFIG`, `TOOLCHANGE_SHARE_RETRACTED`, `H2D_CPP_TOWER`). The live segmentation calls the C++-named `mmu_segmentation_top_and_bottom_layers` (MultiMaterialSegmentation.cpp 1356-1636; `MMS_TOP_BOTTOM_PIN`) and `is_point_closer_to_beginning_of_line` takes its differences in int32 (`MMS_POINT_CLOSER_I32_PIN`), same bytes. Overloads renamed to their C++ names as traits (`interpolate`, `filterCentral`, `filterNoncentralRegions`, `propagateBeadingsDownward`, `project_mesh`, `slice_make_lines`, `colored_points_to_polygon`, `vertex_equal_to_point`). **Verified**: `transform_mesh_vertices_for_slicing`, `is_identity`, `project_mesh` (100 cases), `mmu_segmentation_top_and_bottom_layers` (twin over Majora), `Print::update_filament_maps_to_config`, `Print::update_to_config_by_nozzle_group_result`, `Print::resolve_manual_nozzle_map` (14 scenarios), `SkeletalTrapezoidation::interpolate`, `VoronoiUtils::discretize_parabola` (1,501 cases). `cut_mesh` equals the pin outside its caps (earcut vs glu-libtess). Engine tests 2,618 to 2,624, none failing. Checklist 73.5 % to 73.6 % (by body 72.6 % to 73.0 %), verified 3,306 to 3,318. | `ARACHNE_TRANSITION_ANGLE_F32`, `ARACHNE_DISCRETIZE_BOUND_F32`, `ARACHNE_PARABOLA_EIGEN`, `TIMELAPSE_INLINE_PHOTO_VAR`, `H2D_FILAMENT_MAPS_TO_CONFIG`, `TOOLCHANGE_SHARE_RETRACTED`, `H2D_CPP_TOWER`, `MMS_TOP_BOTTOM_PIN`, `MMS_POINT_CLOSER_I32_PIN` (on); `ARACHNE_COLINEAR_ANGLE_F32` (opt-in, not yet measured) | 190,433 (same bytes) | 242,902 (same in order; verbatim +14) | 2,858,723 to 2,858,741 (+18) |
| R946 | Deadline round, four workers. **Majora's Arachne walls equal the pin twin on layers 0-12**: `fixSelfIntersections` moves its point through a reference, so a move made for one segment is seen by the next (WallToolPaths.cpp 241-264, Line.hpp 41-68; `ARACHNE_FIXSELF_PIN`): Majora +113. The colinear-edge angle in float (WallToolPaths.cpp 406-407; `ARACHNE_COLINEAR_ANGLE_F32`) is now on, same bytes; the pin's unstable sort of the upward quad edges (SkeletalTrapezoidation.cpp 1488; `ARACHNE_UQM_LIBCXX_SORT`) completes layers 0-12 against the twin but stays opt-in: it loses 126 lines against the kept oracle, all on the first layer, where two runs of `slicer_cli` differ, and gains 233 against the second run. **The H2D job goes from 97.50 % to 97.56 % in order**: GCodeProcessor's pre-heating and pre-cooling pass (GCodeProcessor.cpp 571-1300, 6611-7202; `PROCESSOR_PRE_HEATING`: 1,787 lines, the pin's count) and the tower's nozzle-change ramming (GCode.cpp 755, 871-944; `TOWER_NOZZLE_CHANGE_CPP`). The H2D's two extra top layers are localized to the export loop: the pin skips a layer whose tools have no extruders (GCode.cpp 4961-4963). **Verified**: `slice_make_lines`, `slice_mesh`, `slice_mesh_ex`, `make_expolygons_simple`, `make_loops` (72 cases), the `PreCoolingInjector` (48 scenarios), `Print::sequential_print_clearance_valid`, `layered_print_cleareance_valid` (8 scenarios), PrintConfig's skirt, bed-shape and filament-index helpers (10 configurations), the Arachne outline preparation (`simplify`, `fixSelfIntersections`, `createLocToLineGrid`, `removeDegenerateVerts`, `removeColinearEdges`, `removeSmallAreas`; 501 cases). Engine tests 2,624 to 2,631, none failing. Checklist 73.6 % to 74.0 % (by body 73.0 % to 73.8 %), verified 3,318 to 3,359. | `ARACHNE_FIXSELF_PIN`, `ARACHNE_COLINEAR_ANGLE_F32`, `PROCESSOR_PRE_HEATING`, `TOWER_NOZZLE_CHANGE_CPP` (on); `ARACHNE_UQM_LIBCXX_SORT` (opt-in) | 190,433 (same bytes) | 242,902 (same bytes) | 2,858,741 to 2,858,854 (+113) |
| R947 | Deadline round, four workers. **The H2D job (Majora on two nozzles) goes from 97.56 % to 97.62 % in order**: a layer whose tools have no extruders is skipped as `GCode::process_layer` does, so the two empty top layers go and the end G-code takes the last printed layer's Z (GCode.cpp 4960-4963, 3607, 5009-5010; `PROCESS_LAYER_NO_EXTRUDERS_SKIP`; 983 layers, the pin's count); the live timelapse position from the all-layer branch of the picker (TimelapsePosPicker.cpp 9-30, 72-117, 258-358, 455-622; `TIMELAPSE_POS_PICKER_LIVE`) in place of a fixed X0 Y83; the blank line after `; EXECUTABLE_BLOCK_END` (GCode.cpp 3640; `EXECUTABLE_BLOCK_END_BLANK`; the reference ends with it, so every fixture gains that one line); the print's nozzle group handed to the export's GCodeProcessor (GCode.cpp 2193-2202, 2489; GCodeProcessor.cpp 6081-6114; `PROCESSOR_NOZZLE_GROUP_CONTEXT`; estimate 6d6h to 5d18h45m, the pin 5d18h42m). **glu-libtess is ported** (`src/glu_libtess`, one file per C file) and Tesselate.cpp triangulates through it (`GLU_LIBTESS_PIN`): the triangulations and both `cut_mesh` overloads, caps included, equal the pin; `is_narrow_expolygon` no longer scales its width twice (ExPolygon.cpp 462-475; `IS_NARROW_EXPOLYGON_PIN`). A validation refusal reads as `slicer_cli`'s, event line, sentence and exit code (main.cpp 465-484, 11539-11560; `FRONT_END_VALIDATE_REFUSAL_PIN`), line widths are checked in the pin's order (Print.cpp 1791-1800; `FRONT_END_VALIDATE_WIDTH_ORDER_PIN`), and an unmapped filament is on extruder 0 (PrintConfig.cpp 110-117; `EXTRUDER_INDEX_UNMAPPED_PIN`). The twin over Majora layers 13-1200 equals the port from WallToolPaths on. **Verified**: the six Tesselate triangulations (500 cases), `cut_mesh` (both overloads with caps), `to_unscaled_linesf`, `get_extents_rotated`, `is_narrow_expolygon`, `expolygons_match` (1,500 cases), `Print::validate` (20 cases), `constructFromPolygons`, `discretize`, `transferEdge`, `computePointCellRange`, `separatePointyQuadEndNodes` (152 polygon sets). Engine tests 2,631 to 2,638, front end 11 to 12, none failing. Checklist 74.0 % to 74.3 % (by body 73.8 % to 74.2 %), verified 3,359 to 3,377. | `PROCESS_LAYER_NO_EXTRUDERS_SKIP`, `TIMELAPSE_POS_PICKER_LIVE`, `EXECUTABLE_BLOCK_END_BLANK`, `PROCESSOR_NOZZLE_GROUP_CONTEXT`, `GLU_LIBTESS_PIN`, `IS_NARROW_EXPOLYGON_PIN`, `FRONT_END_VALIDATE_REFUSAL_PIN`, `FRONT_END_VALIDATE_WIDTH_ORDER_PIN`, `EXTRUDER_INDEX_UNMAPPED_PIN` (on) | 190,433 (same in order; one trailing blank line) | 242,902 (same in order; one trailing blank line) | 2,858,854 (same in order; one trailing blank line) |
| R948 | Four workers, resumed after a dropped connection. **The H2D job (Majora on two nozzles) goes from 97.62 % to 99.52 % in order** (99.53 % against the second oracle run; outer and inner walls 99.9 %, top surface 100.0 %): a seam perimeter with no region id takes its region's index in the layer, so the aligned seam stops aligning across regions (SeamPlacer.cpp 449, PrintApply.cpp 1038; `SEAM_REGION_ID_FROM_LAYER`); `PerimeterDistancer` measures over the unscaled double lines without truncating the query (SeamPlacer.cpp 886-921, AABBTreeLines.hpp 17-36, 174-219; `SEAM_DISTANCER_LINEF`); monotonic connecting moves read the region's `monotonic_travel_into_wall` percent, 0.45 where the object copy gave 0.0045, so the connectors have the pin's four points (Fill.cpp 49, 282-283, 725-727; `FILL_MONOTONIC_TRAVEL_REGION_PIN`; H2D top surface 92.1 % to 100.0 %). **All three fixtures gain**: a loop's per-path speed is chosen by each path's role, not the loop's first path, so the smooth-speed ramps after an overhang wall are written (GCode.cpp 6777-6811, 7704-7725; `LOOP_SMOOTH_SPEED_BY_PATH_ROLE`; Majora layer 25), and an overhang wall's speed line carries no `_EXTRUDE_SET_SPEED` tag as the pin's bridge path does (GCode.cpp 7931-7934, GCodeEditor.cpp 610-615; `PATH_BRIDGE_SPEED_COMMENT`; Majora's 210 blank lines). `EdgeGrid::calculate_sdf` compares and fuses as the pin (EdgeGrid.cpp 606-612, 722, 750, 873; `EDGE_GRID_SDF_PIN`), `area` of ExPolygons starts its sum at +0.0 (ExPolygon.hpp 488; `EXPOLYGONS_AREA_PIN`). The live front end runs the pin's validate checks in order, support extruders included, and prints its warnings as `slicer_cli` (Print.cpp 523-576, 1423-1841; main.cpp 11483-11494, 11528-11531; `FRONT_END_VALIDATE_PIN_CHECKS`, `FRONT_END_VALIDATE_WARNINGS_PIN`; 12 refusal cases equal). `LayerRegion::auto_circle_compensation` is ported (LayerRegion.cpp 17-18, 69-125; `AUTO_CIRCLE_COMPENSATION_PIN`, not yet called live). Majora's eight layers that differ at the Arachne input are the slab-chaining sort ties: with the opt-in `TMS_CHAIN_LIBCXX_SORT` all 4,031 region slices equal the one-thread pin. Layer 343's `LAYER_HEIGHT` 0.299995 is the pin's float tag arithmetic, which the port already prints. **Verified**: `EdgeGrid::Grid` create (seven overloads), `intersecting_edges`, `cell_inside_or_crossing`, `calculate_sdf`, `closest_point_signed_distance` (700 cases); ExPolygon `area`, `contains`, `overlaps`, `has_duplicate_points`, `remove_sticks`, `remove_same_neighbor`, `keep_largest_contour_only` under their C++ names; `PerimeterDistancer::distance_from_perimeter` (4,800 queries); `SeamPlacer::gather_seam_candidates` and `calculate_overhangs_and_layer_embedding` (pin twin over H2D layers 280-320); `slice_support_enforcers` and `slice_support_blockers`; `LayerRegion::auto_circle_compensation` (300 cases). Engine tests 2,638 to 2,641, none failing; script 31 to 39. Checklist 74.3 % to 74.6 % (by body 74.2 % to 74.7 %), verified 3,377 to 3,408. | `LOOP_SMOOTH_SPEED_BY_PATH_ROLE`, `SEAM_REGION_ID_FROM_LAYER`, `PATH_BRIDGE_SPEED_COMMENT`, `SEAM_DISTANCER_LINEF`, `FILL_MONOTONIC_TRAVEL_REGION_PIN`, `EDGE_GRID_SDF_PIN`, `EXPOLYGONS_AREA_PIN`, `FRONT_END_VALIDATE_PIN_CHECKS`, `FRONT_END_VALIDATE_WARNINGS_PIN`, `AUTO_CIRCLE_COMPENSATION_PIN` (on) | 190,433 to 190,596 | 242,902 to 243,087 | 2,858,854 to 2,860,513 |
| R949 | Four workers. **The H2D job (Majora on two nozzles) goes from 99.52 % to 99.89 % in order** (99.91 % against the second oracle run; floating vertical shell 96.6 % to 99.8 %): the floating concentric fill's width is one fused float expression, as the pin's compiler contracts it (FillFloatingConcentric.cpp 71-76; `FFC_WIDTH_FMA`), so the volumetric speed cap is no longer one float step off; the first layer's bounding box includes the prime tower's corners (Print.cpp 3082-3103, 3229-3239, GCode.cpp 1965-1983; `FIRST_LAYER_BBOX_WIPE_TOWER`). **Majora gains 2,349 lines in order**: the G-code stage unscales by multiplying with SCALING_FACTOR as the pin's `unscale` and `point_to_gcode` do (libslic3r.h 47-50, GCode.cpp 9032; `GCODE_UNSCALE_MUL`), where the crate's division gave other arc I/J and X/Y on exact half-way ties (1,974 arc lines and 309 G1 lines; the arc fits themselves equal the pin's on a replay). Benchy classic gains 6: a travel to a path's first point is decided by exact equality as GCode.cpp 7611 (`TRAVEL_EXACT_LAST_POS`; the same test between the paths of one entity, `TRAVEL_EXACT_LAST_POS_PATH`, stays opt-in until the port's 1-unit joins are found). The seam visibility equals the pin twin on all 103,923 candidates (Eigen's float dot, the fused distance of KDTreeIndirect.hpp 300-303 and SeamPlacer.cpp 306-309, 1060, 1235; `SEAM_VISIBILITY_EIGEN_DOT`, `SEAM_NEARBY_DIST_FMA`, `SEAM_ALIGN_EIGEN_FMA`). The writer's F word goes through the pin's emit_axis (GCodeWriter.cpp 1097-1137; `SET_SPEED_EMIT_AXIS`). The front end checks the configuration as `slicer_cli` does before slicing and refuses with its `config_refused` event, sentence and code (PrintConfig.cpp 8969-9007, 10641-10916; main.cpp 9438-9593; `FRONT_END_CONFIG_VALIDATE_PIN`; a spiral-vase Cube is refused byte-equal); the live config reads `support_filament` and `support_interface_filament` (PrintConfig.cpp 6362-6369, 6395-6403; `PRINT_CONFIG_SUPPORT_FILAMENT_PIN`); live regions carry the ids PrintApply.cpp 1025-1041 gives them (`PRINT_REGION_IDS_PIN`). **Verified**: `validate` and `DynamicPrintConfig::validate` (31 scenarios), ten FilamentMixer validators, the type and serialization of 35 config option classes (602 defaults), `GlobalModelInfo::calculate_point_visibility` (7,500 queries), `SeamPlacer::calculate_candidates_visibility` and `compute_global_occlusion` (pin twin over H2D layers 280-320), 16 Polyline functions under their C++ names (split_at, clip_end, simplify_by_fitting_arc, polylines_merge and others; 1,500 polylines with arcs), `GCodeFormatter::emit_axis`, `emit_f`, `GCodeWriter::set_speed` (15,039 cases). Engine tests 2,641 to 2,647, none failing; front end 12 to 13; script 39 to 43. Checklist 74.6 % to 74.7 % (by body 74.7 % to 75.0 %), verified 3,408 to 3,428. | `FFC_WIDTH_FMA`, `FIRST_LAYER_BBOX_WIPE_TOWER`, `GCODE_UNSCALE_MUL`, `TRAVEL_EXACT_LAST_POS`, `SEAM_VISIBILITY_EIGEN_DOT`, `SEAM_NEARBY_DIST_FMA`, `SEAM_ALIGN_EIGEN_FMA`, `SET_SPEED_EMIT_AXIS`, `FRONT_END_CONFIG_VALIDATE_PIN`, `PRINT_CONFIG_SUPPORT_FILAMENT_PIN`, `PRINT_REGION_IDS_PIN` (on); `TRAVEL_EXACT_LAST_POS_PATH` (opt-in) | 190,596 to 190,602 | 243,087 (same) | 2,860,513 to 2,862,862 |
| R950 | Four workers. **Both Benchys gain about 50 lines in order and reach 99.99 % of the Rust body**: a travel in the regular travel acceleration writes its `M204` after the XY move while the position is not yet clear, as GCodeWriter does (GCodeWriter.cpp 464-478, 715-742, 762-779; `TRAVEL_ACCEL_AFTER_XY_UNCLEAR`; +45 / +51 / +5), an infill bucket's loop is split once from the position before the bucket's travel (GCode.cpp 6677-6682; `INFILL_BUCKET_SPLIT_ONCE`; the 20 gap-fill travels of Benchy classic), and the header's used filament comes from the processor's volumes per extruder (GCodeProcessor.cpp 661-673, 728-766; `HEADER_USED_FILAMENT_PROCESSOR`; both Benchy headers equal the oracle's). The crate root's `unscale` and `unscaled` multiply by SCALING_FACTOR as the pin's (libslic3r.h 112, Point.hpp 560-563; `UNSCALE_MUL`; Majora +23, H2D +12, every moved line a travel toward the oracle). **H2D** 4,611,342 to 4,611,358 in order (99.89 %; custom G-code 100.0 %): the start G-code's first filaments come from `ToolOrdering::cal_non_support_filaments` (GCode.cpp 2783-2847, ToolOrdering.cpp 1489-1546; `FIRST_FILAMENTS_TOOL_ORDERING`; `M620.17 ... L4` as the pin). **Circle compensation runs on the live path** (PrintObjectSlice.cpp 2385-2387; `AUTO_CIRCLE_COMPENSATION_LIVE`) with its options in the typed config (PrintConfig.hpp 1109-1110, 1747-1758): a tube and cylinder job with it on goes from 15.95 % to 99.97 % against `slicer_cli`. ASCII STL is read as admesh reads it and repaired as binary STL is (stlinit.cpp 126-148, 157-330; `STL_ASCII_ADMESH`; a tube job 79.83 % to 99.88 %). Live regions carry their `print_region_id` (PrintApply.cpp 2283-2288; `PRINT_REGION_PRINT_ID_PIN`). The port's GCodeProcessor run over `slicer_cli`'s own H2D G-code gives its times, M73 lines and pre-heating line for line, so H2D's remaining time drift comes from the body. Benchy classic's seam class (the wipe E, the first piece's F, the Z-hop arcs) is one float ulp in the aligned seam position, which moves the seam by one unit. **Verified**: Point (`align_to_grid`, `scaled`, `unscaled`, `rotate`, `rotated`, `ccw`, `new_scale`, `nearest_point_index` and others), the MultiPoint trait (15 functions), Polygon (`contains`, `area`, `to_lines`, `to_polylines`, `to_polygons`, `remove_same_neighbor`, `has_duplicate_points`), BoundingBox (`empty`, `scaled`, `unscaled`), `simulate_st_synchronize`, `update_estimated_times_stats`, `cal_non_support_filaments`, Config `type` (18 classes) and `ConfigOptionVector::clear` / `size` / `empty`, ten FilamentMixer validators in their own file, `GCodeWriter::travel_to_xyz`, `travel_to_z`, `set_travel_acceleration`, `Layer::apply_auto_circle_compensation`. Engine tests 2,647 to 2,660, none failing. Checklist 74.7 % to 75.6 % (by body 75.0 % to 75.2 %), verified 3,428 to 3,525. | `TRAVEL_ACCEL_AFTER_XY_UNCLEAR`, `INFILL_BUCKET_SPLIT_ONCE`, `HEADER_USED_FILAMENT_PROCESSOR`, `UNSCALE_MUL`, `FIRST_FILAMENTS_TOOL_ORDERING`, `AUTO_CIRCLE_COMPENSATION_LIVE`, `STL_ASCII_ADMESH`, `PRINT_REGION_PRINT_ID_PIN` (on) | 190,602 to 190,653 | 243,087 to 243,141 | 2,862,862 to 2,862,890 |
| R951 | Four workers. **Benchy classic is byte-identical to the oracle** (190,680 of 190,680 body lines in order, every line verbatim; `cmp` finds no difference): the aligned seam's curve fit solves with Eigen's full-pivoting Householder QR as the pin's float build runs it, kernel by kernel (Curves.hpp; Eigen 5.0.1's `fullPivHouseholderQr`; `CURVES_FULLPIV_QR`), and the cubic kernel is evaluated in float (`CURVES_KERNEL_F32`, opt-in since R938, now faithful); one float ulp in the aligned seam position had moved the seam point one unit, which gave Benchy's wipe E digits, first-piece speeds, Z-hop arcs and in-path joins. Benchy arachne +6 in order, +31 verbatim. **The H2D job goes from 99.89 % to 99.95 % in order** (99.96 % against the second oracle run; outer and inner walls 100.0 %): a loop that the seam gap empties gets no travel, as `extrude_loop` returns before `_extrude` (GCode.cpp 5738-5747, 6703-6714, 7611; `EMPTY_LOOP_NO_TRAVEL`; +1,911, the header's times now equal the pin's); the window of `is_through_overhang` starts at `float(print_z) - 0.4f` (GCode.cpp 8376-8380; `OVERHANG_WINDOW_F32`; the spiral-lift count equals the pin's 12,063). Also faithful and byte-neutral on the fixtures: the infill bucket's first collection chained from the position before its travel (GCode.cpp 6983-7007; `INFILL_BUCKET_CHAIN_FIRST`), the smoothing convolution fused (Smoothing.cpp 156, 196; `SMOOTHING_CONV_FMA`), the travel acceleration before every Z move (GCodeWriter.cpp 765-800; `TRAVEL_TO_Z_TRAVEL_ACCEL`), FillRectilinear's and BuildVolume's unscales by multiplication (FillRectilinear.cpp 1753-1757, 2863; BuildVolume.cpp 73, 526; `FILL_RECT_UNSCALE_MUL`, `BUILD_VOLUME_UNSCALE_MUL`; the other divisions by 1e5 are scaled round trips into the offset shims that give the same float delta), and a second object's regions numbered after the first's (PrintApply.cpp 2273-2291; `PRINT_REGION_IDS_PER_OBJECT`). The checklist pairs `Format/3mf` with `format/three_mf.rs` (a Rust module cannot start with a digit; the scripts carry the alias). `Model::read_from_file` is ported (Model.cpp 306-491; 36 of 48 cases equal the pin, the STL and AMF loaders still differ). **Verified**: `fit_curve`, `fit_cubic_bspline`, `CubicKernelWrapper::kernel` (160 solves and 200 fits), 17 ExPolygon functions under their C++ names (`to_linesf`, `to_polylines`, `to_polygons`, `get_extents`, `simplify_p`, `simplify`, `scale`, `translate`, `rotate` and others; 1,000 cases), `BoundingBox::cast`, seven `PrusaFileParser` functions (`check_3mf_from_prusa` on 13 files). Engine tests 2,660 to 2,670, none failing. Checklist 75.6 % to 76.8 % (by body 75.2 % to 75.8 %), verified 3,525 to 3,564. | `CURVES_FULLPIV_QR`, `CURVES_KERNEL_F32`, `EMPTY_LOOP_NO_TRAVEL`, `OVERHANG_WINDOW_F32`, `INFILL_BUCKET_CHAIN_FIRST`, `SMOOTHING_CONV_FMA`, `TRAVEL_TO_Z_TRAVEL_ACCEL`, `FILL_RECT_UNSCALE_MUL`, `BUILD_VOLUME_UNSCALE_MUL`, `PRINT_REGION_IDS_PER_OBJECT` (on) | 190,653 to 190,680 (byte-identical to the oracle) | 243,141 to 243,147 | 2,862,890 (same bytes) |
| R952 | Four workers. **Benchy arachne is byte-identical to the oracle too** (243,167 of 243,167 in order, every line verbatim), so both Benchys now equal `slicer_cli`'s G-code: gap fill is simplified with the constant `SCALED_RESOLUTION * 0.1` = 125 as FillRectilinear.cpp 3720 does, where the port used the print's resolution (libslic3r.h 63-64; `GAP_DP_SCALED_RESOLUTION`; the layer 15 gap width), and a point inserted on a floating area's hole boundary counts as inside the area as `ExPolygon::contains` has it (ExPolygon.cpp 109-119; `FFC_FLOATING_CONTAINS_BORDER`; the layer 233 floating-shell start). **Majora +68 in order**: after a tower tool change the writer takes the new filament's retracted length (Extruder.cpp 96-148, GCodeWriter.cpp 419-425; `TOOLCHANGE_SLOT_RETRACTED`; four tool-change unretracts become the oracle's `E2`, the count of `G1 E2 F1800` lines is the oracle's 2,723). On H2D the same gate makes the layer 1 retract the pin's `G1 E-.8` / `G1 E.8` and moves the time estimate, so the M73 lines shift: 4,613,662 to 4,613,532 in order against the first oracle run (-130), 4,614,309 to 4,614,404 against the second (+95). Faithful and byte-neutral: the smoothing coefficient in float (GCode.hpp 252, 659; `SMOOTH_COEFF_F32`), the overhang speed's `a + b*c` fused (GCode.cpp 7200; `OVERHANG_SPEED_FMA`), the processor's `std::stof` (`PROCESSOR_STOF_PIN`), admesh's whole import repair (TriangleMesh.cpp 102-235, connect.cpp, normals.cpp, util.cpp; `STL_ADMESH_REPAIR_PIN`) and the STL object built by `Model::add_object` (STL.cpp 38; `STL_LOAD_ADD_OBJECT_PIN`). The AMF volume path, `obj_to_textured_mesh` and the pin's OBJ polygon loop are ported: `Model::read_from_file` equals the pin on all 60 cases. The 14 Majora arcs whose centres differ fit as the pin's on a replay, so their inputs differ upstream. **Verified**: `trianglemesh_repair_on_import`, `TriangleMesh::from_stl`, `load_stl` (10 STLs), 11 Geometry functions (`directions_parallel`, `segments_intersect`, `foot_pt`, `ray_point_distance`, the Liang-Barsky clipping and others), `Point::projection_onto`, `get_extents`, the speed smoothing (`mapping_speed`, `get_speed_coor_x`, `split_and_mapping_speed`, `set_speed_transition`, `merge_same_speed_paths`, `smooth_speed_discontinuity_area`), four GCodeProcessor helpers, `ArcFitter::do_arc_fitting_and_simplify` (14 live inputs), the AMF reader (11 functions), `load_obj`, `obj_to_textured_mesh`, the objparser (4), `Model::read_from_file` and ModelInstance / ModelVolume accessors (12), five Color overloads. Engine tests 2,670 to 2,679, none failing. Checklist 76.8 % to 77.3 % (by body 75.8 % to 76.3 %), verified 3,564 to 3,642. | `GAP_DP_SCALED_RESOLUTION`, `FFC_FLOATING_CONTAINS_BORDER`, `TOOLCHANGE_SLOT_RETRACTED`, `SMOOTH_COEFF_F32`, `OVERHANG_SPEED_FMA`, `PROCESSOR_STOF_PIN`, `STL_ADMESH_REPAIR_PIN`, `STL_LOAD_ADD_OBJECT_PIN` (on) | 190,680 (byte-identical) | 243,147 to 243,167 (byte-identical to the oracle) | 2,862,890 to 2,862,958 |
| R953 | Four workers; a coverage round: no fixture byte and no H2D byte moved (both Benchys stay byte-identical to the oracle, Majora and H2D are R952's bytes). The medial axis computes with the pin's unfused Eigen arithmetic and equals the pin's `MedialAxis` and `ExPolygon::medial_axis` on 1,196 ExPolygons (MedialAxis.cpp 641-665, ExPolygon.cpp 296-325; `MEDIAL_AXIS_EIGEN_PIN`; the old test compared with the FFI shim and now runs that arm explicitly). The smoothing coefficient takes the filament's `filament_velocity_adaptation_factor`, now in the typed config (GCode.cpp 1570, 6779, 6809; PrintConfig.hpp 1745; `SMOOTH_COEFF_FILAMENT_FACTOR`; every job has 1). The processor's role cache squares the half diameter in double (GCodeProcessor.cpp 1512; `PROCESSOR_ROLE_CACHE_F64`), M702 records its unload entry (GCodeProcessor.cpp 5874-5886; `PROCESS_M702_PIN`), a path's last position is its end even when the last segment is skipped (GCode.cpp 7987-7988, 8087; `LAST_POS_PATH_END`; with it, `TRAVEL_EXACT_LAST_POS_PATH` keeps Benchy classic equal but still adds one travel on Benchy arachne and five on Majora, so it stays opt-in), and the floating shell's width interpolation is fused (FillFloatingConcentric.cpp 257; `FFC_INTERP_WIDTH_FMA`). Print's JSON serializers, `extract_layer` and `extract_support_layer` are ported (Print.cpp 4500-5314). Against the one-thread pin twin the H2D job's perimeters, thin fills and fill areas are equal on the 15 layers that differ most; what is left there comes from the multi-threaded oracle (layers 89, 369-371) and a seam at layer 714. **Verified**: `MedialAxis::build`, `process_edge_neighbors`, `validate_edge`, `ExPolygon::medial_axis`, 19 TriangleSelector functions, 29 clipper2 functions under their C++ names, `transform_normal`, the 12 `GCodeProcessor::UsedFilaments` functions, `process_producers_tags` and five producer tag readers, `get_time_dhm`, `short_time`, `get_time_dhms`, Print's `to_json` / `from_json` and four converters (660 round trips), four AppConfig keys, eight utils functions (`xml_escape`, `xml_unescape`, `string_printf`, the file kinds), the 3MF and BBS 3MF attribute helpers (10), `interpolate_width`. Engine tests 2,679 to 2,697, none failing. Checklist 77.3 % to 77.9 % (by body 76.3 % to 76.8 %), verified 3,642 to 3,736. | `MEDIAL_AXIS_EIGEN_PIN`, `SMOOTH_COEFF_FILAMENT_FACTOR`, `PROCESSOR_ROLE_CACHE_F64`, `PROCESS_M702_PIN`, `LAST_POS_PATH_END`, `FFC_INTERP_WIDTH_FMA` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,862,958 (same bytes) |
| R954 | Majora gains 861 in-order lines. The port predicts the seam travel on the counter-clockwise loop used for extrusion and performs the next path’s travel, acceleration and retraction before its feature and speed tags (GCode.cpp 6668–6682, 7611–7618, 8198–8363). This resolves the five clipped-arc travels that kept exact path travel opt-in. Both Benchys match the oracle byte for byte. H2D reproduces R953. Disabling all five gates reproduces the three R953 fixtures. The KD-tree oracle covers 14,400 queries. Additional native tests cover Voronoi topology and repair, Eigen transforms, floating-shell extrusion, machine variant fields, strict JSON parsing and the SLA bicubic kernels. The pinned SLA grid interpolation templates cannot be compiled as written and remain unverified. | `TRAVEL_TARGET_CCW_SPLIT`, `LOOP_PATH_TRAVEL_FIRST`, `TRAVEL_EXACT_LAST_POS_PATH`, `KD_TREE_DIST_FMA`, `NLOHMANN_PARSE_EXACT` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (+861) |
| R955 | The G-code processor now selects the machine-limit row for the nozzle mounted in the active extruder (GCodeProcessor.cpp 2038–2040, 6596–6610). Of 144 native selections, 30 require a nonzero row. The old lookup returned zero in all 144 cases. The paired test covers exact matches, a missing variant with an owner fallback, absent nozzle groups and out-of-range IDs. All four fixtures reproduce R954 with the gate on and off. The profiled axis limits in these jobs repeat the same value for each row. | `PROCESSOR_MACHINE_CONFIG_ROW` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R956 | The extruder lookup now uses the first row for the requested filament or extruder when the nozzle variant has no exact match (PrintConfig.cpp 993–1008). The pre-cooling lookup also uses this function (GCodeProcessor.cpp 6611–6625). Previously 13 of 40 selections differed from the pin. All 40 now agree. The three standard fixture files and H2D match R955 byte for byte with the gate on and off. | `EXTRUDER_CONFIG_ROW_FALLBACK` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R957 | Nozzle groups and extruder configuration preserve TPU285 (4) and E3D High Flow (5) through parsing, row lookup and serialization. The extruder and nozzle-count paths share the pinned PrintConfig name tables (PrintConfig.hpp 382–390, 436–444 and PrintConfig.cpp 897–905, 952–971, 1023–1030, 1212–1244, 1329–1352). Native serialization tests add 36 cases across all six volume types and both extruders (MultiNozzleUtils.cpp 1103–1147). R956 missed 12. All 17,136 vectors now agree. Both gate settings reproduce every R956 fixture, including H2D. | `NOZZLE_VOLUME_TYPES_PIN` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R958 | Typed settings preserve the speed, acceleration and jerk limits for each of X, Y, Z and E, including empty lists and `nil` slots (PrintConfig.hpp 1312–1342, Config.hpp 918–939). The estimator uses the configured nozzle row and timing mode (GCodeProcessor.cpp 115–119, 2030–2036, 6264–6303). Two 1000 mm X travels at F30000 with profile limits 500,200 mm/s now take 4.107150 s normal and 10.040533 s stealth, matching C++ in both modes. R957 reported 4.107150 s for both. All 360 native axis lookups and six mode times agree. Both gate settings reproduce every R957 fixture, including H2D. | `MACHINE_AXIS_LIMIT_ROWS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R959 | The typed profile keeps the separate normal and stealth motion accelerations and minimum feedrates (PrintConfig.hpp 1328–1342). Modern Marlin and Klipper use the configured travel acceleration. Legacy Marlin copies the extruding limit for travel (GCodeProcessor.cpp 2030–2036, 2055–2066, 6248–6262). With travel acceleration 9000,50 mm/s², the two 1000 mm travels take 17.183027 s in modern Marlin stealth mode in both engines. R958 reported 4.107150 s. Both typed config entry points agree with 750 native values across 75 profiles, and the settings loader matches all 12 native times. All four output files reproduce R958 with the new gate enabled and disabled. | `MACHINE_MOTION_LIMIT_ROWS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R960 | Restore the wipe and remaining retraction on very short paths. At H2D layer 67 both engines store the same two endpoints. Replacing the first with the current position leaves C++ with one point after its append skips the duplicate. It emits both wipe markers and retracts 0.8 mm. Rust kept two coincident points and skipped the retraction (Polyline.hpp 89–96, GCode.cpp 477–520, 8498–8517). All 96 native retractions agree, including zero wipe distance and 0%, 30% and 100% retraction before wiping. H2D gains 809 and 458 in-order motion lines against the two saved C++ runs. The disabled gate reproduces all four R959 files. | `WIPE_SHORT_PATH` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R961 | Keep the pinned Clipper path order when intersecting neighboring vertical-shell holes (PrintObject.cpp 2476–2481, 2564–2570). The layer 671 probe and a three-ring regression both reproduce the R960 order difference. The H2D layer now matches all four saved C++ runs apart from M73 progress. | `VSHELL_HOLE_PATHS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R962 | Apply the selected AMS load and unload times to the filament-change estimator (GCodeProcessor.cpp 2042–2051). On a two-filament T0, T1, T0 test, the AMS Lite profile takes 191.876099 s in both engines. R961 applied the legacy rates and took 35.001102 s. Each typed input path matches all 18 native cases, including a missing time, the external spool and unknown type IDs. All four fixtures match R961 byte for byte with either gate setting. | `PROCESSOR_AMS_TIMES` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R963 | Map each filament to its physical extruder's XY offset. The processor matches 48 native offset tables and 12 travel-move cases (GCodeProcessor.cpp 2016–2022, 6199–6200). With the second extruder offset by (12.25, −3.5) mm, the recorded T1 move at (50, 30) lands at (62.25, 26.5) in both engines. All four slicing fixtures match R962 byte for byte with either gate setting. | `PROCESSOR_FILAMENT_OFFSETS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R964 | Start each wipe at the logical end of the last extrusion path, including after a segment shorter than EPSILON (GCode.cpp 477–483, 7987–7988, 8087). Each writer tracks its own endpoint until its next XY movement. Two wipe retractions at Majora layer 4 and two at H2D layer 319 now match the C++ bytes. The three-decimal motion scores stay flat. The disabled gate reproduces all four R963 files. | `WIPE_PATH_END` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (+2 verbatim) |
| R965 | Pass scaled float distances to the monotonic gap-fill offsets (FillRectilinear.cpp 3703–3707). The eight-point H2D layer 498 island yields the native path and width of 0.092880219221115112 mm. The only changed fixture line is its width comment. The other three files match R964 byte for byte, as do all four with the gate disabled. | `MONOTONIC_GAP_OFFSET_FLOAT` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R966 | Apply the per-filament nozzle hardness, softening temperature and cost to the processor result (GCodeProcessor.cpp 2024–2027). Both typed setters and the project settings loader reproduce all 18 native profiles, including missing and surplus rows. Older serialized profiles retain their scalar price. All four G-code fixtures match R965 byte for byte with either gate setting. | `PROCESSOR_FILAMENT_MATERIAL_INFO` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same bytes) |
| R967 | Emit the forced width once for the first extrusion after a prime tower (GCode.cpp 7869–7902). Width changes and the separately forced height agree with four native multipath cases. Majora loses 71 duplicate width comments on 69 layers. All four native runs agree with the resulting seven-line window at every changed site. The two Benchys and H2D match R966 byte for byte, as do all four fixtures with the gate disabled. | `MULTIPATH_TOWER_WIDTH_ONCE` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same in order) |
| R968 | Keep the paths from a split gyroid surface in one collection (Fill.cpp 835–847, FillBase.cpp 99–110, 127–170). ToolOrdering.cpp 3978–3988 subtracts its volume once. Native narrow- and wide-neck cases verify both path counts and the exact volume of each collection. All four C++ runs agree with the corrected purge commands on Majora. Both Benchys and H2D match R967 byte for byte. Disabling the gate reproduces all four R967 files. | `GYROID_SURFACE_COLLECTION` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 (same in order) |
| R969 | Retract the remaining distance when a tool change requests a longer retraction (GCode.cpp 871–879, 8498–8522, GCodeWriter.cpp 881–946, Extruder.cpp 101–146). The writer matches 48 native cases in absolute and relative E, including shorter, equal and zero requests. On Majora all four native runs agree on the missing 1.2 mm at four tower entries. Both Benchys and H2D match R968 byte for byte. Disabling the gate reproduces all four R968 files. | `RETRACT_TO_REQUESTED_LENGTH` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,863,819 to 2,864,038 (+219) |
| R970 | Walk the full 6.5 mm overhang filter window on short paths (PerimeterGenerator.cpp 548–590). Rust had stopped after a fixed number of neighbors even when the ring had positive length. A four-path native case reproduces the difference. All four C++ runs agree with the feed and retraction text at both changed Majora sites. Both Benchys and H2D match R969, as do all four files with the gate disabled. | `OVERHANG_FILTER_FULL_WINDOW` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,038 to 2,864,040 (+2) |
| R971 | Traced the two differing Majora layer 173 arc moves to the order of equal-key slab segments at layer 172 (TriangleMeshSlicer.cpp 1063–1081, 1176–1205). The existing opt-in ordering reproduces the complete layer against seven native runs. The full-file scores below are for the retained default. | `TMS_CHAIN_LIBCXX_SORT` (existing opt-in) | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R972 | Both seam placers compute the same projected position at Majora layer 355. Its scaled coordinates overflow the pin's 32-bit type (SeamPlacer.cpp 1608–1619, Point.hpp 185). The complete binary and isolated native conversions give different results. | Evidence only | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R973 | The typed processor profile enables layer-tag detection for spiral mode and scarf seams (GCodeProcessor.cpp 2081–2087). An ordinary profile clears it. All 16 native profile transitions reproduce the float heights and move indices of the two tagged layers. All four fixture files match R970 with the gate enabled and disabled. | `PROCESSOR_LAYER_TAG_PROFILES` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R974 | Copy the printable height and the printable, excluded and clumping-detection polygons into the processor result (GCodeProcessor.cpp 1577–1590, 2072, 2089–2091). Six native states agree through both typed setters and the JSON loader, including defaults, empty areas, reapplication and reset. The four fixture files reproduce R973 with the gate enabled and disabled. | `PROCESSOR_PRINTABLE_GEOMETRY` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R975 | Record pause and custom G-code option moves, correct their height on the next extrusion, and expand the first and last progress tags in the file pass. On a Benchy with an end-code pause, the in-order count rises from 190,464 to all 190,638 body lines. The entire export matches C++. All four standard fixtures reproduce R974 with either gate setting. | `PROCESSOR_PAUSE_PROGRESS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R976 | Process color-change tags for active and inactive filaments (GCodeProcessor.cpp 3525–3595). Thirteen native cases check preview colors, stop times and volume per color change. A Benchy with a color change in its end G-code gains 174 in-order body lines and matches the entire C++ file. The four standard fixtures reproduce R975 with either gate setting. | `PROCESSOR_COLOR_CHANGE` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R977 | Record hardware pauses at `M400 U1` and resolve their motion time, layer and progress when finalizing the processor result (GCodeProcessor.cpp 513–542, 2858–2866, 5794–5811). All 56 native snapshots and the complete hardware-pause Benchy replay agree. The four fixture files reproduce R976 with either gate setting. | `PROCESSOR_M400_PAUSE_TIMES` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R978 | Derive the scarf-seam flag in the full and typed configs from the model and its normalized settings (PrintApply.cpp 1323–1435). The 20 native model cases and 14 supplemental slice flags agree. All four standard jobs reproduce R977 with either gate setting. | `PRINT_APPLY_SCARF_SEAM` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R979 | Apply the S temperature on M104, M109 and their virtual commands to the filament indicated by I, to every filament on the physical extruder indicated by T, or to the active filament (GCodeProcessor.cpp 5449–5485, 5534–5542). All 400 native command/profile cases agree. | `PROCESSOR_TEMPERATURE_TARGETS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R980 | Finalize preview times for consecutive extrusion heights (GCodeProcessor.cpp 2881–2883, 6456–6507). The native mixed-color cube export has 381 preview runs for 128 logical layers. All run times agree in both modes. | `PROCESSOR_PREVIEW_LAYER_TIMES` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R981 | Read the global sparse- and solid-infill filament slots and resolve their defaults through the applied region (PrintConfig.cpp 4680–4687, 6090–6100 and PrintObject.cpp 3742–3806). All 72 native cases agree. | `REGION_CONFIG_INFILL_FILAMENTS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R982 | Pass the first and first non-support filaments to the startup templates and the virtual tool tag (GCode.cpp 2840–2863, 2898–2927, 3184–3236). Three single-filament cube exports and a support-first header reproduce native startup. | `EXPORT_STARTUP_FILAMENTS` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R983 | Apply a common physical filament across all unpainted 3MF parts and roles (PrintApply.cpp 1045–1055, 1091 and PrintObject.cpp 3742–3806). Five of 23 supplemental projects gained five in-order lines each. | `SCOPED_MODEL_FILAMENT` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R984 | Order and emit a single region's walls, sparse and solid fills by their physical filament. All 768 native layer-order rows are covered by six jobs. | `FEATURE_FILAMENT_ORDER` (on) | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R985 | Build the Rust front end from the root Cargo package and forbid unsafe code in its targets. The 12 Rust source files move without edits. | Package layout | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R986 | Extract the affine Eigen kernels into a production Rust dependency and port NanoSVG's XML callback parser. | Dependency ports | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R987 | Port native token handling for the root CLI's supported options and the desktop single-instance compatibility flag. | Root CLI parser | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R988 | Port the root CLI's legacy G-code opt-out and the ordered normalization event. | Root CLI and STL/3MF settings | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R989 | Move Boost.Polygon Voronoi construction and libc++ comparator sorting to safe workspace crates. | Dependency ports | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R990 | Register the G-code processor's Rust handler methods directly in its command trie. | G-code processor safety | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R991 | Apply the export's printer kind to bed-level timing, estimated-time headers and the M981 startup command. | Root CLI and G-code export | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R992 | Import and time existing G-code pairs through the root command line. | Root CLI and G-code processor | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R993 | Write binary STL headers, face counts and facets with safe little-endian conversions. | TriangleMesh | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R994 | Build transformed NanoSVG cubic paths and convert them to polygons and polylines in safe Rust. | NanoSVG / NSVGUtils | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R995 | Parse the points geometry of SVG polygon and polyline elements in safe Rust. | NanoSVG | 190,680 (byte-identical) | 243,167 (byte-identical) | 2,864,040 (same bytes) |
| R996 | Preserve unanimous object and part wall counts in Bambu 3MF toolpaths. | PrintApply / PrintObject | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R997 | Apply native CLI geometry options on STL and Bambu 3MF jobs. | Root CLI / config block | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R998 | Route unpainted Bambu part and height-range geometry to live layer regions. | PrintApply / PrintObjectSlice | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R999 | Keep cooling tiers in safe, exclusively borrowed Rust adjustments. | CoolingBuffer | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1000 | Parse NanoSVG coordinate units and convert them to pixels in safe Rust. | NanoSVG | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1001 | Convert SVG line endpoints to open cubic paths in safe Rust. | NanoSVG | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1002 | Borrow the G-code stream processor safely and preserve native C-string writes. | GCode | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1003 | Apply root CLI nozzle and active-plate temperature overrides. | root CLI, Print, GCode | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1004 | Retract the departing filament by its tool-change distance with the tower disabled. | GCode, GCodeWriter | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1005 | Use the profile's extrusion mode in the writer preamble and reset absolute E on retraction. | GCode, GCodeWriter, PrintConfig | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1006 | Port circle and ellipse paths in the safe NanoSVG crate. | NanoSVG | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1007 | Apply the official per-extruder nozzle diameters on STL and Bambu 3MF. | root CLI, profile loading | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1008 | Resolve the four printer fields of a partial external profile over the Bambu project. | root file loading, BBS importer | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1009 | Check physical nozzle diameters and apply the legacy nozzle override on STL and Bambu 3MF. | root CLI, desktop presets, typed config | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1010 | Resolve the bundled parent of typed external settings files before CLI overrides. | root settings loader, desktop presets, GCode | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1011 | Scope seam placement to the exporter and share prepared geometry with safe ownership. | GCode, GCodeWriter, Print | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1012 | Evaluate final filament and machine G-code with the active writer and final layer. | GCode, Print | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1013 | Apply the Bambu plate filament map and group a single filament on multi-extruder printers. | root CLI, BBS importer, Print, ToolOrdering | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1014 | Port NanoSVG sharp and rounded rectangles. | crates/nanosvg, nanosvg.h 2411–2464 | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1015 | Remove five unused direct engine dependencies from the locked CLI build. | Cargo graph, STL, FillAdaptive | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1016 | Protect the shared extrusion and retraction state with one lock per operation. | Extruder.cpp, Extruder.hpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1017 | Emit the departing filament end template on no-tower switches. | GCode.cpp, GCodeWriter.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1018 | Derive the manual filament map from an explicit external physical nozzle map. | root CLI main.cpp, plate filament map | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1019 | Hand the grouped filament map to the typed configuration on multi-filament jobs. | Print.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1020 | Run the SLA support point projection and layer loops on disjoint mutable iterators. | SLA/SupportPointGenerator.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1021 | Link the Arachne half-edge graph by safe handles; take the printer preset's plate and the settings file's nozzle inventory in the root CLI. | Arachne HalfEdge*, SkeletalTrapezoidation*, root main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1022 | Remove the engine's last unsafe code that is not an operating-system or libm call; lay an object's own layer heights on the live 3MF path; compare PrintExtents, FillGyroid, SpiralVase, FillBase and CoolingBuffer helpers with the pin. | PrintBase, Extruder, GCodeWriter, Layer, AnyPtr, PrintObject, Slicing, PrintObjectSlice, cli_layer_ranges.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1023 | Sort what is left of Majora and the H2D job against the saved runs; remove the unused second CoolingBuffer; make the cooling sort and epsilon and `collect_polylines` the pin's; wire the brim on the STL path (opt-in). | SkeletalTrapezoidation, SeamPlacer, CoolingBuffer, ExtrusionEntity, ExtrusionEntityCollection, Surface, Brim, Print, main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1024 | Jobs beyond the fixtures: the brim by default on the STL and 3MF path; tree supports through the pin's step by default, with its simplify, lift, wipe and cooling rules; the flush order with every filament; a 3MF from another program on the defaults; `its_convex_hull` as a quickhull; C++ names for the Surface, Point, Line and Polygon overloads. | Brim, Print, PrintObject, PrintApply, GCode, PerimeterGenerator, TriangleMesh, Point, Line, Polygon, Surface, SurfaceCollection, bbs_3mf, main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1025 | A 3MF project in the pin's object frame; the first layer's hull with the first-layer islands; normal supports through the pin's step; cooling of support-only layers; lifts over overhangs from the layer's start; tree supports on the 3MF path; the unretract speed and the layer change of a job on the defaults; C++ overloads of Line, Polyline, MultiPoint and BoundingBox. | bbs_3mf, Model, PrintApply, Print, PrintObject, SupportMaterial, GCode, GCodeWriter, Extruder, BoundingBox, Line, Polyline, MultiPoint | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1026 | Close the supported jobs: one positioning travel in `extrude_support`, the first layer's slowdown, the optional fan's keys of a settings file; the start of a job on the defaults; the refusal of a grouping without a nozzle; the no-fit polygon and bed helpers of the arrangement; C++ names for libslic3r.h's templates, the path helpers of utils and two LayerRegion helpers. | GCode, GCodeEditor, Config, FilamentGroup, ToolOrdering, Arrange, libslic3r, utils, LayerRegion, PrintConfig, main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1027 | NLopt's subplex and libnest2d's optimizer in the engine; the placer's edge cache, `calcnfp` and `trypack`; the published maps of a one-filament job on a multi-nozzle printer; `set_default_config`'s keys; `Print::extruders()` of the live print; the pin's skirt, lift window and unknown position after an empty time-lapse G-code on the defaults job; `parse_layer_gcode` in its paired file; `group_id` without path compression. | NLopt, libnest2d, Arrange, ToolOrdering, Print, main.cpp, GCode, GCodeWriter, GCodeEditor, LayerRegion | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1028 | The job on the defaults byte-identical: nozzle lines per extruder of the print, the lift window of every lift, reversible infill paths outside the grid pattern, the height tag before the fan marker, the skirt's unretract and the skirt around a brim; a settings file's filament overrides of all retraction keys; a painted object's regions for every filament; the grouping for flush's refusal; the position after a time-lapse template; `AutoArranger::objfunc`; C++ names of 23 Model overloads; Point, Polygon and both priority queues compared with the pin. | Fill, GCode, GCodeWriter, Print, PrintApply, PrintConfig, ToolOrdering, Arrange, Model, Point, Polygon, MutablePriorityQueue, libslic3r | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1029 | #56 closed: the prime tower of the smooth time-lapse without tool changes and the time-lapse's physical extruder; the live brim from an unknown position and with the skirt's wipe path; `arrange` end to end for a rectangular bed (nester, first-fit, `finalAlign`); clang's contractions in two Geometry intersections; Model's overloads compared with the pin; overload names in Preset, AppConfig and Config. | GCode, Print, WipeTower, Arrange, Geometry, Model, Preset, AppConfig, Config | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1030 | The raft in the live slice; the refusal of a multi-diameter plate with one nozzle diameter; the arrangement parameters of several model files; circle and irregular bins of the arrangement (not equal yet); BoundingBox `merge` and `contains` compared with the pin; `option_throw` under its C++ name. | PrintObjectSlice, Slicing, SupportMaterial, TreeSupport, PerimeterGenerator, GCode, main.cpp, Arrange, BoundingBox, Config | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1031 | The raft closed (five raft jobs byte-identical); the concentric fill's truncated spacing; the arrangement on a circular bed; the command line's arrangement of several model files (not wired); `var()`'s path join; BoundingBox's rotations and utils' directories compared with the pin; overload names in 3mf, Model, Preset, Config. | GCode, Fill, FillConcentric, Arrange, main.cpp, ModelArrange, utils, BoundingBox, 3mf, Model, Preset, Config | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1032 | The three tree styles, honeycomb and 3D honeycomb byte-identical (the support chained twice at export, a support loop's speed tag, the fillers' own anchors and z); the skirt's convex hull for the bed-mesh box; the prime tower's fixed item in the arrangement of model files; several model files sliced behind an opt-in gate; EdgeGrid, AABBTreeIndirect, clipper's tree walk, Polyline compared with the pin. | GCode, ExtrusionEntityCollection, Fill, FillHoneycomb, Fill3DHoneycomb, Print, main.cpp, EdgeGrid, AABBTreeIndirect, clipper, BoundingBox, Point, Polyline, Geometry, Model, PresetBundle | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1033 | Lightning infill wired (three jobs byte-identical); the skirt clipped in print coordinates and around a prime tower; boost's R*-tree in the arrangement (17 to 60 items equal to the pin); several model files with `--slice` byte-identical (opt-in on the command line); a 3MF's transforms read with `boost::split` and `atof`; the seam placer's float radius search; FillAdaptive, EdgeGrid contours, clipper's Minkowski, `Line::rotate` compared with the pin. | PrintObject, FillLightning, Lightning/Generator, GCode, Print, Polyline, Arrange, boost rstar, main.cpp, ShortestPath, Geometry, SeamPlacer, AABBTreeIndirect, FillAdaptive, EdgeGrid, clipper, Line | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1034 | The adaptive octree on the live path (support cubic and adaptive cubic byte-identical); the tower primed before the skirt and its rib offset; the skirt around several objects; `--slice` taken by default with the slice mode's outputs; NFC names from the pin's ICU; the irregular bed with boost's overflow; ten jobs joined the identical list. | PrintObject, Model, FillAdaptive, Fill, GCode, WipeTower, GCodeEditor, Print, main.cpp, cli_model_load, utils, Arrange, boost geometry, AABBTreeIndirect, Geometry, Polyline, EdgeGrid, Line | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1035 | Supports in the tool loop (two support filaments, "don't care" filaments flushed into, the interface filament alone, the brim after the supports); the ids of `--slice` jobs from the `ObjectBase` counter; the engine's progress lines and `config_substituted` events; the circle centre's fused multiply-add; MTL texture options; native tests of SVG, SLA bicubic, Point, Polygon, clipper, Circle, ConvexHull, ExtrusionLine, sloped extrusion loops and the binary OBJ writer; five jobs joined the identical list. | GCode, ToolOrdering, Print, PrintObject, main.cpp, cli_model_load, Model, Format/objparser, SVG, SLA/bicubic, Point, Polygon, ExPolygon, clipper, Geometry/Circle, Geometry/ConvexHull, Arachne/utils/ExtrusionLine, ExtrusionEntity | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1036 | The configuration structs from the pin's defaults; a settings file's lists split; a nil retraction length scaled per nozzle; the single-diameter filament map emptied as Print::apply does (an H2D job no longer refused); the first layer's tower wipe in the bed frame; a raft under an object's own height ranges; "don't care" supports with soluble or support filaments; the open-path clipping through ClipperLib; the Taubin fit and the polynomial fit bit for bit; four jobs joined the identical list. | PrintConfig, Config, main.cpp, PrintApply, GCode, GCodeWriter, PrintObject, Slicing, ToolOrdering, ClipperUtils, Geometry/Circle, Geometry/Curves, Polygon, Surface, SurfaceCollection, Model, ShortestPath, ExtrusionEntityCollection, Fill/FillBase, Flow | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1037 | Third-party code as minimal crates: `crates/eigen-min` (inverse, determinant, HouseholderQR, FullPivHouseholderQR, PartialPivLU) under the engine's inverses and `crates/cgal-min` (exact predicates, spatial_sort, Surface_mesh, polygon-soup repairs); the checklist's third-party section; the multi-diameter tower on the C++ driver with its blocks' width; the tree raft under a height range; set_extruder for tool changes without a tower; four of slicer_cli's result events; five jobs joined the identical list. | Eigen, CGAL, Geometry/VoronoiUtilsCgal, TriangleSelector, PrintApply, Measure, WipeTower, Print, PrintConfig, SupportParameters, GCode, GCodeWriter, GCode/GCodeProcessor, TriangleMesh, main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1038 | Several objects one filament at a time across all objects (tower, brim, skirt, no tower); support layers off the object layers without a tower; CGAL's constrained Delaunay triangulation in cgal-min and Triangulation on it; ColPivHouseholderQR, JacobiSVD, quaternions and Euler angles in eigen-min; production-extension 3MF parts; print_sequence kept; per-filament soluble and support flags; slice_warning; expat's duplicate attributes and internal entities; eight jobs joined the identical list. | GCode, ToolOrdering, Print, GCodeWriter, Triangulation, CGAL, Eigen, Measure, PrintConfig, bbs_3mf, expat, GCode/GCodeProcessor, main.cpp | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1039 | Objects of different heights one filament at a time; several objects with set support filaments in the tool loop; a filament's own retraction without single_extruder_multi_material; the flush from the nozzle's status on an H2D; Vec3d dot / cross and cross2 as clang compiles Eigen's; the adaptive octree's rotation on eigen-min; Epeck's 2D point, Arr_segment_traits_2, the surface sweep and repair_polygon_soup in cgal-min; VoronoiVisualUtils and signed_vertex_distances on the faithful diagram; SlicingAdaptive; 27 Model functions; four jobs joined the identical list. | Print, GCode, ToolOrdering, GCodeWriter, Extruder, Point, Fill/FillAdaptive, SlicingAdaptive, Slicing, Model, Triangulation, Geometry/VoronoiVisualUtils, Geometry/VoronoiOffset, Geometry/VoronoiUtilsCgal, CGAL, Eigen | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1040 | Several model files with supports placed as the pin's arrangement places them, the clamped tower position and the front end's settings in the arrangement; ooze prevention's standby temperatures and the skirt on later layers; several objects with support layers of their own; the keys the live loader dropped; the seam placer's float dots and FillAdaptive's triangle-box test as clang compiles them; one Surface_mesh, stitch_borders, does_self_intersect, the lazy exact number and do_curves_intersect in cgal-min; the voronoi walkers' rest on the faithful diagram; six jobs joined the identical list. | ModelArrange, main.cpp, PrintConfig, GCode, GCodeWriter, Print, ToolOrdering, Fill/FillAdaptive, GCode/SeamPlacer, Geometry/VoronoiOffset, Geometry/VoronoiVisualUtils, Geometry/VoronoiUtilsCgal, Triangulation, MeshBoolean, CutSurface, TextureToColor/CgalUtils, CGAL, Eigen | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1041 | A 3MF project of several plain objects, one object per build item; printing by object for one filament; several objects with "don't care" supports; the arrangement's doubles; the fuzzy-skin region keys; CGAL's box intersection, Epeck's lazy 3D point and the corefinement's first stages; SLA's pad, triangulate_wall, the SLA step labels and configurations; the third-party checklist counts only mathematics (owner's decision); five jobs joined the identical list. | bbs_3mf, main.cpp, ModelArrange, PrintConfig, GCode, Print, ToolOrdering, SLAPrint, SLAPrintSteps, SLA/Pad, TriangulateWall, MeshBoolean, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1042 | Printing by object byte-identical: the bed's excluded region scaled with truncation, several filaments by object; "don't care" supports at heights of their own; a settings file over a 3MF project; the filament temperature types in the arrangement; the Voronoi offset on the faithful diagram; the auto-orienter's sort and target function; Clipper2's scaling; SLA's pad outline; CGAL's intersection of triangle meshes, the corefinement to its edge splits, orient_to_bound_a_volume and does_bound_a_volume; seventeen jobs joined the identical list. | main.cpp, ModelArrange, GCode, GCode/ByObjectPrintData, GCode/ToolOrdering, Print, PrintConfig, Geometry/VoronoiOffset, Orient, clipper2/clipper.core, SLA/Pad, MeshBoolean, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1043 | 3MF objects with settings of their own; the filament temperature types with and without resources; each object's support islands in its frame for the skirt; printing by object on an H2D and with flushing into infill; SLA's pad outline 60 of 60; the slicer's facet intersection fused; SelfAdjointEigenSolver in eigen-min; the corefinement through PMP::corefine; sixty functions of the export, layers, slicing, tree supports and extrusions verified; four jobs joined the identical list. | PrintApply, Print, Model, ModelArrange, GCode/ByObjectPrintData, GCode/ToolOrdering, GCode, Layer, Slicing, ShortestPath, Fill/FillRectilinear, PrintObject, Support/TreeSupport, ExtrusionEntity, SLA/Pad, MTUtils, TriangleMeshSlicer, Orient, Geometry/VoronoiUtilsCgal, CGAL, Eigen | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1044 | 3MF parts with settings of their own and an object's filament past the project's; an H2D's time-lapse and wall smoothing by object; the corefinement's output builder, corefine_and_compute_* and PMP::clip in cgal-min; MeshBoolean's CGAL booleans and CutSurface on cgal-min; Orient's cooling directions, SVG's overloads, CutUtils' progress, Time, Surface and SurfaceCollection verified; two jobs joined the identical list. | PrintApply, PrintObjectSlice, Format/bbs_3mf, GCode, GCode/TimelapsePosPicker, GCode/GCodeEditor, ExtrusionEntityCollection, MeshBoolean, CutSurface, Orient, SVG, CutUtils, Point, Time, Surface, SurfaceCollection, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1045 | An island's walls of every region before its infill; objects on other filaments in the tool loop; rafts, first-layer order and the H2D by object byte-identical; a negative part; unprintable 3MF items and a part's own filament; the engine resources line; remove_degenerate_faces and triangulate_hole's search in cgal-min; qhull-min begun; Orient's process, Point's transform, Eigen's scaling and rotation, Emboss, GCodeProcessor verified; 3MF store and load on the live Model; thirteen jobs joined the identical list. | GCode, GCode/GCodeEditor, GCode/ToolOrdering, Print, Fill/FillFloatingConcentric, Format/bbs_3mf, Format/3mf, GCode/GCodeProcessor, Orient, Point, Emboss, CutSurface, TextureToColor, CGAL, Eigen, qhull | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1046 | A 3MF object with a modifier part in the pin's frame; a prime tower turned by its rotation angle; the toolpath conflict check with the fake wipe tower; the 3MF layer height profile and height ranges; CGAL's 3D Delaunay triangulation and triangulate_hole's default call in cgal-min; qhull's initial simplex and facet planes; mcut-min begun; ConflictChecker, Eigen's homogeneous product, Polygon::transform and nineteen 3MF functions verified; eleven jobs joined the identical list. | Format/bbs_3mf, PrintObjectSlice, PrintObject, GCode, GCode/WipeTower, GCode/ConflictChecker, Print, Format/3mf, TriangleMesh, Polygon, Point, TriangleMeshSlicer, MeshBoolean, TextureToColor, CGAL, Eigen, qhull, mcut | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1047 | The command line's conflict refusal and event, `--no-check`, the printable-area check with the G-code processor's arc interpolation; painted objects by object; a Print without objects; the seam before the first move; the sequential clearance check; qhull's hull to the premerge's facet merge; mcut-min to the kernel's inputs; Eigen's coefficient-wise operations, reductions, AlignedBox and Translation2d; twelve jobs joined the identical list. | GCode, GCode/GCodeProcessor, GCode/ConflictChecker, GCode/ToolOrdering, Print, Format/bbs_3mf, Config, PrintConfig, BoundingBox, Eigen, qhull, mcut, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1048 | Several painted objects as several objects for every job, and their flush into each object's infill with a prime tower; several plain 3MF items as several objects; the `clearance_violation` event; the brim around the fake prime tower; the seam's search radius and occlusion; aligned rectilinear, anchoring and plane-path infill; the first-layer box of the start G-code; the unlift's travel acceleration; qhull's whole "Qt" hull; mcut's kernel `dispatch` and `preproc`; Fifty-eight jobs joined the identical list. | Format/bbs_3mf, Print, Brim, GCode, GCode/SeamPlacer, GCode/ConflictChecker, GCode/PrintExtents, GCode/GCodeProcessor, GCodeWriter, Fill, BoundingBox, PrintConfig, Model, Eigen, qhull, mcut | 190,680 (same bytes) | 243,167 (same bytes) | 2,864,040 (same bytes) |
| R1049 | Majora's and the H2D job's references re-recorded from the one-worker `slicer_cli` (the owner's decision); `TMS_CHAIN_LIBCXX_SORT`, `ARACHNE_UQM_LIBCXX_SORT` and `SEAM_NEW_SCALE_NARROW` faithful: Majora and the H2D job byte-identical to it. | TriangleMeshSlicer, Arachne/SkeletalTrapezoidation, GCode/SeamPlacer | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (byte-identical); 2,863,693 against the kept multi-threaded run |
| R1050 | XY contour and hole compensation on the live path; `infill_combination`; first-layer settings only for paths that reach the bed (solid ironing); `its_convex_hull` on qhull-min; several model files without `--slice`; mcut's entry points and MeshBoolean's mcut functions on mcut-min; thirty-three jobs joined the identical list. | PrintObjectSlice, PrintObject, GCode, TriangleMesh, Orient, GCode/GCodeProcessor, MeshBoolean, qhull, mcut | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |
| R1051 | `reduce_crossing_wall` on the live travels; several objects: the support pass's layer, the last position over an object change and the layer count; the first layer's box with the brim islands' area; `xy_hole_compensation`, `xy_contour_compensation` and `infill_combination` in fields of their own; `convex_hull_3d`, `get_chull_rotations` and Orient's cost texts; eigen-min's float quaternion, angle-axis, hyperplane and line; mcut's debug messages, `perform_csgmesh_booleans_mcut` and `ModelObject::make_boolean` on mcut-min; twenty-three jobs joined the identical list. | GCode, GCode/AvoidCrossingPerimeters, GCodeWriter, Print, PrintConfig, TriangleMesh, Orient, SLA/Rotfinder, SLA/Hollowing, CSGMesh/PerformCSGMeshBooleans, Model, Utils, Eigen, qhull, mcut | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |
| R1052 | `is_infill_first` from the settings, with ironing after the walls and the tower's flush order; the travels to and from the prime tower through AvoidCrossingPerimeters; several model files by object refused when too close; the first layer's box with the scaled shift; Rotfinder's two rotation searches; the CGAL arm of the CSG booleans; mcut's .off dumps; CGAL's AABB tree ray count; thirty-six jobs joined the identical list. | GCode, GCodeWriter, Print, PrintObject, ToolOrdering, SLA/Rotfinder, Optimize/BruteforceOptimizer, CSGMesh/PerformCSGMeshBooleans, Utils, qhull, mcut, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |
| R1053 | A pass of an extruder with nothing binned for the object walks no instance; AvoidCrossingPerimeters' `init_layer` for every pass; the offsets of arranged model files through the front end's PlateScope; Rotfinder's `find_least_supports_rotation`, `is_on_floor` and scores; the brute-force optimizer; CutSurface's ray counts on cgal-min's AABB tree; `mcDebugOutput`; clipper's enumerators paired; twenty-five jobs joined the identical list. | GCode, Print, GCode/AvoidCrossingPerimeters, main.cpp (PlateScope), SLA/Rotfinder, Optimize/BruteforceOptimizer, Optimize/Optimizer, CutSurface, MeshBoolean, CGAL, clipper | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |
| R1054 | `is_obj_overriddable` with the object's flush flags; an arrangement that does not fit refused as `slicer_cli` refuses it; Eigen's constants and index type in eigen-min; `StopCriteria::stop_condition` under the pin's name; six CGAL names paired; two jobs joined the identical list. | ToolOrdering, Print, main.cpp (the arrangement's refusal), Optimize/Optimizer, Eigen, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |
| R1055 | A several-object pass starts its first instance with new travel boundaries after the tower; several objects with one support filament set change tools; a file larger than the bed refused as `slicer_cli` refuses it; one model file not arranged; Eigen's dynamic float and integer types and `adjoint`; CGAL's SDF cone, box and segment test and segment traversal; fourteen jobs joined the identical list; a study of the multi-threaded `slicer_cli`. | GCode, AvoidCrossingPerimeters, Print, main.cpp (`arrange_on_bed`), Orient, Eigen, CGAL | 190,680 (same bytes) | 243,167 (same bytes) | 2,867,951 against the one-worker run (same bytes, byte-identical); 2,863,693 against the kept multi-threaded run |

## Findings

- R1055 (a round of half an hour with a hard deadline, closed the same
  morning). The fixtures keep R1054's bytes with the round's five new
  faithful gates on and =0: Majora and the H2D job byte-identical to the
  one-worker `slicer_cli`, and at 2,863,693 and 4,614,210 / 4,615,158
  against the kept multi-threaded runs. The three hundred and eleven
  identical jobs keep their bytes and fourteen join them, three hundred
  and twenty-five in all.
  - `ACP_INIT_LAYER_AFTER_PASS_TOWER` (GCode.cpp 5700-5790, 5837-5840;
    AvoidCrossingPerimeters.cpp 1452-1455): the pin changes the tool and
    visits the tower before a pass's instance loop, and then runs
    `init_layer` for the first instance, which clears the planner's inner
    and outer boundaries. The port's walk of several objects ran the
    entry's `init_layer` first and wrote the tower visit inside the first
    instance's walk, so the boundaries a tower travel had built from the
    object layer (spacing 0.40708) served the support travels that
    followed (the pin's are built from the support layer, 0.4). Two tees
    with `--slice 1`, a tower, `reduce_crossing_wall` and supports go
    from 99.70% to byte-identical; three tees, two tees and a cube, tree
    supports, a skirt and brim, and infill first are byte-identical too.
    Found with the travel probe, which prints five more fields.
  - `SEVERAL_OBJECTS_MIXED_SUPPORTS` (GCode.cpp 5367-5401): several
    objects with one support filament set and the other left to the
    engine (`support_filament` 2 with the interface's 0, or the reverse)
    were written object by object with one tool: no tool change (`M620`
    2 for the pin's 58) and no tower. Four jobs go from 86.51%, 91.44%,
    88.64% and 87.96% to byte-identical; one object was byte-identical
    before.
  - Open, against the one-worker `slicer_cli`: two tees with a tower that
    flushes into infill, 52.43% (15,862 of 30,251; the pin writes 8
    `M620`, the port 54: for several objects the port keeps asking for
    the infill's extruder on layers whose infill is all overridable,
    ToolOrdering.cpp 1002-1012; the one-tee job is byte-identical). Two
    tees with tree supports on the second filament, 99.83% (48,677 of
    48,759: 78 lines, all points of the first travel of a pass into an
    object after the tower; the pin plans a pass's tower travels with the
    layer of the instance printed last). Measured: with
    `flush_into_objects` 1 in the settings both programs write a one-tool
    print, three such jobs byte-identical, so the marks of
    ToolOrdering.cpp 950 and 1006 with a tool change need a second object
    without the flag (not measured).
  - `CLI_OBJECT_LARGER_THAN_BED_REFUSAL` (main.cpp 4481-4511, 3549-3552):
    before it arranges, `arrange_on_bed` refuses an instance that fits
    the bed in neither orientation or is taller than `printable_height`:
    exit code 206, the `plate_error` event `ObjectLargerThanBed` with the
    object's name, and the sentence with the object's size and the
    bed's. A cube with a box of 300 x 20 x 20 mm, and with one of 20 x 20
    x 300 mm: the event, both `Error:` lines and result.json's
    `error_string` and `return_code` equal to `slicer_cli`'s. The port
    exited 235 for the wide box and 1 after an `arranged` event for the
    tall one.
  - `CLI_ONE_MODEL_FILE_NOT_ARRANGED` (main.cpp 11205-11209, 11339): the
    slice mode arranges model files only when more than one printable
    instance was loaded. The port arranged one file as it arranges
    several: an `arranged` event the pin does not write, and a box in
    result.json whose `y` and `depth` differ from the pin's in the last
    digits. The G-code was byte-identical before and is.
  - Open in the front end: one file larger than the bed alone (the pin's
    inside check, main.cpp 3558-3630: exit 204, `ObjectPartlyOutsideBed`;
    the port slices and exits 152); `--repetitions`, which the port
    refuses by name, so main.cpp 4720-4730 and 11324-11337 cannot be
    reached; one `engine_log` event of the pin for one cube with
    `--slice 1`. Settled: main.cpp 3404-3408 writes
    `settings_replaced_by_presets` in every result document, as the port
    does; the oracle binary in use was built from a front end older than
    that key, so where the port and that binary differ in a front-end
    sentence, key or event, main.cpp in the tree decides.
  - eigen-min: `MatrixXf`, `MatrixXi`, `VectorXf`, `VectorXi` and
    `VectorXd` over one `Scalar` trait, with the packet redux of
    `minCoeff` / `maxCoeff` (Redux.h 275-324), and `MatrixBase::adjoint`
    with `transpose` for real scalars (Transpose.h): 1,586 rows over the
    sizes 0 to 41 against Eigen 5.0.1, none differs. `cwiseMin(scalar)`
    is not one function of its operands: the whole packets take FMIN (-0
    wins over +0), the coefficients after the last whole packet take
    `std::min` (the first operand wins).
    `ORIENT_MIN_COEFF_PACKET_REDUX` (Orient.cpp 439): `get_features`
    takes `z_projected.minCoeff()` through that redux; the fold it had
    differs in the sign of a zero minimum and on a NaN.
    `orient_features_native_parity` is 200 of 200 with the gate on and
    =0, so its vectors do not tell the arms apart; the type's own rows
    with both zeros do. Open: orient.rs stores its matrices in
    nalgebra's types (storage only), and the dense product behind
    ColorUtils.cpp 1190.
  - cgal-min, the SDF ray casting, first part (no engine caller yet):
    `calculate_sdf_value_of_facet` and `calculate_sdf_value_of_point`
    (SDF_calculation.h 372-394, 273-354, the `use_diagonal` arm) with
    the cast as a closure: 400 meshes, 2,196 facets, 51,965 segments
    equal bit for bit to those CGAL 5.4's own function is about to cast.
    `SDF_calculation::new` and `Tree::bbox` (134-179; AABB_tree.h
    205-212): `max_diagonal` equal for the 400 meshes.
    `bbox_3_segment_3_do_intersect.rs` (Bbox_3_Segment_3_do_intersect.h
    130-448, in doubles without the static filters): 120,000 answers for
    a segment, a ray and a line equal. `Tree::traversal_segment_sdf`:
    3,200 segments over 80 height fields reach the same 20,689 faces in
    the same order. The pin's build merges `cos(x)` and `sin(x)` of one
    argument into one call whose sine is one ulp from `sin`'s for some
    arguments (1 of the 400 test angles; the default angle, the only one
    libslic3r passes, agrees). Open: `cast_and_return_minimum` (it needs
    the point of `intersection(Segment_3, Triangle_3)`), then
    `calculate_sdf_values`, `sdf_values` and
    `segmentation_from_sdf_values`.
  - The multi-threaded `slicer_cli` against itself (a study; nothing in
    the tree changed for it). The program does not write the same bytes
    twice. Thirteen multi-threaded runs of Majora: 656 layers, of which
    566 have one body in every run and 90 have two to four (68, 15 and 7
    layers); the header (time, filament use) and the `M73` lines differ
    in every run. The port, which is the one-worker run byte for byte,
    has the unanimous body on 566 of 566 layers and one of the runs'
    bodies on 89 of the other 90 (layer 462 is 24 lines from the nearest
    run). Six runs of the H2D job: 983 layers, 707 unanimous; the port
    has the unanimous body on 705 (layer 346: one width 0.474069 against
    0.474071; layer 809: one `M104` with S114 against S116) and one of
    the runs' bodies on 257 of the other 276. With `TMS_CHAIN_LIBCXX_SORT`,
    `ARACHNE_UQM_LIBCXX_SORT` and `SEAM_NEW_SCALE_NARROW` =0: Majora 565
    of 566 and 85 of 90, the H2D job 706 of 707 and 268 of 276. The
    count of unanimous layers shrinks as runs are added (607 to 621 with
    two, 570 with nine, 566 with thirteen), and two layers that differed
    from all of nine runs had the one-worker body in the eleventh: a
    difference seen over few runs is not yet systematic.
    The first stage that differs between two multi-threaded runs is the
    segmentation by painting. Proven by intervention:
    `painted_lines[layer]` is filled in arrival order
    (MultiMaterialSegmentation.cpp 570-571 under one of 64 mutexes; the
    nested `parallel_for` of 2294 and 2306) and the comparator of the
    sort at 704 (694-703) does not compare the colour; a twin that first
    orders each layer's painted lines by volume, colour and facet gives
    the same `segmented_regions` in every run, and the one-worker result
    on 656 of 656 layers. The second cause, found after the round's
    deadline the same morning: `top_raw` / `bottom_raw` of
    `mmu_segmentation_top_and_bottom_layers` (1356 on) differ on 8 of 9
    colours, because the slab lines of `slice_slabs_make_lines`
    (TriangleMeshSlicer.cpp 914 on) are appended in arrival order (622,
    658, 777, under mutexes, from the `parallel_for` of 943-975): the
    same set of lines in another order on 11,633 of 13,513 vectors, and
    `chain_lines_by_triangle_connectivity` (1063 on) sorts them on one
    key (1080-1081) and seeds every loop on the first spare line in
    vector order (1083-1091), so the loops of `make_slab_loops` differ
    on 318 of 3,137 bottom and 341 of 3,700 top slab layers. In the
    one-worker run the arrival order is the facet order on every vector.
    The slicer's own line arrival order (497-506) is real and harmless:
    `make_expolygons` gives the same result.
    A test copy of the multi-threaded program with both orders restored
    (a stable sort of each layer's painted lines by volume, colour and
    facet, and of each vector of slab lines by facet: 58 added lines in
    two files, none of them in the tree) wrote the one-worker run's
    bytes, header and `M73` lines included, on 20 of 20 runs of Majora
    and 10 of 10 of the H2D job, kept both Benchys' bytes, and linked
    with one worker still wrote the one-worker bytes; the program as it
    is wrote four different files in four runs made beside them, and no
    cost in time shows over four alternating pairs (19 to 21 s each).
    That is a count of runs, not a proof that no third place depends on
    the scheduling. Three multi-threaded runs of the unpainted Benchy by
    the program as it is are equal to each other and to the reference,
    and the port writes the same Majora bytes with one worker thread,
    with three and with the default.
    Open: the owner's decision whether `slicer_cli` gets the two
    overrides, which changes what a painted job prints (the one-worker
    bytes on every run, where today no two runs agree); the same two
    places in the OrcaSlicer and Snapmaker engines; painted supports
    (PrintObject.cpp 6744 reaches `slice_mesh_slabs`); Linux and
    Windows; a test that compares two runs of a painted job. Until then
    the measure against a multi-threaded run is membership (the
    unanimous body, or one of the runs' bodies), which can never include
    the header or the `M73` lines.
- R1054 (a round of a quarter of an hour with a hard deadline, closed the
  same evening). The fixtures keep R1053's bytes with the round's two new
  faithful gates on and =0: Majora and the H2D job byte-identical to the
  one-worker `slicer_cli`, and at 2,863,693 and 4,614,210 / 4,615,158
  against the kept multi-threaded runs. The three hundred and nine
  identical jobs keep their bytes and two join them, three hundred and
  eleven in all.
  - `IS_OBJ_OVERRIDDABLE_FLUSH_FLAGS` (ToolOrdering.cpp 3874-3883, called
    per fill at 1006; 3886-3900, 3911): `is_obj_overriddable` is false for
    an object with neither `flush_into_objects` nor `flush_into_infill`,
    so its sparse infill does not make the layer `something_overridable`.
    The port marked the layer on any sparse infill, went on to
    4027-4028 and set the support interface's override on all 92 layers
    with supports where the pin does on 4. The tee with a tower,
    `reduce_crossing_wall` and supports on the second filament goes from
    99.22% to byte-identical. A tee and a cube arranged with `--slice 1`,
    a tower and supports: byte-identical. Open: two tees with the same
    settings, 99.70% (30,084 of 30,175: 45 pairs of travel points 0.011
    mm off under the supports of the second tool's pass, the first
    object; `ACP_INIT_LAYER_EVERY_PASS` covers one object only, and
    switching it on for several gave the same bytes). Not measured:
    `flush_into_objects` 1, where the pin marks on every wall and fill
    collection (ToolOrdering.cpp 950, 1006).
  - `CLI_ARRANGE_FAILED_REFUSAL` (main.cpp 4731-4758, 11342, 13410): an
    arrangement of model files that does not fit is refused with the
    pin's `plate_error` event `ArrangeFailed`, its sentence (with the
    clause for an object that fits only turned by 90 degrees) twice on
    stderr and exit code 235; result.json carries the sentence and the
    code. The port exited 156 with a sentence of its own. Not ported: the
    check for a file larger than the bed before the arrangement (main.cpp
    4483-4545) and the arm for `--repetitions` (4720-4730). Seen and
    older than the round: a failed run's result.json of the port carries
    `settings_replaced_by_presets: []`, the pin's does not.
  - eigen-min: `Dynamic`, the enumerators of `StorageOptions` and
    `TransformTraits` (Constants.h 25, 316-325, 453-463) and `Index` /
    `DenseIndex` (Meta.h 75-82), their values and the layouts of
    `Vector3d`, `Matrix3d` and Point.hpp's `DontAlign` matrices compared
    with Eigen 5.0.1 (13 constants, 16 rows). Eleven of Eigen's names
    have no counterpart yet: the class templates of generic signatures
    (`Matrix`, `Map`, `MatrixBase`, `ArrayBase`, `PlainObjectBase`) and
    the float and integer dynamic matrices orient.rs still holds as
    nalgebra's.
  - `StopCriteria::stop_condition` (Optimizer.hpp 94) has the pin's name;
    it was `check_stop_condition`.
  - CGAL: `Simple_cartesian`, `Filtered_kernel_adaptor`,
    `Type_equality_wrapper`, the two namespace aliases of MeshBoolean.cpp
    109-110 and `parameters::visitor` are paired with what cgal-min has.
    Two are recorded as verified (`parameters::visitor`, the corefinement
    with a recording visitor against CGAL 5.4; `Simple_cartesian`, the
    filtered parabola predicates over its three number types); a
    namespace alias and a declaration nothing uses (the local `Epick` of
    VoronoiUtilsCgal.cpp 37) are not. `CGAL::Aff_transformation_3`
    (ColorUtils.cpp 76) is a typedef nothing uses and stays open.
- R1053 (the workers were stopped by the usage limit six minutes after
  their start and ran again for a quarter of an hour that evening; closed
  the same day). The fixtures keep R1052's bytes with the round's four new
  faithful gates on and =0: Majora and the H2D job byte-identical to the
  one-worker `slicer_cli`, and at 2,863,693 and 4,614,210 / 4,615,158
  against the kept multi-threaded runs. The two hundred and eighty-four
  identical jobs keep their bytes and twenty-five join them, three hundred
  and nine in all.
  - `PASS_WITHOUT_EXTRUSIONS_NO_INSTANCE` (GCode.cpp 5542-5543, 5788,
    5826-5843): an extruder's `instances_to_print` exists only when
    supports or a collection of walls or infill were binned for it; a pass
    with none walks no instance, so it writes no `; OBJECT_ID` and no
    brim, only `; PURGING FINISHED`. The port wrote the label in every
    pass. Infill first with a tower that flushes into infill goes from
    99.98% to byte-identical.
  - `ACP_INIT_LAYER_EVERY_PASS` (GCode.cpp 5829-5840;
    AvoidCrossingPerimeters.cpp 1452-1455): `init_layer` runs for every
    instance of every extruder's pass and clears the planner's boundaries.
    The port initialised once per layer, so the pass that starts with the
    supports travelled on the inner boundary an earlier pass had built
    from the object layer (the regions' spacing, 0.4071 mm) where the pin
    builds one from the support layer (the nozzle's 0.4 mm): 1.5 times the
    difference is the 0.0107 mm of R1052's finding, which was not the
    external boundary's spacing. The tee with a tower, supports and
    `reduce_crossing_wall` goes from 99.58% to byte-identical; so do four
    new jobs (infill first, a flush into infill, tree supports, the
    interface on the second filament). Only for a print of one object.
    Open: supports on the second filament with `flush_into_support`,
    99.22% (the port runs the `print_wipe_extrusions` round on 92 layers,
    the pin on 4: `is_anything_overridden`, GCode.cpp 5826-5828).
  - `PLATE_SCOPE_ARRANGED_OFFSETS` (main.cpp 7942-7994, 11339-11345;
    Point.hpp 185; PrintApply.cpp 150): the front end arranges inside a
    `PlateScope`, whose destructor gives a moved instance
    `scene + (offset - local)`. For the first file, placed at the bed's
    centre on load, 128 + (46.99909 - 128) is one last place below
    46.99909, and `Point::new_scale` truncates the instance's shift to one
    scaled unit less. Three files arranged with `--slice 1` and printed by
    object differed in 21 fill lines by 0.001 mm in Y and are
    byte-identical; `result.json`'s box has the pin's digits. Twenty more
    jobs of several model files with `--slice 1`: eighteen byte-identical
    (four of them only with the gate), one with fuzzy skin where the
    oracle's own two runs differ. Open: four files by object that do not
    fit are refused by both, by `slicer_cli` with exit code 235, the
    `plate_error` event `ArrangeFailed` and the sentence of main.cpp
    4743-4759, by the port with exit code 156 and its own sentence. Not
    looked at: the same scope around a 3MF plate's arrangement and around
    `arrange_repetitions` (main.cpp 11325-11337).
  - SLA/Rotfinder: `find_least_supports_rotation` (Rotfinder.cpp 355-413)
    and `is_on_floor` (196-203) over 150 objects and 40 configurations,
    the rotation bit for bit; an object key `SLAPrintObjectConfig` has no
    member for is an error as in the pin (30 rows). The scores
    (`get_misalginment_score`, both `get_supportedness_score`,
    `find_ground_level`, `get_supportedness_onfloor_score`,
    `bounding_box_with_tr`, `get_transformed_triangle`, `sum_score`,
    `find_min_score`) on 400 meshes, and the brute-force optimizer with
    its stop criteria on 700 rows. Two things a generator has to know:
    `opt::Result` has no initializer (BruteforceOptimizer.hpp 124), so an
    optimum the objective never wrote is stack memory; and the pin's
    `++status` is a plain int in a parallel loop, so the progress values
    on the floor differ between runs of the pin itself.
  - `CUT_SURFACE_CGAL_AABB_TREE` (CutSurface.cpp 2863-2916; AABB_tree.h
    681-686, 729-746): CutSurface's ray counts run on cgal-min's AABB
    tree, which gained the empty tree and `insert`; the counts are equal
    in both arms. `mcDebugOutput` (MeshBoolean.cpp 604-649) over 392 calls
    and 868 log records. A generator that wants the engine's debug or info
    records has to raise the log level first (Log.cpp 105-119 starts at
    error), and the engine's log macro puts the file, line and function
    before every record's text.
  - clipper's 39 symbols and three of boost::polygon's that the checklist
    showed as not started are enumerators and types the port has: the
    name search sees no enum variant or constant, so they are paired in
    `third_party_map.json`. The enumerators' values and the sizes of
    `cInt` and `IntPoint` in both builds are compared with the pin's (51
    values).
- R1052 (the workers were stopped after half an hour by a network error;
  closed the same day on what was in the tree). The fixtures keep R1051's
  bytes with the round's six new faithful gates on and =0: Majora and the
  H2D job byte-identical to the one-worker `slicer_cli`, and at 2,863,693
  and 4,614,210 / 4,615,158 against the kept multi-threaded runs. The two
  hundred and forty-eight identical jobs keep their bytes and thirty-six
  join them, two hundred and eighty-four in all.
  - `IS_INFILL_FIRST_LIVE` (GCode.cpp 5946; ToolOrdering.cpp 3961, 4078):
    `is_infill_first` was a constant false at the export and in the two
    WipingLayer sites. The tee with infill first goes from 80.36% to
    byte-identical, and with `reduce_crossing_wall` from 77.89%.
    `INFILL_FIRST_IRONING_AFTER_WALLS` (GCode.cpp 5976-5977, 6000: infill,
    walls, then ironing): the tee with ironing from 95.61% to
    byte-identical. Open: a tower that flushes into infill, 99.98% (on the
    one layer where every sparse infill of the layer's first tool is
    overridden to the other, the port writes `; OBJECT_ID` for a tool
    with no object extrusion left; GCode.cpp 5826-5843).
  - `TOWER_TRAVELS_AVOID_CROSSING` (GCode.cpp 791-797, 1182, 1376):
    `use_external_mp_once` before the travel to the tower and at the end
    of `append_tcr`, `disable_once` before the moves to the start
    position; the re-check of the retraction on the planned polyline does
    not ask whether the writer is retracted there. The tee with two
    filaments, a tower and `reduce_crossing_wall` goes from 99.57% to
    byte-identical. Open: the same with supports, 99.58% (the two detour
    points of the travel to the tower on layers with supports are 0.011
    mm further out in the pin: the external boundary's spacing after the
    support pass).
  - `combine_infill_live` reads the region's `infill_combination` and the
    XY compensation its own two fields; the `xy_size_compensation`
    fallback stays only in the =0 arm of R1051's gate.
  - `SEVERAL_FILES_CLEARANCE_HULLS` (Model.hpp 1257-1272, Model.cpp
    3531-3535, Print.cpp 777-1122, main.cpp 11997-12033): the Model of
    several placed files carries its volumes' convex hulls when the print
    is by object, so `sequential_print_clearance_valid` sees them; three
    files side by side were sliced where `slicer_cli` exits 1 with a
    `clearance_violation` and a `validation_error` event.
  - `FIRST_LAYER_HULL_ISLANDS_SCALED_SHIFT` (Print.cpp 3073-3077,
    GCode.cpp 1975-1980): the islands are moved by the instance's scaled
    shift and unscaled once; the sum of two doubles was a last place off
    and a box size on a decimal tie printed the other way (`G29 ..
    J38.3674` for 38.3675).
  - Several objects, twenty jobs against the one-worker `slicer_cli`:
    seventeen byte-identical (supports of both kinds, rafts, skirts,
    brims, two filaments, a tower, tree supports by object). One is
    refused by both (exit 155). Open: three files arranged with
    `--slice 1` and printed by object, 21 lines of the first object's
    fills differ in Y by 0.001 on a rounding tie.
  - `BRUTEFORCE_GRID_FMA_PIN` (BruteforceOptimizer.hpp 54): the grid point
    `b.min() + idx * step` is one fused operation in the pin's build.
    SLA/Rotfinder's `find_best_misalignment_rotation` (60 objects) and
    `find_min_z_height_rotation` (240) with `RotfinderBoilerplate`: the
    rotation bit for bit and the status callback's counts. A hull qhull
    cannot start (`qh_maxsimplex`, geom2_r.c 1238-1241) is an error return
    in qhull-min, not a panic. Not ported: `find_least_supports_rotation`,
    `is_on_floor`.
  - CSGMesh: the CGAL arm (`get_cgalmesh`, `detail_cgal::perform_csg`,
    `get_cgalptrs`, `perform_csgmesh_booleans_cgal`,
    `perform_csgmesh_booleans`) over 120 part lists and 305 boolean calls,
    with the corefinement's allocator orders recorded by the generator,
    for three runs of it; the two overloads the checklist paired with
    nothing are functions of their own.
  - mcut-min: `write_off` and the kernel's `dump_mesh` calls (hmesh.cpp
    1246-1306, kernel.cpp 150-178): the 999 .off files of the debug
    vectors, names and bytes. cgal-min: the AABB tree's
    `number_of_intersected_primitives` of a ray with the exact ray and
    box test (280 meshes, 16,574 rays against CGAL 5.4).
  - Utils: `filter_characters` on bytes as the pin's `std::string`, and
    the overloads of `next_highest_power_of_2`, `prev_idx_modulo` and
    `next_idx_modulo` under the pin's names (7,353 rows).
- R1051 (cut short by a usage limit after forty minutes; closed the same
  day on what was in the tree). The fixtures keep R1050's bytes with the
  round's eleven new faithful gates on and =0: Majora and the H2D job
  byte-identical to the one-worker `slicer_cli`, and at 2,863,693 and
  4,614,210 / 4,615,158 against the kept multi-threaded runs. The two
  hundred and twenty-five identical jobs keep their bytes and twenty-three
  join them, two hundred and forty-eight in all.
  - `AVOID_CROSSING_PERIMETERS_LIVE` (GCode.cpp 8203-8251, 8311-8334; the
    skirt and the brim through `use_external_mp` and `disable_once`,
    5763-5785, 5881-5887, 5928-5934; the layer's boundaries, 5837-5840,
    5867-5872): the tee with `reduce_crossing_wall` goes from 97.48% to
    byte-identical and a cube from 99.86%; sixteen jobs of eighteen
    byte-identical (detour limits, a skirt, a brim, 0.12 layers, gyroid,
    three walls, Arachne, two cubes with `--slice`, a Benchy, normal and
    tree supports). `Polyline::append` drops a point equal to the last
    (Polyline.hpp 59-65), which the Benchy needed. Open: the tee with
    `is_infill_first` (77.89%; 79.75% with the gate at 0) and with two
    filaments and a prime tower (99.57%).
  - `SUPPORT_PASS_SUPPORT_LAYER_REGIONS` (GCode.cpp 5875, 5917): in the
    support pass `m_layer` is the support layer, whose `regions()` are
    empty, so a travel is never inside an object layer's infill
    (RetractWhenCrossingPerimeters.cpp 70-80); the port kept the object
    layer exported last. A tee with supports beside a block goes from
    98.06% to byte-identical, and with it the tee with supports and
    `reduce_crossing_wall` (95.64%, tree 98.32%).
  - `SEVERAL_OBJECTS_ORIGIN_LAST_POS` (GCode.cpp 6446-6456): the last
    position moves with the origin from one object to the next also when
    the writer's position is not known; the same two objects with
    `--slice 1` go from 92.85% to byte-identical.
  - `SEVERAL_OBJECTS_LAYER_COUNT` (GCode.cpp 2522-2540):
    `[total_layer_count]` counts the layers of every object; it was the
    first object's.
  - `FIRST_LAYER_HULL_BRIM_ISLANDS_PIN` (Print.cpp 2752-2760): the first
    layer's box is the hull of the first-layer islands and the brim
    islands' area; the port added every object's brim loops with the first
    object's origin (G29's J 10 mm off for three objects with merged outer
    brims). Five jobs byte-identical.
  - `OBJECT_CONFIG_XY_COMPENSATION_PIN` and
    `REGION_CONFIG_INFILL_COMBINATION` (PrintConfig.hpp 1106-1107, 1214):
    `xy_hole_compensation`, `xy_contour_compensation` and
    `infill_combination` in fields of their own; 888 calls of
    `set_deserialize` end as the pin's (299 and 5 differ with the gates at
    0).
  - `ITS_BOUNDING_BOX_EMPTY_ZERO` (TriangleMesh.hpp 368-374):
    `bounding_box(its)` of a mesh without vertices is two zero corners.
    `TriangleMesh::convex_hull_3d` (TriangleMesh.cpp 560-566) through the
    `indexed_triangle_set` overload of `its_convex_hull`: 600 meshes equal.
  - `ROTFINDER_EIGEN_FLOAT_PIN` (SLA/Rotfinder.cpp 181-253):
    `get_chull_rotations`, `to_transform3f` and `from_transform3f` on
    eigen-min's `Quaternionf` (FromTwoVectors with the 2x3 JacobiSVD for
    nearly opposite vectors) and `AngleAxisf`: 300 meshes, 3,000 rotations
    and 4,000 normals bit for bit (641 and 272 differ at 0).
    `HOLLOWING_EIGEN_FLOAT_PIN`: SLA/Hollowing's float hyperplane, line and
    quaternion from eigen-min (6,000 rows against Eigen; Hollowing.cpp is
    not in the engine's library, so `DrainHole` itself is not compared).
  - `UTILS_TIME_FMSUB_PIN` (Utils.hpp 522-755): the pin's build fuses
    `time_in_secs -= (float)n * unit`; `get_time_hms(1e9f)` was
    "277777:46:56" for the pin's "277777:46:40". Found by the test of the
    inline helpers (6,687 rows) at the close; below 2^24 seconds both arms
    agree.
  - Orient: `CostItems::field_names`, `field_values` (a NaN prints "nan")
    and `OrientMesh::apply` (4,000 cost sets, 200 meshes).
  - mcut-min: the debug context, `mcDebugMessageCallback`,
    `mcDebugMessageControl` and `mcGetDebugMessageLog` (478 cases, 920
    callback messages, 816 read from the log). Where the pin reads
    through `end()` in `infer_cutpath_info` (kernel.cpp 3947-3949, the
    assert compiled out) the port takes the value the library behaved as
    in every case measured, with a note. `kernel_input.verbose`
    (preproc.cpp 1312) tests the message types against a source constant;
    the .off files the kernel then writes are not ported.
    `csg::get_mcutmesh`, `get_mcutptrs`, `perform_csgmesh_booleans_mcut`
    and `check_csgmesh_booleans` (140 part lists) and
    `ModelObject::make_boolean` (96 pairs) on it. In the pin nothing
    outside the desktop app's screens calls MeshBoolean's mcut functions.
  - qhull-min read for the opt-level 3 hazard of R1050: only `det3_` and
    `neg_det3_` have its shape; the hyperplane vectors grew to 6,000 rows
    with zero-rich cases and pass at opt-level 3 and 0.
- R1050 (cut short twice by a usage limit; closed three days later on what
  was in the tree). The fixtures keep R1049's bytes with the round's five
  new faithful gates on and =0: Majora and the H2D job byte-identical to
  the one-worker `slicer_cli`, and at 2,863,693 and 4,614,210 / 4,615,158
  against the kept multi-threaded runs. The one hundred and ninety-two
  identical jobs keep their bytes and thirty-three join them, two hundred and twenty-five in all.
  - `XY_CONTOUR_HOLE_COMPENSATION_LIVE` (PrintObjectSlice.cpp 2271-2330:
    `_shrink_contour_holes` on every layer before the slices are made, the
    elephant foot's trimming shrunk with it): the tee at
    `xy_contour_compensation` 0.05 goes from 59.63% to byte-identical;
    sixteen jobs on the tee, a cube, a Benchy and a cube with a modifier,
    fourteen byte-identical, two Benchys with `xy_hole_compensation` 0.1
    at 99.86% and 99.87% (80.00% and less with the gate at 0).
  - `COMBINE_INFILL_LIVE` (PrintObject.cpp 5724-5832): the tee with
    `infill_combination` 87.54% to byte-identical, six jobs of six.
  - `PATH_TOUCHES_BED_PIN` (GCode.hpp 716-718): the first layer's speed,
    acceleration and flow only for a path whose height reaches the bed;
    the tee with solid ironing 99.78% to byte-identical, seven jobs of
    seven.
  - `ITS_CONVEX_HULL_QHULL` (TriangleMesh.cpp 1737-1818): `its_convex_hull`
    on qhull-min's `Qhull`, `QhullFacet`, `QhullVertex` and `QhullPoint`
    (qhull's `qh_initflags`, `qh_init_B` and error exits behind them):
    1,704 point sets, every vertex and face equal to the pin's; Orient's
    `preprocess` computes its own hull with it.
  - `CLI_SEVERAL_MODEL_FILES_OUTPUT` (main.cpp 11028-11036,
    cli_model_load.cpp 280-378): several model files without `--slice`,
    placed as on load; five jobs byte-identical.
  - mcut-min: `mcCreateContext`, `mcDispatch`, `mcGetConnectedComponents`,
    `mcGetConnectedComponentData`, `mcReleaseContext` (258 cases against
    the engine's libmcut); every other query of
    `mcGetConnectedComponentData` and `mcReleaseConnectedComponents` (120
    cases, 545 components, 18,153 queries); MeshBoolean's `make_boolean`,
    `do_boolean` and `do_boolean_single` on it (210 cases against the
    engine's compiled functions). GCodeProcessor's
    `handle_offsets_of_first_process`, `handle_offsets_of_second_process`
    and `CachedPosition::reset` (3,020 cases).
  - Found at the close, in work the limit had cut off before its tests
    ran. The query test's first run gave two differences from libmcut:
    `sizeof(vec3)` is 32, not 24 (`vec2_` has a virtual destructor, math.h
    68), so the perturbation vector query answers and checks 32 bytes; and
    a dispatch whose BVHs do not overlap returns before the output
    conversion (preproc.cpp 1680), so the context gets no connected
    component, not the two input ones. And qhull-min, built at opt-level 3
    since this round, gave the other sign of a zero coordinate of a 4-d
    facet normal in 22 to 40 of the 1,500 point sets of three of its
    tests: `qh_sethyperplane_det`'s four determinants share their `det2_`
    values, LLVM rewrites `-(b1 * D2)` as `b1 * (-D2)` to share `-D2`
    between two of them, and arm64 instruction selection makes a negated
    fused multiply-add one FNMADD, `fma(-a, b, -c)`, whose exact zero is
    `+0` where `-(fma(a, b, c))` is `-0`. `det3_` and `neg_det3_` are kept
    out of line; the tests pass at both optimization levels. A crate's
    tests are run with `--no-fail-fast`: the first failing binary had
    hidden the three behind it.
  - Findings: `reduce_crossing_wall` (97.48% on the tee): the live
    travels never call AvoidCrossingPerimeters; a tee with supports beside
    a block is at 92.85% with `--slice 1` (the support's first-layer
    travels and the G29 box); three objects with merged outer brims differ
    only in the start G-code's G29 box (the brim islands' area);
    `PrintObjectConfig::set_deserialize` keeps `xy_hole_compensation` only
    under `xy_size_compensation`, and the region config has no
    `infill_combination` field. The eight GCodeProcessorResult members of
    R1048 are written only by GCode.cpp's `export_layer_filaments` and
    `do_export`, for an exported 3MF.
- R1049 (the coordinator alone). The owner had Majora's and the H2D job's
  references re-recorded from the one-worker `slicer_cli` (run twice, the
  same bytes, which are also those of R967's and R965's one-worker runs), so
  the three gates of R1023 became faithful: `TMS_CHAIN_LIBCXX_SORT`
  (TriangleMeshSlicer.cpp 1079-1080), `ARACHNE_UQM_LIBCXX_SORT`
  (SkeletalTrapezoidation.cpp 1488) and `SEAM_NEW_SCALE_NARROW`
  (SeamPlacer.cpp 1597, 1619). Majora is byte-identical to the one-worker
  run (2,867,951 of 2,867,951 in order) and at 2,863,693 against the kept
  multi-threaded run (2,864,040 before); the H2D job is byte-identical to
  the one-worker run (4,616,014) and at 4,614,210 and 4,615,158 against the
  two kept multi-threaded runs (4,614,342 and 4,614,863 before). With the
  three gates =0 both keep R1048's bytes. The Benchys and the one hundred and ninety-two
  identical jobs keep their bytes.
- R1048. The fixtures keep R1047's bytes with the round's twenty-two new
  faithful gates on and =0 (`THREEMF_SEVERAL_PAINTED_OBJECTS` is faithful
  now); Majora and the H2D job are scored, as before, against the kept
  multi-threaded runs of `slicer_cli`. The three-gate arm stays
  byte-identical to the one-worker `slicer_cli`; the one hundred and
  thirty-four identical jobs stay byte-identical and fifty-eight join them,
  one hundred and ninety-two in all.
  - Painted and several objects: `THREEMF_SEVERAL_PAINTED_OBJECTS`
    (faithful: two or three painted objects of a 3MF load as that many
    objects; six painted jobs byte-identical),
    `PAINTED_SEVERAL_OBJECTS_WIPE_INTO_INFILL` (ToolOrdering.cpp 4152-4170:
    `entity_map` is keyed by entity and object; two painted cubes by layer
    with a tower 88.40% to byte-identical, the BambuStudio-format project
    88.56% to byte-identical), `THREEMF_SEVERAL_INLINE_OBJECTS` (bbs_3mf.cpp
    4696-4735: three plain cubes by object are refused as slicer_cli refuses
    them), `CLI_CLEARANCE_VIOLATION_EVENT` (main.cpp 11997-12033),
    `BRIM_FAKE_WIPE_TOWER` (Print.cpp 2700-2760, Brim.cpp 1096-1104: a tower
    on the tee, 97.36% to byte-identical).
  - Seams: `SEAM_SEARCH_RADIUS_DOUBLE` (SeamPlacer.cpp 624: `PI` is a
    double, so the radius is rounded to float once; the tee at layer height
    0.12, 96.82% to byte-identical), `SEAM_OCCLUSION_ALIGNED_NEAREST`
    (SeamPlacer.cpp 1505-1519: the port had both conditions inverted; rear
    seams 93.78-97.22% to byte-identical).
  - Infill: `FILL_ALIGNED_RECTILINEAR` (FillRectilinear.hpp 36-44,
    `_layer_angle` 0; five jobs 94.55-99.04% to byte-identical),
    `FILL_ANCHOR_CONCENTRIC_PIN` and `FILL_ANCHOR_LINE_PIN` (Fill.cpp
    869-978; five jobs 97.50-99.41% to byte-identical),
    `FILL_PLANE_PATH_PIN` (FillPlanePath.cpp 69-157 through Fill::fill_surface;
    the tee's octagram 66.91% to byte-identical, Hilbert 65.62% to 99.94%).
  - G-code: `FIRST_LAYER_BBOX_INSTANCE_BOXES` (GCode.cpp 1965-1984, Model.cpp
    1789-1797), `UNLIFT_TRAVEL_ACCEL` (GCodeWriter.cpp 765-780, 851-860; the
    tee with one wall 99.78% to byte-identical), `CONFLICT_QUEUE_LIBCXX_HEAP`
    (ConflictChecker.cpp 93-119: libc++'s priority queue and vector growth),
    `PRINT_EXTENTS_EIGEN_TRAFO` (PrintExtents.cpp 134-190, not on the
    slicing path), `BOUNDING_BOXF_EIGEN_CWISE` (BoundingBox.cpp 73-173),
    `PROCESS_M132_HAS_CHAR`, `PROCESS_M106_M107_HAS_CHAR` (the pin's
    `GCodeLine::has(char)`), `RESULT_RESET_ALL_MEMBERS` (the eight
    GCodeProcessorResult members the pin's reset clears),
    `MATERIAL_COLOR_MIX_FMA` (bbs_3mf.cpp 999-1000, one fused multiply-add),
    `BBS_JOIN_PATH_LEXICALLY_NORMAL` (boost::filesystem's `lexically_normal`).
  - qhull-min: `qh_qhull`, `qh_buildhull`, `qh_addpoint`, `qh_premerge`,
    `qh_postmerge`, every merge and vertex reduction, `qh_triangulate`,
    `qh_prepare_output`, bit for bit on 1,500 point sets per test (dims
    2-5). mcut-min: the kernel's `dispatch` (kernel.cpp 1558-10696) stage by
    stage against the engine's libmcut (369 kernel calls, every stage's
    locals, every output), `resolve_floating_polygons`, `preproc` through
    the kernel loop (258 cases), the connected components and the vertex,
    face and triangulation queries.
  - Verified against the pin: GCodeProcessor's commands, accessors, resets
    (`GCodeProcessorResult::reset`, `GCodeCheckResult::reset` member by
    member), `process_T`, `process_filament_change`, the seams detector
    and `CommandProcessor` (69 functions); Format/bbs_3mf's path helpers
    and material colours (21); PrintConfig's string helpers (7); Model's
    `auto_extruder_id` and `get_real_filament_id`; BoundingBox's merges;
    PrintExtents' wipe tower extents; ConflictChecker's
    `emplace_back_bucket`; Eigen's `Translation3d`, `Hyperplane`,
    `ParametrizedLine`, `Quaternion`, `AngleAxis`, dynamic constructors,
    `colwise` and `rowwise`, fixed vectors.
  - Findings: libc++'s `default_random_engine` is `minstd_rand` (48271);
    mcut's `SAFE_ACCESS` is `at()` in the engine's build, so a missing key
    throws; mcut's threaded FACE_MAP query never writes the buffer's last
    element; Eigen's expression templates are not contracted into fused
    multiply-adds where a plain C expression is; LLVM on arm64 turns
    `-(x.mul_add(y, z))` into one FNMADD, which gives +0.0 for an exact
    zero, only where its instruction selection sees the pair, so the sign
    of such a zero changed between two builds of one test (Eigen's
    Hyperplane offset, now written out as the pin's fused form). Left open: XY contour
    compensation on the live path (59.63% on the tee at 0.05),
    `infill_combination`, `reduce_crossing_wall`, solid ironing; qhull's
    runQhull setup and `its_convex_hull`; mcut's output conversion and
    entry points.
- R1047. The fixtures keep R1046's bytes with the round's fifteen new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the one hundred and twenty-two identical jobs
  stay byte-identical and twelve join them, one hundred and thirty-four in
  all (one painted cube differs with the round's gates at 0; eleven tower,
  conflict and raft jobs were already byte-identical and join as guards).
  - The command line: `CLI_GCODE_PATH_CONFLICT_REFUSAL` (main.cpp
    12177-12187: the `plate_error` event, the sentence and the conflict on
    stderr, exit 155, no plate), `CLI_TOOLPATH_CONFLICT_EVENT` (main.cpp
    324-338), `CLI_NO_CHECK_FLAG` (main.cpp 11888-11894, 12038-12045;
    PrintObject.cpp 1335's status line), `CLI_POST_SLICE_CHECKS` (main.cpp
    5337-5423: outside the printable area, the wrapping area, unprintable
    areas and first-layer filaments) with `PROCESSOR_ARC_INTERPOLATION`
    (GCodeProcessor.cpp 4945-4967: a turned tower's arcs leave the bed the
    long way round). Two cubes with the tower turned 90 degrees: exit 0 to
    exit 152 with slicer_cli's stderr and result.json.
    `BBS_VEC3_SPLIT_COMPRESS` (bbs_3mf.cpp: the split keeps empty tokens).
  - Painted objects: `BY_OBJECT_PAINTED`, `PAINTED_NO_TOWER_TOOL_CHANGES`,
    `PAINTED_NO_TOWER_FLUSH_ORDER`, `PAINTED_SEVERAL_OBJECTS_TOOL_LOOP`,
    `TIMELAPSE_Z_RESTORE_IN_LABELS`; one painted cube without a tower 99.94%
    to byte-identical; two and three painted cubes by object, and two by
    layer without a tower, byte-identical with the opt-in
    `THREEMF_SEVERAL_PAINTED_OBJECTS` (the loader takes several painted
    items; it was lower on two jobs before the print side landed, and on
    the round's final tree each of the five measured painted jobs is equal
    or better with it: by layer with a tower 57.26% to 57.31% in order, by
    object 21.19% and 51.07% to byte-identical, the BambuStudio-format
    projects refused to byte-identical by object and 88.75% by layer).
  - `EMPTY_PRINT_PIN` (Print.cpp 752-755, 2753, 2928-2930): no brim or
    skirt without objects, a panic to exit 0. `SEAM_UNDEFINED_LAST_POS`
    (GCode.cpp 6446-6456): `set_origin` moves `m_last_pos`, so the first
    seam is chosen from the bed's origin. `SEQUENTIAL_CLEARANCE_LIVE`: three
    painted cubes too close by object are refused as slicer_cli refuses
    them. `BOUNDING_BOX_EIGEN_CWISE` (BoundingBox.cpp 73-172): box merges
    through Eigen's packet FMIN / FMAX.
  - qhull-min: partitioning, `qh_findhorizon`, the new facets and their
    matching, `qh_initialhull`, `qh_check_maxout`, the merge sets and
    `qh_mergefacet`'s non-simplex branch, bit for bit on 1,500 point sets
    per test. mcut-min: the halfedge mesh (31,024 operations), the BVH,
    the preprocessing and kernel helpers, `incircle`, the constrained
    Delaunay triangulation's vertex and edge insertion and
    `triangulate_face`, libc++'s hash table order. cgal-min: the SDF
    post-processing, outlier filter and disk samplers of mesh segmentation.
  - Verified against the pin: Eigen's `cwiseMin`, `cwiseMax`, `cwiseAbs`,
    `cwiseProduct`, `cwiseQuotient`, `maxCoeff`, `minCoeff`, `AlignedBox`,
    `Translation2d`, `UnitZ`; mcut.h's definitions (35); Format/bbs_3mf's
    string and attribute helpers (9), Config's option access (6),
    PrintConfig's `get_shared_poly`, GCodeProcessor's arc predicates and
    `volumetric_rate`, ConflictChecker's `getExtrusionPathsFromEntity` and
    `LinesBucket::curRange`.
  - Findings: Eigen on the engine's build takes a 3-vector as a packet of x
    and y and a scalar z, so `cwiseMin` is FMIN, FMIN, `std::min`; qhull's
    merge comparators never return 0, so ties follow the C library's qsort
    (platform-dependent); `1 << d` with `d < 0` shifts by `d mod 32` on
    arm64; clang folds `sin` and `cos` of one argument into `__sincos_stret`.
    Left open: the flush into several painted objects' infill with a tower;
    slicer_cli's re-arrangement of a painted 3MF and its `collision_hulls`
    event; qhull's premerge and `qh_triangulate`; mcut's `dispatch`.
- R1046. The fixtures keep R1045's bytes with the round's six new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the one hundred and eleven identical jobs stay
  byte-identical and eleven join them, one hundred and twenty-two in all
  (ten differ with the round's gates at 0; a tee with the prime tower placed
  on it was already byte-identical and joins as a guard).
  - `THREEMF_FRAME_ALL_VOLUMES` (bbs_3mf.cpp 2642): the loader folds an
    object's volume offset into its instance only for an object of one
    volume, modifiers and negative volumes counted. `PLAN_OBJECT_FRAME`
    (PrintObjectSlice.cpp 2130-2133, Print.hpp 421-422, PrintApply.cpp
    151-152, PrintObject.cpp 94), tied to it: the region plan slices in the
    object's frame. A cube with a modifier part 99.33% to byte-identical, at
    Y 29 too, and beside another cube 84.37% to byte-identical.
  - `WIPE_TOWER_ROTATION` (GCode.cpp 401-437, 766-782, 997-998, 1206-1215,
    1383-1462): the driver keeps each tool change's tower-local start and
    angle, and the tower's G-code, the template's `wipe_tower_box` and the
    detour's avoid box turn as Eigen's `Rotation2Df * v` (fused rows). A tee
    with a tower and skirt at 17, 30, 45, 90 and 135 degrees, two cubes with
    a tower and brim at 30, a cube with walls on filament 2 at 60: 77-83% to
    byte-identical. `ROTATE2D_EIGEN` (TriangleMesh.cpp 1038, 1042,
    1327-1329): `rotate2d` through eigen-min; every call there turns a vector
    with x 0, where both forms agree.
  - `GCODE_PATH_CONFLICT_CHECK` (Print.cpp 2803-2830, ConflictChecker.cpp
    223-287, Print.hpp 1147-1155) and `WIPE_TOWER_CONFLICT_BUCKET` (Print.cpp
    4396, 5855-5888; ConflictChecker.cpp 229-241, 274-281): `Print::process`
    ends with the conflict check over each object's first instance and the
    fake wipe tower. Two cubes on rafts and a tee under its tower give
    slicer_cli's conflict; the command line's refusal (exit 155) and the
    `toolpath_conflict` event are not wired (kept open in
    `gcode_path_conflicts.py`). No identical job has a conflict.
  - Format/3mf (not live: Prusa-format projects): the layer height profile
    and the layer config ranges stored (3mf.cpp 2873-2963) and loaded
    (868-875, 1104-1159), the legacy print config and
    `handle_legacy_project_loaded` (1023-1044, 3244-3253); fourteen
    exporter and five importer functions verified against the pin's
    `store_3mf` and `load_3mf`.
  - cgal-min: `Triangulation_3`, `Delaunay_triangulation_3` (700 point sets:
    every cell, neighbour, finite edge and facet in order) and
    `triangulate_hole`'s default call (400 meshes, 778 holes, the cell
    blocks' address order taken as an input); MeshBoolean's and
    TextureToColor's `triangulate_hole` default to it. qhull-min: qhull's
    poly lists, `qh_createsimplex`, `qh_maxsimplex`, `qh_initialvertices`,
    the hyperplanes, `qh_distplane`, `qh_getangle`, the centrum and
    `qh_setfacetplane`, bit for bit. New crate mcut-min: Shewchuk's
    `orient2d` and `orient3d` (12,000 cases) and mcut's math.cpp (4,000),
    bit for bit.
  - Verified against the pin: ConflictChecker (twelve functions), Eigen's
    `homogeneous`, `prescale` and `pretranslate`, `Polygon::transform` (it
    summed unfused and truncated; no caller), nineteen Format/3mf functions,
    CGAL's `triangulate_hole`.
  - Findings: clang on arm64 folds the negation of `-(a*b + c)` into one
    FNMADD, `fma(-a, b, -c)`, one level deep, so an exact zero comes out +0
    where `-(fma(a, b, c))` gives -0 (qhull's hyperplanes, mcut's math).
    Left open: the command line's conflict refusal and event; the printable
    area check (slicer_cli exits 152 for two cubes with the tower turned 90
    degrees, with the same G-code); painted objects by object; qhull's hull
    construction; mcut's kernel.
- R1045. The fixtures keep R1044's bytes with the round's twelve new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the ninety-eight identical jobs stay
  byte-identical and thirteen join them, one hundred and eleven in all.
  - `ISLAND_WALLS_BEFORE_INFILL` (GCode.cpp 5973-6000, 6959-7008): an
    island's walls of every region, then its infill of every region; a cube
    with a modifier part 91.47% to 99.33%, beside a cube 83.76% to 84.37%
    (the rest is the object's frame, about one scaled unit).
    `SEVERAL_OBJECTS_REGION_FILAMENTS` (ToolOrdering.cpp 939-1017, GCode.cpp
    5479-5537): objects whose regions use other filaments share the tool
    loop; slicer_cli's two-filament project 75.79% to byte-identical, so
    `THREEMF_OBJECT_FILAMENT` is faithful now.
  - By object: `BY_OBJECT_TRAVEL_LAZY_LIFT` (GCode.cpp 8205-8240, the lazy
    lift after a layer-end time-lapse), `COOLING_PER_EXTRUDER_ADJUSTMENTS`
    (GCodeEditor.cpp 27-32, 111-131, 304-314), `SEVERAL_OBJECTS_RAFT`,
    `BY_OBJECT_RAFT_SEVERAL_FILAMENTS`, `BY_OBJECT_FIRST_LAYER_SEQUENCE`
    (ToolOrdering.cpp 529-537, 796-810): the three H2D jobs 99.6% to
    byte-identical, rafts 65.78% and 41.45%, the first-layer order 67.57%,
    all to byte-identical. `FFC_BBOX_OVERLAP_PIN` (FillFloatingConcentric.cpp
    410, 585, 604, the override layer's `BoundingBoxBase::overlap`): a
    straight line's box was undefined, so a floating line over a negative
    part's hole was missed; 99.90% to byte-identical.
  - The front end: `THREEMF_UNPRINTABLE_ITEMS` (bbs_3mf.cpp 532-536,
    4535-4537; PrintApply.cpp 147-148; GCode.cpp 2812-2814): an item with
    `printable="0"` stays out (51.43% to byte-identical) and a project of
    only such items gives the pin's export error instead of a panic.
    `THREEMF_PART_EXTRUDER_LOAD` (bbs_3mf.cpp 2686-2700). `CLI_ENGINE_RESOURCES_LINE`
    (main.cpp 2951-2961): the first stderr line; `--slice N` with several
    model files already matched slicer_cli's result.json and refusal.
    Format/3mf stores and loads the live Model (two cases against the pin;
    nothing on the command line calls the writer).
  - cgal-min: `remove_degenerate_faces` and `remove_degenerate_edges` (900
    of 900 meshes against CGAL 5.4; CGAL 5.4's degree-3 cap test compares a
    `boost::optional` and never holds), Euler operations; `triangulate_hole`
    over all triangles (494 of 494 holes), its default search needs CGAL's
    `Delaunay_triangulation_3`. qhull-min: qhull 2020.2's sets, memory
    sizes, determinants, elimination and normalisation, bit for bit
    (`references/` carries qhull 2015, which differs).
  - Verified against the pin: Orient's `area_cumulation` (libc++'s hash
    table order and sort) and `process`, Point's `transform` (row 2 summed
    alone, `e0+(e1+e2)`), Eigen's `Scaling`, `DiagonalMatrix` and
    `Rotation2D`, sixteen Emboss functions, forty-three CutSurface
    functions run by its end-to-end test, `remove_degenerate_faces`,
    nineteen GCodeProcessor commands, CoolingLine and `calc_aux_fan_speed`.
  - Findings left open: Eigen's `Rotation2Df * v` is `fma(-s, y, c*x)`
    where the port's `rotate2d` (the wipe tower's transform) does not fuse:
    1,326 of 4,000 cases differ, none at angle 0; painted objects by object;
    a modifier part's frame; qhull's hull, mcut, CGAL's 3D Delaunay
    triangulation.
- R1044. The fixtures keep R1043's bytes with the round's seven new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the ninety-six identical jobs stay byte-identical
  and two join them (two cubes with `wall_loops` 4 on a part of one, and
  two cubes whose second object's filament is past the project's),
  ninety-eight in all.
  - `THREEMF_OBJECT_PARTS` (PrintApply.cpp 1045-1091, PrintObjectSlice.cpp
    645-690): each object with modifier or negative parts, or parts with
    settings, gets a ModelGeometryRegions plan of its own and goes in
    through `Print::add_object_with_regions`; a part's settings refused to
    byte-identical, a modifier part refused to 83.76% (the pin prints an
    island's walls of every region, then the infill of every region), a
    negative part refused to 99.90% (one bridge at Z4.4, also on the single
    object path). `THREEMF_OBJECT_EXTRUDER_CLAMP` (bbs_3mf.cpp 2676-2685):
    refused to byte-identical. `THREEMF_OBJECT_FILAMENT` is opt-in (75.79%:
    `physical_region_tools` takes one region configuration for several
    objects).
  - `TIMELAPSE_TRADITIONAL_LAYER_END` (GCode.cpp 5024-5040, 5729-5745,
    6373-6394; TimelapsePosPicker.cpp 128-163, 176-294, 455-537): without a
    tower that takes it, a printer of several extruders writes the
    traditional time-lapse at the end of the layer or before a tool change,
    at the per-layer safe position. `FARTHEST_TIMELAPSE_SEVERAL_FILAMENTS`
    (GCode.cpp 4664-4755, 4818-4835, 7949-7951): the farthest point of a
    print of several filaments on a printer of several nozzles.
    `SET_EXTRUDER_RAW_HOTEND` (GCode.cpp 8948): the next tool change reads
    the raw nozzle id. `BY_OBJECT_ZSMOOTH` (GCode.cpp 3975-4100): z-direction
    wall smoothing object by object. An H2D's two cubes by object, sparse
    infill on filament 2: 71.41% (traditional), 71.49% (farthest point) and
    23.66% (smoothing) to 99.60%, 99.59% and 99.60% in order.
    `COOLING_TOOL_ATOI` (GCodeEditor.cpp 306, 552): `T1 H-1` is tool 1, as
    `atoi` reads it; no measured job moved.
    `ExtrusionEntityCollection::length` panics as the pin throws (no
    caller).
  - cgal-min: `Face_graph_output_builder` with every classification arm
    and the exact side test, `corefine_and_compute_union`, `_intersection`,
    `_difference` (312 of 312 against CGAL 5.4, 23,200 output faces) and
    `PMP::clip` (160 of 160) with its in-place branch. MeshBoolean's
    `minus`, `plus` and `intersect` on it: 432 of 432 with the pin's
    recorded orders, 428 with the fixed defaults (`A` above `B`, as the
    compiled `_mesh_boolean_do` lays out its locals). CutSurface's
    `corefine` and `clip` on cgal-min (34 of 34 and 14 of 14 recorded
    calls) and `cut_surface` end to end (13 of 13). An edge key keeps the
    halfedge it was made from: the builder reads the stored key's.
  - Verified against the pin: Orient's `find_cooling_direction`,
    `find_cooling_direction2`, `orient_for_cooling` (600 cases; double
    comparisons, fused sums, angles through float twice), SVG's overloads
    (72 files) and its `to_json` / `from_json`, Point's `get_extents`,
    CutUtils' progress ranges (2,682 operations), Time's helpers and its
    third format, Surface's free functions and SurfaceCollection's
    operations: 51 functions in all.
  - Findings left open: Orient's `preprocess` needs qhull's hull order;
    Point's `transform` row 2 matches no summation order tried; the H2D by
    object's layer with a tool change to the infill's filament (cooling and
    pre-cooling) and its move up between objects; a modifier part's order
    of walls and infill; objects on different filaments in the tool loop;
    `m_support_traditional_timelapse` is not tracked.
- R1043. The fixtures keep R1042's bytes with the round's six new faithful
  gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the ninety-two identical jobs stay
  byte-identical and four join them (two 3MF projects of two cubes with
  settings of their own, two cubes by object flushing into infill, two tees
  with "don't care" supports, a 3 mm brim and a tower), ninety-six in all.
  - `THREEMF_OBJECT_OWN_SETTINGS` (PrintApply.cpp 2214-2291): each build
    item's object settings over the print's region and object configs, the
    first object in place of the defaults, the others through the new
    `Print::add_object_with_regions`; refused to byte-identical.
    `FILAMENT_TEMP_TYPE_RESOURCES` (Print.cpp 3116-3153, main.cpp's
    resources lookup): 40 lines against the pin, with and without the
    pinned resources. Fourteen Model functions verified (the paint
    predicates, `merge_volumes`).
  - `SKIRT_SUPPORT_ISLANDS_OBJECT_SHIFT` (Print.cpp 3061-3080): the skirt's
    brim block took each object's first support islands without the
    object's shift; two tees with "don't care" supports and a brim 99.91% to
    byte-identical. `BY_OBJECT_EXTRUDER_GROUPS` (ByObjectPrintData.cpp
    117-130, 182-203): an H2D print by object 33.80% to 77.78% (the
    time-lapse of a printer of several extruders goes at the end of the
    layer, GCode.cpp 5037-5040, 6373-6394, and the farthest-point time-lapse
    with several filaments are open). `BY_OBJECT_OBJ_OVERRIDABLE`
    (ToolOrdering.cpp 1002-1008): flushing into an object's infill by
    object, byte-identical.
  - Sixty functions verified with native tests that include the pin's
    sources: ExtrusionEntity's path, multi-path and loop accessors (28),
    Slicing's layer height limits and height texture, Layer's continuity
    and accessors, ShortestPath's flips, FillRectilinear's segment appends,
    PrintObject's zero-gap pieces, Print's `convex_outline_gap`, GCode's
    `need_smooth_speed`, TreeSupport's helpers (12). The pin's
    `ExtrusionEntityCollection::length` throws; the port sums.
  - `SLICE_FACET_INTERSECTION_FMA` (TriangleMeshSlicer.cpp 277-278: one fused
    vector operation in the pin's object code; 20,000 of 20,000 values).
    SLA's `pad_blueprint` 60 of 60: MTUtils' `grid` is
    `fma(float(i), stride, start)` under clang (R1042's note blaming the
    identity slicer came from a multi-threaded C++ run). eigen-min's
    `SelfAdjointEigenSolver<Matrix3d>` with its tridiagonalization (6,000
    of 6,000 bit for bit); Orient's principal axes, projection and features
    (Eigen 5 dots a strided row in its scalar loop, and sums a select over a
    product of boolean arrays sequentially).
  - cgal-min: the triangulations generic over their traits, Epeck's
    `Projection_traits_3`, the corefinement's face triangulation (192 mesh
    pairs, 14,473 new faces), `PMP::corefine` with the named parameters
    libslic3r passes (156 pairs, CutSurface.cpp 1418-1422's parameters
    too), `Patch_container` and the border-edge walks. A second
    allocator-dependent order: CGAL compares face handles by address, so
    the triangulation's face blocks decide which halfedge an edge gets; the
    port takes their ranks as input.
  - Findings left open: an H2D print by object's time-lapse; z-direction
    wall smoothing by object; modifier parts and objects on another
    filament in a 3MF project; the corefinement's output builder; CutSurface
    still replays its corefinement from vectors; Thread's per-OS calls
    would need unsafe code.
- R1042. The fixtures keep R1041's bytes with the round's seven new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the seventy-five identical jobs stay
  byte-identical and seventeen join them (sixteen prints by object of two
  and three cubes, a cube with a box and two tees with supports, one or
  several filaments, with and without a tower, skirt or brim; and one tee
  with "don't care" supports at heights of their own without a tower),
  ninety-two in all.
  - `CLI_ARRANGE_EXCLUDE_SCALED_TRUNC` (main.cpp 3739-3744): the bed's
    excluded region's corners are scaled with `scaled()`, which truncates
    (the X1 Carbon's 18 mm edge is 1,799,999 units); printing by object
    places the second object against that edge, so the one unit was its x.
    Localized by including main.cpp in a native harness.
    `THREEMF_CONFIG_OVER_PROJECT` (main.cpp 9548-9582): `--config` is loaded
    over the project's configuration. `CLI_ARRANGE_FILAMENT_TEMP_TYPE`
    (ModelArrange.cpp 146-155).
  - `BY_OBJECT_SEVERAL_FILAMENTS` (ByObjectPrintData.cpp 86-208;
    ToolOrdering.cpp 478-553; PrintConfig.cpp 8813-8846: no prime tower by
    object; GCode.cpp 3393-3406, 5367-5401): a tool ordering per object, the
    next object starting on the previous one's last filament, the tool
    change before the next object. `BY_OBJECT_OVERHANG_WINDOW` (GCode.cpp
    8376-8384). `DONTCARE_OWN_LAYERS_PASSES`. Two cubes by object with the
    sparse infill on filament 2 67.51% to byte-identical, three cubes
    51.45%, walls on filament 2 52.46%, two tees with "don't care" tree
    supports 42.15%, all to byte-identical.
  - `PAD_BLUEPRINT_IDENTITY_SLICE` (Pad.cpp 483: the identity slicer): 1 to
    47 of 60 outlines equal; the other 13 differ by one unit where the
    identity slicer's loops start and which facet's copy of a shared point
    they keep. VoronoiOffset's `offset` and `edge_offset_contour_intersections`
    on the faithful diagram (590 offsets; the pin's `lerp` is
    `(1-t)*a + t*b`; the pin's offset dereferences a null edge on 6 of 596).
    Orient's `argsort` through libc++'s sort and `target_function` with
    clang's contractions; Clipper2's `ScalePath` family.
  - cgal-min: `Intersection_of_triangle_meshes` (480 mesh pairs, 10,363
    nodes, every visitor call equal; the edge-to-faces map is Boost's
    unordered container, whose iteration order numbers the nodes, ported
    from Boost 1.90), the corefinement visitor up to its edge splits with
    `Euler::split_edge` (336 pairs, 7,097 splits), `orient_to_bound_a_volume`
    and `does_bound_a_volume` with `Side_of_triangle_mesh`, the components
    and `CGAL::Random` (300 meshes); MeshBoolean's `does_bound_a_volume`
    (240 meshes, 60 throws). `filter_intersections` orders the face and edge
    boxes by where the allocator placed the two vectors: the port takes the
    order as a parameter.
  - Findings left open: the bed-mesh hull of tees with a brim and supports
    (the live support layers have no `support_islands`); grouping several
    extruders by object; the filament temperature types of a `slicer_cli`
    that finds its resources; the identity slicer's loop starts; 3MF
    objects with settings of their own; the corefinement's face
    triangulation.
- R1041. The fixtures keep R1040's bytes with the round's eight new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the seventy identical jobs stay byte-identical
  and five join them (two 3MF projects of two objects from `slicer_cli`'s
  export, and two tees with "don't care" supports with a tower, without a
  tower and with normal supports), seventy-five in all.
  - The owner's decision: only third-party code that is mathematics for
    slicing is ported. `scripts/parity/third_party.py` lists TBB, nlohmann,
    cereal, miniz, expat, fast_float, semver, ankerl and boost's utilities
    as not ported on purpose (rayon, serde, zip, quick-xml and std do their
    work) and leaves them out of the count; boost's multiprecision,
    rational and graph traits are counted apart as boost (maths). The
    script also sees types a `macro_rules!` declares and hand-mapped
    constants, and PMP's `triangulate_hole` is mapped as not ported.
  - `THREEMF_SEVERAL_OBJECTS`: a project the merged load refuses (meshes in
    model parts, several build items) whose objects are plain is sliced one
    PrintObject per build item (frame, paint frame, raw local mesh,
    occlusion volume, object and label ids); two cubes and a cube with a
    tee refused to byte-identical. `CLI_ARRANGE_FLOATS_EXACT` (main.cpp
    4092-4095, 4208-4223, 4556-4563). `REGION_SET_DESERIALIZE_ALL_KEYS`: six
    fuzzy-skin options. `get_instance_arrange_poly` and five more
    ModelArrange functions in model_arrange.rs, verified.
  - `BY_OBJECT_EXPORT` (GCode.cpp 3366-3477, 2421-2450, 2503-2521; Print.cpp
    3017-3058): several objects of one filament without a tower printed one
    after the other, with the between-objects block, the summed layer count,
    the cooling buffer per object and a skirt per object. Two cubes 51.52%
    to 99.98%, three 36.11% to 99.97%, a cube with a box 70.33% to 99.98%;
    the rest is the arrangement's second object 10 scaled units off.
  - `SEVERAL_OBJECTS_DONTCARE_SUPPORTS` (GCode.cpp 5822-5830; the wipe into
    each object's supports with per-instance results),
    `WIPING_SUPPORT_VOLUME_DOUBLE` (ToolOrdering's `mark_wiping_extrusions`
    in double), `SKIRT_SEVERAL_OBJECTS_SUPPORTS`: two tees with "don't care"
    supports 74.28% (tower), 79.60% (no tower) and 80.04% (normal) to
    byte-identical; with a 3 mm brim 97.80% to 99.91%.
  - `TRIANGULATE_WALL_SQ_DST_FMA` (TriangulateWall.hpp 38-43: one fused
    operation in the pin's object code); SLA/Pad's `create_pad` 20 of 20
    meshes, SLAPrint's configurations 400 of 400, SLAPrintSteps' labels and
    face hashes, MeshBoolean's mesh conversions; the engine's build has no
    SLA/Hollowing.cpp (OpenVDB), so hollowing cannot be compared.
  - cgal-min: `box_self_intersection_d` and `box_intersection_d` (195 cases,
    157,018 pairs in CGAL's order), `does_self_intersect` and
    `self_intersections` on them (416 meshes); Epeck's lazy `Point_3` with
    the plane-line and line-line constructions and four predicates; the
    corefinement's intersection nodes (3,277 bit-equal), edge-face
    intersection types (12,354 pairs), coplanar triangles (1,567 points),
    the box filter (300 mesh pairs), `copy_face_graph` and
    `Face_filtered_graph` (488 copies). Gmpq adds over a shared denominator
    without growing it (a test from 237 s to 1.2 s).
  - Findings left open: the arrangement's second object in a by-object
    print; the bed-mesh area of tees with a brim and supports (0.25 mm);
    several filaments by object; 3MF objects with settings of their own;
    print.rs's filament temperature table, which is not slicer_cli's
    `filament_info.json`; `sla::pad_blueprint` (1 of 60 meshes); the
    corefinement's later stages.
- R1040. The fixtures keep R1039's bytes with the round's eleven new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the sixty-four identical jobs stay
  byte-identical and six join them (two tees with normal and with tree
  supports sliced together; a tee with ooze prevention, a skirt and
  supports; a tee with `skirt_height` 3; a tee with a draft shield; a tee
  with ooze prevention and a skirt through `--slice`), seventy in all.
  - `CLI_ARRANGE_SUPPORT_BRIM_WIDTH` (ModelArrange.cpp 158-181): the
    arrangement item's brim width is 6 mm for normal supports and
    `max(24, raft_first_layer_expansion)` with `has_tree_support` for tree
    supports, with the item's height and name; two tees with supports
    44.73% (normal) and 39.43% (tree) to byte-identical.
    `CLI_ARRANGE_TOWER_POSITION` (main.cpp 4621-4636): the tower position
    the arrangement clamps reaches the slice. `CLI_ARRANGE_FRONT_END_CONFIG`
    (main.cpp 11341, 11596): the arrangement reads the settings before the
    filament lists are aligned (with one `filament_diameter` entry the
    aligned lists dropped the tower item of two cubes).
  - `OOZE_PREVENTION_STANDBY` (GCode.cpp 2266-2298, 332-376, 8710-8713,
    8983-8985; GCodeWriter.cpp 136-180): the standby points on the skirt,
    the standby travel and temperature before a tool change and the M109
    after it. `SKIRT_OTHER_LAYERS` (GCode.cpp 4530-4566, 5760-5786;
    `Print::has_infinite_skirt`): the skirt on layers above the first while
    `skirt_height` asks for it or the skirt is infinite. The tee with ooze
    prevention and a skirt 8,372 of 11,839 to byte-identical; `skirt_height`
    3 11,806 of 11,842 and the draft shield 8,398 of 11,839 (gates =0) to
    byte-identical.
  - `SEVERAL_OBJECTS_OWN_SUPPORT_LAYERS` (ToolOrdering.cpp 305-347, 557-603,
    1112-1194): several objects whose support layers lie at the same own
    heights; `FIRST_LAYER_HULL_SEVERAL_OBJECTS` (Print.cpp 3061-3080: each
    object's first-layer islands at its own origin for the G29 area);
    `OVERHANGS_PRINT_FRAME` (GCode.cpp 8384-8436). tests/rust-engine/
    several_objects_supports.py joins the shell suite.
  - `SET_DESERIALIZE_ALL_KEYS`: 45 PrintConfig and 57 PrintObjectConfig keys
    that `set_deserialize` dropped go through `apply_key_value`; a native
    test sets every one of the pin's 601 options and compares 95 fields.
    `filament_soluble` and `filament_is_support` stay out (FIDELITY note:
    the port still reads their scalars as every filament's flag; routing
    them broke an identical job), `support_interface_pattern` too
    (`apply_key_value` does not parse the screen's values).
  - `EIGEN_MIN_SEAM_DOT3F_PIN` (SeamPlacer.cpp 198, 846: `Vec3f::dot` through
    eigen-min's `dot3f`; nalgebra's float dot matches Eigen's on 4,603 of
    5,000 pairs); `FILL_ADAPTIVE_SAT_FMA_PIN` (FillAdaptive.cpp 61-63, 88-157,
    1454-1455: FillAdaptive's own `Vec3d` dot and cross were unfused, so
    R1039's `EIGEN_VEC3_ARITH_PIN` did not reach them; clang fuses 28
    operations in the pin's `triangle_AABB_intersects`): 5,000 of 5,000 and
    6,000 of 6,000 cases equal. The seam placer's and the G-code processor's
    float norms are measured equal to Eigen's. `sample_curved_edge` (with
    `discretize`, `parabola_y`, `get_point_projection` fused as clang
    fuses them, 3,638 of 3,638 points) and `skeleton_edges_rough` (300
    diagrams) on the faithful diagram; boost's `discretize` never returns
    on a curved edge with a NaN end, on an unrepaired diagram.
  - cgal-min: one `Surface_mesh` (cut_surface.rs's port written from CGAL
    5.4 moved into cgal-min, cut_surface.rs re-exports it; indices are u32
    as CGAL's); `stitch_borders` (208 meshes, 1,283 pairs stitched, the
    whole mesh state equal), `does_self_intersect` (400 meshes; the box
    pairs come from a one-way scan, not `box_self_intersection_d`: the
    answer is an OR of exact symmetric tests); `Lazy_exact_nt`'s interval
    stage and `to_double` (300 expression graphs, 1,353 `to_double` calls
    bit-equal); `do_curves_intersect` (300 segment sets). VoronoiUtilsCgal's
    planarity checks run on the faithful diagram (300 diagrams), and
    MeshBoolean's `does_self_intersect` for both mesh types (240 meshes).
  - The checklist's third-party section now sees types a `macro_rules!`
    declares (the Surface_mesh indices), and PMP's `triangulate_hole` is
    mapped as not ported (the name had matched the constrained
    triangulation's own `triangulate_hole`).
  - Findings left open: "don't care" supports on several objects; several
    objects whose support layers lie at different heights; several objects
    with other settings (needs #55 step 2); printing by object and #55 step
    2 (plans in the round's notes, no code); `cli_arrange_floats` reads
    configuration doubles back through six-digit text;
    `remove_degenerate_faces`, `orient_to_bound_a_volume`, PMP's
    `triangulate_hole` and the corefinement.
- R1039. The fixtures keep R1038's bytes with the round's seven new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the sixty identical jobs stay byte-identical and
  four join them (two cubes of 25.6 and 10.2 mm with a prime tower and a
  brim, and without a tower; a tee on two filaments without a tower with
  `single_extruder_multi_material` off and a skirt, and with ooze
  prevention), sixty-four in all.
  - `SEVERAL_OBJECTS_HEIGHTS` (ToolOrdering.cpp 557-575, 814-827; GCode.cpp
    1730-1790): objects of different heights on the same layering share the
    tool loop, the object of the most layers leading; the two cube jobs
    17,771 of 19,824 and 14,418 of 19,391 to byte-identical.
    `SEVERAL_OBJECTS_SUPPORTS` (ToolOrdering.cpp 557-603, 1112-1194; GCode.cpp
    5262-5300, 5876-5912): several objects with both support filaments set
    take the tool loop; two tees with supports and a tower 7,118 of 16,363
    to 8,939 of 19,986 (placement: below).
  - `FILAMENT_OWN_RETRACTION` (Extruder.cpp 100-148, GCodeWriter.cpp 78):
    without `single_extruder_multi_material` each filament keeps its own
    retraction state; the tee with a skirt 11,838 of 11,841 to
    byte-identical, with ooze prevention and no skirt byte-identical.
    `NOZZLE_STATUS_FLUSH` (GCode.cpp 8754-8776): a change to the other
    extruder or to a filament of another nozzle flushes from what the
    processor's nozzle status holds there (nothing for an empty nozzle); an
    H2D tee without a tower has the pin's filament totals and tool changes
    (tests/rust-engine/set_extruder_branches.py), 5,752 of 8,456 to 5,789 of
    8,441 in order.
  - `EIGEN_VEC3_ARITH_PIN`: `Point3F::dot` (Eigen 5's packet of two
    products, `predux`, then the fused third), `Point3F::cross` (each
    difference fused) and `PointF::cross` (Point.hpp `cross2`, the left
    product fused) through eigen-min; 5,000 of 5,000 pairs equal to Eigen
    5.0.1 for each (=0: 4,671, 2,965 and 3,664). `EIGEN_MIN_FILL_ADAPTIVE_PIN`
    (FillAdaptive.cpp 404-415, 1463, 1504, 1510-1512): the octree's rotation
    through eigen-min's quaternion product, `toRotationMatrix`,
    `_transformVector` and lazy 3x3 product; 2,000 of 2,000 rotated centres
    equal (nalgebra: 599). A coverage run over twelve identical jobs found
    nalgebra still live in the seam placer's float norms and dots (5.6
    million calls at SeamPlacer.cpp 1072) and one norm of the G-code
    processor; R1038's records said none was.
  - `CUT_PLANE_INVERSE_QUATERNION` (Model.cpp 2238-2266): the cut plane's
    inverse matrix from Eigen's quaternion product (the three AngleAxis
    matrices multiplied one by one were 1-2 ulps off); 27 more Model
    functions verified, 1,369 lines equal.
  - cgal-min: `Exact_predicates_exact_constructions_kernel::Point_2` on exact
    rationals, `Arr_segment_traits_2`, `Surface_sweep_2` with CGAL's
    `Multiset` (its red-black tree: stale status-line entries make
    `find_lower` depend on the tree's shape) and events in a
    `Compact_container` (a freed event's slot is reused, so a stale
    left-event pointer can equal the next event):
    `compute_intersection_points` 260 cases, 4,299 points equal to CGAL 5.4
    in order. VoronoiUtilsCgal's `is_voronoi_diagram_planar_intersection`
    runs on it (the pin calls it only in an assert).
    `repair_polygon_soup`, 300 of 300 soups. Triangulation's input checks
    run in debug builds; Emboss's 80 cases now all whole.
  - VoronoiVisualUtils' `color_exterior`, `retrieve_point` and
    `clip_infinite_edge` (300 diagrams, 4,556 edges) and VoronoiOffset's
    `signed_vertex_distances` (300 diagrams) on the faithful diagram, bit
    for bit; `sample_curved_edge` is untested (boost's `discretize` did not
    return on one generated diagram). SlicingAdaptive's `prepare` (Eigen's
    fused cross, the zero guard of `normalized`, libc++'s sort, the fused
    `lerp`), `next_layer_height` and `horizontal_facet_distance`, and
    `layer_height_profile_adaptive`: 240 objects equal to the pin's (no
    caller outside the GUI, no gate).
  - Findings left open: the arrangement's brim width for supports
    (ModelArrange.cpp 158-176; several model files with supports are
    placed 5 mm closer per side); ooze prevention with a skirt (the infinite
    skirt and `OozePrevention`); printing by object and #55 step 2 (plans
    in the round's notes, no code); 62 keys `set_deserialize` drops, of
    which `reduce_crossing_wall` and `travel_speed_z` differ downstream
    (travel paths, the time estimate); nalgebra in the seam placer.
- R1038. The fixtures keep R1037's bytes with the round's fourteen new
  faithful gates on and =0; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the fifty-two identical jobs stay byte-identical
  and eight join them, sixty in all.
  - `SEVERAL_OBJECTS_TOOL_LOOP`: objects of one region configuration and
    layer height without supports, paint or raft take the per-feature tool
    path: the tool ordering collects every object's filaments per layer
    (ToolOrdering.cpp 305-347), the tower is planned over all objects
    (457-469), and the export prints one filament at a time across the
    objects, each with its `; OBJECT_ID`, label, origin, brim and islands
    (GCode.cpp 5698-6010, 5843-5873; the end label after the tool change's
    retract, 881-882, 947, 8680-8683). Two cubes with a tower and a brim
    22,766 of 26,399 to byte-identical; two cubes without a tower 38,576 of
    38,816 to byte-identical. `SKIRT_SEVERAL_OBJECTS_BRIM` (Print.cpp
    2893-2926), `HEIGHT_TAG_FORCE_ONCE` (GCode.cpp 7900-7904; one cube with
    walls on the second filament and a tower had one line too many).
  - `SUPPORT_OWN_LAYERS_PASSES` (ToolOrdering.cpp 305-347, 1112-1194;
    GCode.cpp 5713-5719): two support filaments without a tower 9,062 of
    9,159 to byte-identical. `NOZZLE_CAN_PRINT_LAYER_PIN` (GCode.cpp
    5316-5355, 5390-5397; no job reaches it) and `FIRST_LAYER_PHASE_PIN`
    (GCode.cpp 4844-4911, in place of `layer_index == 0`; no job moves).
  - `TRIANGULATION_CGAL_CDT`: cgal-min's `Triangulation_data_structure_2`,
    `Triangulation_2` (the zig-zag walk with its rand48 coin),
    `Constrained_triangulation_2` and `Constrained_Delaunay_triangulation_2`,
    264 cases and 39,684 faces equal to CGAL 5.4 in its face order;
    `Triangulation::triangulate` on it, 316 cases and 24,644 triangles equal
    to the pin's (its callers write no G-code).
  - `EIGEN_MIN_COL_PIV_QR_PIN`: Measure.cpp 807-814 on eigen-min's
    ColPivHouseholderQR (nalgebra gave the minimum-norm solution, not
    Eigen's basic one), 1,700 cases bit for bit; JacobiSVD, eulerAngles,
    Quaterniond, AngleAxisd and the transform products moved into eigen-min.
    The crates.io `boostvoronoi` is built by no fixture and no identical
    job (probe `VORONOI_REACH_PROBE`); against Boost it is nondeterministic
    on 2 of 600 generated inputs and attributes 1,728 of 12,480 cells
    differently.
  - `THREEMF_PRODUCTION_PARTS`: a 3MF's objects in `3D/Objects/*.model`
    parts are read (slicer_cli's `--export-3mf` of one cube was refused,
    now byte-identical). `PRINT_SEQUENCE_LOAD_PIN`: `print_sequence` reached
    the config block but not the live config (`set_deserialize` had no arm
    for it); the timelapse and slice warnings of printing by object now
    match. `FILAMENT_FLAGS_LIST_PIN`: `filament_soluble` / `filament_is_support`
    per filament. `SLICE_WARNINGS_PIN` (GCodeProcessor.cpp 2885, GCode.cpp
    2089-2106, main.cpp 314-323). `EXPAT_DUPLICATE_ATTRIBUTE`,
    `EXPAT_INTERNAL_ENTITIES`: 18 crafted documents equal to libexpat.
  - Findings left open: printing by object (GCode.cpp 3860-3990); several
    objects with supports or different settings; a project of several
    objects (#55); Epeck and the corefinement; slicing_adaptive's `prepare`
    without clang's fused cross product and with a stable sort where the pin
    sorts unstably.
- R1037. The fixtures keep R1036's bytes with the round's nine new faithful
  gates on and =0; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the forty-seven identical jobs stay byte-identical and five
  join them (the calibration project on a raft under a 0.12 mm height range,
  the pillar with the first filament a support filament, the pillar with
  sparse infill on the second filament and no tower, and an H2D job in the
  multi-diameter mode with one nozzle diameter, from an STL and from the
  calibration project), fifty-two in all.
  - The owner's decision of R1036: every third-party function libslic3r
    calls is ported faithfully in a minimal crate named after the library,
    with no crates.io stand-in where its numbers or order can differ. The
    checklist has a section 'Third-party code' (`scripts/parity/third_party.py`,
    names mapped by hand in `scripts/parity/third_party_map.json`): 22
    libraries, 127 of 779 symbols ported or verified, 167 stand-in call
    sites listed one by one.
  - `crates/eigen-min` (no dependencies, files named after Eigen's headers;
    `crates/eigen-transform` now re-exports it): the fixed-size 3x3 inverse
    and determinant in float and double, the affine `Transform3d` inverse,
    HouseholderQR and FullPivHouseholderQR (moved from curves.rs) and
    PartialPivLU's unblocked path, each bit for bit with Eigen on 1,500
    matrices. `EIGEN_MIN_INVERSE_PIN`: the engine's nalgebra inverses at
    TriangleSelector.cpp 349, 399, 1446, 2400, PrintApply.cpp 566 and
    Measure.cpp 61, 306 go through it.
  - `crates/cgal-min` (no dependencies, files named after CGAL 5.4's
    headers): `orientation_2`, `orientation_3` and
    `side_of_oriented_circle_2` with CGAL's static filter, interval stage and
    exact stage (11,424, 3,500 and 5,000 cases with thousands of degenerate
    ones, equal to CGAL); `spatial_sort` with boost's rand48 shuffle (200
    point sets, index order equal); `Compact_container`; the `Surface_mesh`
    port and its helpers moved from texture_to_color; `orient_polygon_soup`,
    `polygon_soup_to_polygon_mesh` and `duplicate_non_manifold_vertices`.
    VoronoiUtilsCgal's parabola predicates now run CGAL's filtered path (the
    plain double version disagreed on 1,876 cases); nothing on the slicing
    path calls them.
  - `TOWER_CPP_DRIVER_MULTI_DIAMETER_MODE` (Print.cpp 4225, WipeTower.cpp
    2054-2062) and `TOWER_OUT_WALL_WIDTH_TAG` (the out-wall-only block's
    `; LINE_WIDTH:` from its writer's capped width, WipeTower.cpp 708-722,
    8215-8228): the H2D job with the mode on and one nozzle diameter 68.79%
    to byte-identical (99.57% with the second gate =0).
  - `TREE_VARIABLE_LAYER_HEIGHTS_PIN` (Print.cpp 1519-1532,
    SupportParameters.hpp 199-211): a raft under a 0.12 mm range 14,328 of
    14,784 to byte-identical. `SET_INITIAL_EXTRUDER_PIN` and
    `SET_EXTRUDER_MULTI_PIN`: the multi-extruder arm of GCode::set_extruder
    (GCode.cpp 8617-8988) for the first filament after the preamble
    (3276-3282) and for tool changes without a prime tower; the pillar with
    the first filament a support filament 12,582 of 12,668 to
    byte-identical, sparse infill on the second filament without a tower
    6,087 of 6,525 to byte-identical.
  - `FILAMENT_MAP_LIMITED_PIN` (`GCodeProcessor::check_multi_extruder_gcode_valid`,
    GCodeProcessor.cpp 1785-1963, run between processing and finalizing,
    GCode.cpp 2129-2139), `TIMELAPSE_WARNING_EVENT`,
    `FILAMENT_UNPRINTABLE_EVENT`: the events equal to `slicer_cli`'s on the
    recorded jobs; `toolpath_outside_bed` cannot fire from `slicer_cli`
    (only the GUI's viewer sets it). The settings file's retraction overrides
    call the verified `apply_multi_nozzle_retraction_length`.
  - The TriangleMesh class moved from model.rs to triangle_mesh.rs, re-exported.
  - Findings left open: CGAL's constrained Delaunay triangulation (about
    2,000 lines; Triangulation.cpp's callers write no G-code); Epeck and the
    corefinement; `surface_mesh.rs` was written from CGAL 6.1.1 and is to be
    re-read against 5.4; a second `Surface_mesh` port in cut_surface.rs;
    the crates.io `boostvoronoi` diagram is the engine's `VoronoiDiagram`
    type, so moving to the faithful crate changes every walker; Measure.cpp
    813's ColPivHouseholderQR; `slice_warning` and `toolpath_conflict`;
    several objects with supports and brims (#55 too).
- R1036. The fixtures keep R1035's bytes with the round's twelve gates on and
  =0 (eleven new faithful gates, and `TAUBIN_NEWTON_FMA_PIN` made faithful);
  the three-gate arm stays byte-identical to the one-worker `slicer_cli`; the
  forty-three identical jobs stay byte-identical and four join them (the
  cube with a prime tower and no tool change, the calibration project on a
  raft with a height range of five walls, the pillar on "don't care" support
  filaments with a support filament and with a soluble filament), forty-seven
  in all.
  - `CONFIG_STRUCT_DEFAULTS_PIN`: `load_bambustudio_settings` starts
    PrintConfig, PrintObjectConfig and PrintRegionConfig from the def
    table's defaults, which equal the pin's (102 keys differed, among them
    `wipe_tower_x` / `wipe_tower_y`, 0 / 0 against 15 / 220, PrintConfig.cpp
    7054-7062); `retract_when_changing_layer` is set into its own field.
  - `CONFIG_STRINGS_LIST_SPLIT`: a settings file's strings lists go through
    `escape_strings_cstyle` / `unescape` as `load_json_config` does (main.cpp
    795-826): `filament_diameter_map` "0.4;0.6" is two entries and the plate
    is refused as `slicer_cli` refuses it. `MULTI_NOZZLE_RETRACTION_LENGTH`:
    a nil `retraction_length` scaled to the nozzle's diameter
    (PrintConfig.cpp 10552-10571; 8 configurations equal to the pin's
    `compute_filament_override_value`).
  - `PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR`: `normalize_fdm_1` (PrintConfig.cpp
    8802-8808), which `Print::apply` runs on its copy of the configuration
    (PrintApply.cpp 1323-1325), empties the filament diameter map when the
    configured nozzle diameters are all equal: an H2D job with the mode on
    and a map of 0.4 / 0.8 that the port refused with "Nozzle assignment
    error" slices (68.6% in order; the mode's other effects are open). The
    plate refusal still reads the front end's map (main.cpp 11941-11970).
  - `TOWER_WIPE_ORIGIN_ZERO`: the writer's origin is still 0 at the first
    layer's tower exits (GCode.hpp 176), so the wipe is clipped in the bed
    frame (GCode.cpp 477-484, 526-529, 6446-6456): the cube with a tower and
    no tool change 26,486 of 26,487 to byte-identical, on the defaults too
    with `CONFIG_STRUCT_DEFAULTS_PIN`.
  - `RAFT_OWN_LAYER_HEIGHTS`: an object with its own height ranges or layer
    profile on a raft is laid with `update_layer_height_profile`
    (PrintObject.cpp 3925-3968): a range with five walls 7,272 of 14,864 to
    byte-identical; a 0.12 mm range 6,393 of 13,892 to 14,328 of 14,784.
    `SUPPORT_SOLUBLE_ARMS`: "don't care" supports with a soluble or support
    filament print in the tool loop, skipping those filaments (GCode.cpp
    5334-5375): 31,482 of 35,898 and 31,456 of 35,934 to byte-identical.
  - `CLIPPER_OPEN_PATHS_PIN`: `diff_pl` runs `_clipper_pl_open(ctDifference)`
    on the port's ClipperLib (ClipperUtils.cpp 909-938), 29 to 600 of 600
    cases equal; every open-path overload under its C++ name, 600 of 600.
    `TAUBIN_NEWTON_FMA_PIN` (faithful now): clang vectorizes the moment loop
    two points at a time unfused and fuses the scalar remainder; 1,500 of
    1,500 fits equal (live through `circle_ransac`). `fit_polynomial` solves
    with a port of Eigen's float HouseholderQR (unblocked; the blocked
    update runs only past 48 columns): `curves_fits_native_parity` passes,
    400 of 400.
  - Surface and SurfaceCollection (`SURFACE_COLLECTION_CONTAINS_BORDER`,
    `SURFACE_COLLECTION_SIMPLIFY_PIN`, `SURFACE_TYPE_COLOR_SUB_TOP`; nothing
    on the slicing path calls them), Config's option types and accessors,
    Model, Slicing's height profile (clang's fused operations in
    `smooth_height_profile` and `adjust_layer_height_profile`), ShortestPath,
    ExtrusionEntityCollection, FillBase, Flow: native tests against the pin.
    Algorithm/LineSegmentation now lives in the file named after it; the
    simplified copy without a caller is gone, with the twelve unit tests of
    its stub segmentation; the faithful port's five tests moved with it.
  - Findings left open: several objects with supports (the per-feature tool
    path takes one object) and several objects' brims with a prime tower;
    the raft's 0.12 mm range; `filament_map_limited`; a 3MF project of
    several objects (#55); the TriangleMesh class still in model.rs.
- R1035. The fixtures keep R1034's bytes with the round's eight new faithful
  gates on and off; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the thirty-eight identical jobs stay byte-identical and five
  join them (the pillar under a slab with two support filaments under normal
  and tree supports, on "don't care" filaments with two skirt loops, with a
  3 mm brim too, and with only the interface filament set), forty-three in
  all. The round's code was committed without its records; this entry, the
  map, the checklist and the evidence were added after it was verified.
  - `SUPPORT_FILAMENT_PASSES`: an object with supports takes the per-feature
    tool path when its support filaments are set; ToolOrdering::collect_extruders
    gives each support layer's base and interface filament to the layer's
    tools (ToolOrdering.cpp 1112-1194), the tower driver takes the support
    layers, and the export prints the base in the support filament's pass and
    the interface (then its ironing) in the interface filament's, each after
    the pass's `; OBJECT_ID` line, the supports' brim first (GCode.cpp
    5262-5422, 5876-5912). Normal supports 7,504 of 9,186 in order to the same
    bytes; tree supports 26,982 of 26,999 to the same bytes.
  - `SUPPORT_DONTCARE_PASSES`: "don't care" support filaments (0) push 0 into
    the layer tools, `is_support_overriddable_and_mark` (ToolOrdering.cpp
    1191-1193), the wipe arm runs for `flush_into_support`, the overrides are
    kept per layer and the support is printed in the overriding filament's
    wipe pass, otherwise with the layer's first filament (GCode.cpp 5292-5306,
    5333-5401); one support filament set and the other "don't care" takes the
    layer's first filament that is not the interface's. Tree supports on
    "don't care" filaments with sparse infill on the second filament and two
    skirt loops 13,915 of 23,646 to the same bytes; the interface filament
    alone byte-identical.
  - `TOWER_ROLE_SINGLE_TOOL_LAYER` (GCode.cpp 5755-5757 on a layer of one tool
    above the last tool change) and `SKIRT_AFTER_FIRST_TOOL_CHANGE_SUPPORT_BRIM`
    (R1034's deferral for an object whose supports go in the tool loop:
    tower, skirt, `; OBJECT_ID`, the supports, the brim, the islands; GCode.cpp
    5876-5937): with a 3 mm brim 13,986 of 23,716 to the same bytes.
  - `CLI_MODEL_LOAD_PIN`: cli_model_load.cpp's load sequence (110-280): the
    run's Model, per file `Model::read_from_file` moved into a temporary
    (`Model(Model&&)` default-constructs its `wipe_tower`, a new id; Model.hpp
    1807), `ensure_on_bed`, `Model::add_object` clones; the object ids of
    `result.json` and the label ids of the export come from the counter. One
    to eight cubes byte-identical with equal ids.
  - `STATUS_LINES_PIN`: `Print::set_status` at the pin's points (PrintObjectSlice.cpp
    277, 1098, 1128, 1130, 2143; PrintObject.cpp 482, 909, 1163, 1295, 1338,
    1359, 1377, 1395, 1413; Print.cpp 2610, 2845-2852; GCode.cpp 3859), printed
    by the slice mode as `SliceProgress` events (main.cpp 11842-11865); the
    port's own "Print time" status line, which the pin does not make, goes.
    Every progress line equal for two and three cubes and `--slice 0`; the
    `config_substituted` events (main.cpp 216-228) equal on a settings file
    with two bad enum values.
  - `MTL_TEXTURE_OPTIONS`: `map_Kd`'s options skipped as objparser.cpp 379-478
    skips them (27 materials equal to the pin's `mtlparse`, 18 differed).
    `objbinsave` is byte-identical; the pin's `objbinload` cannot read its
    own files (the version is written as `size_t` and read as `int`).
  - `CIRCLE_CENTER_FMA_PIN`: `circle_center`'s determinant fused as clang
    fuses it (collinear points give the pin's finite centre; used by
    `circle_ransac` for a circular bed). `TAUBIN_NEWTON_FMA_PIN` (opt-in):
    the Taubin fit with clang's fused operations is equal on 90.5% of fits,
    the rest differ by ulps (not localized).
  - Native tests against the pin: `draw` / `draw_outline` of SVG and its JSON
    dumps (the header's indentation, `to_svg_coord` in float, the default
    offset truncated, `dump(4)` fixed; debug output only), the SLA bicubic
    kernels' coefficients, Point's `to_string`, the boost::polygon traits of
    Polygon and ExPolygon, the clipper's `PointIsVertex`, the circle fits,
    `convex_polygons_intersect`, Arachne's `ExtrusionLine` (eleven
    functions), the sloped extrusion loops (sixteen functions; the lerp, the
    scaling by 0.00001 and the speed mapping fused or rounded as the pin
    does, `subtract_expolygons` through the vendored ClipperLib; nothing live
    calls them), the binary OBJ writer.
  - Findings left open: the port's `PrintConfig` struct defaults
    `wipe_tower_x` / `wipe_tower_y` are 0, the pin's 15 / 220 (PrintConfig.cpp
    7054-7062); `clipper_utils::diff_pl` (the geo-clipper approximation)
    differs from ClipperUtils' on 382 of 400 polylines against rectangles;
    the live 3MF path cannot read a 3MF with the production extension, which
    a project of several objects needs (#55); `filament_map_limited`;
    `fit_polynomial` (Curves.hpp 51) solves with nalgebra's QR, not Eigen's
    float `householderQr`: its new native test, committed failing (400 of
    400 fits off by ulps), is ignored with that reason until it is ported.
- R1034. The fixtures keep R1033's bytes with the round's sixteen faithful
  gates on and off; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the twenty-eight identical jobs stay byte-identical and ten
  join them (support cubic and adaptive cubic on the pillar and on the
  Benchy, support cubic on the calibration project with a settings file, the
  pillar with a tower and two skirt loops with and without a brim, two cubes
  with a skirt, two and three cubes with `--slice 1`), thirty-eight in all.
  - `FILL_ADAPTIVE_OCTREE_PIN`: `PrintObject::prepare_adaptive_infill_data`
    (PrintObject.cpp 1430-1465) from `bridge_over_infill` (2958-2966) over
    the object's mesh (`raw_indexed_triangle_set` and `trafo_centered`,
    Model.cpp 1708-1735) through `to_octree * trafo_centered`; the octrees go
    to `make_fills` and the anchors, the paths stay reversible, and no lower
    sparse lines are taken above adaptive, lightning or support cubic infill
    (Fill.cpp 748-754). Support cubic on the pillar 5,073 of 6,187 to the
    same bytes; on the Benchy without supports 94,995 of 105,408 to the same
    bytes; adaptive cubic was refused and is byte-identical on both.
  - The first layer with a prime tower: `SKIRT_AFTER_FIRST_TOOL_CHANGE` (the
    tower is primed before the skirt, GCode.cpp 5696-5786),
    `SKIRT_AFTER_FIRST_TOOL_CHANGE_BRIM` (an object's brim after the skirt and
    the pass's `; OBJECT_ID`, 5843, 5925-5937), `WIPE_TOWER_RIB_OFFSET_PIN`
    (the tower's G-code moved by its position plus `rib_offset`, 759-779; it
    printed about 2 mm off), `TOWER_XFORM_ARCS` (G2 / G3 transformed as G1,
    1403-1404), `TOWER_ROLE_EVERY_EXTRUDER` (5755-5757),
    `EDITOR_F_WORD_TAIL_PIN` (the space before a comment kept when the F word
    goes, GCodeEditor.cpp 646-664), `GCODE_TRAVEL_POINTS_LIVE_MODEL`. The
    pillar with two filaments, a tower and two skirt loops 13,989 of 18,602 to
    the same bytes; with a brim 18,772 of 18,920 to the same bytes.
  - The skirt: `SKIRT_SEVERAL_OBJECTS_PIN` (Print.cpp 2893-2918),
    `SKIRT_SPLIT_PRINT_FRAME` (the loop split in print coordinates, GCode.cpp
    6684); two cubes with a skirt and `--slice 1` 24,649 of 25,982 to the same
    bytes. `SKIRT_PIN_PAINTED_MODEL`: `_make_skirt` takes the project's Model
    with its paint where it had none (the painted cube with a skirt 95.21% to
    99.83% in order).
  - `--slice` on the command line (`CLI_SEVERAL_MODEL_FILES`, faithful now):
    `--outputdir` (main.cpp 12836, 13066-13070), `plate_<N>.gcode`,
    `result.json` (`write_result_json` 3301-3497, the error sentences
    3103-3160, the plate figures of `record_plate_statistics` 5097-5190, with
    nlohmann's number printing), the refusal of a plate past the last one
    (13178-13195), `--slice 0`, a missing model file (13113-13120), the
    `model_loaded` (cli_model_load.cpp 269-271), `config_unknown_keys`
    (main.cpp 214-238, 714-905) and front-end progress events.
    `tests/rust-engine/several_model_files.py` compares the G-code, the
    events in order, the stderr line and `result.json` as text with the times
    masked. The object and label ids are formulas for STL files of one object
    each (open).
  - `NORMALIZE_UTF8_NFC_ICU`: NFC from tables generated from the pin's ICU
    (78.3, Unicode 17.0; `crates/libslic3r-rs/data/icu_nfc`), equal to the
    pin's `normalize_utf8_nfc` under a UTF-8 locale on every code point and
    15,000 mixed strings (9,391 differed without it); the pin's result
    depends on the locale, the port follows the UTF-8 one.
  - `ARRANGE_POLYGON_BED_PIN`: boost 1.90's `cartesian_segments` path on int32
    points, wrapping determinants, clang's fused multiply-add in `use_a`,
    `comparable_length`'s sum of squares read as unsigned, and the
    `numeric_cast` that throws; `_trypack` keeps the zero result. 4,000
    hull / bed cases (173 throw in the pin) and the 80 generated irregular
    beds equal the pin; `arrange` takes an irregular bed.
  - `AABB_DOUBLE_CENTROID_PIN` (faithful now): the double tree always takes
    the double centroid (AABBTreeIndirect.hpp 707); its float-data callers
    build the float tree as the pin does (SLA/IndexedMesh.cpp 32,
    AABBMesh.cpp 30, TextureToColor.cpp 632-634, ColorUtils.cpp 714-716).
    `LINE_SCALE_TRUNCATE_PIN`: `Line::scale` truncates (Point.hpp 199).
  - Checklist: `PrintObject::prepare_adaptive_infill_data`,
    `get_path_of_change_filament`, `normalize_utf8_nfc`, the utils headers,
    `AutoArranger::get_objfn`, Geometry's extract functions and `contains`,
    Polyline's `foot_pt`, `new_scale` and fitting bookkeeping, EdgeGrid's line
    walk and cell range, Line's members, `build_aabb_tree_over_indexed_triangle_set`.
  - Findings left open: support in two passes when the support and interface
    filaments differ (GCode.cpp 5405-5422, 5895-5912: the port prints support
    before the tool loop); the ids of `--slice` jobs; the engine's progress
    lines.
- R1033. The fixtures keep R1032's bytes with the round's six faithful gates
  on and off; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the twenty-five identical jobs stay byte-identical and three
  join them (the pillar under a slab with lightning at 15% and 40%, the
  Benchy without supports with lightning), twenty-eight in all.
  - `FILL_LIGHTNING_PIN` (faithful): `bridge_over_infill`'s lightning section
    (PrintObject.cpp 2865-2952, in ascending layer order as one worker runs
    the pin's loop), `PrintObject::prepare_lightning_infill_data`
    (1467-1477), `build_generator` (FillLightning.cpp 34-37) and
    `Generator` over the live object (Generator.cpp 66-98, the initial
    overhangs with ClipperLib, `generateTrees`); the anchors and
    `make_fills` take the generator. The pillar with lightning at 15%
    5,032 of 5,343 to 6,321 (the same bytes), at 40% 5,088 to the same
    bytes, the Benchy without supports 93,577 of 100,282 to 105,508.
  - `SKIRT_CLIP_PRINT_FRAME` (faithful): the pin prints the skirt with the
    origin at 0 (GCode.cpp 5761) and `Polyline::clip_end` truncates its
    cast toward zero (Polyline.cpp 67), a floor in print coordinates and a
    ceiling in the port's negative object frame; the loops are clipped in
    print coordinates now (two skirt loops: 6,237 of 6,238 to the same
    bytes). `SKIRT_WIPE_TOWER_CORNERS` (faithful): the hull takes the
    tower's first-layer corners (Print.cpp 2922-2923, 3082-3104) and
    `_make_skirt` no longer falls back for a print with a tower (the pillar
    with two filaments and two skirt loops 8,258 of 9,576 to 8,325 of 8,381
    on the painted cube's settings, 13,958 of 19,807 to 13,989 of 18,602 on
    the calibration settings; the export order on the first layer is left).
  - `ARRANGE_RSTAR_TREE` (faithful): boost::geometry::index rstar<16,4>
    (insertion with forced reinsertion, the R* split, `choose_next_node`,
    the spatial query) in `boost_rtree_rstar.rs`; the visit order of 400
    trees of 1 to 300 boxes over 4,800 queries equals boost's, and
    `arrange` on 90 beds of 17 to 60 items (3,547 items) equals the pin.
  - Several model files: the instances of a layer in the order of
    `chain_print_object_instances` from the tower's position (GCode.cpp
    5545-5563), the brim's objects in that order (Print.cpp 2731-2740), the
    label-object block (GCode.cpp 2580-2625, 3207-3210, 3568-3582,
    4818-4835, 5843-5855, 6004-6012) and the `arranged` event (main.cpp
    4764-4776): two, three, four, six and eight cubes with `--slice 1`
    byte-identical to the one-worker `slicer_cli`
    (two and three in `tests/rust-engine/several_model_files.py`). The G-code goes to
    `plate_<N>.gcode` in the current directory, as `slicer_cli` writes it
    (main.cpp 13310-13317); the flag stays opt-in until the mode's
    `result.json` and the refusal of a plate past the last one are ported.
  - `TRANSFORM3D_FROM_STRING_ATOF` (faithful): a 3MF's transform is split
    with `boost::split(..., token_compress_on)` (a leading or trailing space
    gives an empty token, 17 tokens and the identity) and read with C's
    `atof` (a prefix such as `1.5x`, hex, `inf`, `nan` with its payload);
    7 of 90 generated rows differed.
  - `SEAM_RADIUS_TREE3F` (faithful): the seam placer's enforcer and blocker
    lookups search a float tree as the pin's `Tree3f` (SeamPlacer.cpp
    287-299); a generated test of 4,800 points (half on the radius) found
    139 differing with the double search. The other callers of the double
    builder keep float centroids unless `AABB_DOUBLE_CENTROID_PIN=1`
    (opt-in; they build what the pin builds as `Tree3f`).
  - Checklist: FillAdaptive's octree and filler (`build_octree`,
    `Octree::insert_triangle`, `generate_infill_lines_recursive`,
    `connect_lines_using_hooks`, `Filler::_fill_surface_single` and their
    helpers) against the pin on a generated mesh, not wired; the lightning
    generator; AABBTreeIndirect's `intersecting` / `within`; EdgeGrid's
    contour walk; clipper's Minkowski functions; `Line::rotate` about a
    centre; `transform3d_from_string`.
  - Findings left open: the adaptive octree on the live path; support in two
    passes when the support and interface filaments differ (GCode.cpp
    5405-5422); the skirt of several objects; NFC names (no vendored
    normalizer: a table generated from the pin's ICU is the offline way).
- R1032. The fixtures keep R1031's bytes with the round's nine faithful gates
  on and off; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the nineteen identical jobs stay byte-identical and six join
  them (the three tree styles, honeycomb, 3D honeycomb, and two skirt loops
  around tree(auto) supports), twenty-five in all.
  - The tree styles, against the one-worker `slicer_cli`: slim 14,557 of
    14,669 to 14,666 (the same bytes), strong 12,905 of 13,004 to 13,004,
    hybrid 11,544 of 12,269 to 12,275. `SUPPORT_CHAINED_PATH_FROM_PIN`
    (faithful): the pin chains a layer's support collection with
    `chained_path_from(m_last_pos, role)` before `extrude_support` chains
    it again (GCode.cpp 5908 / 6286, ExtrusionEntityCollection.cpp 89-98,
    7042); the port chained once. R1031's reading was wrong: the order it
    quoted for the pin was taken after the first chain, and the pin's
    `chain_extrusion_entities` on the generator's eleven entities gives the
    port's order. `SUPPORT_LOOP_COOLING_PARTICIPATION_PIN` (faithful): a
    support loop with an overhang degree takes no `;_EXTRUDE_SET_SPEED`
    (GCode.cpp 7930-7936; R1024's gate covered paths only); that was all of
    the hybrid style's difference, feedrates between Z 5.69 and 8.70.
  - Infill patterns without supports: honeycomb 6,280 of 6,406 to 6,425 (the
    same bytes), `FILL_ANCHOR_HONEYCOMB_PIN` (faithful): the anchors of the
    internal bridge come from FillHoneycomb (Fill.cpp 912, 971), the old
    helper's lines turned the bridge at Z 11.2 by about 17 degrees. 3D
    honeycomb 5,021 of 7,369 to 6,101 (the same bytes),
    `FILL_3D_HONEYCOMB_PIN` (faithful): Fill3DHoneycomb through
    `Fill::fill_surface` with `f->z = print_z` and the region's density
    (Fill.cpp 703, 916; Fill3DHoneycomb.cpp 190-296), where a shim gave it z
    0 and density 1, and no adjusted spacing of an earlier solid fill (it
    re-spaced the single-line layers to 0.42222 mm). Lightning is unchanged
    (the generator is not wired).
  - `SKIRT_CONVEX_HULL_PIN` (faithful): the start G-code's `G29 A ... I/J` box
    takes `m_skirt_convex_hull` (Print.cpp 3013-3015), not the skirt loops
    plus half a spacing; two skirt loops around tree(auto) supports are the
    same bytes now.
  - The arrangement of model files: `CLI_ARRANGE_PRIME_TOWER_ITEM`
    (faithful): the prime tower's fixed item (main.cpp 4547-4651, with
    the tower's size estimate 4021-4146, the instance test 3985-4008, the
    exclusion boxes 3685-3699 and the options 3665-3678); four and eight
    cubes around a smooth time-lapse's tower, and four, six and eight cubes
    without one, land where the one-worker `slicer_cli --slice 1` puts them.
    Several model files sliced (opt-in `CLI_SEVERAL_MODEL_FILES`): one live
    object per file at its arranged offset, `GCode::set_origin` per object
    (GCode.cpp 5869, 6446-6456), each object's brim at its pass
    (5925-5937); two cubes 43.7% to 96.86% in order, the label-object block
    left.
  - `EDGE_GRID_BILINEAR_FMA`, `AABB_CLOSEST_POINT_FMA`,
    `AABB_EXTERIOR_DISTANCE_FMA` (faithful): the multiply-adds clang contracts
    in `Grid::signed_distance_bilinear` (EdgeGrid.cpp 1018-1020), in
    `closest_point_to_triangle` (AABBTreeIndirect.hpp 475-521) and in Eigen's
    `squaredExteriorDistance` for the double tree; generated tests found 519,
    113 and one result differing without them. No fixture moved.
  - Checklist: EdgeGrid's signed distance and cell walk, AABBTreeIndirect's
    build, traversal and queries (double and float trees), clipper's tree
    walk, `BoundingBoxBase::construct`, `ClosestPointInRadiusLookup`,
    Polyline's members, Geometry's transformations, ModelObject's
    `center_around_origin` and `ensure_on_bed`, Fill3DHoneycomb.
  - Findings left open: the R*-tree's query order beyond 16 items (about
    2,400 lines of boost's rstar); `transform3d_from_string` reads a 3MF
    transform with Rust's `parse` where the pin uses `boost::split` and
    `atof` (a leading space or an `atof` prefix such as `1.5x` differ);
    `normalize_utf8_nfc` returns its input, the pin normalizes with ICU; the
    seam placer's AABB tree takes float centroids when the vertices fit in
    floats; the `filament_diameter_map` list is resolved only while presets
    load for `--load-settings` / `--load-filaments`, which `slicer_cli-rust`
    refuses.
- R1031. The raft closes (the fixtures keep R1030's bytes with the round's
  seven gates on and off; the three-gate arm stays byte-identical to the
  one-worker `slicer_cli`; the fourteen identical jobs stay byte-identical and
  five raft jobs join them, nineteen in all).
  - The pillar under a slab on a raft, against the one-worker `slicer_cli`:
    normal(auto) on 2 raft layers 9,153 of 9,202 to 9,810 lines, the same
    bytes; tree(auto) on 2 23,892 of 24,029 to 24,555; normal(auto) on 3
    6,939 of 9,341 to 9,958; tree(auto) on 3 13,697 of 23,989 to 24,540; a
    raft without a contact gap 9,195 of 9,207 (its gate off) to 9,816.
    `RAFT_OBJECT_BASE_SPEEDS` is faithful now: its 6m24s were not the
    estimator's, its condition also caught the raft's base layer, which then
    printed at `F9000` / `M204 S10000` instead of the first layer's `F3000` /
    `S500`; `RAFT_BASE_LAYER_FIRST` (faithful) keeps the base layer a first
    layer. `COOLING_FLUSH_AT_RAFT_LAYER` (faithful): every raft layer is
    cooled on its own (GCode.cpp 4941-4949, 6399; the second raft layer had
    no fan start and no slowdown). `FILL_LAYER_ID_ABOVE_RAFT` (faithful): the
    filler's layer id counts from the object's first layer (Fill.cpp 701,
    914); with three raft layers the solid infill was turned by 90 degrees.
    `BOTTOM_SURFACE_OFF_BED_SPEED` (faithful): a bottom surface off the bed
    and not over a raft gap prints at `internal_solid_infill_speed`
    (GCode.cpp 7777-7778), not the wall speed.
    `FILL_CONCENTRIC_MIN_SPACING_TRUNC` (faithful): `coord_t min_spacing =
    scale_(spacing)` truncates (FillConcentric.cpp 22); the port rounded
    (45708 against 45707) and every loop drifted one unit further.
    `tests/rust-engine/raft_live_slice.py` compares the whole file now and has
    the gapless case; `tests/rust-engine/tree_first_layer_paths.py` (tree
    strong and hybrid, the first layer's support end points).
  - The tree styles' first layer: the generator's paths equal a twin of the
    pin's TreeSupport.cpp; `chain_and_reorder_extrusion_entities`
    (TreeSupport.cpp 3491) orders eleven closed paths differently (pin 10, 9,
    8r, 7r, 1, 2, 3, 4, 5r, 6, 0; port 7r, 8, 9, 10, 1, 2, 3r, 4r, 5r, 6, 0):
    the tie between a closed path's two equal end points is broken
    differently in `shortest_path.rs` or `kd_tree_indirect.rs`. Slim 14,481
    of 14,668 to 14,557 of 14,669, strong 12,893 to 12,905 of 13,004, hybrid
    11,540 to 11,544 of 12,269.
  - The Grid audit on the pillar without supports: cubic, triangles,
    tri-hexagon and grid byte-identical; support cubic (the adaptive octree is
    not wired, so it fills as Grid) 5,073 of 6,187, honeycomb 6,280 of 6,406,
    3D honeycomb 5,035 of 7,363, lightning 5,032 of 5,343; adaptive cubic is
    refused.
  - The arrangement: a circular bed agrees with the pin end to end (the
    object function through `_trypack` on 200 beds, first-fit and
    `finalAlign(Circle)` on 200, `bounding_circle` on 2,000 hulls, libnest2d's
    `convexHull` on 3,000 sets; `arrange` on 80 circular beds), so `arrange`
    accepts it. R1030's circular mismatches were beds of an odd number of
    points, which `call_with_bed` takes for irregular in both engines (the
    box's centre lies about r/1000 off the circle's). An irregular bed stays
    refused: `boost/geometry/strategies/cartesian/intersection.hpp`
    `assign()` multiplies coordinates of tens of millimetres in int64, the
    product wraps and the cast back throws `negative_overflow`, which NLopt's
    wrapper turns into a failure and `_trypack` into a zero score that wins.
  - Several model files, stage 2 (not wired): `get_instance_arrange_poly`
    (ModelArrange.cpp 91-150), `arrange_add_exclude_areas` (main.cpp
    3685-3745), the two `arrange` calls, `apply_arrange_result`,
    `ensure_on_bed` and the centres of the `arranged` event (3542-3547): two
    and three cubes land where the one-worker `slicer_cli --slice 1` puts
    them, bit for bit. Not ported: the prime tower's fixed item (4512-4651).
    Without `--slice` `slicer_cli` slices two model files where they lie.
  - `UTILS_VAR_BOOST_APPEND` (faithful): `var()` joins as boost::filesystem
    v3's `operator/` (an empty name leaves the directory, a name starting
    with `/` is appended); 670 of 3,000 generated cases differed.
  - Checklist: BoundingBox `rotated` / `rotate` about the origin and about a
    centre, `scaled`, `reset`, `scale`; utils' directory setters, `var`,
    `encode_path`, `decode_path`; `ModelInstance::get_arrange_polygon` and
    `apply_arrange_result` through the arrangement test; overload names in
    `format/three_mf.rs`, `model.rs`, `preset.rs`, `config.rs`.
  - Findings left open: the `filament_diameter_map` list is resolved in
    PresetBundle (PresetBundle.cpp 3921-4460), not in the front end;
    normal(auto) with `support_top_z_distance` 0 is 97.75% in order, not
    looked into.
- R1030. The raft (the fixtures keep R1029's bytes with the round's two gates
  on and off; the three-gate arm stays byte-identical to the one-worker
  `slicer_cli`; the fourteen identical jobs stay byte-identical).
  - `LIVE_RAFT_SLICE` (faithful): `Print::prepare_live_raft_slice` takes the
    object's slicing parameters (`SlicingParameters::create_from_config`,
    `layer_height_profile_from_ranges`, `generate_object_layers`) for one live
    object on a raft without its own layer heights; after slicing, the layer
    ids start at `raft_layers` and print_z rises by `object_print_z_min`
    (PrintObjectSlice.cpp 37-60), the regions follow, there is no elephant
    foot compensation above a raft (2277-2280), overhangs for the lift are
    detected from `raft_layers + 1` (PrintObject.cpp 1293-1300), and the
    perimeter generator reads `raft_layers` from the object (PerimeterGenerator.cpp
    351, 667; it was 0). Normal supports with a raft now go through the pin's
    step too (R1025's underflow came from the ids). The pillar under a slab:
    tree(auto) on 2 raft layers 8,337 of 24,086 to 23,892 of 24,029, on 3
    4,426 of 25,066 to 13,697 of 23,989; normal(auto) on 2 3,146 of 6,187 to
    9,153 of 9,202, on 3 3,135 of 6,187 to 6,939 of 9,341.
    `tests/rust-engine/raft_live_slice.py` (four jobs).
  - `RAFT_OBJECT_BASE_SPEEDS` (opt-in): the first object layer above a raft is
    not a first layer (GCode.hpp 713) and its bottom surface takes the bridge
    speed over the raft gap (GCode.cpp 7752-7779). That layer then matches
    `slicer_cli` line for line, but the port's time estimate drops from 6m48s
    to 6m24s and the `M73` lines after it differ, so the scores fall; it stays
    opt-in until the estimate is localized.
  - `PLATE_SINGLE_NOZZLE_DIAMETER_REFUSAL` (faithful): with
    `multi_nozzle_diameter_mode` on, a plate whose filaments all select one
    diameter of `filament_diameter_map` is refused (main.cpp 11941-11970 with
    `arrange_plate_extruders` 3767-3880, cli_nozzle_diameter.cpp 93-113,
    155-161): the `config_refused` event with tag `PlateSingleNozzleDiameter`,
    the sentence on stderr, exit 1, no G-code, as `slicer_cli`.
    `tests/rust-engine/plate_nozzle_diameter.py`.
  - Several model files, first stage (not wired): the arrangement parameters
    of main.cpp `arrange_on_bed` (4659-4710: no rotations, several materials
    on a plate, the printer's clearances and height, `min_obj_distance` 0,
    the bed shrink of sequential printing, `align_to_y_axis` on an I3
    printer). `slicer_cli` arranges model files only with `--slice`
    (main.cpp 11181) and reports each object's centre in the `arranged`
    event (4764-4776, 3542-3547). Left: `get_instance_arrange_poly`
    (ModelArrange.cpp 117-150, with the bed and print temperatures),
    `arrange_add_exclude_areas` (main.cpp 3709-3745), the prime tower's fixed
    item (4512-4651), the two `arrange` calls and `apply_arrange_polys` /
    `ensure_on_bed` (4713-4762).
  - The arrangement's circle and irregular bins (not wired, not equal yet):
    `NestBin`, `finalAlign(Circle)`, `minimizeCircle` over `crate::nlopt`,
    `boost::geometry::within` for a hull in a polygon (equal to the pin's
    `sl::isInside` on 2,997 cases), the `get_objfn` of a circle and of a
    polygon. 7 of 80 circular and 27 of 80 irregular generated beds still
    differ; on the polygon bed the pin's `within` sometimes throws
    `boost::numeric::negative_overflow`, NLopt's C++ wrapper turns it into a
    failure and `_trypack` keeps a zero result that wins (not ported).
  - Checklist: `merge` and `contains` of `BoundingBoxBase` and
    `BoundingBox3Base` under the C++ names in `bounding_box.rs`, compared with
    the pin on 8,000 cases; the `option_throw` overloads in `config.rs`.
  - Findings left open: on three raft layers the object's first layers have a
    third bridge block and two more solid infill blocks than at the pin; on
    the tree raft the pin alternates the support's speed on the first object
    layer (`F9000` / `F7709`); the live speed table gives an off-bed bottom
    surface the perimeter speed where the pin gives the internal solid infill
    speed. A raft job with its own layer heights still slices from the bed.
    The `--config` path's resolution of a `filament_diameter_map` list is not
    found.
- R1029. Three more jobs byte-identical (the fixtures keep R1028's bytes with
  the round's five gates on and off; the three-gate arm stays byte-identical
  to the one-worker `slicer_cli`; the eleven jobs of R1028 stay byte-identical
  and three join them, fourteen in all).
  - #56, the X1C calibration project with an H2D machine's settings file
    (15,962 of 17,196 lines in order to 28,966 lines, the same bytes):
    `TIMELAPSE_PHYSICAL_EXTRUDER_IDS` (faithful): `M9711 M1
    E{most_used_physical_extruder_id}` and `curr_physical_extruder_id` go
    through `physical_extruder_map` (GCode.cpp 4768-4769, 5082, 5621); the
    port wrote 0; the printing filament of a one-filament print is the
    startup filament. `WIPE_TOWER_WITHOUT_TOOL_CHANGE` (faithful): the driver
    already planned the tower for the smooth time-lapse (`has_wipe_tower()`,
    Print.cpp 3655-3669), but the export visited it only with several tools;
    on a layer with one tool the wall is printed on its own first (GCode.cpp
    1508-1512), the layer's finish comes before the objects (5698-5726) and
    `; OBJECT_ID` follows the tower visit (5843). Tests
    `tests/rust-engine/timelapse_physical_extruder.py` (three two-extruder
    jobs with a template that writes both ids) and
    `tests/rust-engine/tower_without_tool_change.py` (256 tower features, the
    order tower, tower, object on all 128 layers; that synthetic job is
    otherwise 22,817 of 26,380 in order).
  - The live brim: `LIVE_BRIM_UNKNOWN_POSITION` (faithful): with the origin at
    0 for the brim the port set a placeholder position and counted it as
    known; `GCode::set_origin` moves `m_last_pos` only and the writer's
    position stays unclear after the start G-code (GCode.cpp 3213) and the
    time-lapse block (4789-4790), so the first travel goes in XY and then in
    Z (GCodeWriter.cpp 724-733). A cube without a retraction at the layer
    change: 13,873 of 13,918 to 14,781 lines, the same bytes.
    `LIVE_BRIM_WIPE_PATH_FRAME` (faithful): the wipe path the last skirt loop
    left (GCode.cpp 6830-6837) was in the live frame where the brim's travel
    read it in the absolute one; the pillar under a slab with two skirt loops
    and an outer brim: 6,477 of 6,484 to 6,945 lines, the same bytes. Cases in
    `filament_overrides.py` and `skirt_first_layer.py`.
  - `arrangement::arrange` (not wired): the placer writes back into the
    caller's items as the C++ references do, `finalAlign(Box)`
    (nfpplacer.hpp 1215-1363: the pile's hull, the excluded items' NFPs,
    `projection_onto`), first-fit `packItems` (the BBS sort, plates, fixed
    bins, unfit items, the extrusion-calibration retry), `_Nester::execute`,
    the BBS sort and `operator()` of `AutoArranger`, `_arrange` (Arrange.cpp
    915-1099) and `arrange` (1195-1236) for a rectangular or infinite bed;
    1,024 items on 200 beds (convex and concave, fixed items, distances,
    inflation, bed shrink, rotations, `align_to_y_axis`, sequential printing)
    equal the pin's translation, rotation, plate and id bit for bit. A circle
    or irregular bed returns false; not merged as evidence while those
    branches are missing. An item to arrange needs `bed_idx` 0 as
    `get_arrange_poly` sets it (ModelArrange.cpp 95-98).
  - `GEOMETRY_INTERSECTION_FMA` (faithful): `ray_ray_intersection` and
    `segment_segment_intersection` (Geometry.hpp 75-115) lacked clang's
    contractions (2,070 of 4,000 generated cases in the last bits); live
    callers are the lightning and conformal fills, which no fixture uses.
    `Geometry::arrange`'s cell distance lacked one (36 of 1,500 orders); no
    engine caller. `tests/geometry_small_helpers_native_parity.rs` (15,500
    cases).
  - Checklist: Model's overloads (20 functions) compared with the pin in
    `tests/model_overloads_native_parity.rs`; overload names in `preset.rs`
    (13), `app_config.rs` (6) and `config.rs` (5).
  - Findings left open: `slicer_cli` refuses a multi-diameter job with one
    nozzle diameter on the plate (`config_refused`,
    `PlateSingleNozzleDiameter`), the port slices it.
- R1028. The job on the defaults closes (the fixtures keep R1027's bytes with
  the round's eight gates on and off; the three-gate arm stays byte-identical
  to the one-worker `slicer_cli`; the eight jobs of R1026 stay byte-identical
  and three more join them).
  - The painted cube of another program on the full print config's defaults:
    5,918 of 7,753 in order to 7,767 of 7,767, the same bytes as the
    one-worker `slicer_cli`. Four causes, all faithful gates:
    `FILL_NO_REVERSE_GRID_ONLY` (`layer.rs` `make_fills`): Fill.cpp 832-833
    forbids reversing the paths of `ipGrid` and `ipFloatingConcentric` only;
    the port's cubic, triangles and stars patterns reach that test as Grid, so
    `extrude_infill`'s chaining entered every path at its first point (the
    sparse infill of every layer, and the outer wall after it). Found with a
    twin of the pin's `extrude_infill`.
    `START_TEMPERATURES_PRINT_EXTRUDERS`: the header's nozzle lines for
    `Print::extruders()` of the live print (GCode.cpp 4248; the default
    argument, false), so a painted volume's second filament gets its `M104`
    and `M109`. `LIFT_ABOVE_BELOW_PIN`, finished: one `lift_target` for the
    lazy lift, the immediate lift and the spiral lift (GCodeWriter.cpp
    487-498, 541-556, 593), the window per printing extruder; the port's one
    `G17` and arc were the last retraction's immediate lift.
    `HEIGHT_TAG_BEFORE_FAN_MARKER`: the height tag (GCode.cpp 7900-7904)
    before the cooling markers (7914-7922).
  - `SKIRT_PIN`, extended: `_extrude`'s unretract (GCode.cpp 7635) before a
    skirt loop that is the layer's first extrusion (with a layer-change lift
    the port printed the skirt retracted and lifted), and the hull around a
    brim (the first support layer's islands and the brim's area, Print.cpp
    2752-2760, 2925-2926, 3061-3080). The pillar under a slab with two skirt
    loops: 6,206 of 6,229 to 6,237 of 6,238; with tree(auto) supports 23,605
    of 23,638 to 23,646 of 23,646 in order (a clipped loop's last point is
    1 um off, so not the same bytes); with an outer brim 6,346 of 7,676 to
    6,477 of 6,484. `tests/rust-engine/skirt_first_layer.py`.
  - `TIMELAPSE_TEMPLATE_POSITION_UNCLEAR` (faithful): the pin's writer has no
    known position after the time-lapse block whatever the template (GCode.cpp
    4789-4790); the port set a flag nothing reads by default. With
    `filament_retract_when_changing_layer` 0 the first travel of a layer
    climbed on a slope where the pin moves in XY and then in Z
    (GCodeWriter.cpp 724-733): a cube 13,116 of 13,918 to 13,873 of 13,918.
    `tests/rust-engine/layer_change_without_retraction.py`.
  - `FILAMENT_OVERRIDES_ALL_KEYS` (faithful): the print gets every filament
    override of the fifteen extruder retraction keys (PrintApply.cpp 229-246,
    PrintConfig.cpp 10573-10635, Config.hpp 773-813: a nil filament value
    keeps the printer's value at its default index, and the
    long-retraction-when-cut rule); the port patched five keys.
    `RETRACT_BEFORE_WIPE_PERCENT` (faithful): the loader divided
    `retract_before_wipe` by 100 and its readers scaled it by 0.01 again
    (Extruder.cpp 181-182): 50% retracted `G1 E-.004` for the pin's
    `G1 E-.4`; every fixture has 0%. With both, a cube sliced with a settings
    file without `filament_wipe`, `filament_z_hop` and
    `filament_retraction_speed` (13,756 lines; no wipes, as
    `set_default_config`'s `filament_wipe` 0 says) and one with
    `filament_wipe_distance` 3 and 50% before the wipe (15,240 lines; 12,874
    of 14,377 body lines in order before) are byte-identical; the pillar
    under a slab without the three keys went from 12,245 of 23,539 in order
    to the same bytes. `tests/rust-engine/filament_overrides.py`.
  - `PAINTED_REGIONS_EVERY_FILAMENT` (faithful): a painted object gets a
    painting region for every filament of the job (PrintApply.cpp 2132-2139),
    not for the painted ones only, so `out.num_regions` is never 0 and a
    build with debug assertions no longer trips the ported assert
    (MultiMaterialSegmentation.cpp 1572). The bytes do not move;
    `tests/painted_cube_regions.rs` slices the tagged painted cube with debug
    assertions on and compares with the one-worker `slicer_cli`'s G-code.
  - `LIVE_GROUPING_STATISTICS` (faithful): after the ordering the live
    wrapper calls `ToolOrdering::calculate_and_store_statistics`
    (ToolOrdering.cpp 3622), whose second grouping for flush in a mode other
    than Auto For Flush (2774-2776) throws `No valid nozzle found` for a
    two-extruder job with one filament and per-slot nozzle statistics, as
    `slicer_cli` does. Only the call and its error are taken; the live export
    does not read the statistics.
  - `arrange::auto_arranger` (not wired): `AutoArranger` with `norm`,
    `dist_for_BOTTOM_LEFT`, `dist_to_bin`, `objfunc`, `before_packing`,
    `preload` and the box bed's `get_objfn` (Arrange.cpp 286-823); with the
    placer it places 908 items on 300 beds exactly as the pin (fit,
    translation, rotation, score bit for bit; sequential printing, fixed
    items, the remaining items, TPU and multi-material plates, priorities).
    The R*-trees are kept as lists in insertion order, exact while a plate has
    at most 16 items (one leaf). Next: the placer holds clones where the
    pin's holds references to the caller's items (`accept` and `finalAlign`
    move them), then `finalAlign(Box)`, first-fit, `_Nester::execute`,
    `arrange`.
  - Checklist: 23 C++ overloads of Model as traits in `model.rs`; Point's
    `apply` for both overloads; `turn90_ccw`, the duplicate-point tests, twelve
    Polygon helpers, `MutablePriorityQueue` and
    `MutableSkipHeapPriorityQueue` with its addressing helpers compared with
    the pin on generated input. Found there: `SkipHeapAddressing::parent_of`
    overflowed in a debug build for node 1, where the pin's `size_t`
    arithmetic wraps and the value is discarded; now wrapping.
    `RESOLUTION`, `SPARSE_INFILL_RESOLUTION` and `SUPPORT_RESOLUTION`
    (libslic3r.h 63-68) in `libslic3r.rs`.
  - Findings left open. Every other test of the Grid pattern in `layer.rs`
    also sees cubic, triangles and stars as Grid and is not checked against
    the pin yet. The lift window lives in `gcode/writer.rs`, not in the
    paired `g_code_writer.rs`; the live infill printer is
    `extrude_infill_entities`, not `extrude_infill`; the filament override
    rule runs on the settings path, not in `print_config.rs`. With a skirt
    before a brim the port retracts in one straight move where the pin wipes
    along the skirt loop it just printed (GCode.cpp 6830-6837). In
    multi-diameter mode a nil `retraction_length` is not scaled to the
    nozzle's diameter. Not started: #56's prime tower without tool changes
    and `M9711`'s physical extruder, the raft, the tree styles' first layer.
- R1027. The arrangement's optimizer and placer, and more of the job on the
  defaults (the fixtures keep R1026's bytes with the round's six gates on and
  off; the three-gate arm stays byte-identical to the one-worker `slicer_cli`;
  the eight jobs of R1026 stay byte-identical to it).
  - `crate::nlopt` (not wired): NLopt's `sbplx.c`, `nldrmd.c`, `redblack.c`,
    `stop.c`, `qsort_r.c` and the subplex path of `options.c` / `optimize.c`,
    with libnest2d's `NloptOptimizer` on top. `tests/nlopt_sbplx_native_parity.rs`
    replays 200 + 720 + 400 recorded runs (LN_SBPLX and LN_NELDERMEAD, 1 to 8
    dimensions, bounds, fixed dimensions, maximization, stop values and
    tolerances, forced stops; 300 of them through libnest2d's
    `TOptimizer<Method::L_SUBPLEX>`): every evaluation point and value, the
    result code and the optimum, bit for bit. The traces are of NLopt 2.10.1
    on macOS arm64; libnest2d sets no xtol, so 2.5.0 (the pin's deps)
    evaluates the same points. Findings: the macOS `qsort_r` NLopt calls is
    the BSD quicksort with insertion sort below 8 elements, NLopt's own
    fallback (Windows) switches at 7, and they order 7 tied indices
    differently (subplex with 7 or more coordinates; the placer optimizes one);
    glibc's `qsort_r` is not ported. `nlopt_set_max_objective` turns an
    infinite default stop value into `+HUGE_VAL` (options.c 353-355).
  - `arrange::nfpplacer` (not wired): `EdgeCache` (nfpplacer.hpp 155-353;
    2,500 shapes), `calcnfp` with `nfp::merge` / `nfp::subtract` (613-702;
    2,000 beds with 0 to 5 placed items, the degenerate inner NFP of a bed the
    item's size included) and `NofitPolyPlacer` for a box bed with `_trypack`,
    `accept` and `preload` (793-1061; 400 beds, 815 items packed in turn, the
    fit, translation, rotation and score bit for bit). Finding: libnest2d's
    default object function never widens the item's box by the pile's
    (`sl::boundingBox` of the merged pile leaves `defined` false,
    geometry_traits.hpp 946-950); ported as it is. Missing before `arrange`
    can be called: `AutoArranger::objfunc` with its R-trees (Arrange.cpp
    286-801), the circle and irregular beds, `selections/firstfit.hpp`,
    `_Nester::execute`, Arrange.cpp 916-1099 and 1195-1236.
  - `LIVE_GROUPING_USED_FILAMENTS` (faithful; #45's second half): the pin's
    ToolOrdering groups the filaments the print uses (ToolOrdering.cpp
    2789-2812, 3530-3543) and writes the maps back (3601-3614, Print.cpp
    3241-3290); the port grouped a one-filament job only when the settings
    declared one filament. `calib_base.3mf` with a two-nozzle printer's
    settings: `filament_nozzle_map` 1,0,0,... to 0,1,1,..., the whole config
    block equal to the one-worker `slicer_cli`'s.
    `tests/rust-engine/published_nozzle_map.py`.
  - `CLI_SET_DEFAULT_CONFIG_KEYS` (faithful): `slicer_cli` lays every run over
    `set_default_config` (main.cpp 1111-1376): the three settings ids,
    `printer_technology` and the filament options a file lacks, a nullable
    filament override created from its definition. The painted cube's config
    block on the defaults 602 to 618 lines, a settings file without those
    keys 617 to 624, both equal to `slicer_cli`'s.
    `tests/rust-engine/default_config_keys.py`.
  - `LIVE_PRINT_EXTRUDERS` (faithful, no output yet): `Print::extruders`,
    `object_extruders` and `support_material_extruders` (Print.cpp 481-576) on
    the live print over the project's Model; the header's nozzle temperature
    loop does not call it yet.
  - The job on the defaults, three faithful gates, each covered by
    `tests/rust-engine/foreign_3mf_gcode_lines.py` (the painted cube in order
    5,698 of 8,638 to 5,918 of 7,753; the reference's body is 7,767 lines):
    `SKIRT_PIN`, the pin's `_make_skirt` (Print.cpp 2869-3011: the hull of the
    first layers' islands and support fills, offset with round joints and
    simplified, one `ExtrusionLoop`, split at the point nearest the nozzle,
    GCode.cpp 6677-6684) for one object without brim and prime tower; the
    instance shifts, the tower's corners and the first layer's hull (2913-2926)
    are not ported and such a job keeps the older skirt.
    `LIFT_ABOVE_BELOW_PIN`: a travel lifts only between `retract_lift_above`
    and `retract_lift_below` (GCodeWriter.cpp 487-498), both 0 on the defaults
    (342 `G1 Z` lines to the pin's 102); the same window of `eager_lift`
    (540-553) and a second extruder's values are not ported.
    `TIMELAPSE_POSITION_UNCLEAR_PIN`: with an empty `time_lapse_gcode` the pin
    forgets the position at each layer change (GCode.cpp 4789-4790), so the
    layer's first travel is written as an XY and a Z move (GCodeWriter.cpp
    724-733). Left there: one `G17` and one arc the pin does not write, the
    nozzle lines per extruder, the sparse infill, the outer wall.
  - `parse_layer_gcode` (GCodeEditor.cpp 100-349) moved from `gcode/cooling.rs`
    to the paired `gcode/g_code_editor.rs`; no byte moves.
    `region_expansion.rs` calls `layer_region::group_id` (LayerRegion.cpp
    241-250) and no longer compresses the path; it could not be seen, the
    only direct reads of a link come after the links were reset.
    `sort_remove_duplicates_f64` of `gcode/tool_ordering.rs` calls the
    libslic3r.h template; its one caller sorts print_z values above zero.
  - Findings left open. The slim and strong tree styles' first layer differs
    before `chain_and_reorder_extrusion_entities`: the four small islands come
    in the reverse order, three paths run the other way and coordinates are up
    to 0.4 um apart, so the cause is the generator's first-layer paths
    (TreeSupport.cpp 3373-3382, `tree_supports_generate_paths`). The painted
    cube's `out.num_regions` is never 0 at the pin (8 layer regions per layer,
    one for each filament of the project); the port's layers carry regions
    only for the painted filaments, which the ported assert catches in a
    build with debug assertions; the G-code is the same. #56's missing prime
    tower: the smooth time-lapse makes `has_wipe_tower()` true without a tool
    change, and `M9711 M1 E` takes the physical extruder (GCode.cpp
    4768-4769). A settings file's `filament_wipe = 0` from
    `set_default_config` switches the wipes off at the pin, which applies
    every filament override (Print.cpp 3294-3315); the port applies five
    keys. A two-extruder job with one filament and per-slot nozzle statistics
    is refused by `slicer_cli` (`No valid nozzle found`) and sliced by the
    port; the throwing caller is not found yet.
- R1026. The supported jobs close (the fixtures keep R1025's bytes with the
  round's seven gates on and off; the three-gate arm stays byte-identical to
  the one-worker `slicer_cli`; `calib_base.3mf` and the two-colour painted
  cube stay byte-identical).
  - `SUPPORT_NESTED_FIRST_TRAVEL_PIN` (faithful): the pin's `extrude_support`
    makes no travel of its own; for a nested collection it recurses (GCode.cpp
    7068-7069) and the travel is `_extrude`'s, written only when the position
    differs (7611). The port travelled to the nested collection's stored first
    point, the nested call travelled again (the doubled `G1 X Y`), and its
    loops were split from that stored point instead of the position the
    nozzle left (GCode.cpp 7039-7042, 6679-6684), which is also what the
    support-only layers of the slim, strong and hybrid styles differed in.
  - `COOLING_FIRST_LAYER_SLOWDOWN_PIN` (faithful): GCodeEditor.cpp 117 takes
    `cooling_slow_down_enabled` on every layer; the first layer is only kept
    out of the outer walls' z smoothing (94, 227). The port switched the
    slowdown off on the first layer (`G1 F3000` where the pin has `F1234` on
    a 6 x 6 mm pillar).
  - `CONFIG_LOAD_FROM_JSON_FAN_FALLBACK` (faithful): `ConfigBase::load_from_json`
    (Config.cpp 1088-1131) copies an old file's `close_fan_the_first_x_layers`
    and lets the optional auxiliary fan's four keys fall back to the standard
    fan's (43-48). On the settings-file path only: `slicer_cli` prints a
    project's own values as saved. `optional_cooling_fan_speed` was 0 against
    70; it is not a definition default (a native test now compares all 602
    keys of `full_print_config()`, the nine enum vectors included: none
    differs).
  - With these three: the pillar under a slab with tree(auto) (24,042 lines),
    normal(auto) (9,713), the snug style, the same model without supports,
    the brim job `outer-only-support` (24,114) and the Benchy with tree(auto)
    supports (123,628) are byte-identical to the one-worker `slicer_cli`.
    Slim 14,255 of 14,677 to 14,481 of 14,668, strong 12,771 of 13,009 to
    12,893 of 13,004, hybrid 11,461 of 12,267 to 11,540 of 12,269.
  - The job on the defaults (5,693 of 8,635 to 5,698 of 8,638):
    `MACHINE_ENVELOPE_M204_PIN` (GCode.cpp 4147-4156: P from
    `machine_max_acceleration_extruding`, T from `..._travel`; the port wrote
    the X limit), `START_FAN_PIN` (2875-2882), `START_TEMPERATURES_PIN`
    (3185-3190, 3248, 4195-4259: `M190` and `M104` before and `M109` after a
    start G-code that sets no temperature).
  - #45: no field of the nozzle list differed. The diameter filter of
    `build_filament_group_context` (ToolOrdering.cpp 1921-1944) leaves no
    nozzle installed, and the port's grouping already returned the pin's
    error; the live wrapper dropped it and fell back to the single-matrix
    order. `LIVE_GROUPING_RUNTIME_ERROR` (faithful) returns it, and the root
    CLI reports it as main.cpp 12324-12330 does (event `slicing_error`, kind
    `RuntimeError`, phase `process`, exit 1, no G-code).
  - `GCode::needs_retraction` (GCode.cpp 8363-8496) has its name in
    `g_code.rs`; three travel sites call it. No behaviour change.
  - The arrangement: `arrange::nfp::nfp_convex_only` is libnest2d's
    `nfpConvexOnly` with `boost::rational` edge comparison and libc++'s sort
    (geometry_traits_nfp.hpp 31-68, 270-385), equal on 4,000 pairs;
    `nfp_inner_rect_bed`, `correct_nfp_position` and the vertex helpers equal
    on 9,000 cases. The optimizer is nlopt's LN_SBPLX (sbplx.c over nldrmd.c
    and redblack.c); libnest2d sets no xtol, so 2.5.0 (the pin's deps) and
    2.10.1 evaluate the same points. Not ported yet; nothing is wired.
  - `PerlUtils::path_to_filename`, `path_to_stem`, `path_to_extension` and
    `path_to_parent_path` used `std::path` and differed from
    boost::filesystem's decomposition on 2,456 of 8,000 generated paths; now
    a port of it. No engine caller.
  - Findings left open: `sort_remove_duplicates` on doubles keeps the other
    of `-0.0` and `0.0` in 501 of 3,000 cases (libc++ sorts arithmetic types
    with a branchless introsort the port's `libcxx_sort` does not emulate;
    the copies in `gcode/tool_ordering.rs` share it). The live
    `resolve_group_id` (`region_expansion.rs`) compresses the path where the
    pin's `group_id` (LayerRegion.cpp 241-250) does not: same roots, other
    links, and LayerRegion.cpp 390 reads `candidate.group_id` directly. The
    cooling pass the slice runs is `gcode/cooling.rs`'s `parse_layer_gcode`,
    not the paired `gcode/g_code_editor.rs`; the start G-code's envelope and
    temperature lines run in `GCodeHeader`, not in the functions of the
    C++ names. A painted project sliced where the bundled profiles are not
    found panics (`out.num_regions > 0`) instead of being refused. With an
    H2D machine settings file over the X1C calibration project `slicer_cli`
    prints a prime tower (256 blocks) and the port none (#56).
- R1025. More of the jobs beyond the fixtures (the fixtures keep R1024's bytes
  with the round's gates on and off, and the three-gate arm stays
  byte-identical to the one-worker `slicer_cli`).
  - The 3MF path's frame (`THREEMF_OBJECT_FRAME`, faithful): the loader's
    volume data goes through `ModelVolume::center_geometry_after_creation`
    (Model.cpp 3513-3529) and, for an object of one volume (negative volumes
    count, bbs_3mf.cpp 2641), the volume's offset moves into the instance
    (2637-2657); the exact-frame block, until now the painted path's, then
    slices every single-volume project in the object's frame and exports with
    `shift = new_scale(offset) + center_offset` (PrintApply.cpp 148-152). A
    first try moved Majora and the H2D job: both are one part and six
    negative volumes, where the pin moves no offset.
    `tests/fixtures/calib_base.3mf` is byte-identical to the one-worker
    `slicer_cli` (14,907 lines).
  - The bed-mesh area (`G29 A X Y I J`) of the two-colour painted cube was
    0.001 off. Not the prime tower: without skirt or brim the pin's hull holds
    the first-layer islands (Print.cpp 3229-3236; 109.99999 against the mesh
    box's 110), and the port rounded the box to four decimals before the
    placeholder printed six digits (GCode.cpp 2988-2994 hands the doubles).
    With a brim the hull is the islands, the supports' included, united with
    the brim's area (Print.cpp 2756-2760). All under
    `FIRST_LAYER_HULL_ABSOLUTE`. The painted cube is byte-identical too
    (29,820 lines).
  - Normal supports (`NORMAL_SUPPORT_PIN`, faithful): PrintObject.cpp
    5931-5934 runs `PrintObjectSupportMaterial::generate` for every type that
    is not a tree; the live path ran the crate's old generator, which leaves
    no toolpaths. A raft stays on the old path: the live slice does not lift
    the object (PrintObjectSlice.cpp 37-60), and `layer.id() - raft_layers`
    underflowed.
  - `COOLING_FLUSH_AT_OBJECT_LAYER` (faithful): GCode.cpp 6399 flushes the
    cooling buffer only after a layer with an object layer, so a support-only
    layer is slowed down together with the next object layer.
    `LAYER_HEIGHT_G6`: `; LAYER_HEIGHT:` is `%g` (GCode.cpp 5005-5006).
  - Lifts: `LIFT_TRAVEL_BBOX_DEFINED` (GCode.cpp 8372-8374 forces the travel's
    box defined and 8411 compares corners only; the port's box of a travel
    along X or Y was undefined, so such a travel never crossed an overhang)
    and `LIFT_OVERHANGS_AT_LAYER_START` (GCode.cpp 8376-8384 gathers the
    layers by print_z at every travel; the port handed a layer's overhangs to
    the writer only when the object's extrusions began, after its supports).
  - The job on the defaults: `DERETRACT_SPEED_FALLBACK` (Extruder.cpp 206-215:
    `G1 E.8 F1800`, was `F0`) and `LAYER_CHANGE_EMPTY_TEMPLATE_PIN` (GCode.cpp
    5074-5099: without a `layer_change_gcode` only the fan marker).
  - Scores in order against the one-worker `slicer_cli`: the pillar under a
    slab with normal(auto) 3,310 of 6,185 to 9,112 of 9,119, snug 9,276 of
    9,283, tree(auto) 23,438 of 23,513 to 23,530 of 23,537, tree_slim 14,255
    of 14,677, tree_strong 12,771 of 13,009, tree_hybrid 11,461 of 12,267; a
    raft not done (8,336 of 24,087 and 3,145 of 6,186); the Benchy with
    tree(auto) supports 118,951 of 119,154 to 119,153 of 119,159; the painted
    cube on the defaults 5,469 of 9,115 to 5,693 of 8,635.
  - `BOUNDING_BOX_POINT_LRINT` (faithful): `translate` and `offset` of the 2D
    box build `Point(double, double)`, which rounds (Point.hpp 181); the port
    truncated (2,579 and 1,798 of 6,000 generated boxes). The fixtures do not
    move. `get_extents(Polylines)` merged each point where the pin merges the
    box of each polyline (BoundingBox.cpp 89-93), 489 of 4,000 cases; no
    engine caller. The two `BoundingBox` types have clashing signatures for
    the same names, so they are not one type yet; both are compared with the
    pin in one test.
  - Left: what the supported jobs still differ in is the config block's
    `optional_cooling_fan_speed` (0 against 70: not a default, the fallback of
    Config.cpp 40-48 from the standard fan's keys on a settings-file run) and
    one doubled travel before the first support path of the first layer
    (written between `extrude_support`'s unretract and the role tag; not the
    collection printer's travel). Several model files need the arrangement's
    nester (libnest2d: NFP placer, nlopt subplex, first-fit, R*-tree). #45's
    refusal `No valid nozzle found. Please check nozzle count.` is thrown by
    `FilamentGroup::calc_min_flush_group`; the live path does not build the
    grouping context for that job. A first layer shorter than the layer time
    keeps its speed in the port where the pin slows it down (`G1 F1234`
    against `F3000` on a 6 x 6 mm pillar).
- R1024. Jobs the four fixtures do not cover (the fixtures keep R1023's bytes
  with the round's fifteen gates on and off, and the three-gate arm stays
  byte-identical to the one-worker `slicer_cli`).
  - The brim: `LIVE_BRIM_PIN` is faithful. Two causes of R1023's one-unit
    split points, found with a twin of the pin that dumps layer 0's lslices
    and `m_brimMap`: the live frame is one unit off the pin's object frame
    (origin 128.0 mm against the pin's shift 12799999), now mapped through the
    export origin both ways, after which the brim polygons equal the pin's
    vertex for vertex; and the brim was extruded in the centred frame, where
    the loop split and clip truncate differently, so it is now printed in
    absolute coordinates at origin 0 as the pin's `set_origin(0, 0)` does
    (GCode.cpp 5876-5890, 5925-5937, 6446-6456). `Point::projection_onto` was
    not the cause: the pin fuses the first numerator product, and that cannot
    change a result below about 950 mm (`PROJECT_ONTO_SEGMENT_FMA`, 64,000
    native cases equal in both arms). Nine jobs equal `slicer_cli`
    (`tests/rust-engine/live_brim.py`); open: two model files (exit 254) and
    the supports' brim.
  - `its_convex_hull` ran away on Benchy (16 minutes, 74 GB): points inserted
    in x order, each tested against every live face. Now a conflict-list
    quickhull with qhull's coplanar rule (`ITS_CONVEX_HULL_QUICKHULL`): vertex
    sets and face counts equal the pin's on Benchy and 240 generated sets,
    0.11 s. Vertex and face order are not qhull's; the one reader sorts.
  - The first layer's wall order after an outer brim (PerimeterGenerator.cpp
    1270-1277): the rule was there, but the typed object config never received
    `brim_type` and `brim_width` (`OBJECT_CONFIG_BRIM_PIN`); 8 of 8 jobs.
  - Tree supports: `TREE_SUPPORT_ORGANIC_PIN` is faithful (the hull was the
    reason it was opt-in). Four rules closed behind it: the
    posSimplifySupportPath step (PrintObject.cpp 1412-1427; 36,461 support
    lines became 16,900 against the pin's 16,515), support islands in
    `loverhangs` for the spiral lift (1280, 1308-1322), a tree support path's
    forward wipe (GCode.cpp 6932-6947), and no slowdown marker on a support
    path of overhang degree 10 (7930-7936). A pillar under a slab: 23.8% to
    99.65% in order; a Benchy with tree(auto) supports 99.83%. Open: spiral
    lifts on two layers of the tee and one layer's feedrates; the normal
    support types and the 3MF path print no supports.
  - A painted cube on an eight-filament project crashed: the flush-order
    solver got the two filaments in use beside a map of all eight
    (`FLUSH_ORDER_FILAMENT_LISTS_PIN`, ToolOrdering.cpp 2815-2823, 2863). Now
    25,984 of 26,244 in order, tool lines equal on all 67 layers.
  - `crates/libslic3r-rs/tests/data/painted_cube.3mf` names no `BambuStudio-`
    Application, so the pin reads it without its settings (bbs_3mf.cpp
    2261-2271, 2322-2325, 4576-4581) and `slicer_cli` slices it on the full
    print config's defaults; with one filament PrintApply.cpp 1017 reads no
    paint. Ported (`THREEMF_FOREIGN_VENDOR_DEFAULTS`,
    `MM_PAINT_NEEDS_TWO_FILAMENTS`): 817 of 17,881 lines in order became 5,018
    of 9,161, with `slicer_cli`'s feature blocks; the rest is the preamble,
    acceleration lines and skirt start of a job on the defaults.
  - The calibration cube sliced directly (10,186 of 25,366): the first stage
    that differs is the slices. The 3MF path slices one scaled unit off the
    pin's frame (see the README's open list); not fixed this round. Its G29
    bed-mesh line equals `slicer_cli`'s now (`FIRST_LAYER_HULL_ABSOLUTE`), and
    its whole config block (622 lines) already did.
  - No prime tower for one declared filament or several of one colour on one
    extruder (main.cpp 10535-10583), and `filament_nozzle_map` all 0 on a
    one-nozzle printer (Print.cpp 3241-3262).
  - A second `BoundingBox` type lives in `bounding_box.rs` beside
    `geometry::BoundingBox`; unifying them is left for a round of its own.
- R1023. What is left of Majora and the H2D job, sorted against 12 and 10
  saved runs of `slicer_cli` (the program is multi-threaded; two runs differ
  from each other on 35 to 49 Majora layers). Majora, 3,948 lines lost in order
  against the kept run: 3,530 are matched in order by another run, 376 are M73
  progress lines (the port's model time, 48m21s, is inside the runs' 48m20s to
  48m23s), 37 are points, widths or feedrates in no run (layers 0, 1, 355 and
  435), 3 are header comments; no whole path or island is out of order. Less
  M73 the port equals some run on 651 of 656 layers. The H2D job, 1,683 lost
  against the first run: 1,303 matched by another run, 373 M73, 7 in no run;
  equal to some run on 968 of 983 layers. The lines no run explains come from
  three places. (1) `generateSegments`' `std::sort` of the upward quad middles
  (SkeletalTrapezoidation.cpp 1488) is not stable and the port's default arm
  sorts stably: at Majora layer 435 the walls first differ after
  `generateToolpaths` (junction width 32679 where the pin has 33566);
  `ARACHNE_UQM_LIBCXX_SORT=1` makes them equal, and a native test now runs the
  pin's `generateToolpaths` on that layer's 64 calls (291 lines, 19,245
  junctions, equal with the gate). (2) `Point::new_scale` in
  `SeamPlacer::place_seam` (SeamPlacer.cpp 1597, 1619; Point.hpp 185): a
  concave corner sends the final position far outside `coord_t`'s range, and
  the arm64 program converts the pair with `fdiv.2d`, `fcvtzs.2d`, `xtn.2s`,
  keeping the low 32 bits, where the port kept the 64-bit value; new opt-in
  gate `SEAM_NEW_SCALE_NARROW` (Majora layer 355 then equals every run less
  M73; Majora 32 lines lower in order against the kept run, all M73). The
  conversion is undefined in C++ outside the range, so the gate is confined to
  those two sites. (3) The slab chaining's sort (`TMS_CHAIN_LIBCXX_SORT`): 13
  Majora layers and everything left on the H2D job. With the three gates set
  to 1 the port's G-code is byte-identical on Majora and on the H2D job to
  that of a `slicer_cli` linked with a static
  `tbb::global_control(max_allowed_parallelism, 1)`, which gives the same
  bytes on every run; both Benchys stay byte-identical with them. Against the
  kept multi-threaded runs that arm scores 2,863,693 on Majora and 4,614,210 /
  4,615,158 on the H2D job (`slicer_cli`'s own reruns: 2,863,766 to 2,864,266
  on Majora), so the three stay opt-in: whether the references become one-worker
  runs is open. Also in this round: `cooling.rs`'s second `CoolingBuffer` and
  the three functions that used it had no caller and are removed (the live
  path runs `cooling_buffer.rs`); the slow-down passes follow the pin's sort
  and double `EPSILON` (`COOLING_SORT_PIN`, `COOLING_EPSILON_PIN`;
  CoolingBuffer.cpp 28, 123-139, 178, 202-210, 244; 2,800 native layers, 260
  of them differ with the epsilon gate off); `collect_polylines` of a
  collection asked each path where the pin asks each entity
  (`COLLECTION_COLLECT_POLYLINES_PIN`; 301 of 600 nested collections differed);
  ExtrusionEntity's covered polygons, `collect_points`, `as_polylines` and
  `extrusion_paths_append`, and Surface's free functions exist under their C++
  names with native tests (4,500 and 2,000 cases). The brim runs on the STL
  path behind the opt-in `LIVE_BRIM_PIN` (Print.cpp 2749-2768, 752-755;
  main.cpp 11869-11886; GCode.cpp 5925-5937, 7611-7618): of eight jobs recorded
  from `slicer_cli` the two without a brim match and five have its number of
  brim lines with 1 to 5 differing. Open for the brim: the loop split point
  (`Point::project_onto_segment` lacks the pin's fused multiply-add), a second
  model file, the 3MF path, the support brim, `its_convex_hull` not ending on
  Benchy, and the first-layer wall order after an outer brim
  (PerimeterGenerator.cpp 1270-1277), which differs in both arms. Seen on the
  way: the painted cube job scores 817 of 17,881 in order (`slicer_cli` writes
  one filament and a skirt, the port two filaments).
- R1022. The engine's unsafe code is down to calls into the operating system
  and libm: 5, 1, 1 and 3 diagnostics on macOS arm64, Linux musl x86_64, Linux
  musl arm64 and Windows GNU x86_64 (14, 10, 10 and 14 before).
  `PrintObjectBaseWithState` no longer stores a pointer to its print: each
  member that reads it takes the print, as the live `PrintObject` does. The
  extruder read the writer's configuration through a raw pointer, and the
  writer changes that configuration after it makes its extruders (GCode.cpp
  5122, 8531-8549); the writer and its extruders now share one
  `Arc<GCodeConfig>` that only `GCodeWriter::update_config` changes, pointing
  every extruder at the changed one. `Layer`'s `Send` and `Sync` follow from
  its fields, `AnyPtr` borrows, and two Windows-only sites (a `static mut`
  singleton, a zeroed struct) are plain Rust. What is left: three macOS
  `__sincos_stret` calls, `proc_pidpath`, `getrusage` and the Windows process
  queries. On the live 3MF path a model of one object takes its own
  `layer_height`, height ranges and variable layer height profile
  (`LIVE_OBJECT_LAYER_HEIGHTS`; PrintObject.cpp 3925-3967, Slicing.cpp 723-779,
  PrintObjectSlice.cpp 37-60, 1099-1109): 8 jobs recorded from `slicer_cli`
  agree on every `; Z_HEIGHT:` line (before: 128 layers of 0.2 mm where
  `slicer_cli` lays 86 at the object's 0.3 mm). A range without a layer height
  read as 0 and looped on zero-height layers; the front end's fill is ported
  with its `RangeLayerHeightFilled` event (cli_layer_ranges.cpp 14-42). New
  native tests: `extrusionentity_extents` (12,001 cases; the radius is the
  pin's truncating division), the gyroid wave helpers (950;
  `GYROID_WAVES_PIN`), the spiral vase helpers (8,000;
  `SPIRAL_VASE_HELPERS_PIN`: `distance` and `dot` differed in the last bit on
  840 and 826 cases), FillBase's segment collision, contour distances and
  `take` (30,000), CoolingBuffer's two slow-down functions (4,000),
  `Model::setPrintSpeedTable` (240; the excluded-area points now round as the
  pin's `Point(double, double)`), and the brim on seven more print scenarios
  (22). The four standard files are R1021's bytes with the round's gates on
  and off. Open: the brim is not on the live path (it needs the faithful print
  of the live job and the per-object export); layer heights per object on a
  model of several objects; a range's settings other than its layer height;
  `cooling.rs` keeps a second `CoolingBuffer` that only tests reach.
- R1021. The Arachne half-edge graph reached its edges and nodes through raw
  pointers into lists (70 unsafe sites per target). Edge and node handles now
  index arenas whose slots never move, and a deque keeps each C++ list's order;
  every traversal walks a copy of the handles in list order. All Arachne native
  tests pass unchanged, and the four standard files are R1020's bytes. In the
  root CLI, a settings file without `curr_bed_type` now takes the printer
  preset's plate and prints `slicer_cli`'s `PrinterDefaultPlate` event (main.cpp
  6231-6253, 9701-9736, 9806-9821; desktop_presets.cpp 26-70, 435-500;
  `CLI_PRINTER_DEFAULT_PLATE`; before: Cool Plate at 35 C where `slicer_cli`
  gives Textured PEI at 55 C), and a settings-file run publishes the nozzle
  inventory and per-slot keys (main.cpp 10069-10187;
  `CLI_SETTINGS_NOZZLE_STATS`). Each has a portable test recorded from
  `slicer_cli` that fails with its gate off.

- R1020. SupportPointGenerator.cpp 88–155 lets each worker own one support
  point or one layer; the port reached them through a shared raw pointer with
  two unsafe impls and two raw dereferences. The pin's generator, linked into a
  native probe, gives 546 bit-exact rows over five point sets and four layer
  sequences; the port matched them before the change and after it, with one
  and with four Rayon workers. Engine unsafe diagnostics fall by four on all
  four targets.

- R1019. The port wrote the grouped filament map into the raw settings, the
  header and the full configuration, but into the typed configuration only
  for single-filament jobs (R1013), so the live writer kept the old physical
  extruder. A trace of the pin's `Print::update_filament_maps_to_config` on
  six two-material, two-head projects gives the grouped map in both typed and
  full configurations; with the handoff all 121 departing-template markers
  agree on each project, and four complete files gain 60 in-order lines
  (8,558 to 8,618) while the cross and manual controls stay level. The
  portable explicit_nozzle_mapping.py now records the physical writer at each
  switch: it fails with the gate off and passes with it on.

- R1018. With an explicit `filament_nozzle_map` in the external settings
  file, `slicer_cli` derives a manual filament map before slicing; the port
  kept the automatic plate map and printed the second filament on the wrong
  physical nozzle. The pin's settings reader over 31 rows and its derivation
  over 120 typed snapshots are equal in the port. On 16 supplemental jobs the
  provenance and derivation messages match; the four true cross-nozzle
  projects gain 520 in-order lines each and the others score level; with
  `EXPLICIT_NOZZLE_MAPPING=0` all 16 reproduce the prior files. R1017's two
  automatic controls now match all native switch markers. The four standard
  files match R1017 in both gate positions.

- R1017. The previous exporter skipped the departing material's custom
  G-code between tools. Eleven jobs reproduce every native end-template
  marker, including a reversed physical head order, first-row fallback and
  multiline templates. Ten supplemental jobs gain 5–240 in-order lines.
  The empty-template control and two automatic routing jobs score level.
  The automatic jobs still lose the explicit external nozzle map before
  export. All thirteen disabled jobs reproduce the prior files. Each of
  the four standard files matches R1016 in both gate positions, including
  H2D at 4,614,342 and 4,614,863.

- R1016. The earlier port reproduced the native numbers but accessed mutable
  class-level data through 15 unsafe blocks. The writer regression follows
  the positions, parks and usage of four extruders over 60 native snapshots
  in absolute and relative mode, including a reset and an ordered handoff to
  another thread. All 60 legacy snapshots also replay. Four concurrent
  Rust workers preserve every extrusion and share one retraction. The
  regression ran on macOS arm64 and both Linux musl targets. Each of those
  targets reproduced three complete slices. The Windows x86_64 GNU CLI
  and regression executable linked and were inspected as PE files. Each full fixture
  matched R1015 with `EXTRUDER_PIN` on and off. H2D scored 4,614,342
  and 4,614,863.

- R1015. The Cargo manifest still selected five libraries that the engine,
  CLI, tests, examples and benchmarks did not reference. Removing their
  dependency edges dropped 39 packages from the workspace lockfile. Every
  retained package kept its version and checksum. The four target graphs
  now compile 27–32 fewer packages. The safety table in the Rust engine
  README gives the diagnostics for each target with the same toolchain.
  The engine itself still reports 99 or 103, depending on the target.
  The complete workspace checked with `--all-targets` on macOS. The four
  standard files in both plate-routing gate settings matched R1014. H2D
  scored 4,614,342 and 4,614,863.

- R1014. Both parsers reached the same rectangle start callbacks in 43 SVG
  documents. The safe dependency now constructs the path with NanoSVG's
  corner radii, per-axis units, cutoffs and cubic control points. Native
  arm64 and x86_64 produced 39 paths. Every coordinate, bound and closure
  matched on both architectures. The seven NanoSVG regression suites passed
  on macOS arm64, macOS x86_64 under Rosetta, Linux musl x86_64 and Linux
  musl arm64. The Windows GNU x86_64 suites linked. Callers still supply
  the viewport and transform. Full styled-shape and image parsing remain open.
  Four standard outputs in both plate-routing gate settings match R1013.
  The H2D scores are 4,614,342 and 4,614,863.

- R1013. The native and Rust BBS importers read identical plate data, but
  the Rust loader discarded it. A manual plate that assigned filament one
  to head two reached Print on head one when the external profile named
  head one. The loader now hands over the plate mode, map and matching
  volume rows. ToolOrdering resolves the nozzle on a fixed multi-extruder
  printer even when the object uses only one filament. The published map,
  its zero-based counterpart, nozzle and volume agree with the actual
  terminal G-code. A manual refusal considers printable instances, part
  and range assignments, support, plate tool changes and mixed components.

  The CLI regression covers 31 projects, including opposite file and plate
  assignments, omitted and legacy modes, the two printable masks, mixed
  filament and scoped support. On twelve two-head projects, eleven gained
  one to 69 native lines in order and one stayed level. All eighteen
  R1012 terminal sections now match native. The standard four jobs
  reproduce R1012 with either gate setting. H2D scores are 4,614,342
  and 4,614,863. The merged-model loader still needs individual plate
  selection for projects with several plates.


- R1012. At the end of a 128-layer cube, the native exporter supplies layer
  127, writer Z 26 and maximum layer Z 25.6. Each filament row receives its
  own filament and nozzle IDs while the global current extruder stays with
  the writer. The machine template inherits the final row's overrides and
  gets a terminating newline before the progress command. The root regression
  compares eleven complete end sections with the native CLI, including
  identical template strings in different slots. In eighteen supplemental
  slices, seventeen gained two to four native lines in order and one stayed
  level. On that 3MF the selected plate and external profile disagree on the
  physical nozzle. The disagreement occurs before export. The four standard
  jobs reproduce R1011 with either setting of `END_TEMPLATE_CONTEXT`.
  H2D scores are 4,614,342 and 4,614,863. Eight additional STL and 3MF
  controls reproduced the previous behavior with an earlier gate disabled.

- R1011. The pinned GCode owns its seam placer and current layer. Selecting
  layer 0 on exporter A leaves B unset. Selecting layer 1 on B leaves A at
  0. At this first differing selection R1010 gave 0/0 and 1/1. Both actual
  native exporters retain their placer addresses across seven transitions.
  Rust now matches those selections and restores the previous one after
  nested calls or an unwinding export. Each object prepares its geometry
  once. Both gate positions pass a reference-counted handle between
  layers. The public borrowed guard also shares the prepared layers and candidate
  points. Reinitializing a copy leaves the existing layers intact. The
  exporter module now forbids unsafe code at compile time.
  The current and previous outputs are byte-identical on both Benchys,
  Majora, H2D and six additional aligned, rear, nearest, random, spiral
  and skirt/brim jobs. H2D scores are 4,614,342 and 4,614,863. The locked
  production audit has one fewer unsafe-code diagnostic in the engine and
  in the complete target graph on every supported target.
  The full CLI linked for all four targets. The macOS arm64 and both Linux
  binaries reproduced the 468,100-byte R1009 nozzle cube. The Windows
  x86_64 result was checked as a linked executable.

- R1010. A settings file inheriting the shipped X1 Carbon 0.6 mm nozzle
  sliced at 0.4 mm in R1009 unless the legacy nozzle flag was present.
  The native CLI resolves the file parent for ordinary slices too.
  Twelve native file snapshots cover machine, process and filament
  presets, local overrides and unresolved parents. A six-slice root
  regression covers a nested manifest path, a folder-relative include,
  defaults filtering, the file's own wall count, a later CLI layer height,
  both model formats and the verbose notice. It failed against R1009 and
  passed against the C++ and Rust binaries. On eight real machine-profile
  jobs, all seven recorded settings match native. The four jobs with a
  shipped parent gain 1,448 and 98 in-order matches on STL, 515 and 7 on
  3MF. The four controls retain their prior counts. All eight jobs exactly
  reproduce R1009 with `CLI_FILE_INHERITS=0`. Sixteen legacy nozzle checks
  retain the native refusal or printer metadata under both gate settings.
  On the successful ones, the native parent name is the only added line.
  All eight standard outputs match R1009. H2D scores against its two
  saved native runs remain 4,614,342 and 4,614,863. Named preset flags
  and rebasing all project settings remain separate work.

- R1009. R1008 refused the legacy `--nozzle` flag at the parser. C++ checks
  a fully consumed finite diameter against every resolved nozzle with a
  strict tolerance of 0.000001 mm. It separately accepts a numeric prefix
  when applying the raw override. The port follows both operations. The
  native generator gives 105 presence and double-bit snapshots, including
  partial list mutation, overflows and subnormals. Fourteen live edge cases
  match the native exits and events. Twelve comparisons reproduce the exact
  printer-variant refusal with the two packaged layouts and an empty catalogue.
  Eight supported project/profile cases and 16 file-parent cases reproduce
  the native results. Two additional synthetic projects hit a separate
  native printer-fit check that Rust has yet to implement. The broader
  application of file inheritance without a nozzle request is still open.
  Ten successful flag jobs reproduce every motion and the nozzle header
  of their equivalent settings file within each engine. The two engines'
  underlying motion still differs, including 9,760 native cube commands
  and 9,632 Rust commands at 0.6 mm. With `CLI_NOZZLE_OVERRIDE=0` the
  earlier flag refusal is byte-identical. Both Benchys, Majora and H2D
  match R1008 byte for byte with the gate on and off. The two H2D scores
  are 4,614,342 and 4,614,863. The root binary links on all four targets.
  macOS and both Linux targets produced the same 21,024-line cube with
  `--nozzle 0.6mm`. The Windows PE was inspected. The typed snapshots
  use the macOS C++ oracle. A C runtime probe found a platform difference
  for the exact decimal spelling of the smallest positive float. macOS
  reports underflow, while Ubuntu glibc accepts it. Linux musl also accepts
  some inexact subnormal inputs that glibc rejects. Linux C++ CLI diagnostic
  parity on these subnormal arguments remains open.

- R1008. With a partial external settings bundle, R1007 discarded a saved
  0.6 mm nozzle and used the 0.4 mm default. The native root file loader
  first reads a typed config, then accepts numeric and mixed JSON arrays
  per key. The second pass skips printer_variant. The 120 native snapshots
  cover four fields with and without a project value, down to the nozzle
  bits and the presence of each option. The root slice regression fails on
  R1007 and passes on C++ and Rust. Five supplemental projects match all
  four fields. The number of lines matching the native output in order
  increases from 11,013 to 11,534 on the omitted and ignored settings,
  from 7,992 to 8,629 on the numeric and mixed arrays, and from 11,563 to
  11,576 on the numeric scalar. A config-only BBS read returns byte-identical
  G-code to a full-model read in all five cases. Both readers ignore printer
  fields embedded in an unmarked project. Native also writes an empty
  printer_settings_id on that control, which Rust still omits. All 112
  prior extrusion-mode source cases reproduce their native modes and
  header values. All four standard files match R1007 with
  `PROJECT_PRINTER_PROFILE` enabled and disabled. H2D matches 4,614,342
  and 4,614,863 lines against the two saved runs. Parent-preset resolution
  and rebasing the rest of a project's settings remain separate work.

- R1007. The C++ CLI accepts `--nozzle-diameter` before loading a model.
  R1006 refused it with exit 254. The native option is a nullable double
  vector (PrintConfig.cpp 5223–5230). The first occurrence replaces the
  default and subsequent occurrences append (cli_command_line.cpp 227–252).
  The Rust CLI carries full precision into the profile array and engine.
  The generator records 64 parser cases across the typed and legacy flags.
  Seven successful STL and Bambu 3MF comparisons reproduce the motion and
  nozzle header of an equivalent profile within each engine. These include
  mixed diameters, a nullable second row and a value with 15 decimal places.
  On the embedded-only project, C++ emits 9,118 motion commands in both
  forms and Rust emits 16,784 in both. Switching
  `CLI_NOZZLE_DIAMETER` off reproduces R1006's named refusal. For an
  overflowing exponent the native build aborts during serialization. Rust
  exits 1 with the serialization error. Interior empty CSV fields can read
  an uninitialized native double and have no deterministic numeric target.
  All eight standard files match R1006. H2D scores 4,614,342 and 4,614,863
  against the two saved runs. The legacy printer-variant guard belongs to
  the separate `--nozzle` flag.

- R1006. The XML callbacks matched C++ in all 46 complete SVG documents.
  The missing step was circle and ellipse geometry. Both elements now use
  the pinned coordinate conversion and closed cubic path builder. Five
  documents produce no path because a radius is absent or zero. The other
  41 match every control point and bound on macOS arm64 and x86_64,
  including the architecture-specific rounding of cubic handles. All six
  NanoSVG suites run on both architectures. The library and six test
  targets also compile for Linux musl x86_64 and arm64, and Windows GNU
  x86_64. The complete CLI also cross-linked for all three targets. A cube
  with absolute extrusion and nozzle/bed temperature overrides produced the
  same 21,199 lines on macOS and both Linux targets. The Windows executable
  was inspected as x86_64 PE. Current compiler unsafe-code counts for each
  target are in the engine README. Full SVG rendering and mesh import remain open. All
  four standard jobs match R1005 byte for byte in both settings of the
  existing extrusion-mode gate. H2D holds at 4,614,342 and 4,614,863.

- R1005. The native config block requested absolute extrusion on both an STL
  and a Bambu 3MF. Rust printed the same setting but emitted the relative
  command M83. With the profile value applied to the preamble and exporter,
  the first retraction exposed a second difference. Native reset E before
  lifting, so the first STL deposition ended at E1.28964. Rust emitted E.88964.
  The revised exporter matches all 257 STL and 263 3MF resets. STL in-order
  matches rise from 9,506 to 17,432, and embedded 3MF matches rise from
  6,187 to 9,010. Relative-mode controls keep the same bytes. The 3MF's
  remaining object-motion differences are outside this change.
  The typed writer matches 260 native cases across 13 dialects. On real
  jobs the preamble and serialized mode agree in 112 cases covering external
  settings, embedded settings and external overrides of both project modes.
  Four more jobs cover per-plate metadata and unmarked project generators.
  `EXPORT_EXTRUSION_MODE=0` reproduces the earlier exporter. All four
  standard files match R1004 with the gate on and off. H2D stays at
  4,614,342 and 4,614,863.

- R1004. At the first tower-disabled tool change on the three-slot project,
  both writers had retracted 0 mm and had a 2 mm tool-change setting. Rust
  retracted 0.8 mm. With identical inputs, the revised writer reaches the
  native target on all 480 changes across four profiles covering 2 mm,
  0.25 mm, zero and disabled wiping. The 32 native writer cases also cover
  a prior retraction and absolute and relative E modes. The project gains
  422 in-order lines (9,819 to 10,241). The remaining template, temperature
  and conditional tool-selection steps are partial. The live profile loader
  also loses the absolute extrusion setting before the writer is initialized.
  `NO_TOWER_TOOLCHANGE_RETRACT=0` reproduces all six supplemental controls.
  All four standard fixtures match R1003 byte for byte with the gate on and
  off. H2D holds at 4,614,342 and 4,614,863.

- R1003. The root CLI accepts `--temp` and `--bed-temp` on STL and Bambu
  3MF inputs (cli_command_line.cpp 562–563, main.cpp 7267–7327).
  All 144 typed native cases match, including empty, nullable and plain
  integer vectors. Five plate profiles and three projects produce the same
  motion and heating commands as their file-setting controls in each engine.
  The complete heating-command sequences agree across engines on seven jobs.
  With the tower disabled, the three-slot job emits 144 commands in Rust and
  624 in C++ with either source of settings. The 120 material changes account
  for the difference. Eighteen pairs of real jobs match in exit status and
  override or validation events. `CLI_TEMPERATURE_OPTIONS=0` restores the
  prior refusals. All four standard fixtures match R1002 byte for byte with
  the gate on and off. H2D holds at 4,614,342 and 4,614,863.

- R1002. GCode.cpp 7106–7117 sends the prefix ending at the first NUL
  to both the file and the processor. R1001 wrote extra bytes in nine
  of 27 native stream cases. Every file, open/error state and processor
  move now matches, including a command written after each tested input.
  `GCODE_STREAM_C_STRING=0` reproduces all nine earlier outputs. An
  exclusive borrow ties the stream to its processor. The G-code class
  module now forbids unsafe code. On macOS arm64 the engine's unsafe-code
  diagnostics fell from 106 to 104, the target graph from 8,971 to 8,969,
  and the graph including host dependencies from 9,104 to 9,102. All four
  fixtures match R1001 byte for byte with the gate enabled and disabled.
  H2D holds at 4,614,342 and 4,614,863.

- R1001. After identical XML callbacks, the line reader follows the pin's
  attribute order. A font-size change affects subsequent endpoints in the
  same element. The reader accepts the inherited font size, viewport and
  resolved transform and uses the existing cubic path builder. Across 32
  complete line documents, the open flag, every point and all bounds agree
  bit for bit with native on macOS arm64 and x86_64. The cases include
  coincident endpoints, omitted coordinates, repeated attributes, relative
  units and a transform. Full styled document import remains partial. All
  four standard jobs reproduce R1000 under both settings of the previous
  geometry gate. H2D holds at 4,614,342 and 4,614,863. The complete CLI also
  cross-linked for Linux musl on arm64 and x86_64 and for Windows GNU x86_64.
  Both Linux binaries sliced the geometry-option cube byte-identically to
  macOS arm64 (20,616 lines, including 10,853 motion commands). Windows
  execution remains open. The four target-specific unsafe-code counts are
  recorded in the engine README.

- R1000. NanoSVG's raw coordinate parser reads up to 63 number bytes and
  recognizes the unit at the end of the full token. The conversion uses
  the viewport axis, DPI or current font size according to the unit. The
  shared numeric reader also serves the existing polygon/polyline parser.
  All 319 native unit, raw-value and pixel-value cases agree on macOS arm64
  and x86_64. Six percentage conversions round differently between the two
  native builds. The safe crate and its four test targets also compile on
  Linux musl x86_64 and arm64, and Windows GNU x86_64. The converted values
  are available to shape readers. Full SVG import and full cross-platform
  CLI safety remain open. Four standard slicing jobs reproduce R999 with the
  previous geometry gate enabled and disabled. H2D holds at 4,614,342 and
  4,614,863.

- R999. The compiled compatibility cooling API collected mutable row pointers
  and dereferenced them to slow down a tier of extruders. It now collects
  exclusive references once and processes a sorted slice of them, preserving
  the caller's row order. The cooling module and its editor-based child now
  forbid unsafe code. The previous implementation fails that compiler check.
  Across all six permutations of three extruders and four disabled-slot
  configurations, the returned time and each row's elapsed time match native
  float bits before and after the change. The active G-code editor uses the
  child implementation. With no change to the slicing behavior, the four
  fixtures reproduce R998 with its geometry gate enabled and disabled. H2D
  holds at 4,614,342 and 4,614,863. Fresh macOS arm64 compiler audits count
  106 engine diagnostics (previously 107), 8,971 across the target graph
  (previously 8,972), and 9,104 including host builds (previously 9,105).

- R998. In two disjoint cubes, switching their three-wall and five-wall
  overrides swaps the native inner-wall move counts (10 and 20 at each of
  three heights). R997 produced 10 in both parts. A five-wall height band
  likewise produced 10 until its own region reached the live slicing path.
  The 3MF driver now uses the imported model's volume and height ranges
  to assign slices to the corresponding layer regions. The same pipeline
  handles hollow and 30% infill parts in either order, plus a hollow band.
  All 96 sampled feature/side/height counts across eight jobs match native,
  including the unchanged controls. All eight regional jobs reproduce R997
  byte for byte with `MODEL_GEOMETRY_REGIONS=0`. The four standard fixtures
  reproduce R997 both ways and the H2D scores hold at 4,614,342 and 4,614,863.
  Painted projects and independently scheduled objects with different layer
  grids remain separate porting units.

- R997. The root driver now parses the three official height, wall and sparse
  density settings, validates the final typed values and applies the two
  legacy integer overrides last. In both engines the geometry flags produce
  103 layers on the test cube. With equivalent profiles, all 10,956 native
  and 10,853 Rust STL motions match each engine's flagged run. On the Bambu
  project the corresponding counts are 11,367 and 10,561. The legacy density
  option is published alongside the canonical density. Rejected legacy values
  retain the native event, key order and exit status. The 173 native parser
  vectors include still-refused nozzle and temperature controls. Forty
  supplemental calls cover scopes, precedence, diagnostics and gate-off
  behavior. All eight standard outputs reproduce R996. The H2D scores
  remain 4,614,342 and 4,614,863. Multi-region geometry remains partial.

- R996. On the calibrated Bambu cube, native model resolution and the Rust
  importer both returned five walls for object and part overrides of five.
  The live Rust region received the global count instead. The 3MF entry now
  passes the resolved wall count to the region when every part agrees.
  All 12 combinations in the native Print::apply vectors reproduce the
  complete motions of their effective-count control. The exported config
  retains the requested count. Changing the global count from three to five
  changes the plate control in both engines. For the five-wall job the native
  emits 10,738 motion lines and Rust emits 10,559. Different counts across
  parts, modifiers and height ranges still require per-layer geometry.
  Disabling `MODEL_REGION_WALL_LOOPS` reproduces all six R995 scope files.
  All four standard jobs match R995 byte for byte with the gate on and off.
  The two H2D scores remain 4,614,342 and 4,614,863.

- R995. All 120 SVG documents reproduce the native cubic points, bounds and
  closure on macOS arm64 and x86_64 under Rosetta. The first numeric
  difference occurs before geometry. NanoSVG saturates each integer and
  fractional digit sequence at the signed 64-bit limit and divides the
  fractional part by ten to the full number of digits. It consumes a long
  token even after its 63-byte buffer fills. A trailing separator after an
  unmatched X produces a final Y of zero. The parser takes the resolved
  element transform, which two documents check with an explicit matrix.
  Full style, viewport and document handling remain partial. No existing
  slicing mode calls this new function. The four standard jobs reproduce
  R994 with the previous STL gate enabled and disabled. H2D holds at
  4,614,342 and 4,614,863 against the two native runs.

- R994. All 344 native cubic-path vectors reproduce the point and bounds
  bits on macOS arm64 and baseline x86_64 under Rosetta. Clang contracts
  the first product in the arm64 transform. The native min/max helpers
  select their second operand on ties, including signed zero. The engine's
  path conversion reproduces 51 native lists of polygons and polylines
  from 21 SVG path strings. The safe NanoSVG crate and its tests also
  compile for Linux musl on x86_64 and arm64, and Windows GNU on x86_64.
  These are crate-level compile checks. Styled documents and the complete
  SVG import pipeline remain partial. This round adds a callable engine
  function. Standard slicing jobs do not read SVG paths. All four outputs
  reproduce R993 with the previous STL gate in both positions. Both H2D
  scores hold at 4,614,342 and 4,614,863.

- R993. The native STL label stops at the first zero byte. With the label
  `A\0B`, Rust had written `B` at offset 2. This was the only differing
  byte in the 134-byte single-face file. The writer now uses the native
  label length and encodes each 32-bit value in little endian once.
  `BINARY_STL_LABEL=0` restores the previous label bytes. All 24 native
  files match, including counts 0, 1, 255 and 256, and labels that cross
  byte 80 inside a UTF-8 character. The TriangleMesh module now forbids
  unsafe code. On macOS arm64 the engine audit reports 107 unsafe-code
  diagnostics. The production target graph has 8,972 diagnostics, or
  9,105 including host dependencies. Both H2D scores hold at 4,614,342
  and 4,614,863.

- R992. The root Bambu timing command reads the embedded profile before
  motion and reuses the original file's published nozzle grouping. The
  793 native option checks cover cases where an earlier option consumes the
  timing token. The file-import generator records 28 states for seven inputs
  and four seed contexts, including an unknown producer, an empty diameter
  list and incomplete profiles. The two full Benchys report 2851.219970703125
  and 2873.909912109375 seconds. H2D reports 540256.4375 seconds after Majora
  and 499681.3125 seconds after itself, exactly as the native CLI does. All
  three pairs preserve their input hashes. The C++ viewer reads the back of
  an empty diameter vector for geometry in that edge case. Rust uses its
  existing default diameter there and retains the native zero filament count
  and timing. Dynamic viewer-only metadata and thermal post-processing remain
  partial. Both H2D scores hold at 4,614,342 and 4,614,863. The prior R991
  fixture driver toggled the older CLI normalization gate. A repeat with
  `EXPORT_PRINTER_KIND=0` reproduced R990 on all four files.

- R991, printer vendor. With identical moves and 12.5 seconds of configured
  compensation, a generic printer adds the compensation on a plain G29.
  A Bambu printer adds it within the M622 block. The processor reproduces
  the native times and substituted header lines across eight programs and
  keeps independently configured processors separate. On real STL and 3MF
  jobs the generic printer now gets the generic print-time header and omits
  Bambu's M981 command. The Bambu controls reproduce R990. The supplemental
  Cube still has a separate timing difference across engines. The two new
  dependency checks on macOS arm64 count 108 unsafe-code diagnostics in the
  engine, 8,973 across target code and 9,106 including host dependencies.
  Each export supplies its own vendor. Standalone Rust callers that update
  the public fallback `S_IS_BBL_PRINTER` now use `AtomicBool::store`.
  All four standard jobs reproduce R990 with the gate on and off. H2D
  matches 4,614,342 and 4,614,863 motion lines against the saved native runs.

- R990, command dispatch. The native table binds 47 spellings to 46 methods.
  G2 and G3 share a handler, T matches a prefix and virtual commands inside
  comments use the same trie. The engine now registers typed Rust methods
  and calls them directly. The public standalone trie still accepts caller
  IDs. Four new native programs exercise arcs, tool changes, temperature
  commands and virtual moves, including lower-case and unrecognized input.
  All earlier processor vectors, times and postprocessed output still agree.
  The clean macOS arm64 safety check reports 110 engine diagnostics, down
  from 111. The full host build has 9,108 across 85 packages, down from
  9,109. All eight fixture files reproduce R989 and H2D matches 4,614,342
  and 4,614,863 motion lines against the two native runs.

- R989, the production dependency ports. The engine and Voronoi builder now
  import the same Rust implementation of libc++ comparator sorting. Its native
  generator checks the exact order of equal keys in 36 lists, including the
  insertion-sort and pivot-selection boundaries. The Boost 1.90 oracle agrees
  on all 110,546 diagrams tested, including 106 Benchy slices. The existing
  oracle skips four slices with invalid geometry after coordinate rounding.
  Both crates forbid unsafe code. Two sort tests previously ran once in each
  Clipper instantiation and now run in the sort crate alongside the native
  ordering test. The four fixtures match R988 byte for byte in both runs.
  H2D matches 4,614,342 and 4,614,863 motion lines against the two native runs.
  One Clipper dependency remains open on macOS. On 250,004 angles, replacing
  Apple's paired sine/cosine call with Rust's `f64::sin_cos` reproduced every
  native pair at optimization level 3. At level 0 it changed 207 pairs.

- R988, legacy placeholders. The previous Rust CLI refused
  `--no-normalize-legacy-gcode` and silently rewrote templates by default.
  The checkout's C++ normalizer and Rust now agree on 27 settings snapshots
  and five exact event records. On a real STL the default reports three
  replacements across two keys. A 3MF reports two across the same keys.
  Preserving the spellings keeps both historical placeholder names usable
  by the Bambu exporter. The event follows early configuration checks and
  precedes print validation. All four fixtures reproduce R987 in both gate
  positions, including H2D at 4,614,342 and 4,614,863.
- R987, the root command line. The native parser accepts `-- -calib.3mf`,
  one or two dashes before option names, and `--single-instance`. The Rust
  parser previously refused these calls. The new parser matches all 29
  vectors generated from the checkout's Bambu `parse_command_line`. A real
  dash-prefixed project produces identical G-code with the canonical and
  alternate spellings in each engine. The disabled gate reproduces the
  earlier help and refusals. All four official jobs reproduce R986 in both
  gate positions. H2D scores remain 4,614,342 and 4,614,863.
- R986, the first separate safe Rust dependency crates. The engine uses
  `eigen-transform` through its existing mesh API. Three native Eigen tests
  compare the output bits over 20,000 inputs each. The new `nanosvg` crate
  matches the pinned XML callbacks, including attribute truncation, NUL input
  and tag spelling. Four pinned SVG assets and 256 generated inputs produced
  418 identical native and Rust callbacks. SVG shape construction and OCCT
  meshing are still pending. Both crates forbid unsafe code. The four fixture
  files match R985 byte for byte, including H2D at 4,614,342 and 4,614,863.
- R985, the root Cargo package. A default Cargo build produces both previous
  binaries. The root CLI and parity tool preserve all 13 CLI tests and 43
  shell checks. All four standard fixture files match R984 byte for byte,
  including H2D at 4,614,342 and 4,614,863 in-order matches. A separate
  clean macOS arm64 build succeeded with both build-script C and C++
  compilers disabled. The root package forbids unsafe code. The production
  engine and its dependency ports are still being brought under that rule.
- R984, per-feature filament selection. All 768 input rows agreed on
  region slots, perimeters and fill roles before ordering. At layer 4 of
  the sparse cube both engines assigned sparse fill to slot 3. Only C++
  registered both tools. Rust now uses the parent fill collection to
  register the tool before flattening, then uses the same layer order
  for emission and the prime tower. The machine-start header and the
  writer also share the initial non-support filament. This removes a
  duplicate first-layer T command on four jobs. The 768 native layer
  orders reproduce the actual T commands on each layer of the six
  exports, including a uniform control. Counts of depositing moves agree
  for every outer wall, inner wall, sparse and solid fill, bottom, top
  and prime tower on each tool. With flushing into infill, 3,570 sparse
  moves use T1 and 22 use T2. In-order matches before and after:
  uniform 10,179 → 10,179, sparse 9,501 → 27,095, solid 9,065 → 14,640,
  three roles 8,765 → 29,498, tower disabled 8,542 → 9,817, and flushing
  into infill 9,788 → 13,924. With a tower the volume reported on the
  first active filament differs from native by roughly 3.25, also present
  on the uniform control. Without a tower the two volume entries are
  3,274.24 and 2,257.35 in Rust against 20,366.10 and 19,345.94 in C++.
  A marker in the filament-change script localized the missing purge on
  all 120 switches. Seven of the 23 earlier object and part jobs gain
  matches. The other 16 retain their bytes. Gate-off reproduces R983 on
  all 23, the six cubes and all four standard fixtures. Both gate positions
  reproduce all four standard fixture files. H2D remains at 4,614,342
  and 4,614,863. Mixed, support, object flushing, differing part scopes
  and per-layer assignments still require their respective registrations.
- R983, object and part filaments in a merged 3MF. The Rust Bambu 3MF model
  importer and region resolver reproduced all 15 native region
  assignments. The live geometry loader had discarded the scopes. The
  shared slicing region now takes the resolved slot when all printable
  parts and all three feature roles agree on one physical filament. The
  existing scarf check shares the model read. A 3MF slice test compares
  object, part, global and out-of-range settings with six native region
  configurations. Five live projects, including two parts with the
  same assignment, now match the native filament header, virtual tool and
  three AMS startup commands. Each gains five in-order lines (10,174 to
  10,179 on the cubes and 21,150 to 21,155 on the two-part job). The other
  18 controls and all 23 gate-off files match R982 byte for byte. Across
  both gate positions the four standard files reproduce R982, including
  H2D at 4,614,342 and 4,614,863. Distinct part and role filaments, layer
  overrides, painted regions and virtual-slot expansion still need their
  own region and tool ordering.
- R982, startup filament selection. The native layer tool ordering selected
  zero-based slot 1 for a cube assigned entirely to filament 2. Rust had the
  correct applied region but passed slot 0 to the startup templates. Both
  the provisional header used for statistics and the final header now read
  the ordered slots. The three physical-slot STL exports reproduce all nine
  native startup lines. A support-first ordering reproduces the three native
  lines with different slots for the machine and filament starts. Across 12
  supplemental 3MFs the gate restores the earlier file on every job. With
  it enabled, three exports select the correct filament and report 5,531.59
  mm³ where their volume lists were empty. Native reports 5,534.84 mm³.
  Unplanned multi-material jobs still need the per-feature ordering. In the
  wall-2, infill-1 cube its first layer is ordered 1, 0 by native and Rust
  still starts on 0. Both gate settings reproduce the four R981 files. H2D
  retains 4,614,342 and 4,614,863 matches in order.

- R981, global infill filament selection. On an unpainted 3MF with explicit
  wall, sparse and solid slots of 2, 3 and 2, Rust previously applied 2, 1
  and 1. Both typed profile slots and both effective slots now match native
  across 72 configurations, including inherited and out-of-range slots.
  Seven of 15 live 3MFs now match native on all three region assignments,
  up from five. The other eight require object or part settings. The four
  standard jobs and seven supplemental exports reproduce R980 with the
  gate on and off. H2D retains 4,614,342 and 4,614,863 in order. On a job
  assigned entirely to filament 2, the exporter still starts on filament 1.

- R980, mixed-color preview. A two-layer program revisiting the same height
  had matching total and logical-layer times. The native result also had four
  durations for the preview slider, while Rust returned an empty list.
  Calling the existing per-height calculation at the end of finalization
  reproduces every duration. All 120 native snapshots agree across normal
  and stealth timing, both file-processing options, scarf and spiral modes,
  small Z changes, travel, pauses and repeated heights. On the same
  86,731-line native mixed-color export, all 381 durations per mode match
  bit for bit. The Rust slicer still omits the tool changes on that model.
  Both gate settings reproduce the four R979 files. H2D retains 4,614,342
  and 4,614,863 matches in order.

- R979, H2D temperature preview. The 1,400-line startup replay has 128
  preview moves. The first differing temperature was on line 838 at
  `T0 H-1`: native stored 220 °C and Rust stored 140 °C. Line 794 had
  requested 220 °C on physical extruder 1. Rust discarded the physical
  extruder map on config application. In a three-filament replay the
  previous command handler also missed the second filament on the same
  extruder and ignored the explicit I selector. Both input maps now
  survive profile application, including empty maps on reconfiguration.
  All 400 native cases agree immediately after the command and on three
  subsequent travel moves. Both gate settings reproduce all four R978 files.
  H2D retains 4,614,342 and 4,614,863 matches in order. On the same first
  15,000 H2D lines the enabled replay agrees on 11,001 moves for the
  compared IDs, roles, positions, temperatures, flow, fan and path fields.

- R978, scarf-seam config. Rust previously exported zero for a circle-enabled
  Benchy even though both engines read the circle settings as enabled. In
  six Bambu calibration projects the two importers agreed on all 68 scoped
  input rows, but the CLI discarded part, object and layer-range settings
  before deriving the flag. The CLI now uses the full importer when the
  profile or scoped metadata can enable scarf. An unmarked 3MF ignores
  embedded global settings and still honors the part override. A bare STL's
  unpainted triangles select filament 1. All 20 model decisions match the
  full and typed native configs, including a plate tool change, an unused
  filament, nonprintable objects and per-scope overrides. Across 14 STL and
  3MF jobs nine exported flags change to the native value. Every other byte
  reproduces R977, as does every gate-off export. H2D retains 4,614,342 and
  4,614,863 matches in order.

- R977, hardware-pause Benchy. The two processors already agreed on the
  normal and stealth totals and all three motion times of the 360-second
  example. When the native processor read `M400 U1`, it saved the current
  motion and layer. Rust first differed here. The finalized example now
  reports 33% complete, four minutes remaining, on layer 1. An identical-file
  replay of the 197,591-line Benchy also reproduces the native hardware pause
  on motion 151,378, its exact elapsed time in both modes and the public
  result of 99%, zero minutes remaining, on layer 300. The ordinary tagged
  stop list stays empty. H2D retains 4,614,342 and 4,614,863 matches in order.

- R976, color-change Benchy. A two-filament probe first differed at the
  active T0 tag. C++ recorded a color-change move and item with the supplied
  color, then assigned preview color 3 to inactive T1 before its next travel.
  Both moves now carry the native color. The generated programs cover the
  rotating default palette, malformed tool and color fields, consecutive
  delimiters, a 255-count wrap, time in both modes and filament volume.
  On the supplemental slice the native file is 4,639,237 bytes. The enabled
  gate reproduces every byte, and the disabled gate reproduces R975.
  H2D retains 4,614,342 and 4,614,863 in-order matches.

- R975, pause-print Benchy. The same two-move probe first differed at the pause
  tag. Rust omitted the option move and stop time. With those restored, the
  first progress marker expands to the normal and stealth estimates and their
  stop countdowns (GCodeProcessor.cpp 675–703, 3597–3614). The file pass
  matches native text and move line numbers for 18 cases. Twenty observations
  before and after finalization cover the option move, item height and stop
  times through linear and arc extrusion (GCodeProcessor.hpp 1067–1100).
  On the full slice the native opening commands are `M73 P0 R49` and
  `M73 C49`. R974 emitted `M73 P0 R50` and omitted the stop. Enabling the
  gate reproduces all 4,639,219 native bytes. Disabling it reproduces R974.
  H2D retains 4,614,342 and 4,614,863 in-order matches against the two oracles.

- R972, Majora layer 355. Both seam placers receive the same five-point loop,
  choose candidate 1434 in the same perimeter and compute the same concave
  bisector. A depth of 0.824215 mm and a half-angle cosine of 0.00000329415
  put the projected position at (−72581.578125, −161326.203125) mm.
  Both scaled coordinates exceed the range of the signed 32-bit coordinate
  used by the pin. At this point the live C++ writer obtained
  (1331776780, 1047248872). Standalone macOS arm64 and x86_64 builds of the
  same conversion returned the minimum signed 32-bit value on both axes.
  The native floating-point-to-integer conversion is undefined for this
  input. The Rust port keeps its wider coordinates and the resulting seam
  remains different on this fixture.

- R971, Majora. Both engines supplied the same 33 subject points and 41
  overhang samples at layer 173. The first difference came from the slab for
  color 8 at layer 172. The same 380 vertices formed four rings in C++ and
  three in Rust. Replaying the native lower outline in Rust reproduced the
  four signed distances bit for bit. The existing libc++ tie ordering
  reproduced the slab, the final painted region and all of layer 173 excluding
  M73. Across the four saved oracles it raised whole-layer consensus matches
  from 583 to 584 of 586. With that option enabled, the Majora in-order score
  fell from 2,864,040 to 2,863,853. H2D fell from 4,614,342 to 4,614,210
  against the first oracle and rose from 4,614,863 to 4,615,158 against the
  second. Both Benchys stayed byte-identical. The default keeps the R970
  scores. Across seven native runs the layer 435 outputs also vary.

- R970, Majora. At layer 24 the filter receives the same four paths in both
  engines. Rust had assigned degree 2 to each. Covering the full window
  yields native degree 3 and the wall runs at 30 mm/s. At layers 24 and 150
  the redundant F3000 and the F1800 word on the subsequent retraction both
  disappear. All four C++ runs reproduce every changed window. Excluding M73,
  layer 24 matches all four and layer 150 matches two. Full matches rise to
  583 of 586 consensus layers and 650 of 656 layers seen in any run. The
  whole-file unordered verbatim overlap falls by one to 3,022,796. H2D
  retains 4,614,342 and 4,614,863 in-order matches.

- R969, Majora. At layer 91 the tool change requests 2.0 mm after the ordinary
  retraction has already taken 0.8 mm. Rust now emits the native
  `G1 E-1.2 F1800` and records the full 2.0 mm. Layers 91, 276, 590 and 594
  each gain that single extrusion command and match all four native runs in
  full when M73 is excluded. Agreement rises from 578 to 582 of the 586
  consensus layers. The estimated model time increases by one second and
  progress command placement changes. The whole-file verbatim overlap rises
  from 3,022,792 to 3,022,797. H2D retains 4,614,342 and 4,614,863 in-order
  matches against the two saved runs.

- R968, Majora. At layer 134, Rust had split the native collection of
  22.609158145468456 mm³ into two collections. Subtracting their volumes
  separately changed the residual purge volume by one float step. After the
  fix, all 26 changed five-line windows on layers 15, 134, 435 and 520 agree
  with all four native runs. Layers 15, 134 and 520 now match in full apart
  from M73, bringing agreement to 578 of the 586 consensus layers. The
  whole-file verbatim overlap rises by 26 to 3,022,792. H2D retains
  4,614,342 and 4,614,863 in-order matches against the two saved runs.

- R967, Majora. Excluding M73 progress, four native runs agree on 586 of 656 layers.
  Rust matches 575 of those layers, up from 517 at R966. Every changed site has one
  width tag in C++. The whole-file unordered verbatim count against the saved run goes
  from 3,022,768 to 3,022,766 of 3,024,752. Rust now emits 5,009 instances of width
  0.404381 and that C++ run emits 5,011. Removing 23 duplicates of this width accounts
  for the two fewer unordered matches. All 23 resulting sites agree with all four runs.

- R966, H2D heating and cooling. Replaying the single-worker C++ file through the Rust
  processor reproduces every temperature command and its placement in all 984 blocks
  (preamble plus 983 layers, with M73 and standalone M400 excluded when aligning commands).
  Replacing just layers 369–371 of the Rust file with those C++ layers reproduces the same
  result, including heating positions at layers 422 and 538 and the 114 °C command at
  layer 820. Three other C++ runs reproduce the Rust motion at layers 369–371. After
  excluding those postprocessor commands, all 983 Rust layers match at least one of seven
  native runs, including all 863 layers where the seven agree.

- R809: after placement, straight-wall coordinates agree to the last digit, so
  the frame is exact.
- R810, from the `PP` checksums on Benchy classic: the slices of both engines
  are identical on 299 of 300 layers (layer 76 differs; layer 0 differs in the
  region slices, the elephant-foot contour). After the fix the perimeters are
  identical on 298 of 300 layers and the gap fills on 248 of 254. The fill
  surfaces left by the perimeter step agree on 77 of 204 layers; where they
  differ it is by a few scaled units on single points. After `prepare_infill`
  almost no layer's internal or solid surfaces agree, and the fills agree on
  109 of 289 layers. That is where the next rounds go.
- R810: the new `stSubTop` surface type (the `sub_top_surface_pattern` setting)
  appears on three Benchy layers in the oracle and is not ported.
- R810, open after it (the seam and the wipe order were closed by R811): feed
  rates differ on walls whose geometry agrees. In the start G-code `{max(...)}` is not evaluated,
  `first_layer_print_min` is 144.9995 where the oracle prints 145, `;VT0` lacks
  ` H-1`, and the `M73` progress lines are fewer.
- R812: the 300 inline timelapse blocks are in the same place and have the same
  text as the oracle's. Six of them are followed or preceded by an extrusion
  whose E differs in the fifth decimal (`E.03564` against `E.03563`).
- R812, from `PP` checksums after each step of `prepare_infill` on Benchy
  classic: the typed region slices agree on 286 of 298 layers (internal) and
  168 of 169 (top). The fill surfaces already differ before `prepare_infill`,
  on 127 of 204 layers, by a few scaled units on a few points: on layer 3 four
  corner points are 10 units off (a safety offset applied on one side only, in
  the top-one-wall branch); on layer 29 three points are 1 to 4 units off.
  `discover_vertical_shells` then leaves 2 of 142 layers' internal surfaces
  equal. `combine_infill` and the new `discover_sub_top_surfaces` are not
  ported (the oracle has `stSubTop` surfaces on layers 38, 51 and 126).
- R813, looked at and left open:
  - Gap fill rings come out in the other direction and from another start point
    than the oracle's, so their lines carry other E values (Benchy layer 244).
  - `needs_retraction` did not change between 02.06 and 02.09; the oracle's
    extra wipes inside gap fill follow from the ring order above.
  - Majora, layer 300: the merged slice itself differs (1,386 points against
    1,367) and the region slices are 54 pieces against 47, so the wall
    differences there start before the wall generator. On layers whose slices
    agree, arachne junctions are 1 to 20 scaled units apart.
  - Benchy arachne, layer 100: the same paths, widths and flows as the oracle
    with coordinates 1 to 133 scaled units apart; the arachne input preparation
    is the first suspect.
- R814, what each part moved on Benchy classic / arachne, measured one at a
  time from the R813 state plus the gates of (6): E-less connectors +2,861 /
  +2,014; no second simplification +2,904 / +1,479; sub-top surfaces +76 /
  +256; the top-one-wall clip +303 / 0; the bridge split +20 / -21. The gates
  of (6) together +1,231 / +1,195, of which `FILL_NOOVERLAP_SAFETY` +825 / +786.
- R814, the parked gates, each alone against the new oracle (Benchy classic /
  arachne / Majora): `LINEWIDTH_BEFORE_SPEED` +215 / +14 / -91;
  `NO_COLLECTION_PRESPEED` +203 / +3 / 0; `WIPE_TOWER_FORCE_TAGS` 0 / 0 / +118;
  `ARACHNE_SIMPLIFY_FAITHFUL` 0 / 0 / +3,969. Left off: `GEO_SCALE_COORDT`
  (+335 / +876 / +1,713, but the 1e5 geo-clipper grid makes round offsets take
  minutes in the unit tests; the call sites have to move to the ClipperLib
  helpers instead), `TOWER_PRE_RETRACT` (Majora -14,271), `ISLAND_FLATTEN`
  (-25,803 / -4,104 / -84,842), `WRITER_POS_CLEAR_CPP` (Majora -1,311),
  `RASTER_QUANT` (-74 / +151 / +3), `MMS_PAINT_FMA` and `MMSEG_DIFF_CLIB` (no
  change).
- R814, from the `PP` and `FBIS` probes on Benchy classic after the round: the
  fill surfaces the perimeter step leaves agree on 197 of 204 layers (from 77),
  the top surfaces on 48 of 48 at every step of `prepare_infill`, the sub-top
  surfaces on 3 of 3. Still different: the internal bridges of
  `bridge_over_infill` (11 surfaces against 10, none equal), the bottom bridge
  of layer 2, and the fills on 155 of 289 layers.
- R814, looked at and left: `FillGrid::_layer_angle` is 0 in C++
  (FillRectilinear.hpp 75) and the port turns the grid by 90 degrees on odd
  layers; dropping the turn, or always turning, moves the scores by less than
  the noise between runs (-117 to +118 lines), because both sweeps of a grid
  are 90 degrees apart anyway. Sparse infill is 48% in order: on the layers
  looked at the polylines are the oracle's, started from the other end and
  taken in another order. With the same end point of the previous fill the
  oracle starts at the farther end of the first polyline, so the order comes
  from the chaining of the fill collections, not from the grid.
- R815: on Benchy layer 2 the wave seeds, the expansions, the bridge
  directions, the direction groups, every step of `partition_bridge_anchors`
  and the 104 bridge surfaces that come out are now the oracle's, and the
  bottom bridges agree on 4 of 4 layers after `process_external_surfaces`.
  Bridge lines in order: Benchy classic 110 → 383 of 1,587, arachne 206 → 500,
  Majora 2,351 → 3,574. The content match rises by 552 / 576 / 1,173 lines;
  the in-order score rises less because the fills printed after a bridge now
  start from another point (`FILL_PATTERN_CHAIN` alone: -56 / -77 in order,
  +388 / +414 content on the two Benchy jobs).
- R815: two results of the oracle depend on how it was built, and the port
  follows the build the scores are taken against (macOS, arm64, libc++). The
  sign of a bridge direction with tied costs follows the iteration order of
  libc++'s `std::unordered_map<double, …>`; libstdc++ orders it differently.
  The principal components of a fully anchored bridge are computed with fused
  multiply-adds; an x86-64 build without FMA rounds each product. Both are
  behind gates (`BRIDGE_DIR_HASH_ORDER`, `PCA_FP_CONTRACT`), so a Linux or
  x86-64 oracle can be matched by turning them off or by adding its arm.
- R815, open: `bridge_over_infill` (internal bridges on 11 layers against 10,
  none equal), the fill surfaces of layers 1, 71, 74, 99, 117, 125 (they follow
  the gap fills, which differ on layers 0, 1, 71, 72, 117, 196), and the fills,
  identical on 135 of 289 layers.
- R816, from the `BOI` probe on Benchy classic: the 20 bridge candidates, the
  anchoring lines of all 17 layers, and the internal bridges of all 11 layers
  are the oracle's. `prepare_infill` as a whole no longer adds a difference:
  what differs after it (internal surfaces on layers 4, 74, 93, solid ones on
  1, 4, 71, 93, 99, 117, 125) already differs before it, in the fill surfaces
  the perimeter step leaves and in `discover_vertical_shells`. The fills are
  identical on 173 of 289 layers (from 135). Bridge lines in order: 383 → 869
  of 1,604 on Benchy classic.
- R816: the grid layer angle that R814 left as noise was half of a real
  difference. With the angles also formed in `float` the anchoring lines agree
  to the unit; in double one point in twenty lands one unit off.
- R816, open: two layers' deep-infill areas (33, 46) are 70 to 90 units off on
  one vertex and one bridging angle differs in the tenth digit; sparse infill
  is still only 47% in order although its lines agree, because the fills
  printed before it end elsewhere.
- R817: of the 119 Benchy classic layers whose fills differed after R816, 107
  had identical grouped fill inputs. After the round the fills agree on 185 of
  289 layers. What is left on the layers looked at is the two fills that go
  through the arachne wall generator: the floating vertical shell
  (`FillFloatingConcentric`, 8 paths against 14 with other widths on layer 20)
  and the narrow internal solid fill (`FillConcentricInternal`, widths 0.66176
  against 0.66177, a ring started at the mirrored point on layer 22). They
  share the cause with the arachne walls of the other Benchy job.
- R818: with the same outline the port's `WallToolPaths` returns the oracle's
  toolpaths: of 2,680 calls with equal input, 2,694 prepared outlines agree to
  the point and 2,412 final toolpath sets agree to the unit. The other 275
  have the same lines and junction counts, with junction sums one or two
  units off (10 to 20 nm), which the G-code's three decimals do not show.
  The earlier finding that "junctions are 1 to 130 units apart" was the input,
  not the wall generator.
- R818: content match is now 88.5% on Benchy arachne and 77.1% on Majora, the
  in-order score 67.0% and 66.3%: a quarter of the matching wall lines come in
  another order. The order in which arachne walls are emitted is the next
  thing to look at.
- R819: with the islands in lslice order the in-order score is within two
  points of the content score on both Benchy jobs (88.6% of 90.7%, 86.6% of
  88.7%); walls are 97% in order on Benchy classic. What still comes in
  another order is the fills of one island: on Benchy classic layer 101 the
  oracle prints floating vertical shell, sparse infill, gap infill where the
  port prints sparse, gap, floating shell (`extrude_infill`,
  GCode.cpp 6983-7009).
- R819, Majora: content 77.1%, in order 68.1%. Floating vertical shell (25%
  in order), sparse infill (35%), top surface (50%) and bridges (42%) are the
  weak features; outer and inner walls are at 73% and 76%.
- R820, Benchy classic by feature, in order: walls 97%, sparse infill 91%
  (from 48%), solid infill 91%, bridges 92%, top surface 92%, gap infill 83%,
  floating vertical shell 75%. The floating shell is the one fill that still
  starts elsewhere: on layer 101 its first run begins at the mirrored point.
- R820: Majora gains 482 lines in order and loses 1,704 in content; its
  floating vertical shell (25% in order) and sparse infill (35%) did not move
  with Benchy's, so they differ for another reason.
- R821, the first source map: 310 C++ units, 276 with a Rust file of the same name, 34 without (6 of them
  on the FFF path: `Fill/FillRadialZigZag`, `Fill/FillConformalChart`, `Fill/FillConformal`,
  `ColorDecomposeRecipe`, `GCode/CoolingBuffer`, `GCode/BedExcludeChecker`). Of 9,059 named C++ functions
  3,662 have a Rust function of the same name in the paired file (3,084 estimated faithful, 357 partial, 190
  divergent, 31 stubs); of the 4,724 that do not, 1,633 exist under that name in another Rust file. 51 Rust
  files are named after no C++ file, among them the live G-code writer (`gcode/exporter.rs`,
  `gcode/writer.rs`, `gcode/cooling.rs`, `gcode/generator.rs`), and 7 names are held by two Rust files.
- R822, Majora: prime tower 83.6% → 93.5% in order, sparse infill 35% → 51%, content 77.2% → 80.1%. The
  number of `; PURGING FINISHED` lines agrees on every layer both engines print. The port takes wipe into
  infill for one object, with `flush_into_infill` and without `flush_into_objects`; wiping into supports
  and into whole objects, `flush_multiplier` and `grab_length` (1 and 0 on Majora) are not read yet.
- R822, found and not fixed: the tool order of the first two Majora layers differs (oracle T0, T4, T2, T3
  on the first layer; the port ends the layer with T0), every later layer has the oracle's order.
- R822, the source map against R821: units with a Rust file of the same name 276 → 277, without 34 → 33;
  functions matched 3,662 → 3,671 (faithful 3,084 → 3,089, partial 357 → 361), missing in the pair
  4,724 → 4,720, in a unit with no Rust file 673 → 668, Rust only 4,395 → 4,399.
- R823: the first-layer tool order of Majora is the oracle's (T0, T4, T2, T3). It is read from the
  compensated `raw_slices` (ToolOrdering.cpp 642-728); uncompensated, a 0.27 mm piece of the first filament
  survived the shrink and put that filament last. On layer 0 the top surfaces now agree with the oracle
  exactly, the region slices are 792 pieces against 788 (815 before), `lslices` 1,927 points against 1,928.
- R823, found and not fixed: on Majora layers 1 and 2 the `lslices` differ before any compensation (same
  point count with other sums on layer 1; 6 outlines against 7 on layer 2), so slicing or the segmentation.
- R823, the source map: headline unchanged against R822; the round's code is part of `PrintObject::slice_volumes`
  (2,266 tokens, listed as missing), which the port keeps inside `PrintObject::slice`.
  `GCode/BedExcludeChecker` (no Rust file) was read: it checks a finished `GCodeProcessorResult` against the
  exclude areas and writes no G-code, so it waits behind the files that do.
- R824, the oracle is not reproducible in the multi-material segmentation: over six runs of `slicer_cli` the
  output of `multi_material_segmentation_by_painting` differs on 83 of Majora's 656 layers and the region
  slices after `apply_mm_segmentation` on 63. What R823 listed as a difference on layers 1 and 2 is this:
  the port equals some runs and not others. The kept oracle G-code is one sample, so these layers bound
  the Majora score. Against the six runs the port's region slices equal none on 4 layers (175, 300, 493
  of the stable ones), down from 49 before the operands of the intersection were put in the C++ order.
- R824, Majora stage by stage after the round (layers equal to one probed oracle run): region slices 618
  of 656, fill surfaces from the perimeter generator 611 of 651, internal fill surfaces after
  `discover_vertical_shells` 585 of 635 (154 before), after `bridge_over_infill` 523 of 631 (151 before).
  The extrusions themselves still differ on most layers: walls on 576 of 656, fills on 634 of 650.
- R824, Majora walls by line: 86% of the wall extrusion lines of a layer are in the oracle, evenly over
  the layers. Of the standalone `G1 F` lines 220,019 of 318,505 matched before `UNSCALE_FLOAT`. What is
  left in walls is mostly structure: where an open wall starts, and the wipe at its end (the oracle
  retracts in one move, the port in several along the path).
- R824, by feature in order on Majora: outer wall 74.2%, inner wall 77.6%, floating vertical shell 32.1%,
  sparse infill 51.4%, prime tower 93.6%.
- R824, the source map against R823: Rust files named after no C++ file 51 → 50 (`gcode/exporter.rs` is
  gone); functions matched 3,671 → 3,684 (faithful 3,089 → 3,090, partial 361 → 365, divergent 190 → 198:
  the exporter's functions are now measured against `GCode.cpp`, and several are free functions that cover
  part of a method); missing in the pair 4,720 → 4,707; Rust only 4,399 → 4,438. The five exporter tests
  that fail are the same five, under `g_code::exporter_tests`.
- R825, Majora by feature in order: outer wall 76.3% (74.2), inner wall 77.7%, sparse infill 68.8% (51.4),
  floating vertical shell 32.3%, prime tower 94.6% (93.6). Extrusion runs that start at the oracle's point:
  outer wall 72.5% (56.0), inner wall 73.0% (53.3), sparse infill 83%, floating vertical shell 56.5%.
- R825, found and not fixed: on 353 layers the first wall after a tower visit still starts elsewhere,
  because the nozzle leaves the tower from another place. `WipeTower::generate_new` (WipeTower.cpp 7760)
  puts the finish of a tower layer (`finish_layer_new`, merged by `merge_tcr`) into one of the layer's
  tool-change results, which `WipeTowerIntegration::tool_change` prints before the objects of that tool
  (GCode.cpp 1489-1522); the port's tower is the earlier `generate`/`finish_layer` shape and prints the
  finish at the end of the layer. The map lists `generate_new`, `finish_layer_new`, `tool_change_new`,
  `merge_tcr` and `only_generate_out_wall` as missing.
- R825, the source map against R824: Rust files named after no C++ file 50 → 49 (`gcode/generator.rs`);
  functions matched 3,684 → 3,685; divergent 198 → 199; missing in the pair 4,707 → 4,706; Rust only
  4,438 → 4,478 (the header and config-block helpers now counted against `GCode.cpp`).
- R826, floating vertical shell in order: Majora 32.3% → 79.9%, Benchy classic 74.7% → 95.5%, Benchy
  arachne 66.6% → 93.7%. `; Slow Down Start` lines: Majora 22,630 against 22,753, Benchy classic 82 against
  83, Benchy arachne 164 against 165.
- R826, Majora by feature in order: outer wall 76.4%, inner wall 77.7%, prime tower 94.7%, floating
  vertical shell 79.9%, sparse infill 69.0%, internal solid infill 97.4%. The walls are now the largest
  part of what does not match; the tower's finish-layer placement (R825 note) is the known cause of a part
  of it.
- R826, the source map against R825: with `Fill/FillFloatingConcentric.cpp`, `LogSink.cpp` and `Thread.cpp`
  read from the override layer, functions matched 3,685 → 3,682 (faithful 3,090 → 3,088, partial 365 →
  364), missing in the pair 4,706 → 4,702, Rust only 4,478 → 4,482. The other headline rows are unchanged.
- R827, Majora sparse infill in order 69.0% → 92.7%. Stage by stage against one probed oracle run, of the
  port's 5,935 gyroid calls: rotated outline equal 5,378, waves 5,903 (0 before), clipped 5,754, connected
  5,496 of 5,814.
- R827, what is left on Majora by feature in order: outer wall 76.4%, inner wall 77.7%, top surface 66.2%,
  bridge 54.0%, bottom surface 17.0% (1,362 lines), floating vertical shell 80%, prime tower 94.7%.
- R827, the source map against R826: Rust files named after no C++ file 49 → 48 (`gcode/smooth_speed.rs`);
  functions matched 3,682 → 3,689 (faithful 3,088 → 3,094, partial 364 → 365); missing in the pair
  4,702 → 4,695; Rust only 4,482 → 4,488.
- R828, `G1 F3000;_EXTRUDE_SET_SPEED` lines on Majora: 4,370 against the oracle's 4,819; the marker alone
  18,246 against 17,934. No separate item from the source map this round, and its headline is unchanged.
- R828, seen and left: on Benchy arachne the outer wall's standalone `G1 F` lines match on 5,919 of 12,781.
  The first of a ramp is the layer's cooling slowdown (`F8570` against `F8564`), so the estimated layer
  time differs by about 0.07%; the steps of the ramp (`smooth_speed_discontinuity_area`) differ in the
  third decimal.
- R829, prime tower in order 94.8% → 95.7%. Not yet as the oracle: the wall's gaps at the skip points (the
  oracle breaks the right edge where the tool changes enter, the port splits the bottom edge), the start
  corner of the wall, and the finish blocks, which `generate_new` merges into a tool-change result
  (`finish_block`, `merge_tcr`) and the port prints at the end of the layer.
- R829, why 27% of Majora's wall runs still start elsewhere: for the nearest seam the candidates of a
  perimeter agree with the oracle in position, angle and embedded distance, and differ in visibility
  (0.614 against 0.687 on one vertex), so two similar corners rank the other way. The oracle's visibility
  is the same from run to run. Stage by stage in `compute_global_occlusion`: both start from 799,380
  triangles; after `its_short_edge_collpase` the oracle has 15,958 and the port 15,952 (the port decimates
  in bed coordinates, the oracle in the volume's own); the oracle then merges 10,812 triangles of negative
  volumes (26,770 in all, lowest z -0.05) and the port none.
- R829, the source map against R828: functions matched 3,689 → 3,690 (partial 365 → 366), missing in the
  pair 4,695 → 4,694, Rust only 4,488 → 4,489.
- R830, checked with the same checksum lines in both engines: the vertices of the set that is sampled
  (26,770 triangles) and the sum of the 30,000 sample visibilities (21227.115779) are now the oracle's.
  Wall runs that start at the oracle's point: outer 72.5% → 79.5%, inner 73.1% → 78.8%.
- R830, found and not fixed: Majora's 3MF paints seams (`paint_seam` on 28,792 triangles). In the oracle
  `process_perimeter_polygon` oversamples a perimeter inside an enforcer and `SeamComparator` ranks enforced
  and blocked points first (SeamPlacer.cpp 467-485, 645-668, 287-299); one perimeter has 71 candidates there
  and 55 in the port. The port's loader drops the attribute and `is_enforced` / `is_blocked` return false.
- R830, the source map against R829: matched 3,690 (unchanged), faithful 3,094 → 3,093, divergent 199 → 200
  (`compute_global_occlusion` now carries both arms), Rust only 4,489 → 4,491.
- R831, Majora by feature in order: outer wall 77.6% → 89.5%, inner wall 78.9% → 93.9%, floating vertical
  shell 82.5%, sparse infill 94.0%, internal solid infill 97.9%, prime tower 95.9%, overhang wall 83.9%,
  top surface 68.4%, bridge 55.0%. Wall runs starting at the oracle's point: outer 88.8%, inner 90.4%.
  The model has 53,179 enforcer triangles after the selector's splits and no blockers; the perimeter that
  had 55 seam candidates against the oracle's 71 has 71 at the same positions.
- R831, the AABB tree of the crate works in double where the oracle's enforcer tree works in float; the
  float vertices and the float radius squared are handed over as they are. Not seen to matter.
- R831, the source map against R830: functions matched 3,690 → 3,691 (faithful 3,093 → 3,095, partial
  366 → 367, divergent 200 → 198), missing in the pair 4,694 → 4,693, Rust only 4,491 → 4,492.
- R832, arachne: with the same input, `WallToolPaths` toolpaths after generation equal the oracle's on
  40,642 of 40,732 calls (38,094 before the circle was rounded); 49,596 of about 50,150 calls have the same
  input.
- R832, the nearest seam: where the nozzle position at `place_seam` is the oracle's, the port picks the same
  point in 25,626 cases and another in 10. In 2,412 of the oracle's 28,238 calls the nozzle is elsewhere,
  which is what is left of the wall start points (outer 88.8%, inner 90.4% at the oracle's point).
- R832, Majora sparse infill in order 94.0% → 95.4%; 52 layers have the oracle's sequence of extrusion runs
  from first to last (29 before).
- R832, seen and left: the steps of a speed ramp (`split_and_mapping_speed`) differ in the third decimal of
  F where a point of the split overhang path is one unit off; neighbours then differ by +d and -d.
- R832, the source map: headline unchanged against R831.
- R833, lines of the oracle's body the port has verbatim (`exact_lines.py`), before → after: Benchy classic
  181,421 → 181,709 of 196,495; Benchy arachne 224,205 → 224,493 of 248,190; Majora 2,634,431 → 2,706,453
  of 3,024,752. `; Z_HEIGHT` differed on 288 of 300 Benchy layers and 641 of 656 Majora layers, now on none.
- R833, what is missing verbatim on Majora, by shape: `; LINE_WIDTH` 20,308 (22,776 the other way), empty
  lines 12,103, `M<n> S<n>` 6,847, `; OBJECT_ID` 6,063, `M73 P R` 5,802, `; WIPE_START` / `; WIPE_END` 2,285
  each, `; set nozzle temperature` 655. On Benchy classic: `; OBJECT_ID` has another value on all 300
  layers (28 against 13), 440 wipe marker pairs and 131 `M73` lines are missing.
- R833, found: the oracle writes `; OBJECT_ID` for every instance in every extruder pass
  (GCode.cpp 5843), the port once a layer; and between the end of the tool-change block and the tower's
  first move it travels along `generate_path_to_wipe_tower` before the filament-start text, which the
  port writes first.
- R833, the source map: headline unchanged.
- R834, lines of the oracle's body the port has verbatim, before → after: Benchy classic 181,709 → 187,738
  of 196,495 (95.5%); Benchy arachne 224,493 → 232,419 of 248,190 (93.6%); Majora 2,706,453 → 2,730,277 of
  3,024,752 (90.3%).
- R834, wipe marker pairs, port against oracle, before → after: Benchy classic 2,111 → 2,667 against 2,551;
  Benchy arachne 2,041 → 2,571 against 2,530; Majora 43,339 → 44,799 against 45,624. By feature on Benchy
  classic after the round: gap infill 1,223 against 1,207 (834 before), sparse infill 161 and floating
  vertical shell 91 on both sides, outer wall 707 against 665, inner wall 117 against 87. On Majora the port
  is short on overhang wall (6 against 141), floating vertical shell (3,677 against 3,935) and internal solid
  infill (4,982 against 5,197), and over on top surface (373 against 298).
- R834, the source map against R833: functions matched 3,691 → 3,692 (faithful 3,095 → 3,096), missing in
  the pair 4,693 → 4,692, Rust only 4,492 → 4,494. `gcode/retract_when_crossing_perimeters.rs` has every
  function of its C++ file.
- R835, lines of the oracle's body the port has verbatim, before → after: Majora 2,730,277 → 2,750,295 of
  3,024,752 (90.9%); the Benchy jobs have no tower and are unchanged. Majora prime tower in order 95.8% → 96.4%.
- R835, the text between `; FilamentChangeGCodeEnd` and the `G4 S0` that ends the filament-start text is the
  oracle's in 2,685 of 2,723 tool changes (none before). Of the rest, 24 have other numbers, 7 differ only by
  an `M73` line (the time estimate, which the port does not write) and 7 otherwise, among them an `M204` in
  another place: the oracle's `travel_to_xyz` builds the XY move and the `travel_to_z` that follows before
  it adds `set_travel_acceleration()` (GCodeWriter.cpp:743), so the `M204` of the Z move lands between the
  two; and an `M204 S6000` the port writes before the first travel of the first layer's tool changes,
  which the oracle writes with the spiral lift of the entry retract (see the next item).
- R835, tried and left out: `_spiral_travel_to_z` begins with `set_travel_acceleration()` (GCodeWriter.cpp:800).
  Written so in the port it adds an `M204` before 656 `G17` lines where the oracle has 8: the port keeps
  `last_travel_accel` apart from the extrusion acceleration, the C++ writer one `m_last_acceleration`.
  Neutral on the scores; not committed.
- R835, the brim and chamfer loops are the oracle's on layers 1-7 (7, 5, 4, 3, 2, 1, 0 loops, the same
  coordinates). The first layer's brim starts at another corner and a chamfer loop carries an `F` the oracle
  drops: the port's finish of the layer still draws the fill first and is not merged into a tool change
  (`generate_new`, `finish_block`, `merge_tcr`).
- R835, the source map against R834: functions matched 3,692 → 3,700 (faithful 3,096 → 3,101, partial
  367 → 369, divergent 198 → 199), missing in the pair 4,692 → 4,684, Rust only 4,494 → 4,499.
  `gcode/wipe_tower.rs` matched 70 → 77.
- R836, Majora lines verbatim 2,750,295 → 2,752,858 of 3,024,752; prime tower in order 96.4% → 97.5%. The
  fill blocks after the last tool change of a layer are the oracle's text (layer 50: rectangle, grid, wipe).
- R836, what still differs in the tower, by layer: the timelapse wall at the head of every layer — its skip
  points (the oracle breaks the right side, the port the lower side), the travel to it (`append_tcr`'s
  `is_finish_first` travel through `GCode::travel_to`: extruder offset, unretract; the port writes a raw
  move), the writer's start (`only_generate_out_wall` starts at the fill box's upper corner of the full
  timelapse depth), `generate_path` writing the feedrate on the move, not on a `G1 F` line of its own;
  and the feedrates of the tool-change wipe (`G1 F4989.605` where the oracle has `G1 F5400`).
- R836, `GCode.cpp:4783-4800`: when the timelapse template moves Z, the oracle appends `G1 Z%.3f` with the Z
  from before it (656 lines on Majora); the port does not.
- R836, the source map against R835: functions matched 3,700 → 3,706 (faithful 3,101 → 3,102, partial
  369 → 374), missing in the pair 4,684 → 4,678, Rust only 4,499 → 4,505. `gcode/wipe_tower.rs` matched
  77 → 83 (`merge_tcr`, `finish_layer_new`, `finish_block`, `get_wall_filament_for_all_layer`,
  `get_wall_filament_for_layer`, `get_block_fill_filament`).
- R837, Majora lines verbatim 2,752,858 → 2,758,231 of 3,024,752; prime tower in order 97.5% → 98.5%. By step,
  in order: timelapse wall start, feedrate and inline F +2,263; `layer_z` with six digits and the Z restore
  +641 (656 `G1 Z%.3f` lines, the oracle's count); the travel to non-tool-change results +1,186; the
  template's feedrate +592.
- R837, left in the timelapse wall: the skip points. On the oracle's second layer the wall breaks on the
  right side at y 5.5, 11 and 16.5 (`layer_id % 4 == 1`, `process_depth + wipe_depth - gap`); the port's
  wall has split points around x 17.5 on the lower side and no gaps there.
- R837, the source map: headline unchanged.
- R838, Majora lines verbatim 2,758,231 → 2,769,131 of 3,024,752; prime tower in order 98.5% → 99.0%. By step,
  in order: the gaps +5,600; the simplification +1,184. Verbatim: the filament area +673, the empty
  line +3,443.
- R838, two tests that failed since they were written pass now: `wall_gap_geometry::gaps_actually_remove_length`
  and `two_skip_points_open_two_gaps`. `wipe_tower_transform::preserves_trailing_newline_structure`
  asserted the old end of the text and now asserts the C++ one. Suite: 84 failures (86 before), 1,979 pass.
- R838, left in the tower group: the wipe after a tower block (`G1 F5400`, the feedrate the oracle's text
  had last, where the port writes the cooled object speed), and how the entry wipe of a tool change shares
  its 1.9 mm of retraction along the path (`G1 X208.897 Y59.355 E-1.17414` against `E-.51398`).
- R838, the source map against R837: functions matched 3,706 → 3,707 (faithful 3,102 → 3,103), missing in
  the pair 4,678 → 4,677, Rust only 4,505 → 4,506 (`WipeTower::filament_area`).
- R839, Majora lines verbatim 2,769,131 → 2,774,529 of 3,024,752. The grid adds 5,396; the layer head adds
  655 `M104 M` lines and takes 656 empty lines out that matched empty lines elsewhere in the oracle (the
  verbatim count is a multiset), so it moves the verbatim count by 2 and the in-order score by 660.
- R839, the second layer's head is the oracle's but for `G1 E.8 F1800` against `G1 E.8`: the oracle's editor
  drops a feedrate the text already has, the port's writer decides it when writing E moves.
- R839, the source map against R838: functions matched 3,707 → 3,708 (faithful 3,103 → 3,104), missing in
  the pair 4,677 → 4,676, Rust only 4,506 → 4,508 (`WipeTower::set_last_layer_extruder_fill`).
- R840, Majora lines verbatim 2,774,529 → 2,779,643 of 3,024,752; prime tower in order 99.0% → 99.6%. The wipe
  speed adds 5,226 in order, the layer counter 209.
- R840, what is left in the tower group on a layer is a handful of lines: the first wipe segment where the
  last object path ends elsewhere (geometry), flush lines of the change-filament template (`G1 E5.41814`
  against `E5.41813`, and one pair of flush lines in another place) and the retraction after a wipe
  (`G1 E-.09999` against `E-.1`).
- R840, the source map: headline unchanged.
- R841, Majora lines verbatim 2,779,643 → 2,781,551 of 3,024,752 (the flush lines; the in-order score rounds to
  1e-3 and moves by 4).
- R841, how much of what is left differs only in the third decimal: Majora in order at 3 decimals 92.21%,
  at 2 decimals 93.81% (+45,884 lines), at 1 decimal 95.04%; Benchy arachne 92.95%, 93.93%, 95.80%.
  Outer-wall arcs that end at the oracle's point differ in 32,165 of 139k cases, almost all in the centre
  (I/J) by a micron or, on long nearly straight arcs, by more. The wipe of a tool change sums to 1.90001 in
  the oracle (`G1 E-.09999` after it, 187 lines) and to 1.9 in the port. (Corrected in R842: this item first
  put these down to a finer coordinate grid in C++; Bambu Studio's `SCALING_FACTOR` is 0.00001
  (libslic3r.h:58), the port's too, so they are differences of arithmetic still to be found.)
- R841, looked at and left, all following geometry: the bottom surface of Majora's first layer has the
  oracle's strokes in another order, because the wall before it ends at another point; bridges are the same
  round 0.4 mm extrusion on both sides where the oracle's E per mm varies along the bridge (R490/R491);
  `M204` lines differ by values that follow which paths exist (Benchy's line up); `; Slow Down Start/End`
  blocks differ by one to three per layer over many layers.
- R841, `M73 P R` (5,802 lines on Majora, 131 on Benchy) needs the processor's time estimate: the port
  estimates Benchy at 43m 27s against the oracle's 47m 31s and Majora at 2d 5h against 3d 23h 55m, so
  the estimator has to reach the oracle's before `TimeProcessor::post_process` (GCodeProcessor.cpp:571-) is
  worth porting.
- R841, the source map against R840: Rust files without a C++ name 48 → 47; functions matched 3,708 → 3,710
  (divergent 199 → 201), missing in the pair 4,676 → 4,674, Rust only 4,508 → 4,509.
- R842, lines verbatim, before → after: Benchy classic 187,738 → 187,844; Benchy arachne 232,419 → 232,655;
  Majora 2,781,551 → 2,786,734. `G1 E-.09999` on Majora 0 → 175 (oracle 187), `G1 E-.03999` 0 → 19 (21).
- R842, corrections. R838's row said `35.0f / 1e-6f`; Bambu Studio's `SCALING_FACTOR` is 0.00001
  (libslic3r.h:58), so it is `35.0f / 1e-5f`, which a float rounds to exactly 3500000 where the double
  quotient truncates to 3499999 — the fix stands, the arithmetic in the row was wrong. R841's finding put the
  third-decimal differences down to a finer grid in C++; the grids are the same, so they are differences of
  arithmetic. R842's wipe is one; another candidate is clang contracting `a*b + c` into fused
  multiply-adds on arm64 in the arc fitter's circle formula (Circle.cpp:29-43), which Rust never does —
  to be checked with a twin probe.
- R842, the source map: headline unchanged.
- R843, lines verbatim, before → after: Benchy classic 187,844 → 188,987 (96.2%); Benchy arachne 232,655 →
  234,065 (94.3%); Majora 2,786,734 → 2,800,654 (92.6%). The in-order score rounds E to 1e-3, so it moves little.
  Moves with the oracle's X and Y and E one unit off: Benchy 1,427 → 285, Majora 24,894 → 11,013; what is
  left is as often above as below (widths of variable-width paths), not one-sided.
- R843, the outer-wall arcs whose centre differs by a micron: the circle is taken through the path's first,
  middle and last points (Circle.cpp:57-95) and its centre rounded to an integer point, so these follow the
  path's points, not the circle arithmetic.
- R843, contraction applies wherever the C++ sums inexact products in double; the port has no general
  treatment of it. A place where a last-bit difference survives into the output is a candidate.
- R843, the source map: headline unchanged.
- R844, lines verbatim, before → after: Benchy classic 188,987 → 189,743 (96.56%); Benchy arachne 234,065 →
  234,761 (94.59%); Majora 2,800,654 → 2,801,056 (92.60%). The in-order score moves more than the verbatim
  count because the wipe and lift lines were already in the oracle, in another place.
- R844, left at the layer change: where the head's position is unknown after a custom block, C++ writes the
  `M204` of `_travel_to_z` between the XY move and the Z move (`travel_to_xyz` builds the string with the
  inner `_travel_to_z` before it calls the outer `set_travel_acceleration`), 5 times on Majora. The spiral
  of an eager lift tries four directions to stay on the bed (GCodeWriter.cpp `spiral_arc_within_bed`); the
  port always takes +X, which is the oracle's on every layer of the fixtures.
- R844, the source map against R843: `GCode::change_layer` divergent (17%) → partial (30%); estimate
  divergent 201 → 200, partial 374 → 375. Suite: 84 failures, the same as R843; 1,980 pass.
- R845, lines verbatim, before → after: Benchy classic 189,743 → 189,787; Benchy arachne 234,761 → 235,040;
  Majora 2,801,056 → 2,802,824. Empty lines the oracle has and the port not, Majora 1,129 → 396.
- R845, Majora's `M204 S10000` was already 41 over the oracle's count outside the overhang walls (215 over
  outside the contexts this round touched); `S2000` is 810 against 632 and `S6000` 0 against 111. Overhang
  walls: 1,122 features against the oracle's 1,276 (detection, geometry).
- R845, correction: R844's `change_layer` comment cited `to_lift_type` at GCode.cpp:8370-8383; it is at
  :8348-8361.
- R845, the source map against R844: functions matched 3,710 → 3,711 (faithful 3,104 → 3,105), missing in the
  pair 4,674 → 4,673, Rust only 4,509 → 4,511 (`lift_type_code`, `loop_path_acceleration`). Suite: 84 failures, the same as R844.
- R846, lines verbatim: Benchy classic 189,787 and Benchy arachne 235,040 unchanged; Majora 2,802,824 →
  2,802,827 (the `M204` before a spiral lift: 8 on Majora, as in the oracle). The header is not in the body.
- R846, the header's time line, port against oracle: Benchy classic model 42m 46s / total 47m 39s against
  42m 13s / 47m 31s; Benchy arachne 42m 55s / 47m 48s against 42m 36s / 47m 53s; Majora 2d 4h 58m / 2d 5h 5m
  against 3d 23h 48m / 3d 23h 55m. The port's processor over the oracle's own Benchy G-code: total 2,835.8 s
  against 2,851 s, prepare 293.3 s against 318 s. Majora's gap is the time of its 2,723 tool changes:
  `process_filament_change` (GCodeProcessor.cpp:6054-6125) adds unload plus load time (28 s + 29 s) to a
  `Tool_change` block per change, about 43 h; it needs the nozzle group result and the nozzle status
  recorder (`MultiNozzleUtils`), which the port does not have yet, and `process_T` is a no-op.
- R846, `M73 P R` needs `TimeProcessor::post_process` (GCodeProcessor.cpp:571-, missing in the port), and the
  processor's time per layer to be the oracle's first.
- R846, `PrintConfig::set_deserialize` hands only a vetted list of keys to `apply_key_value`; the machine limits
  (`machine_max_acceleration_*`, `machine_max_speed_*`, `machine_max_jerk_*`) are read only there, so the
  processor runs with their defaults. To check against the oracle's model time next.
- R846, the source map against R845: functions matched 3,711 → 3,717 (faithful 3,105 → 3,113), stubs 31 → 30,
  divergent 200 → 198, missing in the pair 4,673 → 4,667; `GCode/GCodeProcessor` faithful 83 → 91,
  `process_tags` stub → partial. Suite: 84 failures, the same as R845.
- R847, the header's time line, port against oracle: Benchy classic model 42m 46s / total 48m 5s against 42m 13s /
  47m 31s; Benchy arachne 42m 55s / 48m 14s against 42m 36s / 47m 53s; Majora 3d 23h 52m 49s / 4d 0h 0m 15s
  against 3d 23h 48m 22s / 3d 23h 55m 47s (was 2d 5h). The prepare time is the oracle's to a second on Benchy
  (5m 19s against 5m 18s); what is left is model time, +33 s on Benchy, +4.5 min on Majora. Only the header's
  time line changes; the body is R846's byte for byte.
- R847, the source map against R846: functions matched 3,717 → 3,723 (faithful 3,113 → 3,120), stubs 30 → 29,
  divergent 198 → 196, missing in the pair 4,667 → 4,661; `GCode/GCodeProcessor` faithful 91 → 97,
  `MultiNozzleUtils` 38 → 39. Suite: 84 failures, the same as R846.
- R848, the header's time line: Benchy classic 42m 44s / 48m 2s (was 42m 46s / 48m 5s; oracle 42m 13s / 47m 31s),
  Benchy arachne 42m 52s / 48m 11s; Majora unchanged (its limits are the defaults: 500 mm/s, travel 9000, which
  another path already read). What is left: about +8 s on the oracle's own Benchy G-code, +31 s on the port's,
  so most of the rest follows the G-code's differences (slow-down blocks, extra wipes and travels).
- R848, the source map against R847: stubs 29 → 25, faithful 3,120 → 3,121, partial 378 → 381;
  `GCode/GCodeProcessor` stubs 7 → 3. Suite: 84 failures, the same as R847.
- R849, lines verbatim, before → after: Benchy classic 189,787 unchanged; Benchy arachne 235,040 → 241,689 (97.38%);
  Majora 2,802,827 → 2,871,150 (94.92%). Majora outer wall in order 89.7% → 95.6%; Benchy arachne walls 98.7% and
  98.8%. The split-point truncation alone gives +6,340 / +58,619 in order, the offset +71 / +2,281 on top of it.
- R849, the `PP` probe on Majora after the round: perimeters agree on 121 of 656 layers (79 before). In the probed
  region every point's distance, degree and mapped degree now equal the oracle's to the bit. What is left there:
  the open-path clip of a wall against the grown lower slices (`clip_extrusion`, ClipperLib_Z) keeps a few points
  the port's clip does not (a zero-length spike on the boundary), and the bridge role of some overhang pieces
  (`detect_brigde_wall_arachne`) follows from that.
- R849, looked at and left: contracting `low_idx * (1 - t) + t * high_idx` (:265) and the sampling interpolation
  (:130-132) into fused multiply-adds changed nothing measurable here, so neither is in the port.
- R849, the README's Majora summary is brought up to this round's `PP` run.
- R849, the source map against R848: Rust only 4,515 → 4,517 (the `OVD` probe's helpers); headline otherwise unchanged. Suite: 84 failures, the same as R848.
- R850, lines verbatim: Benchy classic 189,787 and Benchy arachne 241,689 unchanged; Majora 2,871,150 → 2,884,786
  (95.37%). Majora outer wall in order 95.6% → 96.3%, inner wall 95.1% → 95.8%. The origin carries +14,361 in order,
  the bbox clip +204.
- R850, what is left on Majora's walls, sampled over 31 layers: no longer last-digit X or speed differences, but
  blocks of different length (paths split differently), travel moves and wipes. Floating vertical shell 82.9%,
  top surface 69%, bridges 57%, bottom surface 18% are the largest losses by share.
- R850, the instance shift is recorded on the 3MF path that carries the paint frame (Majora's); a 3MF without it
  keeps the old origin.
- R850, the source map: headline unchanged. Suite: 84 failures, the same as R849.
- R851, lines verbatim: Benchy classic 189,787 and Benchy arachne 241,689 unchanged (their sparse infill is grid);
  Majora 2,884,786 → 2,905,284 (96.05%). Majora floating vertical shell in order 82.9% → 90.3%, bridges 57.0% → 92.5%
  (the same strokes, now in the oracle's place), prime tower 99.6% → 99.8%.
- R851, the `FFC` probe after the round: for the same fill expolygon the anchor polygons are within 0.01% to 2% of the
  oracle's area but not equal (7 polygons of 8.92e11 against 9 of 8.74e11), and the unsupported areas differ in the
  fourth digit (4.107866e12 against 4.107637e12); 15 of 5,157 calls receive the oracle's inputs exactly. Next: the
  polyline offset (`offset(Polylines, float delta)` is ClipperLib with a square join on scaled integers; the port
  offsets in millimetres through another backend) and the union and shrink of the lower layer's internal surfaces.
- R851, the source map: headline unchanged. Suite: 84 failures, the same as R850.
- R852, lines verbatim, before → after: Benchy classic 189,787 → 189,897 (96.64%); Benchy arachne 241,689 → 241,808
  (97.43%); Majora 2,905,284 → 2,910,852 (96.23%). Of the oracle's `M73 P R` lines the port now has all but 21 of 136
  on Benchy classic, 11 on Benchy arachne and 234 of 5,802 on Majora; the rest differ by a minute or a percent where
  the estimates differ (Benchy 48m 2s against 47m 31s, Majora 4d 0h 0m against 3d 23h 55m).
- R852, the in-order score does not match `M73` lines but counts them in the body, so the percentage of the port's
  body falls a little while the matched count rises: Benchy classic 95.96% → 95.89% (183,740 of 191,616), Benchy
  arachne 97.18% → 97.13%, Majora 96.25% → 96.06%. The oracle's body has the same lines.
- R852, the source map against R851: functions matched 3,723 → 3,724 (`TimeProcessor::post_process`, which the
  map rates divergent, 196 → 197: the body is the M73 part of a function of 730 lines), missing in the pair
  4,661 → 4,660.
- R853, open in the estimator after the three fixes, from the Benchy replay: 251
  blocks differ in the cruise feedrate alone (242.84 against 242.72 on a 0.035 mm
  move, so no time moves with it); the last block's exit feedrate is 2.5 in C++
  and 3.0 in the port; the per-line elapsed times agree to 0.0006 s, which is two
  float steps at 2851 s and puts 4 of the replay's 133 `M73` lines one move early
  or late. The replay does not write the first `M73 P0` and the last `M73 P100`.
- R853: `seq_parity.py` counts `M73` lines in the port's body and matches the ones
  whose text and place agree, so a change of the estimator moves the in-order
  count by a few lines in either direction while the moves are byte for byte the
  same. Compare bodies without `M73` lines before reading such a change as a gain
  or a loss.
- R854: the estimator's open items of R853 are closed (see the round). What is left of the `M73` lines on
  the port's own G-code is the moves themselves: the port's Benchy takes 47m 54s against the oracle's 47m 31s,
  arachne 48m 3s against 47m 53s, Majora 3d 23h 57m 7s against 3d 23h 55m 47s, each from the 3 to 4% of lines
  that still differ. `process_VG1` has the same single-against-double arithmetic as `process_G1` and is not
  touched: no fixture writes `;VG1` lines.
- R854, a pattern: a float expression that mixes in an `AxisCoords` element, `M_PI`, `PI` or a `0.5` literal is
  evaluated in double and rounded once; an unqualified `cos`/`sqrt` of a float is the float overload on libc++.
- R855, Majora layer by layer against the kept oracle (lines of the port's body the oracle does not have, as
  written): Floating vertical shell 27,692 before the round, then Outer wall 19,529, Inner wall 11,140, Top
  surface 5,083, Sparse infill 2,139, Internal solid infill 1,349, Prime tower 1,219, Bridge 1,126, Bottom
  surface 1,117. The wall losses are spread: half of the Outer wall loss is in 133 layers.
- R855, Bottom surface (17.9%) is one fill on layer 0. `MONO=1` prints the monotonic regions and the chosen
  path of every `chain_monotonic_regions` call (C++ twin: one `fprintf` after each of the two calls in
  `FillRectilinear.cpp`). On Benchy the path is the same in every call whose regions are the same (19 of 80;
  78 have the same topology and differ in `len1`/`len2`, the float lengths of
  `montonous_region_path_length`). On Majora the region boundaries differ by one scan line because the
  layer-0 slices do, and layer 0 is one of the layers the oracle's segmentation does not reproduce. Five
  oracle runs agree with each other on the Bottom surface to 99.2% and more, so the port's difference there
  is its own: open.
- R855, `seq_parity.py` of one oracle run against another: 99.87% and 99.92% in order on Majora. That is the
  ceiling of the Majora score against one kept sample.
- R856: `GEO_SCALE_COORDT=1` (the geo backend on the coord_t grid) priced the class before the round at 0
  lines on Benchy classic, +1,103 on arachne and +347 on Majora; the exact ports gave 0, +1,408 and +477. A
  finer grid is not the same computation as ClipperLib, so the pricing run is a lower bound.
- R856: the helpers of `clipper_utils.rs` without `_clib` in the name are the geo backend unless a routing
  gate sends them to ClipperLib (`union_ex`, `union_polygons_ex`, `intersection`, `difference` are routed;
  `offset_*`, `shrink`, `grow`, `union`, `xor`, `offset_polyline*` are not). A new fixture should be run with
  `GEOCALLS=1` first: every line it prints is a call site to port.

- R956, H2D layer 714 (zero-based, Z 143 mm). A single-threaded C++ seam probe and Rust agree on all recorded fields of 1,023 candidates and 27 perimeters after each of the five stages of `SeamPlacer::init`, from candidate collection through alignment. Both saved C++ G-code runs travel to X170.974 Y169.507 before the 0.378512 mm outer wall. Rust travels to X170.969 Y169.508. The next comparison is the input loop, the closest candidate in `place_seam`, and the first vertex after the split (SeamPlacer.cpp 1563–1627, GCode.cpp 6665–6682).

- R958, H2D layer 714. Two consecutive runs of the unmodified pinned C++ executable on the same 3MF produced both observed seam travels. One matched Rust for the entire layer (3,993 lines, 84,556 bytes, SHA-256 prefix `b51aa34d66b8c048`). The other matched the first saved C++ layer (84,557 bytes, `82cdc2264eeb3c97`). A placement probe found all 49 native seam and split-point pairs in the Rust trace. The saved runs remain the scoring references.

- R960, H2D. With the new gate, the matched motion-line counts rise from 4,613,532 to 4,614,341 against the first saved C++ run and from 4,614,404 to 4,614,862 against the second. In the complete layer comparison with four C++ runs, excluding M73 progress lines, 714 blocks (including the preamble) are identical across the four runs. Rust matches 709 of these after R960 and 700 before. The remaining five differ first at pre-heating or pre-cooling commands on layers 422, 538, 774 and 820, and at a floating vertical shell feedrate on layer 671.
- R961, H2D. The seven subject rings at layer 671 match C++ exactly. The five clip rings contain the same points, but R960 swapped the last two when rebuilding a polygon tree. Replaying the intersection output in native order changes the following difference from 515 vertices to the native 513. In-order matches increase by one against each saved run, to 4,614,342 and 4,614,863. Of the 714 blocks stable across four native runs with M73 excluded, 710 now match. Turning the gate off reproduces all four R960 fixture files byte for byte.
