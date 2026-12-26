//! Faithful 1:1 port of `src/libslic3r/SurfaceCollection.cpp`
//! (BambuStudio) and the inline methods of `SurfaceCollection.hpp`.
//!
//! The `SurfaceCollection` *struct* itself lives in [`crate::surface`] (mirroring
//! the C++ split where `Surfaces`/`SurfacesPtr` are declared in `Surface.hpp`),
//! so this module only contributes the methods declared & defined in
//! `SurfaceCollection.{hpp,cpp}`. Rust permits multiple `impl` blocks for the
//! same type across modules of the same crate, so these methods are merged into
//! the one canonical `SurfaceCollection`.
//!
//! C++ Reference:
//! - SurfaceCollection.hpp
//! - SurfaceCollection.cpp
//!
//! Translation conventions:
//! - `coord_t`  -> `i64`
//! - `coordf_t` -> `f64`
//! - `SurfacesPtr` (`std::vector<Surface*>`) -> `Vec<&Surface>` borrowing `self`.
//! - `std::initializer_list<SurfaceType>` -> `&[SurfaceType]`.

// #include "SurfaceCollection.hpp"                                     SurfaceCollection.cpp:1
// #include "BoundingBox.hpp"                                           SurfaceCollection.cpp:2
// #include "SVG.hpp"                                                   SurfaceCollection.cpp:3
//
// #include <map>                                                       SurfaceCollection.cpp:5
//
// namespace Slic3r {                                                   SurfaceCollection.cpp:7

use crate::geometry::{polygons_append_expoly, ExPolygon, ExPolygons, Polygons};
use crate::surface::{surfaces_append, surfaces_could_merge, Surface, SurfaceType};
use crate::CoordF;
use serde::{Deserialize, Serialize};
use std::fmt;

/// Collection of surfaces with utility methods.
/// `class SurfaceCollection` — SurfaceCollection.hpp:10.
#[derive(Clone, Default, Serialize, Deserialize, Debug)]
pub struct SurfaceCollection {
    /// The surfaces in this collection.
    pub surfaces: Vec<Surface>,
}

impl SurfaceCollection {
    // Create a new empty surface collection.
    pub fn new() -> Self {
        Self {
            surfaces: Vec::new(),
        }
    }

    /// Create a surface collection from a vector of surfaces.
    pub fn from_surfaces(surfaces: Vec<Surface>) -> Self {
        Self { surfaces }
    }

    /// Check if the collection is empty.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.surfaces.is_empty()
    }

    /// Get the number of surfaces.
    #[inline]
    pub fn len(&self) -> usize {
        self.surfaces.len()
    }

    /// Add a surface to the collection.
    pub fn push(&mut self, surface: Surface) {
        self.surfaces.push(surface);
    }

    /// Clear all surfaces.
    pub fn clear(&mut self) {
        self.surfaces.clear();
    }

    /// Get all top surfaces.
    pub fn top_surfaces(&self) -> Vec<&Surface> {
        self.surfaces.iter().filter(|s| s.is_top()).collect()
    }

    /// Get all bottom surfaces.
    pub fn bottom_surfaces(&self) -> Vec<&Surface> {
        self.surfaces.iter().filter(|s| s.is_bottom()).collect()
    }

    /// Get all solid surfaces.
    pub fn solid_surfaces(&self) -> Vec<&Surface> {
        self.surfaces.iter().filter(|s| s.is_solid()).collect()
    }

    /// Get all bridge surfaces.
    pub fn bridge_surfaces(&self) -> Vec<&Surface> {
        self.surfaces.iter().filter(|s| s.is_bridge()).collect()
    }

    /// Get the total area of all surfaces.
    pub fn total_area(&self) -> CoordF {
        self.surfaces.iter().map(|s| s.area()).sum()
    }

    /// Check if any surface has the given type.
    pub fn has_type(&self, surface_type: SurfaceType) -> bool {
        self.surfaces.iter().any(|s| s.surface_type == surface_type)
    }

    /// Convert all surfaces to ExPolygons
    pub fn to_expolygons(&self) -> ExPolygons {
        self.surfaces.iter().map(|s| s.expolygon.clone()).collect()
    }

    /// Set surfaces from ExPolygons with a given type.
    /// `void set(const ExPolygons &src, SurfaceType surfaceType) { clear(); this->append(src, surfaceType); }`
    /// SurfaceCollection.hpp:59 — faithful: routes through `surfaces_append`
    /// (the borrow-friendly `&ExPolygons` arg clones into the canonical path).
    /// SurfaceCollection.hpp:59-63, the four `set(<const ExPolygons & | ExPolygons &&> src,
    /// <SurfaceType | const Surface &surfaceTempl>)` overloads: `clear(); this->append(src, ...)`.
    pub fn set<S: crate::surface::SurfacesAppendSource, K: crate::surface::SurfacesAppendKind>(&mut self, src: S, kind: K) {
        // clear();                                                      SurfaceCollection.hpp:59
        self.clear();
        // this->append(src, surfaceType);                              SurfaceCollection.hpp:59
        surfaces_append(&mut self.surfaces, src, kind);
    }

    /// Append ExPolygons as surfaces with given type.
    /// `void append(const ExPolygons &src, SurfaceType surfaceType) { surfaces_append(this->surfaces, src, surfaceType); }`
    /// SurfaceCollection.hpp:68
    /// SurfaceCollection.hpp:68-72, the four `append(<const ExPolygons & | ExPolygons &&> src,
    /// <SurfaceType | const Surface &surfaceTempl>)` overloads: `surfaces_append(this->surfaces, src, ...)`.
    pub fn append<S: crate::surface::SurfacesAppendSource, K: crate::surface::SurfacesAppendKind>(&mut self, src: S, kind: K) {
        // surfaces_append(this->surfaces, src, surfaceType);           SurfaceCollection.hpp:68
        surfaces_append(&mut self.surfaces, src, kind);
    }
}

impl fmt::Display for SurfaceCollection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "SurfaceCollection({} surfaces)", self.surfaces.len())
    }
}

// Implement IntoIterator to allow for-in loops on references
impl<'a> IntoIterator for &'a SurfaceCollection {
    type Item = &'a Surface;
    type IntoIter = std::slice::Iter<'a, Surface>;

    fn into_iter(self) -> Self::IntoIter {
        self.surfaces.iter()
    }
}

// Implement IntoIterator for owned collection
impl IntoIterator for SurfaceCollection {
    type Item = Surface;
    type IntoIter = std::vec::IntoIter<Surface>;

    fn into_iter(self) -> Self::IntoIter {
        self.surfaces.into_iter()
    }
}

impl SurfaceCollection {
    // void SurfaceCollection::simplify(double tolerance)                SurfaceCollection.cpp:9
    pub fn simplify(&mut self, tolerance: f64) {
        // Surfaces ss;                                                  SurfaceCollection.cpp:11
        let mut ss: Vec<Surface> = Vec::new();
        // for (Surfaces::const_iterator it_s = this->surfaces.begin(); it_s != this->surfaces.end(); ++it_s) {  SurfaceCollection.cpp:12
        for it_s in &self.surfaces {
            // ExPolygons expp;                                          SurfaceCollection.cpp:13
            let mut expp: ExPolygons = Vec::new();
            // it_s->expolygon.simplify(tolerance, &expp);               SurfaceCollection.cpp:14
            //
            // C++ `ExPolygon::simplify(double tolerance, ExPolygons*)` is
            // `append(*expolygons, this->simplify(tolerance))`, and
            // `ExPolygon::simplify(double tolerance)` is
            // `union_ex(this->simplify_p(tolerance))` where the `Polygons`
            // overload of `union_ex` maps to `union_polygons_ex`.
            // FIDELITY-NOTE(F1): geo-clipper approximation vs C++ ClipperLib —
            // `union_polygons_ex` unions via the `geo` crate at fixed scale 1000,
            // not ClipperLib at coord_t integer precision.
            if crate::faithful_gate("SURFACE_COLLECTION_SIMPLIFY_PIN") {
                // R1036: ExPolygon::simplify_p (ExPolygon.cpp 231-251: MultiPoint::_douglas_peucker of every closed
                // ring, then simplify_polygons(pp) = ClipperLib::SimplifyPolygons, ClipperUtils.cpp 1026-1040) and
                // union_ex(Polygons, pftNonZero) (ClipperUtils.cpp 813-814), on the port's ClipperLib.
                let pp = crate::clipper_utils::cpp::simplify_polygons(&it_s.expolygon.simplify_p_dp_rings_faithful(tolerance), false);
                expp.extend(<[crate::geometry::Polygon] as crate::clipper_utils::cpp::UnionEx<crate::clipper::PolyFillType>>::union_ex(
                    &pp,
                    crate::clipper::PolyFillType::pftNonZero,
                ));
            } else {
                expp.extend(crate::clipper_utils::union_polygons_ex(
                    &it_s.expolygon.simplify_p(tolerance),
                ));
            }
            // for (ExPolygons::const_iterator it_e = expp.begin(); it_e != expp.end(); ++it_e) {  SurfaceCollection.cpp:15
            for it_e in &expp {
                // Surface s = *it_s;                                    SurfaceCollection.cpp:16
                let mut s = it_s.clone();
                // s.expolygon = *it_e;                                  SurfaceCollection.cpp:17
                s.expolygon = it_e.clone();
                // ss.push_back(s);                                      SurfaceCollection.cpp:18
                ss.push(s);
            }
        }
        // this->surfaces = ss;                                          SurfaceCollection.cpp:21
        self.surfaces = ss;
    }

    /* group surfaces by common properties */ //                        SurfaceCollection.cpp:24
    // void SurfaceCollection::group(std::vector<SurfacesPtr> *retval)   SurfaceCollection.cpp:25
    //
    // In C++ this fills `*retval` with raw `Surface*` borrowed from `this->surfaces`.
    // The faithful Rust analog borrows `&self` and returns the grouping.
    pub fn group(&self) -> Vec<Vec<&Surface>> {
        let mut retval: Vec<Vec<&Surface>> = Vec::new();
        // for (Surfaces::iterator it = this->surfaces.begin(); it != this->surfaces.end(); ++it) {  SurfaceCollection.cpp:27
        for it in &self.surfaces {
            // find a group with the same properties                    SurfaceCollection.cpp:28
            // SurfacesPtr* group = NULL;                                SurfaceCollection.cpp:29
            let mut group: Option<usize> = None;
            // for (std::vector<SurfacesPtr>::iterator git = retval->begin(); git != retval->end(); ++git)  SurfaceCollection.cpp:30
            for (gi, git) in retval.iter().enumerate() {
                // if (! git->empty() && surfaces_could_merge(*git->front(), *it)) {  SurfaceCollection.cpp:31
                if !git.is_empty() && surfaces_could_merge(git[0], it) {
                    // group = &*git;                                    SurfaceCollection.cpp:32
                    group = Some(gi);
                    // break;                                            SurfaceCollection.cpp:33
                    break;
                }
            }
            // if no group with these properties exists, add one         SurfaceCollection.cpp:35
            // if (group == NULL) {                                      SurfaceCollection.cpp:36
            let gi = match group {
                Some(gi) => gi,
                None => {
                    // retval->resize(retval->size() + 1);               SurfaceCollection.cpp:37
                    // group = &retval->back();                          SurfaceCollection.cpp:38
                    retval.push(Vec::new());
                    retval.len() - 1
                }
            };
            // append surface to group                                  SurfaceCollection.cpp:40
            // group->push_back(&*it);                                   SurfaceCollection.cpp:41
            retval[gi].push(it);
        }
        retval
    }

    // SurfacesPtr SurfaceCollection::filter_by_type(const SurfaceType type)  SurfaceCollection.cpp:45
    pub fn filter_by_type(&self, ty: SurfaceType) -> Vec<&Surface> {
        // SurfacesPtr ss;                                              SurfaceCollection.cpp:47
        let mut ss: Vec<&Surface> = Vec::new();
        // for (Surface &surface : this->surfaces)                      SurfaceCollection.cpp:48
        for surface in &self.surfaces {
            // if (surface.surface_type == type)                        SurfaceCollection.cpp:49
            if surface.surface_type == ty {
                // ss.push_back(&surface);                              SurfaceCollection.cpp:50
                ss.push(surface);
            }
        }
        // return ss;                                                   SurfaceCollection.cpp:51
        ss
    }

    // SurfacesPtr SurfaceCollection::filter_by_types(std::initializer_list<SurfaceType> types)  SurfaceCollection.cpp:54
    pub fn filter_by_types(&self, types: &[SurfaceType]) -> Vec<&Surface> {
        // SurfacesPtr ss;                                              SurfaceCollection.cpp:56
        let mut ss: Vec<&Surface> = Vec::new();
        // for (Surface& surface : this->surfaces)                      SurfaceCollection.cpp:57
        for surface in &self.surfaces {
            // if (std::find(types.begin(), types.end(), surface.surface_type) != types.end())  SurfaceCollection.cpp:58
            if types.iter().any(|t| *t == surface.surface_type) {
                // ss.push_back(&surface);                              SurfaceCollection.cpp:59
                ss.push(surface);
            }
        }
        // return ss;                                                   SurfaceCollection.cpp:60
        ss
    }

    // void SurfaceCollection::filter_by_type(SurfaceType type, Polygons* polygons)  SurfaceCollection.cpp:63
    //
    // Renamed `filter_by_type_into` (Rust has no overloading on the
    // `filter_by_type(SurfaceType) -> SurfacesPtr` above).
    pub fn filter_by_type_into(&self, ty: SurfaceType, polygons: &mut Polygons) {
        // for (const Surface &surface : this->surfaces)                SurfaceCollection.cpp:65
        for surface in &self.surfaces {
            // if (surface.surface_type == type)                        SurfaceCollection.cpp:66
            if surface.surface_type == ty {
                // polygons_append(*polygons, to_polygons(surface.expolygon));  SurfaceCollection.cpp:67
                polygons_append_expoly(polygons, &surface.expolygon);
            }
        }
    }

    // void SurfaceCollection::keep_type(SurfaceType type, ExPolygons &exps)  SurfaceCollection.cpp:70
    //
    // Renamed `keep_type_collect_exps` to disambiguate from the
    // `keep_type(SurfaceType)` overload (Rust has no fn overloading).
    pub fn keep_type_collect_exps(&mut self, ty: SurfaceType, exps: &mut ExPolygons) {
        // size_t j = 0;                                                SurfaceCollection.cpp:72
        let mut j: usize = 0;
        // for (size_t i = 0; i < surfaces.size(); ++ i) {              SurfaceCollection.cpp:73
        for i in 0..self.surfaces.len() {
            // if (surfaces[i].surface_type == type) {                  SurfaceCollection.cpp:74
            if self.surfaces[i].surface_type == ty {
                // if (j < i)                                           SurfaceCollection.cpp:75
                if j < i {
                    // std::swap(surfaces[i], surfaces[j]);              SurfaceCollection.cpp:76
                    self.surfaces.swap(i, j);
                }
                // ++ j;                                                SurfaceCollection.cpp:77
                j += 1;
            } else {
                // exps.push_back(surfaces[i].expolygon);               SurfaceCollection.cpp:79
                //
                // NOTE: C++ reads `surfaces[i]` *after* the potential swap above.
                // The swap only triggers in the `== type` branch, so in this
                // `else` branch `surfaces[i]` is untouched and equals the
                // pre-swap value, matching C++ exactly.
                exps.push(self.surfaces[i].expolygon.clone());
            }
        }
        // if (j < surfaces.size())                                     SurfaceCollection.cpp:82
        if j < self.surfaces.len() {
            // surfaces.erase(surfaces.begin() + j, surfaces.end());    SurfaceCollection.cpp:83
            self.surfaces.truncate(j);
        }
    }

    // void SurfaceCollection::keep_type(const SurfaceType type)        SurfaceCollection.cpp:86
    pub fn keep_type(&mut self, ty: SurfaceType) {
        // size_t j = 0;                                                SurfaceCollection.cpp:88
        let mut j: usize = 0;
        // for (size_t i = 0; i < surfaces.size(); ++ i) {              SurfaceCollection.cpp:89
        for i in 0..self.surfaces.len() {
            // if (surfaces[i].surface_type == type) {                  SurfaceCollection.cpp:90
            if self.surfaces[i].surface_type == ty {
                // if (j < i)                                           SurfaceCollection.cpp:91
                if j < i {
                    // std::swap(surfaces[i], surfaces[j]);              SurfaceCollection.cpp:92
                    self.surfaces.swap(i, j);
                }
                // ++ j;                                                SurfaceCollection.cpp:93
                j += 1;
            }
        }
        // if (j < surfaces.size())                                     SurfaceCollection.cpp:96
        if j < self.surfaces.len() {
            // surfaces.erase(surfaces.begin() + j, surfaces.end());    SurfaceCollection.cpp:97
            self.surfaces.truncate(j);
        }
    }

    // void SurfaceCollection::keep_types(std::initializer_list<SurfaceType> types)  SurfaceCollection.cpp:100
    pub fn keep_types(&mut self, types: &[SurfaceType]) {
        // size_t j = 0;                                                SurfaceCollection.cpp:101
        let mut j: usize = 0;
        // for (size_t i = 0; i < surfaces.size(); ++ i)                SurfaceCollection.cpp:103
        for i in 0..self.surfaces.len() {
            // if (std::find(types.begin(), types.end(), surfaces[i].surface_type) != types.end()) {  SurfaceCollection.cpp:104
            if types.iter().any(|t| *t == self.surfaces[i].surface_type) {
                // if (j < i)                                           SurfaceCollection.cpp:105
                if j < i {
                    // std::swap(surfaces[i], surfaces[j]);              SurfaceCollection.cpp:106
                    self.surfaces.swap(i, j);
                }
                // ++ j;                                                SurfaceCollection.cpp:107
                j += 1;
            }
        }
        // if (j < surfaces.size())                                     SurfaceCollection.cpp:109
        if j < self.surfaces.len() {
            // surfaces.erase(surfaces.begin() + j, surfaces.end());    SurfaceCollection.cpp:110
            self.surfaces.truncate(j);
        }
    }

    // void SurfaceCollection::remove_type(const SurfaceType type)      SurfaceCollection.cpp:113
    pub fn remove_type(&mut self, ty: SurfaceType) {
        // size_t j = 0;                                                SurfaceCollection.cpp:115
        let mut j: usize = 0;
        // for (size_t i = 0; i < surfaces.size(); ++ i) {              SurfaceCollection.cpp:116
        for i in 0..self.surfaces.len() {
            // if (surfaces[i].surface_type != type) {                  SurfaceCollection.cpp:117
            if self.surfaces[i].surface_type != ty {
                // if (j < i)                                           SurfaceCollection.cpp:118
                if j < i {
                    // std::swap(surfaces[i], surfaces[j]);              SurfaceCollection.cpp:119
                    self.surfaces.swap(i, j);
                }
                // ++ j;                                                SurfaceCollection.cpp:120
                j += 1;
            }
        }
        // if (j < surfaces.size())                                     SurfaceCollection.cpp:123
        if j < self.surfaces.len() {
            // surfaces.erase(surfaces.begin() + j, surfaces.end());    SurfaceCollection.cpp:124
            self.surfaces.truncate(j);
        }
    }

    // void SurfaceCollection::remove_types(std::initializer_list<SurfaceType> types)  SurfaceCollection.cpp:127
    pub fn remove_types(&mut self, types: &[SurfaceType]) {
        // size_t j = 0;                                                SurfaceCollection.cpp:129
        let mut j: usize = 0;
        // for (size_t i = 0; i < surfaces.size(); ++ i)                SurfaceCollection.cpp:130
        for i in 0..self.surfaces.len() {
            // if (std::find(types.begin(), types.end(), surfaces[i].surface_type) == types.end()) {  SurfaceCollection.cpp:131
            if !types.iter().any(|t| *t == self.surfaces[i].surface_type) {
                // if (j < i)                                           SurfaceCollection.cpp:132
                if j < i {
                    // std::swap(surfaces[i], surfaces[j]);              SurfaceCollection.cpp:133
                    self.surfaces.swap(i, j);
                }
                // ++ j;                                                SurfaceCollection.cpp:134
                j += 1;
            }
        }
        // if (j < surfaces.size())                                     SurfaceCollection.cpp:136
        if j < self.surfaces.len() {
            // surfaces.erase(surfaces.begin() + j, surfaces.end());    SurfaceCollection.cpp:137
            self.surfaces.truncate(j);
        }
    }

    // void SurfaceCollection::export_to_svg(const char *path, bool show_labels)  SurfaceCollection.cpp:140
    pub fn export_to_svg(&self, path: &str, show_labels: bool) {
        // BoundingBox bbox;                                            SurfaceCollection.cpp:142
        let mut bbox = crate::geometry::BoundingBox::new();
        // for (Surfaces::const_iterator surface = this->surfaces.begin(); surface != this->surfaces.end(); ++surface)  SurfaceCollection.cpp:143
        //     bbox.merge(get_extents(surface->expolygon));             SurfaceCollection.cpp:144
        for surface in &self.surfaces {
            bbox.merge(&crate::geometry::get_extents_expoly(&surface.expolygon));
        }
        // Point legend_size = export_surface_type_legend_to_svg_box_size();  SurfaceCollection.cpp:145
        let legend_size = crate::surface::export_surface_type_legend_to_svg_box_size();
        // Point legend_pos(bbox.min(0), bbox.max(1));                   SurfaceCollection.cpp:146
        let legend_pos = crate::geometry::Point::new(bbox.min.x(), bbox.max.y());
        // bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));  SurfaceCollection.cpp:147
        bbox.merge_point(crate::geometry::Point::new(
            std::cmp::max(bbox.min.x() + legend_size.x(), bbox.max.x()),
            bbox.max.y() + legend_size.y(),
        ));

        // SVG svg(path, bbox);                                         SurfaceCollection.cpp:149
        let mut svg = crate::svg::SVG::new_bbox_default(path, &bbox);
        // const float transparency = 0.5f;                            SurfaceCollection.cpp:150
        let transparency: f32 = 0.5f32;
        // for (Surfaces::const_iterator surface = this->surfaces.begin(); surface != this->surfaces.end(); ++surface) {  SurfaceCollection.cpp:151
        for (idx, surface) in self.surfaces.iter().enumerate() {
            // svg.draw(surface->expolygon, surface_type_to_color_name(surface->surface_type), transparency);  SurfaceCollection.cpp:152
            svg.draw_expolygon(
                &surface.expolygon,
                crate::surface::surface_type_to_color_name(surface.surface_type),
                transparency,
            );
            // if (show_labels) {                                       SurfaceCollection.cpp:153
            if show_labels {
                // int idx = int(surface - this->surfaces.begin());     SurfaceCollection.cpp:154
                // char label[64];                                      SurfaceCollection.cpp:155
                // sprintf(label, "%d", idx);                           SurfaceCollection.cpp:156
                let label = format!("{}", idx);
                // svg.draw_text(surface->expolygon.contour.points.front(), label, "black");  SurfaceCollection.cpp:157
                svg.draw_text(&surface.expolygon.contour.points[0], &label, "black", 20);
            }
        }
        // export_surface_type_legend_to_svg(svg, legend_pos);          SurfaceCollection.cpp:160
        crate::surface::export_surface_type_legend_to_svg(&mut svg, &legend_pos);
        // svg.Close();                                                 SurfaceCollection.cpp:161
        svg.close();
    }

    // ---- SurfaceCollection.hpp inline methods ----

    // template <class T> bool any_internal_contains(const T &item) const  SurfaceCollection.hpp:21
    pub fn any_internal_contains<T: ExPolygonContains>(&self, item: &T) -> bool {
        // for (const Surface &surface : this->surfaces) if (surface.is_internal() && surface.expolygon.contains(item)) return true;  SurfaceCollection.hpp:22
        for surface in &self.surfaces {
            if surface.is_internal() && item.contained_in(&surface.expolygon) {
                return true;
            }
        }
        // return false;                                                SurfaceCollection.hpp:23
        false
    }

    // template <class T> bool any_bottom_contains(const T &item) const   SurfaceCollection.hpp:25
    pub fn any_bottom_contains<T: ExPolygonContains>(&self, item: &T) -> bool {
        // for (const Surface &surface : this->surfaces) if (surface.is_bottom() && surface.expolygon.contains(item)) return true;  SurfaceCollection.hpp:26
        for surface in &self.surfaces {
            if surface.is_bottom() && item.contained_in(&surface.expolygon) {
                return true;
            }
        }
        // return false;                                                SurfaceCollection.hpp:27
        false
    }

    // void set_type(SurfaceType type)                                  SurfaceCollection.hpp:37
    pub fn set_type(&mut self, ty: SurfaceType) {
        // for (Surface &surface : this->surfaces)                      SurfaceCollection.hpp:38
        //     surface.surface_type = type;                             SurfaceCollection.hpp:39
        for surface in &mut self.surfaces {
            surface.surface_type = ty;
        }
    }

    //BBS                                                               SurfaceCollection.hpp:41
    // void change_to_new_type(SurfaceType old_type, SurfaceType new_type)  SurfaceCollection.hpp:42
    pub fn change_to_new_type(&mut self, old_type: SurfaceType, new_type: SurfaceType) {
        // for (Surface& surface : this->surfaces)                      SurfaceCollection.hpp:43
        //     if (surface.surface_type == old_type)                    SurfaceCollection.hpp:44
        //         surface.surface_type = new_type;                     SurfaceCollection.hpp:45
        for surface in &mut self.surfaces {
            if surface.surface_type == old_type {
                surface.surface_type = new_type;
            }
        }
    }

    /// SurfaceCollection.hpp:49 `bool empty() const { return surfaces.empty(); }`
    pub fn empty(&self) -> bool {
        self.surfaces.is_empty()
    }

    /// SurfaceCollection.hpp:50 `size_t size() const { return surfaces.size(); }`
    pub fn size(&self) -> usize {
        self.surfaces.len()
    }

    // bool has(SurfaceType type) const                                 SurfaceCollection.hpp:51
    pub fn has(&self, ty: SurfaceType) -> bool {
        // for (const Surface &surface : this->surfaces)                SurfaceCollection.hpp:52
        //     if (surface.surface_type == type) return true;           SurfaceCollection.hpp:53
        for surface in &self.surfaces {
            if surface.surface_type == ty {
                return true;
            }
        }
        // return false;                                                SurfaceCollection.hpp:54
        false
    }

    // void set(const SurfaceCollection &coll)                          SurfaceCollection.hpp:57
    pub fn set_from_collection(&mut self, coll: &SurfaceCollection) {
        self.surfaces = coll.surfaces.clone();
    }

    // void set(SurfaceCollection &&coll)                               SurfaceCollection.hpp:58
    pub fn set_from_collection_owned(&mut self, coll: SurfaceCollection) {
        self.surfaces = coll.surfaces;
    }

    // void set(const ExPolygons &src, SurfaceType surfaceType)         SurfaceCollection.hpp:59
    //
    // Renamed `set_expolygons` (clashes with `surface.rs`'s convenience
    // `set(&ExPolygons, SurfaceType)`; both are faithful, see note below).
    pub fn set_expolygons(&mut self, src: ExPolygons, surface_type: SurfaceType) {
        // clear(); this->append(src, surfaceType);                     SurfaceCollection.hpp:59
        self.clear();
        self.append_expolygons(src, surface_type);
    }

    // void set(const ExPolygons &src, const Surface &surfaceTempl)     SurfaceCollection.hpp:60
    pub fn set_expolygons_templ(&mut self, src: ExPolygons, surface_templ: &Surface) {
        // clear(); this->append(src, surfaceTempl);                    SurfaceCollection.hpp:60
        self.clear();
        self.append_expolygons_templ(src, surface_templ);
    }

    // void set(const Surfaces &src)                                    SurfaceCollection.hpp:61
    pub fn set_surfaces(&mut self, src: Vec<Surface>) {
        // clear(); this->append(src);                                  SurfaceCollection.hpp:61
        self.clear();
        self.append_surfaces(src);
    }

    // void append(const SurfaceCollection &coll)                       SurfaceCollection.hpp:66
    pub fn append_collection(&mut self, coll: &SurfaceCollection) {
        // this->append(coll.surfaces);                                 SurfaceCollection.hpp:66
        self.append_surfaces(coll.surfaces.clone());
    }

    // void append(const ExPolygons &src, SurfaceType surfaceType)      SurfaceCollection.hpp:68
    pub fn append_expolygons(&mut self, src: ExPolygons, surface_type: SurfaceType) {
        // surfaces_append(this->surfaces, src, surfaceType);           SurfaceCollection.hpp:68
        surfaces_append(&mut self.surfaces, src, surface_type);
    }

    // void append(const ExPolygons &src, const Surface &surfaceTempl)  SurfaceCollection.hpp:69
    pub fn append_expolygons_templ(&mut self, src: ExPolygons, surface_templ: &Surface) {
        // surfaces_append(this->surfaces, src, surfaceTempl);          SurfaceCollection.hpp:69
        crate::surface::surfaces_append_templ(&mut self.surfaces, src, surface_templ);
    }

    // void append(const Surfaces &src)                                 SurfaceCollection.hpp:70
    pub fn append_surfaces(&mut self, src: Vec<Surface>) {
        // surfaces_append(this->surfaces, src);                        SurfaceCollection.hpp:70
        crate::surface::surfaces_append_surfaces(&mut self.surfaces, src);
    }
}

/// Helper trait modeling the C++ `ExPolygon::contains(const T&)` overload set
/// used by the `any_internal_contains` / `any_bottom_contains` templates
/// (`SurfaceCollection.hpp:21-28`). Only the ported `contains(const Point&)`
/// overload is currently available; the `Line`/`Polyline`/`Polylines`
/// overloads are added here as `ExPolygon::contains` becomes ported.
pub trait ExPolygonContains {
    fn contained_in(&self, ex: &ExPolygon) -> bool;
}

// bool ExPolygon::contains(const Point &point, bool border_result = true) const  ExPolygon.hpp:54
impl ExPolygonContains for crate::geometry::Point {
    fn contained_in(&self, ex: &ExPolygon) -> bool {
        // R1036: the templates call ExPolygon::contains(point) with its default border_result = true
        // (ExPolygon.cpp 109-119, ex_polygon.rs ExPolygon::contains): a point on the contour counts as inside, one on
        // a hole's boundary as not in the hole. contains_point said "outside" for a contour vertex
        // (tests/surface_collection_ops_native_parity.rs: 13 of 3,000 cases).
        if crate::faithful_gate("SURFACE_COLLECTION_CONTAINS_BORDER") {
            ex.contains(self, true)
        } else {
            ex.contains_point(self)
        }
    }
}

// } // namespace Slic3r                                                SurfaceCollection.cpp:164

#[cfg(test)]
mod surface_collection_ops_tests {
    use super::*;
    use crate::geometry::{Point, Polygon};

    fn sq(x: i64, y: i64, s: i64) -> ExPolygon {
        ExPolygon {
            contour: Polygon::from_points(vec![Point::new(x, y), Point::new(x + s, y), Point::new(x + s, y + s), Point::new(x, y + s)]),
            holes: vec![],
        }
    }
    fn ss(v: &[Surface]) -> String {
        let mut s = v.len().to_string();
        for f in v {
            s += &format!(" {}@{}", f.surface_type as i32, f.expolygon.contour.points()[0].x);
        }
        s
    }
    fn sp(v: &[&Surface]) -> String {
        let mut s = v.len().to_string();
        for f in v {
            s += &format!(" {}@{}", f.surface_type as i32, f.expolygon.contour.points()[0].x);
        }
        s
    }
    fn make() -> SurfaceCollection {
        let mut c = SurfaceCollection::new();
        c.surfaces.push(Surface::new(SurfaceType::Internal, sq(0, 0, 100)));
        c.surfaces.push(Surface::new(SurfaceType::Top, sq(200, 0, 100)));
        c.surfaces.push(Surface::new(SurfaceType::Internal, sq(400, 0, 100)));
        c.surfaces.push(Surface::new(SurfaceType::Bottom, sq(600, 0, 100)));
        c.surfaces.push(Surface::new(SurfaceType::Top, sq(800, 0, 100)));
        c.surfaces.push(Surface::new(SurfaceType::BottomBridge, sq(1000, 0, 100)));
        let mut s = Surface::new(SurfaceType::Internal, sq(1200, 0, 100));
        s.bridge_angle = Some(0.5);
        c.surfaces.push(s);
        c
    }

    /// R1044: SurfaceCollection's operations against the pin (tests/data/surface_collection_ops: gen.cpp on the same
    /// collection): group, filter_by_type (SurfacesPtr, by types, into polygons), has, empty, any_internal_contains,
    /// any_bottom_contains, keep_type (with the kept expolygons), keep_types, remove_type, remove_types, set_type,
    /// change_to_new_type.
    #[test]
    fn surface_collection_ops_match_the_pin() {
        let mut got = Vec::new();
        let c = make();
        let groups = c.group();
        let mut g = format!("group {}", groups.len());
        for p in &groups {
            g += &format!(" [{}]", sp(p));
        }
        got.push(g);
        got.push(format!("fbt {}", sp(&c.filter_by_type(SurfaceType::Top))));
        got.push(format!("fbts {}", sp(&c.filter_by_types(&[SurfaceType::Bottom, SurfaceType::BottomBridge]))));
        let mut polys: Polygons = vec![Polygon::from_points(vec![Point::new(1, 1), Point::new(2, 1), Point::new(2, 2)])];
        c.filter_by_type_into(SurfaceType::Internal, &mut polys);
        got.push(format!("fbtp {} {}", polys.len(), polys.last().unwrap().points()[0].x));
        got.push(format!("has {} {} {} {}", c.has(SurfaceType::Top) as i32, c.has(SurfaceType::InternalVoid) as i32, c.empty() as i32,
            SurfaceCollection::new().empty() as i32));
        got.push(format!("contains {} {} {} {}", c.any_internal_contains(&Point::new(50, 50)) as i32,
            c.any_internal_contains(&Point::new(250, 50)) as i32, c.any_bottom_contains(&Point::new(650, 50)) as i32,
            c.any_bottom_contains(&Point::new(1050, 50)) as i32));
        let mut d = make();
        let mut exps = ExPolygons::new();
        d.keep_type_collect_exps(SurfaceType::Top, &mut exps);
        got.push(format!("ktx {} {}", ss(&d.surfaces), exps.len()));
        let mut d = make();
        d.keep_type(SurfaceType::Internal);
        got.push(format!("kt {}", ss(&d.surfaces)));
        let mut d = make();
        d.keep_types(&[SurfaceType::Top, SurfaceType::Bottom]);
        got.push(format!("kts {}", ss(&d.surfaces)));
        let mut d = make();
        d.remove_type(SurfaceType::Internal);
        got.push(format!("rt {}", ss(&d.surfaces)));
        let mut d = make();
        d.remove_types(&[SurfaceType::Top, SurfaceType::BottomBridge]);
        got.push(format!("rts {}", ss(&d.surfaces)));
        let mut d = make();
        d.set_type(SurfaceType::InternalSolid);
        got.push(format!("st {}", ss(&d.surfaces)));
        let mut d = make();
        d.change_to_new_type(SurfaceType::Top, SurfaceType::InternalVoid);
        got.push(format!("ct {}", ss(&d.surfaces)));
        let want = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/surface_collection_ops/vectors.txt")).unwrap();
        let want: Vec<&str> = want.lines().collect();
        assert_eq!(got.len(), want.len());
        for (g, w) in got.iter().zip(want) {
            assert_eq!(g, w);
        }
    }
}
