//! Faithful 1:1 port of `src/libslic3r/ExtrusionEntityCollection.cpp` (BambuStudio).
//!
//! C++ Reference:
//! - ExtrusionEntityCollection.hpp
//! - ExtrusionEntityCollection.cpp
//!
//! The `ExtrusionEntityCollection` struct itself (and its enum `ExtrusionEntityType`)
//! lives in [`crate::extrusion_entity`] — it was placed there together with the rest
//! of the `ExtrusionEntity` hierarchy. This module ports the free functions and the
//! methods that the C++ defines in `ExtrusionEntityCollection.cpp`, operating on that
//! same struct. The struct is re-exported here for convenience.
//!
//! C++ uses raw owning pointers (`ExtrusionEntitiesPtr = std::vector<ExtrusionEntity*>`)
//! with manual `clone()`/`delete`. The Rust port uses an owned `Vec<ExtrusionEntityType>`
//! enum, so the deep-copy semantics of `clone()`/`operator=` are provided by `#[derive(Clone)]`
//! and the destructor (`~ExtrusionEntityCollection`/`clear`) is provided by `Drop`/`Vec`.

// ExtrusionEntityCollection.cpp:1
// #include "ExtrusionEntityCollection.hpp"
// ExtrusionEntityCollection.cpp:2
// #include "ShortestPath.hpp"
pub use crate::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionPath, ExtrusionRole,
};
use crate::extrusion_entity::ExtrusionLoop;
use crate::geometry::{Point, Polygons, Polylines};
use crate::CoordF;

// ExtrusionEntityCollection.cpp:7
// namespace Slic3r {

// In C++ `ExtrusionEntitiesPtr` is `std::vector<ExtrusionEntity*>`. The Rust analog of
// a heterogeneous owning vector of extrusion entities is `Vec<ExtrusionEntityType>`.
type ExtrusionEntitiesPtr = Vec<ExtrusionEntityType>;

/// Return the role of a single entity, mirroring `ExtrusionEntity::role()`.
///
/// Only `ExtrusionEntityCollection::role()` (ExtrusionEntityCollection.hpp:54-61)
/// collapses distinct child roles to `erMixed`. `ExtrusionLoop::role()`
/// (ExtrusionEntity.hpp:535) and `ExtrusionMultiPath::role()` (ibid:464) do NOT —
/// each is `paths.empty() ? erNone : paths.front().role()`.
fn entity_role(entity: &ExtrusionEntityType) -> ExtrusionRole {
    match entity {
        ExtrusionEntityType::Path(p) => p.role,
        // ExtrusionEntity.hpp:464
        ExtrusionEntityType::MultiPath(m) => m.role(),
        ExtrusionEntityType::Loop(l) => {
            // ExtrusionEntity.hpp:535
            // ExtrusionRole role() const override { return this->paths.empty() ? erNone : this->paths.front().role(); }
            if l.paths.is_empty() {
                ExtrusionRole::None
            } else {
                l.paths[0].role
            }
        }
        ExtrusionEntityType::Collection(c) => c.role(),
    }
}

// ExtrusionEntityCollection.cpp:9
// void filter_by_extrusion_role_in_place(ExtrusionEntitiesPtr &extrusion_entities, ExtrusionRole role)
//
// Remove those items from extrusion_entities, that do not match role.
// Do nothing if role is mixed. (ExtrusionEntityCollection.hpp:10-12)
// Removed elements are NOT being deleted.
pub fn filter_by_extrusion_role_in_place(
    extrusion_entities: &mut ExtrusionEntitiesPtr,
    role: ExtrusionRole,
) {
    // ExtrusionEntityCollection.cpp:11
    // if (role != erMixed) {
    if role != ExtrusionRole::Mixed {
        // ExtrusionEntityCollection.cpp:12-19
        // auto first  = extrusion_entities.begin();
        // auto last   = extrusion_entities.end();
        // extrusion_entities.erase(
        //     std::remove_if(first, last, [&role](const ExtrusionEntity* ee) {
        //         if((ee->role() == erSupportTransition && role ==erSupportMaterial))
        //             return false;
        //         return ee->role() != role; }),
        //     last);
        extrusion_entities.retain(|ee| {
            let ee_role = entity_role(ee);
            if ee_role == ExtrusionRole::SupportTransition && role == ExtrusionRole::SupportMaterial
            {
                // remove_if predicate returned false -> keep the element
                return true;
            }
            // remove_if predicate returned `ee->role() != role` -> keep iff role == role
            ee_role == role
        });
    }
    // ExtrusionEntityCollection.cpp:20
    // }
}

// ExtrusionEntityCollection.hpp:15-23
// Return new vector of ExtrusionEntities* with only those items from input extrusion_entities,
// that match role. Return all extrusion entities if role is mixed.
//
// NOTE: in C++ the returned pointers are *shared* with the source vector (not cloned).
// In the Rust port we own the entities by value, so producing a filtered list necessarily
// clones the kept entities. Callers that need the shared-pointer semantics should filter
// in place via `filter_by_extrusion_role_in_place`.
//
// inline ExtrusionEntitiesPtr filter_by_extrusion_role(const ExtrusionEntitiesPtr &extrusion_entities, ExtrusionRole role)
pub fn filter_by_extrusion_role(
    extrusion_entities: &ExtrusionEntitiesPtr,
    role: ExtrusionRole,
) -> ExtrusionEntitiesPtr {
    // ExtrusionEntityCollection.hpp:20
    // ExtrusionEntitiesPtr out { extrusion_entities };
    let mut out: ExtrusionEntitiesPtr = extrusion_entities.clone();
    // ExtrusionEntityCollection.hpp:21
    // filter_by_extrusion_role_in_place(out, role);
    filter_by_extrusion_role_in_place(&mut out, role);
    // ExtrusionEntityCollection.hpp:22
    // return out;
    out
}

impl ExtrusionEntityCollection {
    // ExtrusionEntityCollection.hpp:54-61
    // ExtrusionRole role() const override {
    //     ExtrusionRole out = erNone;
    //     for (const ExtrusionEntity *ee : entities) {
    //         ExtrusionRole er = ee->role();
    //         out = (out == erNone || out == er) ? er : erMixed;
    //     }
    //     return out;
    // }
    pub fn role(&self) -> ExtrusionRole {
        let mut out = ExtrusionRole::None;
        for ee in &self.entities {
            let er = entity_role(ee);
            out = if out == ExtrusionRole::None || out == er {
                er
            } else {
                ExtrusionRole::Mixed
            };
        }
        out
    }

    // ExtrusionEntityCollection.cpp:23
    // ExtrusionEntityCollection::ExtrusionEntityCollection(const ExtrusionPaths &paths)
    //     : no_sort(false)
    // {
    //     this->append(paths);
    // }
    pub fn from_paths(paths: &[ExtrusionPath]) -> Self {
        let mut out = ExtrusionEntityCollection {
            entities: Vec::new(),
            no_sort: false,
            orig_indices: Vec::new(),
            // ExtrusionEntityCollection.hpp:148 `bool is_reverse{true};`
            is_reverse: true,
            loop_node_range: (0, 0),
        };
        out.append_paths(paths);
        out
    }

    // ExtrusionEntityCollection.hpp:89-93
    // void append(const ExtrusionPaths &paths) {
    //     this->entities.reserve(this->entities.size() + paths.size());
    //     for (const ExtrusionPath &path : paths)
    //         this->entities.emplace_back(path.clone());
    // }
    pub fn append_paths(&mut self, paths: &[ExtrusionPath]) {
        self.entities.reserve(self.entities.len() + paths.len());
        for path in paths {
            self.entities
                .push(ExtrusionEntityType::Path(path.clone()));
        }
    }

    // ExtrusionEntityCollection.cpp:29
    // ExtrusionEntityCollection& ExtrusionEntityCollection::operator=(const ExtrusionEntityCollection &other)
    // {
    //     clear();
    //     this->entities      = other.entities;
    //     for (size_t i = 0; i < this->entities.size(); ++i)
    //         this->entities[i] = this->entities[i]->clone();
    //     this->no_sort       = other.no_sort;
    //     return *this;
    // }
    //
    // The copy-assignment operator (ExtrusionEntityCollection.cpp:29) deep-clones `entities`
    // and copies `no_sort` only; it intentionally leaves `is_reverse`/`loop_node_range`
    // unchanged (unlike the move-assignment at ExtrusionEntityCollection.hpp:42-49, which
    // copies them). We mirror that: `is_reverse` is left as-is. `loop_node_range` is not
    // modeled in the Rust struct.
    pub fn assign(&mut self, other: &ExtrusionEntityCollection) {
        // clear();
        self.clear();
        // this->entities = other.entities; then deep clone every element.
        self.entities = other.entities.clone();
        // this->no_sort = other.no_sort;
        self.no_sort = other.no_sort;
    }

    // ExtrusionEntityCollection.cpp:39
    // void ExtrusionEntityCollection::swap(ExtrusionEntityCollection &c)
    // {
    //     std::swap(this->entities, c.entities);
    //     std::swap(this->no_sort, c.no_sort);
    // }
    pub fn swap(&mut self, c: &mut ExtrusionEntityCollection) {
        std::mem::swap(&mut self.entities, &mut c.entities);
        std::mem::swap(&mut self.no_sort, &mut c.no_sort);
    }

    // ExtrusionEntityCollection.cpp:45
    // void ExtrusionEntityCollection::clear()
    // {
    //     for (size_t i = 0; i < this->entities.size(); ++i)
    //         delete this->entities[i];
    //     this->entities.clear();
    // }
    //
    // Already implemented in `crate::extrusion_entity` (Vec drop handles the C++ `delete`).
    // Not re-declared here to avoid a duplicate-method definition.

    // ExtrusionEntityCollection.cpp:52
    // ExtrusionEntityCollection::operator ExtrusionPaths() const
    // {
    //     ExtrusionPaths paths;
    //     for (const ExtrusionEntity *ptr : this->entities) {
    //         if (const ExtrusionPath *path = dynamic_cast<const ExtrusionPath*>(ptr))
    //             paths.push_back(*path);
    //     }
    //     return paths;
    // }
    pub fn to_extrusion_paths(&self) -> Vec<ExtrusionPath> {
        // ExtrusionEntityCollection.cpp:54
        // ExtrusionPaths paths;
        let mut paths: Vec<ExtrusionPath> = Vec::new();
        // ExtrusionEntityCollection.cpp:55-58
        // for (const ExtrusionEntity *ptr : this->entities) {
        //     if (const ExtrusionPath *path = dynamic_cast<const ExtrusionPath*>(ptr))
        //         paths.push_back(*path);
        // }
        for ptr in &self.entities {
            if let ExtrusionEntityType::Path(path) = ptr {
                paths.push(path.clone());
            }
        }
        // ExtrusionEntityCollection.cpp:59
        // return paths;
        paths
    }

    // ExtrusionEntityCollection.cpp:62
    // ExtrusionEntity* ExtrusionEntityCollection::clone() const
    // {
    //     return new ExtrusionEntityCollection(*this);
    // }
    //
    // Provided by `#[derive(Clone)]` on `ExtrusionEntityCollection`.

    // ExtrusionEntityCollection.cpp:67
    // void ExtrusionEntityCollection::reverse()
    //
    // Ported in `crate::extrusion_entity` (it must coexist with the rest of the struct's
    // inherent methods); the loop-skipping behaviour matches the C++ exactly.

    // ExtrusionEntityCollection.cpp:77
    // void ExtrusionEntityCollection::replace(size_t i, const ExtrusionEntity &entity)
    // {
    //     delete this->entities[i];
    //     this->entities[i] = entity.clone();
    // }
    pub fn replace(&mut self, i: usize, entity: ExtrusionEntityType) {
        // delete this->entities[i]; this->entities[i] = entity.clone();
        self.entities[i] = entity;
    }

    // ExtrusionEntityCollection.cpp:83
    // void ExtrusionEntityCollection::remove(size_t i)
    // {
    //     delete this->entities[i];
    //     this->entities.erase(this->entities.begin() + i);
    // }
    pub fn remove(&mut self, i: usize) {
        // delete this->entities[i]; this->entities.erase(begin + i);
        self.entities.remove(i);
    }

    // ExtrusionEntityCollection.cpp:101
    // void ExtrusionEntityCollection::polygons_covered_by_width(Polygons &out, const float scaled_epsilon) const
    // {
    //     for (const ExtrusionEntity *entity : this->entities)
    //         entity->polygons_covered_by_width(out, scaled_epsilon);
    // }
    pub fn polygons_covered_by_width(&self, out: &mut Polygons, scaled_epsilon: f32) {
        // for (const ExtrusionEntity *entity : this->entities)
        //     entity->polygons_covered_by_width(out, scaled_epsilon);
        for entity in &self.entities {
            match entity {
                ExtrusionEntityType::Path(p) => p.polygons_covered_by_width(out, scaled_epsilon),
                ExtrusionEntityType::MultiPath(m) => m.polygons_covered_by_width(out, scaled_epsilon),
                ExtrusionEntityType::Loop(l) => l.polygons_covered_by_width(out, scaled_epsilon),
                ExtrusionEntityType::Collection(c) => {
                    c.polygons_covered_by_width(out, scaled_epsilon)
                }
            }
        }
    }

    // ExtrusionEntityCollection.cpp:107
    // void ExtrusionEntityCollection::polygons_covered_by_spacing(Polygons &out, const float scaled_epsilon) const
    // {
    //     for (const ExtrusionEntity *entity : this->entities)
    //         entity->polygons_covered_by_spacing(out, scaled_epsilon);
    // }
    pub fn polygons_covered_by_spacing(&self, out: &mut Polygons, scaled_epsilon: f32) {
        // for (const ExtrusionEntity *entity : this->entities)
        //     entity->polygons_covered_by_spacing(out, scaled_epsilon);
        for entity in &self.entities {
            match entity {
                ExtrusionEntityType::Path(p) => p.polygons_covered_by_spacing(out, scaled_epsilon),
                ExtrusionEntityType::MultiPath(m) => m.polygons_covered_by_spacing(out, scaled_epsilon),
                ExtrusionEntityType::Loop(l) => l.polygons_covered_by_spacing(out, scaled_epsilon),
                ExtrusionEntityType::Collection(c) => {
                    c.polygons_covered_by_spacing(out, scaled_epsilon)
                }
            }
        }
    }

    // ExtrusionEntityCollection.hpp:53 `bool is_collection() const override { return true; }`
    pub fn is_collection(&self) -> bool {
        true
    }

    // ExtrusionEntityCollection.hpp:71 `bool empty() const { return this->entities.empty(); }`
    pub fn empty(&self) -> bool {
        self.entities.is_empty()
    }

    // ExtrusionEntityCollection.hpp:137-140 `void collect_points(Points &dst) const override`: each
    // entity's points in order.
    pub fn collect_points(&self, dst: &mut Vec<Point>) {
        use crate::extrusion_entity::ExtrusionEntity;
        for entity in &self.entities {
            match entity {
                ExtrusionEntityType::Path(p) => p.collect_points(dst),
                ExtrusionEntityType::MultiPath(m) => m.collect_points(dst),
                ExtrusionEntityType::Loop(l) => l.collect_points(dst),
                ExtrusionEntityType::Collection(c) => c.collect_points(dst),
            }
        }
    }

    // ExtrusionEntityCollection.cpp:113-114
    // Recursively count paths and loops contained in this collection.
    // size_t ExtrusionEntityCollection::items_count() const
    pub fn items_count(&self) -> usize {
        // ExtrusionEntityCollection.cpp:116
        // size_t count = 0;
        let mut count: usize = 0;
        // ExtrusionEntityCollection.cpp:117-121
        // for (const ExtrusionEntity *entity : this->entities)
        //     if (entity->is_collection())
        //         count += static_cast<const ExtrusionEntityCollection*>(entity)->items_count();
        //     else
        //         ++ count;
        for entity in &self.entities {
            if let ExtrusionEntityType::Collection(c) = entity {
                count += c.items_count();
            } else {
                count += 1;
            }
        }
        // ExtrusionEntityCollection.cpp:122
        // return count;
        count
    }

    // ExtrusionEntityCollection.cpp:125-148
    // Returns a single vector of pointers to all non-collection items contained in this one.
    // ExtrusionEntityCollection ExtrusionEntityCollection::flatten(bool preserve_ordering) const
    pub fn flatten(&self, preserve_ordering: bool) -> ExtrusionEntityCollection {
        // ExtrusionEntityCollection.cpp:128-144
        // struct Flatten {
        //     Flatten(bool preserve_ordering) : preserve_ordering(preserve_ordering) {}
        //     ExtrusionEntityCollection out;
        //     bool                      preserve_ordering;
        //     void recursive_do(const ExtrusionEntityCollection &collection) { ... }
        // } flatten(preserve_ordering);
        fn recursive_do(
            out: &mut ExtrusionEntityCollection,
            preserve_ordering: bool,
            collection: &ExtrusionEntityCollection,
        ) {
            // ExtrusionEntityCollection.cpp:133-135
            // if (collection.no_sort && preserve_ordering) {
            //     // Don't flatten whatever happens below this level.
            //     out.append(collection);
            if collection.no_sort && preserve_ordering {
                // out.append(const ExtrusionEntity&) clones the whole collection as one entity.
                out.append(ExtrusionEntityType::Collection(Box::new(collection.clone())));
            } else {
                // ExtrusionEntityCollection.cpp:137-141
                // for (const ExtrusionEntity *entity : collection.entities)
                //     if (entity->is_collection())
                //         this->recursive_do(*static_cast<const ExtrusionEntityCollection*>(entity));
                //     else
                //         out.append(*entity);
                for entity in &collection.entities {
                    if let ExtrusionEntityType::Collection(c) = entity {
                        recursive_do(out, preserve_ordering, c);
                    } else {
                        out.append(entity.clone());
                    }
                }
            }
        }

        // ExtrusionEntityCollection.cpp:130
        // ExtrusionEntityCollection out;
        let mut out = ExtrusionEntityCollection {
            entities: Vec::new(),
            no_sort: false,
            orig_indices: Vec::new(),
            // ExtrusionEntityCollection.hpp:148 `bool is_reverse{true};`
            is_reverse: true,
            loop_node_range: (0, 0),
        };
        // ExtrusionEntityCollection.cpp:146
        // flatten.recursive_do(*this);
        recursive_do(&mut out, preserve_ordering, self);
        // ExtrusionEntityCollection.cpp:147
        // return flatten.out;
        out
    }

    // ExtrusionEntityCollection.cpp:150
    // double ExtrusionEntityCollection::min_mm3_per_mm() const
    pub fn min_mm3_per_mm(&self) -> CoordF {
        // ExtrusionEntityCollection.cpp:152
        // double min_mm3_per_mm = std::numeric_limits<double>::max();
        let mut min_mm3_per_mm = f64::MAX;
        // ExtrusionEntityCollection.cpp:153-154
        // for (const ExtrusionEntity *entity : this->entities)
        //     min_mm3_per_mm = std::min(min_mm3_per_mm, entity->min_mm3_per_mm());
        for entity in &self.entities {
            let entity_min = match entity {
                // ExtrusionPath::min_mm3_per_mm() == this->mm3_per_mm
                ExtrusionEntityType::Path(p) => p.mm3_per_mm,
                ExtrusionEntityType::MultiPath(m) => m.min_mm3_per_mm(),
                // ExtrusionLoop::min_mm3_per_mm() == min over paths' mm3_per_mm
                ExtrusionEntityType::Loop(l) => l
                    .paths
                    .iter()
                    .map(|p| p.mm3_per_mm)
                    .fold(f64::MAX, f64::min),
                // ExtrusionEntityCollection::min_mm3_per_mm() recurses
                ExtrusionEntityType::Collection(c) => c.min_mm3_per_mm(),
            };
            min_mm3_per_mm = min_mm3_per_mm.min(entity_min);
        }
        // ExtrusionEntityCollection.cpp:155
        // return min_mm3_per_mm;
        min_mm3_per_mm
    }

    // ExtrusionEntityCollection.hpp:102-103
    // ExtrusionEntityCollection chained_path_from(const Point &start_near, ExtrusionRole role = erMixed) const
    //     { return this->no_sort ? *this : chained_path_from(this->entities, start_near, role); }
    pub fn chained_path_from_self(
        &self,
        start_near: &Point,
        role: ExtrusionRole,
    ) -> ExtrusionEntityCollection {
        if self.no_sort {
            self.clone()
        } else {
            chained_path_from(&self.entities, start_near, role)
        }
    }
}

// ExtrusionEntityCollection.cpp:89
// ExtrusionEntityCollection ExtrusionEntityCollection::chained_path_from(const ExtrusionEntitiesPtr& extrusion_entities, const Point &start_near, ExtrusionRole role)
// {
//     // Return a filtered copy of the collection.
//     ExtrusionEntityCollection out;
//     out.entities = filter_by_extrusion_role(extrusion_entities, role);
//     // Clone the extrusion entities.
//     for (auto &ptr : out.entities)
//         ptr = ptr->clone();
//     chain_and_reorder_extrusion_entities(out.entities, &start_near);
//     return out;
// }
//
pub fn chained_path_from(
    extrusion_entities: &ExtrusionEntitiesPtr,
    start_near: &Point,
    role: ExtrusionRole,
) -> ExtrusionEntityCollection {
    // Return a filtered copy of the collection.
    let mut out = ExtrusionEntityCollection {
        // ExtrusionEntityCollection.cpp:93 + 95-96
        // out.entities = filter_by_extrusion_role(extrusion_entities, role);
        // // Clone the extrusion entities.
        // for (auto &ptr : out.entities) ptr = ptr->clone();
        // (filter already returns cloned entities, fusing C++ lines 93 + 95-96.)
        entities: filter_by_extrusion_role(extrusion_entities, role),
        no_sort: false,
        orig_indices: Vec::new(),
        // ExtrusionEntityCollection.hpp:148 `bool is_reverse{true};`
        is_reverse: true,
        loop_node_range: (0, 0),
    };
    // ExtrusionEntityCollection.cpp:97
    // chain_and_reorder_extrusion_entities(out.entities, &start_near);
    crate::shortest_path::chain_and_reorder_extrusion_entities(&mut out.entities, Some(start_near));
    // ExtrusionEntityCollection.cpp:98
    // return out;
    out
}

// ExtrusionEntityCollection.cpp:158
// } // namespace Slic3r

// ExtrusionEntityCollection.hpp:30-145, the members the header defines inline (moved here from
// extrusion_entity.rs in R1023, unchanged).
impl ExtrusionEntityCollection {
    pub fn new() -> Self {
        Self {
            entities: Vec::new(),
            no_sort: false,
            orig_indices: Vec::new(),
            // ExtrusionEntityCollection.hpp:148 `bool is_reverse{true};`
            is_reverse: true,
            loop_node_range: (0, 0),
        }
    }

    pub fn append(&mut self, entity: ExtrusionEntityType) {
        self.entities.push(entity);
    }

    pub fn append_path(&mut self, path: ExtrusionPath) {
        self.entities.push(ExtrusionEntityType::Path(path));
    }

    pub fn append_loop(&mut self, loop_: ExtrusionLoop) {
        self.entities.push(ExtrusionEntityType::Loop(loop_));
    }

    pub fn append_collection(&mut self, collection: ExtrusionEntityCollection) {
        self.entities
            .push(ExtrusionEntityType::Collection(Box::new(collection)));
    }

    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }

    pub fn len(&self) -> usize {
        self.entities.len()
    }

    pub fn clear(&mut self) {
        self.entities.clear();
        self.orig_indices.clear();
    }

    // NOTE: `ExtrusionEntityCollection::role()` (which collapses to erMixed when child
    // roles differ) is ported in `crate::extrusion_entity_collection` alongside the rest
    // of ExtrusionEntityCollection.cpp; not redefined here to avoid a duplicate method.

    // ExtrusionEntityCollection.hpp:62 `bool can_sort() const override { return !this->no_sort; }`
    pub fn can_sort(&self) -> bool {
        !self.no_sort
    }

    // ExtrusionEntityCollection.hpp:63-69
    // bool can_reverse() const override {
    //     if (this->no_sort) return false;
    //     else return is_reverse;
    // }
    pub fn can_reverse(&self) -> bool {
        if self.no_sort {
            false
        } else {
            self.is_reverse
        }
    }

    // ExtrusionEntityCollection.hpp:70 `void set_reverse() override { is_reverse = false; }`
    pub fn set_reverse(&mut self) {
        self.is_reverse = false;
    }

    // ExtrusionEntityCollection.cpp:67-75 `void ExtrusionEntityCollection::reverse()`
    pub fn reverse(&mut self) {
        // for (ExtrusionEntity *ptr : this->entities)
        //     // Don't reverse it if it's a loop, as it doesn't change anything in terms of elements ordering
        //     // and caller might rely on winding order
        //     if (! ptr->is_loop())
        //         ptr->reverse();
        for entity in &mut self.entities {
            match entity {
                ExtrusionEntityType::Path(path) => path.reverse(),
                ExtrusionEntityType::MultiPath(multipath) => multipath.reverse(),
                ExtrusionEntityType::Loop(_) => {}
                ExtrusionEntityType::Collection(coll) => coll.reverse(),
            }
        }
        // std::reverse(this->entities.begin(), this->entities.end());
        self.entities.reverse();
    }

    pub fn first_point(&self) -> Option<Point> {
        if self.entities.is_empty() {
            return None;
        }
        Some(match &self.entities[0] {
            ExtrusionEntityType::Path(path) => path.first_point(),
            ExtrusionEntityType::MultiPath(multipath) => multipath.first_point(),
            ExtrusionEntityType::Loop(loop_) => loop_.first_point(),
            ExtrusionEntityType::Collection(coll) => coll.first_point()?,
        })
    }

    pub fn last_point(&self) -> Option<Point> {
        if self.entities.is_empty() {
            return None;
        }
        Some(match self.entities.last().unwrap() {
            ExtrusionEntityType::Path(path) => path.last_point(),
            ExtrusionEntityType::MultiPath(multipath) => multipath.last_point(),
            ExtrusionEntityType::Loop(loop_) => loop_.last_point(),
            ExtrusionEntityType::Collection(coll) => coll.last_point()?,
        })
    }

    /// Rust convenience helper (NOT a direct C++ port): returns references to all
    /// `ExtrusionPath`s contained anywhere in this collection, descending into loops
    /// and nested collections. For the faithful C++ `ExtrusionEntityCollection::flatten`
    /// (which returns an `ExtrusionEntityCollection` and keeps loops intact), see
    /// `crate::extrusion_entity_collection`.
    pub fn flatten_paths(&self) -> Vec<&ExtrusionPath> {
        let mut result = Vec::new();
        for entity in &self.entities {
            match entity {
                ExtrusionEntityType::Path(path) => result.push(path),
                ExtrusionEntityType::MultiPath(multipath) => {
                    for path in &multipath.paths {
                        result.push(path);
                    }
                }
                ExtrusionEntityType::Loop(loop_) => {
                    for path in &loop_.paths {
                        result.push(path);
                    }
                }
                ExtrusionEntityType::Collection(coll) => {
                    result.extend(coll.flatten_paths());
                }
            }
        }
        result
    }

    pub fn collect_polylines(&self) -> Polylines {
        // ExtrusionEntityCollection.hpp:132-135 `collect_polylines(Polylines &dst)`: each entity's own
        // collect_polylines (a path's polyline, a multi-path's and a loop's as_polyline, hpp 347, 479,
        // 552), the returned list starting empty. COLLECTION_COLLECT_POLYLINES_PIN=0 keeps the earlier
        // body, which listed every path of a multi-path or loop on its own.
        if crate::faithful_gate("COLLECTION_COLLECT_POLYLINES_PIN") {
            use crate::extrusion_entity::ExtrusionEntity;
            let mut dst = Polylines::new();
            for entity in &self.entities {
                match entity {
                    ExtrusionEntityType::Path(p) => ExtrusionEntity::collect_polylines(p, &mut dst),
                    ExtrusionEntityType::MultiPath(m) => ExtrusionEntity::collect_polylines(m, &mut dst),
                    ExtrusionEntityType::Loop(l) => ExtrusionEntity::collect_polylines(l, &mut dst),
                    ExtrusionEntityType::Collection(c) => dst.extend(c.collect_polylines()),
                }
            }
            return dst;
        }
        let mut result = Polylines::new();
        for entity in &self.entities {
            match entity {
                ExtrusionEntityType::Path(path) => result.push(path.polyline.clone()),
                ExtrusionEntityType::MultiPath(multipath) => {
                    for path in &multipath.paths {
                        result.push(path.polyline.clone());
                    }
                }
                ExtrusionEntityType::Loop(loop_) => {
                    for path in &loop_.paths {
                        result.push(path.polyline.clone());
                    }
                }
                ExtrusionEntityType::Collection(coll) => {
                    result.extend(coll.collect_polylines());
                }
            }
        }
        result
    }

    /// ExtrusionEntityCollection.hpp 142-145: `throw Slic3r::RuntimeError("Calling length() on a
    /// ExtrusionEntityCollection")`. R1044: the port summed its entities' lengths; nothing calls it (the pin's
    /// callers never reach it with a collection), so it follows the pin.
    pub fn length(&self) -> CoordF {
        panic!("Calling length() on a ExtrusionEntityCollection")
    }

    pub fn total_volume(&self) -> CoordF {
        self.entities
            .iter()
            .map(|e| match e {
                ExtrusionEntityType::Path(path) => path.total_volume(),
                ExtrusionEntityType::MultiPath(multipath) => multipath.total_volume(),
                ExtrusionEntityType::Loop(loop_) => loop_.total_volume(),
                ExtrusionEntityType::Collection(coll) => coll.total_volume(),
            })
            .sum()
    }
}

#[cfg(test)]
mod length_tests {
    use crate::extrusion_entity::ExtrusionEntityCollection;

    /// ExtrusionEntityCollection.hpp 142-145: `length()` of a collection throws (R1044, the port summed).
    #[test]
    #[should_panic(expected = "Calling length() on a ExtrusionEntityCollection")]
    fn length_of_a_collection_throws() {
        let collection = ExtrusionEntityCollection::default();
        let _ = collection.length();
    }
}
