//! Faithful 1:1 port of BambuStudio `src/libslic3r/AnyPtr.hpp`.
//!
//! Header-only template class. The C++ has no `.cpp` translation unit; all
//! logic lives in the header and is reproduced here line-by-line.

use std::sync::Arc;

// AnyPtr.hpp:8  namespace Slic3r {

// AnyPtr.hpp:10-25
// A general purpose pointer holder that can hold any type of smart pointer
// or raw pointer which can own or not own any object they point to.
// In case a raw pointer is stored, it is not destructed so ownership is
// assumed to be foreign.
//
// The stored pointer is not checked for being null when dereferenced.
//
// This is a movable only object due to the fact that it can possibly hold
// a unique_ptr which can only be moved.
//
// Drawbacks:
// No custom deleters are supported when storing a unique_ptr, but overloading
// std::default_delete for a particular type could be a workaround
//
// raw array types are problematic, since std::default_delete also does not
// support them well.
//
// AnyPtr.hpp:26  template<class T> class AnyPtr
//
// C++ backs the storage with `boost::variant<T*, std::unique_ptr<T>,
// std::shared_ptr<T>>`. The Rust equivalent is an enum with the same three
// alternatives in the same order:
//   - RawPtr -> `Option<&'a T>`    (non-owning, foreign ownership; `None` is the null
//                                   pointer). The pin only instantiates `AnyPtr<const T>`
//                                   (CSGMesh.hpp:69, CSGMeshCopy.hpp:28), so the borrowed
//                                   pointee is shared and read-only, and the borrow checker
//                                   carries the C++ rule that the foreign owner outlives it.
//   - UPtr   -> `Box<T>`           (std::unique_ptr<T>)
//   - ShPtr  -> `Arc<T>`           (std::shared_ptr<T>; BambuStudio's
//                                   shared_ptr is thread-safe, hence Arc)
//
// This is a move-only type: there is intentionally no `Clone`/`Copy` impl,
// mirroring `AnyPtr(const AnyPtr &other) = delete;` (AnyPtr.hpp:62) and
// `AnyPtr &operator=(const AnyPtr &other) = delete;` (AnyPtr.hpp:70).
#[derive(Debug)]
pub enum AnyPtr<'a, T> {
    // AnyPtr.hpp:30  boost::variant alternative 0: T*
    RawPtr(Option<&'a T>),
    // AnyPtr.hpp:30  boost::variant alternative 1: std::unique_ptr<T>
    UPtr(Box<T>),
    // AnyPtr.hpp:30  boost::variant alternative 2: std::shared_ptr<T>
    ShPtr(Arc<T>),
}

// AnyPtr.hpp:28  enum { RawPtr, UPtr, ShPtr };
// The boost::variant discriminant values (the `which()` indices) that the C++
// switch statements compare against. Preserved as constants for the line-by-line
// translation of those switches.
const RAW_PTR: usize = 0;
const U_PTR: usize = 1;
const SH_PTR: usize = 2;

impl<'a, T> AnyPtr<'a, T> {
    // AnyPtr.hpp:32-41  template<class Self> static T *get_ptr(Self &&s)
    //
    //     switch (s.ptr.which()) {
    //     case RawPtr: return boost::get<T *>(s.ptr);
    //     case UPtr: return boost::get<std::unique_ptr<T>>(s.ptr).get();
    //     case ShPtr: return boost::get<std::shared_ptr<T>>(s.ptr).get();
    //     }
    //     return nullptr;
    //
    // In C++ this is a single templated helper used by both the const and
    // non-const `operator*`/`operator->`/`get`. Rust gives the const use a
    // shared reference (`None` for a null raw pointer) and the non-const one
    // `get_ptr_mut` below.
    fn get_ptr(&self) -> Option<&T> {
        match self {
            // case RawPtr: return boost::get<T *>(s.ptr);   AnyPtr.hpp:35
            AnyPtr::RawPtr(p) => *p,
            // case UPtr: ... .get();                        AnyPtr.hpp:36
            AnyPtr::UPtr(b) => Some(b.as_ref()),
            // case ShPtr: ... .get();                       AnyPtr.hpp:37
            AnyPtr::ShPtr(a) => Some(a.as_ref()),
        }
    }

    // AnyPtr.hpp:32-41 `get_ptr(Self &&s)` for a non-const `Self`. The raw
    // alternative is a shared borrow of a `const T` (the only instantiation
    // the pin has), so it gives no mutable access; a shared pointer gives it
    // only while this is its sole owner (`Arc::get_mut`), the condition under
    // which writing through it cannot be observed by another owner.
    fn get_ptr_mut(&mut self) -> Option<&mut T> {
        match self {
            // case RawPtr: return boost::get<T *>(s.ptr);   AnyPtr.hpp:35
            AnyPtr::RawPtr(_) => None,
            // case UPtr: ... .get();                        AnyPtr.hpp:36
            AnyPtr::UPtr(b) => Some(b.as_mut()),
            // case ShPtr: ... .get();                       AnyPtr.hpp:37
            AnyPtr::ShPtr(a) => Arc::get_mut(a),
        }
    }

    // AnyPtr.hpp:34  s.ptr.which()
    // Returns the boost::variant discriminant index for the held alternative.
    fn which(&self) -> usize {
        match self {
            AnyPtr::RawPtr(_) => RAW_PTR,
            AnyPtr::UPtr(_) => U_PTR,
            AnyPtr::ShPtr(_) => SH_PTR,
        }
    }

    // AnyPtr.hpp:48  AnyPtr() noexcept = default;
    //
    // A default-constructed boost::variant holds its first alternative
    // (`T*`) value-initialized, i.e. a null raw pointer.
    pub fn new() -> Self {
        AnyPtr::RawPtr(None)
    }

    // AnyPtr.hpp:50  AnyPtr(T *p) noexcept : ptr{p} {}
    // AnyPtr.hpp:54  template<class TT, class = SimilarPtrOnly<TT>> AnyPtr(TT *p) noexcept : ptr{p} {}
    //
    // The `SimilarPtrOnly` / `is_convertible_v<TT*, T*>` overloads exist in
    // C++ purely to accept pointers to derived types; Rust lacks inheritance
    // pointer conversions, so they collapse into this single constructor.
    pub fn from_raw(p: Option<&'a T>) -> Self {
        AnyPtr::RawPtr(p)
    }

    // AnyPtr.hpp:52  AnyPtr(std::nullptr_t) noexcept {};
    //
    // Constructing from nullptr leaves the default (null raw pointer) state.
    pub fn from_null() -> Self {
        AnyPtr::RawPtr(None)
    }

    // AnyPtr.hpp:55  template<class TT = T, class = SimilarPtrOnly<TT>>
    //                AnyPtr(std::unique_ptr<TT> p) noexcept
    //                    : ptr{std::unique_ptr<T>(std::move(p))} {}
    pub fn from_unique(p: Box<T>) -> Self {
        AnyPtr::UPtr(p)
    }

    // AnyPtr.hpp:56  template<class TT = T, class = SimilarPtrOnly<TT>>
    //                AnyPtr(std::shared_ptr<TT> p) noexcept
    //                    : ptr{std::shared_ptr<T>(std::move(p))} {}
    pub fn from_shared(p: Arc<T>) -> Self {
        AnyPtr::ShPtr(p)
    }

    // AnyPtr.hpp:58  AnyPtr(AnyPtr &&other) noexcept : ptr{std::move(other.ptr)} {}
    // AnyPtr.hpp:60  template<class TT, ...> AnyPtr(AnyPtr<TT> &&other) noexcept ...
    //
    // Move construction is provided natively by Rust's move semantics; no
    // explicit method is required (and the cross-type derived overload has no
    // Rust analogue).

    // AnyPtr.hpp:101  const T &operator*() const noexcept { return *get_ptr(*this); }
    // AnyPtr.hpp:102  T &      operator*() noexcept { return *get_ptr(*this); }
    //
    // The stored pointer is not checked for being null when dereferenced
    // (AnyPtr.hpp:15): dereferencing a null one is undefined in the C++; here
    // it panics.
    #[allow(clippy::should_implement_trait)]
    pub fn as_ref(&self) -> &T {
        self.get_ptr().expect("AnyPtr: dereferencing a null pointer (AnyPtr.hpp:15)")
    }

    // AnyPtr.hpp:102  T &operator*() noexcept { return *get_ptr(*this); }
    // Mutable access as `get_ptr_mut` gives it; a borrowed (raw) pointee or a
    // shared pointer with other owners panics.
    pub fn as_mut(&mut self) -> &mut T {
        self.get_ptr_mut().expect("AnyPtr: no mutable access to a borrowed or co-owned pointee")
    }

    // AnyPtr.hpp:104  T *      operator->() noexcept { return get_ptr(*this); }
    // AnyPtr.hpp:105  const T *operator->() const noexcept { return get_ptr(*this); }
    // AnyPtr.hpp:107  T *      get() noexcept { return get_ptr(*this); }
    // AnyPtr.hpp:108  const T *get() const noexcept { return get_ptr(*this); }
    // `None` is the C++ null pointer.
    pub fn get(&self) -> Option<&T> {
        self.get_ptr()
    }

    // AnyPtr.hpp:110-119  operator bool() const noexcept
    //
    //     switch (ptr.which()) {
    //     case RawPtr: return bool(boost::get<T *>(ptr));
    //     case UPtr: return bool(boost::get<std::unique_ptr<T>>(ptr));
    //     case ShPtr: return bool(boost::get<std::shared_ptr<T>>(ptr));
    //     }
    //     return false;
    //
    // For RawPtr the result is whether the raw pointer is non-null. A Box / Arc
    // in Rust can never be empty (they always own a value), so the UPtr / ShPtr
    // arms are always true, matching a non-null unique_ptr / shared_ptr.
    #[allow(clippy::wrong_self_convention)]
    pub fn is_valid(&self) -> bool {
        match self.which() {
            // case RawPtr: return bool(boost::get<T *>(ptr));
            RAW_PTR => match self {
                AnyPtr::RawPtr(p) => p.is_some(),
                _ => unreachable!(),
            },
            // case UPtr: return bool(boost::get<std::unique_ptr<T>>(ptr));
            U_PTR => true,
            // case ShPtr: return bool(boost::get<std::shared_ptr<T>>(ptr));
            SH_PTR => true,
            // return false;
            _ => false,
        }
    }

    // AnyPtr.hpp:121-130
    // If the stored pointer is a shared pointer, returns a reference
    // counted copy. Empty shared pointer is returned otherwise.
    //
    //     std::shared_ptr<T> get_shared_cpy() const noexcept
    //     {
    //         std::shared_ptr<T> ret;
    //         if (ptr.which() == ShPtr) ret = boost::get<std::shared_ptr<T>>(ptr);
    //         return ret;
    //     }
    //
    // C++ returns an empty shared_ptr when the variant is not ShPtr; the Rust
    // equivalent of an empty shared_ptr is `None`.
    pub fn get_shared_cpy(&self) -> Option<Arc<T>> {
        let mut ret: Option<Arc<T>> = None;

        if self.which() == SH_PTR {
            if let AnyPtr::ShPtr(a) = self {
                ret = Some(Arc::clone(a));
            }
        }

        ret
    }

    // AnyPtr.hpp:132-136
    // If the underlying pointer is unique, convert to shared pointer
    //
    //     void convert_unique_to_shared() noexcept
    //     {
    //         if (ptr.which() == UPtr)
    //             ptr = std::shared_ptr<T>{std::move(boost::get<std::unique_ptr<T>>(ptr))};
    //     }
    pub fn convert_unique_to_shared(&mut self) {
        if self.which() == U_PTR {
            // Extract the Box, then replace `self` with the shared pointer.
            // The temporary default state (null raw pointer) is never observed
            // because it is immediately overwritten, matching the in-place
            // C++ `ptr = ...` assignment.
            let taken = std::mem::replace(self, AnyPtr::RawPtr(None));
            if let AnyPtr::UPtr(b) = taken {
                *self = AnyPtr::ShPtr(Arc::from(b));
            }
        }
    }

    // AnyPtr.hpp:138-139
    // Returns true if the data is owned by this AnyPtr instance
    //     bool is_owned() const noexcept { return ptr.which() == UPtr || ptr.which() == ShPtr; }
    pub fn is_owned(&self) -> bool {
        self.which() == U_PTR || self.which() == SH_PTR
    }
}

// AnyPtr.hpp:48  AnyPtr() noexcept = default;
impl<T> Default for AnyPtr<'_, T> {
    fn default() -> Self {
        AnyPtr::new()
    }
}

// AnyPtr.hpp:50,54  AnyPtr(T *p) / AnyPtr(TT *p)
impl<'a, T> From<&'a T> for AnyPtr<'a, T> {
    fn from(p: &'a T) -> Self {
        AnyPtr::from_raw(Some(p))
    }
}

// AnyPtr.hpp:55  AnyPtr(std::unique_ptr<TT> p)
impl<T> From<Box<T>> for AnyPtr<'_, T> {
    fn from(p: Box<T>) -> Self {
        AnyPtr::from_unique(p)
    }
}

// AnyPtr.hpp:56  AnyPtr(std::shared_ptr<TT> p)
impl<T> From<Arc<T>> for AnyPtr<'_, T> {
    fn from(p: Arc<T>) -> Self {
        AnyPtr::from_shared(p)
    }
}

// AnyPtr.hpp:142  } // namespace Slic3r

#[cfg(test)]
mod tests {
    use super::*;

    // AnyPtr.hpp:50  AnyPtr(T *p)
    #[test]
    fn test_from_raw() {
        let value = 42;
        let ptr = AnyPtr::from_raw(Some(&value));
        // operator bool() -> true for non-null raw pointer
        assert!(ptr.is_valid());
        assert_eq!(*ptr.as_ref(), 42);
        // raw pointer is not owned
        assert!(!ptr.is_owned());
    }

    // AnyPtr.hpp:55  AnyPtr(std::unique_ptr<TT> p)
    #[test]
    fn test_from_unique() {
        let ptr = AnyPtr::from_unique(Box::new(42));
        assert!(ptr.is_owned());
        assert!(ptr.is_valid());
        assert_eq!(*ptr.as_ref(), 42);
    }

    // AnyPtr.hpp:56  AnyPtr(std::shared_ptr<TT> p)
    #[test]
    fn test_from_shared() {
        let ptr = AnyPtr::from_shared(Arc::new(42));
        assert!(ptr.is_owned());
        assert!(ptr.is_valid());
        assert_eq!(*ptr.as_ref(), 42);
    }

    // AnyPtr.hpp:48 / AnyPtr.hpp:52  default / nullptr_t
    #[test]
    fn test_default_is_null_raw() {
        let ptr: AnyPtr<i32> = AnyPtr::default();
        // operator bool() -> false for null raw pointer
        assert!(!ptr.is_valid());
        assert!(!ptr.is_owned());
        assert!(ptr.get().is_none());
    }

    // AnyPtr.hpp:121-130  get_shared_cpy
    #[test]
    fn test_get_shared_cpy() {
        let arc = Arc::new(42);
        let ptr = AnyPtr::from_shared(Arc::clone(&arc));
        let copy = ptr.get_shared_cpy();
        assert!(copy.is_some());
        // Borrow the copy: `copy.unwrap()` would move it out and drop it before the count.
        assert_eq!(**copy.as_ref().unwrap(), 42);
        // original + ptr + copy: the pin gives use_count() == 3 (a generator holding a shared_ptr,
        // an AnyPtr made from it and the AnyPtr's get_shared_cpy()).
        assert_eq!(Arc::strong_count(&arc), 3);
        drop(copy);
        assert_eq!(Arc::strong_count(&arc), 2);

        // Empty shared pointer returned otherwise.
        let raw = AnyPtr::<i32>::from_raw(None);
        assert!(raw.get_shared_cpy().is_none());
    }

    // AnyPtr.hpp:132-136  convert_unique_to_shared
    #[test]
    fn test_convert_unique_to_shared() {
        let mut ptr = AnyPtr::from_unique(Box::new(42));
        assert!(matches!(ptr, AnyPtr::UPtr(_)));

        ptr.convert_unique_to_shared();
        assert!(matches!(ptr, AnyPtr::ShPtr(_)));
        assert!(ptr.is_owned());
        assert_eq!(*ptr.as_ref(), 42);

        // No-op when not unique.
        let mut raw = AnyPtr::<i32>::from_raw(None);
        raw.convert_unique_to_shared();
        assert!(matches!(raw, AnyPtr::RawPtr(_)));
    }

    // AnyPtr.hpp:138-139  is_owned
    #[test]
    fn test_is_owned() {
        let raw = AnyPtr::<i32>::from_raw(None);
        assert!(!raw.is_owned());

        let uptr = AnyPtr::from_unique(Box::new(42));
        assert!(uptr.is_owned());

        let shptr = AnyPtr::from_shared(Arc::new(42));
        assert!(shptr.is_owned());
    }

    // AnyPtr.hpp:102  T &operator*()
    #[test]
    fn test_as_mut() {
        let mut ptr = AnyPtr::from_unique(Box::new(42));
        *ptr.as_mut() = 100;
        assert_eq!(*ptr.as_ref(), 100);

        // A sole shared owner writes through; a borrowed pointee does not.
        let mut sh = AnyPtr::from_shared(Arc::new(1));
        *sh.as_mut() = 2;
        assert_eq!(*sh.as_ref(), 2);
        let value = 7;
        let mut raw = AnyPtr::from(&value);
        assert!(raw.get_ptr_mut().is_none());
        assert_eq!(*raw.as_ref(), 7);
    }
}
