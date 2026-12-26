//! CGAL/enum.h (CGAL 5.4): the sign type and its aliases.

/// enum.h:28-44, `enum Sign { NEGATIVE = -1, ZERO = 0, POSITIVE = 1, ... }`. CGAL's
/// `Orientation`, `Oriented_side` and `Comparison_result` are typedefs of `Sign` (enum.h:46-48), so
/// they are aliases here too and the named constants below are the same values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i8)]
pub enum Sign {
    NEGATIVE = -1,
    ZERO = 0,
    POSITIVE = 1,
}

/// enum.h:46
pub type Orientation = Sign;
/// enum.h:47
pub type Oriented_side = Sign;
/// enum.h:48
pub type Comparison_result = Sign;

/// enum.h:33, `RIGHT_TURN = -1`
pub const RIGHT_TURN: Orientation = Sign::NEGATIVE;
/// enum.h:33, `LEFT_TURN = 1`
pub const LEFT_TURN: Orientation = Sign::POSITIVE;
/// enum.h:34, `CLOCKWISE = -1`
pub const CLOCKWISE: Orientation = Sign::NEGATIVE;
/// enum.h:34, `COUNTERCLOCKWISE = 1`
pub const COUNTERCLOCKWISE: Orientation = Sign::POSITIVE;
/// enum.h:37, `COLLINEAR = 0`
pub const COLLINEAR: Orientation = Sign::ZERO;
/// enum.h:37, `COPLANAR = 0`
pub const COPLANAR: Orientation = Sign::ZERO;
/// enum.h:40, `ON_NEGATIVE_SIDE = -1`
pub const ON_NEGATIVE_SIDE: Oriented_side = Sign::NEGATIVE;
/// enum.h:40, `ON_ORIENTED_BOUNDARY = 0`
pub const ON_ORIENTED_BOUNDARY: Oriented_side = Sign::ZERO;
/// enum.h:40, `ON_POSITIVE_SIDE = 1`
pub const ON_POSITIVE_SIDE: Oriented_side = Sign::POSITIVE;
/// enum.h:43, `SMALLER = -1`
pub const SMALLER: Comparison_result = Sign::NEGATIVE;
/// enum.h:43, `EQUAL = 0`
pub const EQUAL: Comparison_result = Sign::ZERO;
/// enum.h:43, `LARGER = 1`
pub const LARGER: Comparison_result = Sign::POSITIVE;

impl Sign {
    /// The value of the enumerator (`static_cast<int>(s)`).
    pub fn as_i32(self) -> i32 {
        self as i8 as i32
    }

    /// enum.h:68-72, `opposite(const T& t)`: `-t`.
    pub fn opposite(self) -> Sign {
        match self {
            Sign::NEGATIVE => Sign::POSITIVE,
            Sign::ZERO => Sign::ZERO,
            Sign::POSITIVE => Sign::NEGATIVE,
        }
    }
}

/// enum.h:68-72, `CGAL::opposite(t)`
pub fn opposite(s: Sign) -> Sign {
    s.opposite()
}

/// number_utils.h `CGAL::compare` of two doubles (`Real_embeddable_traits<double>::Compare`):
/// `(x < y) ? SMALLER : (y < x) ? LARGER : EQUAL`.
pub fn compare_f64(x: f64, y: f64) -> Comparison_result {
    if x < y {
        SMALLER
    } else if y < x {
        LARGER
    } else {
        EQUAL
    }
}

/// enum.h `enum Bounded_side { ON_UNBOUNDED_SIDE = -1, ON_BOUNDARY, ON_BOUNDED_SIDE }`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bounded_side {
    ON_UNBOUNDED_SIDE = -1,
    ON_BOUNDARY = 0,
    ON_BOUNDED_SIDE = 1,
}

/// enum.h `enum_cast<Bounded_side>(Sign)`: NEGATIVE is ON_UNBOUNDED_SIDE, ZERO ON_BOUNDARY,
/// POSITIVE ON_BOUNDED_SIDE (the same values)
pub fn bounded_side_from_sign(s: Sign) -> Bounded_side {
    match s {
        Sign::NEGATIVE => Bounded_side::ON_UNBOUNDED_SIDE,
        Sign::ZERO => Bounded_side::ON_BOUNDARY,
        Sign::POSITIVE => Bounded_side::ON_BOUNDED_SIDE,
    }
}
