//! Faithful 1:1 port of `Arrange.cpp` (BambuStudio `src/libslic3r/Arrange.cpp`).
//!
//! C++ Reference:
//! - src/libslic3r/Arrange.cpp
//! - src/libslic3r/Arrange.hpp
//!
//! Type mapping: `coord_t` (`int32_t` at the pin, libslic3r.h:40) -> `Coord` (`i64`) with the
//! int32 arithmetic reproduced where it can wrap; `coordf_t`/`double` -> `f64`; `float` -> `f32`.
//! Floating expressions are contracted as clang (`-ffp-contract=on`) contracts them: `a*b + c` and
//! `a*b - c*d` become `fma(a, b, ...)` within one expression, never across statements or calls.
//!
//! The pieces of the header-only libnest2d library that the arrange helpers call are ported in the
//! inline module [`libnest2d`] below: `_Box`, `_Circle`, the libslic3r backend's shape functions
//! (`geometries.hpp`, the boost envelope bounding box, the default `area`, `isInside` for box and
//! circle hosts), the rotating calipers (`utils/rotcalipers.hpp`, with `boost::rational<int128>`
//! as [`libnest2d::Rational`]), the item class `_Item` (`nester.hpp`, the state and transforms the
//! helpers use) and the placer configuration `NfpPConfig` (`placers/nfpplacer.hpp`).
//!
//! NOT ported (and not stubbed): the nester itself and everything that drives it, i.e.
//! `AutoArranger<TBin>` (Arrange.cpp:286-801: `norm`, `dist_for_BOTTOM_LEFT`, `dist_to_bin`,
//! `objfunc`, `preload`, the three `get_objfn` specializations), `_arrange` (Arrange.cpp:916-1099)
//! and the `arrange` entry points (Arrange.cpp:1195-1236). They need libnest2d's `_Nester`, the
//! NFP placer `_NofitPolyPlacer` (placers/nfpplacer.hpp, 1425 lines, with the convex NFP over
//! `boost::rational<int128>` of geometry_traits_nfp.hpp and the nlopt subplex optimizer of
//! optimizers/nlopt), the first-fit selection (selections/firstfit.hpp), boost's R*-tree spatial
//! index (`bgi::rtree<SpatElement, bgi::rstar<16, 4>>`, whose query order feeds the floating sums
//! of `objfunc`) and `boost::geometry::within` for polygon bins. None of these exist in the crate;
//! `slicer_cli-rust` refuses `--arrange`, so nothing here is on the slicing path.

use std::rc::Rc;

use crate::config::{ConfigOption, ConfigOptionResolver, ConfigOptionType};
use crate::geometry::{BoundingBox, ExPolygon, Point, Points, Polygon};
use crate::libslic3r::{EPSILON};
use crate::print_config::config_def::{get_bed_shape, DynamicPrintConfig};
use crate::Coord;

use self::libnest2d::{NfpPConfigAlignment, _Box, _Circle, _Item};

// Arrange.hpp:48-105 — the arrangement data types are ported in model_arrange.rs.
// Re-export them so `crate::arrange` mirrors the C++ `Slic3r::arrangement`
// namespace surface (CircleBed, InfiniteBed, UNARRANGED, ArrangePolygon, ...).
pub use crate::model_arrange::{ArrangePolygon, ArrangePolygons, CircleBed, InfiniteBed, UNARRANGED};

// ============================================================================
// Scaling helpers as the C++ spells them (libslic3r.h:81-82, Point.hpp:524-561)
// ============================================================================

/// libslic3r.h:81 `#define scale_(val) ((val) / SCALING_FACTOR)` — a double.
#[inline]
fn scale_(val: f64) -> f64 {
    val / crate::libslic3r::scaling_factor()
}

/// libslic3r.h:82 `#define unscale_(val) ((val) * SCALING_FACTOR)` — a double.
#[inline]
fn unscale_(val: f64) -> f64 {
    val * crate::libslic3r::scaling_factor()
}

/// Point.hpp:535-540 `scaled<coord_t>(const double &v)`: `coord_t(v / double(SCALING_FACTOR))`,
/// a truncation to int32.
#[inline]
fn scaled_f64(v: f64) -> Coord {
    (v / crate::libslic3r::scaling_factor()) as i32 as Coord
}

/// Point.hpp:535-540 `scaled<coord_t>(const float &v)`: `coord_t(v / float(SCALING_FACTOR))`, the
/// division in float, then a truncation to int32.
#[inline]
fn scaled_f32(v: f32) -> Coord {
    (v / crate::libslic3r::scaling_factor() as f32) as i32 as Coord
}

/// libslic3r.h:84 `#define SCALED_EPSILON scale_(EPSILON)`.
#[inline]
fn scaled_epsilon() -> f64 {
    scale_(EPSILON)
}

// ============================================================================
// Arrange.cpp:55-61 — unscaled(ClipperLib::IntPoint)
// ============================================================================

/// Arrange.cpp:55-61
/// `template<class Tout = double, ...> Eigen::Matrix<Tout, 2> unscaled(const ClipperLib::IntPoint &v)`:
/// `{unscaled<Tout>(v.x()), unscaled<Tout>(v.y())}` with `unscaled<double>(v) = double(v) * SCALING_FACTOR`
/// (Point.hpp:560). `ClipperLib::IntPoint` is `Slic3r::Point` in the libslic3r backend.
#[inline]
pub fn unscaled(v: &Point) -> crate::geometry::Vec2d {
    crate::geometry::Vec2d::new(v.x() as f64 * crate::libslic3r::scaling_factor(), v.y() as f64 * crate::libslic3r::scaling_factor())
}

// ============================================================================
// libnest2d (header-only, src/libnest2d/include/libnest2d) — the parts the helpers use
// ============================================================================

/// libnest2d's `NloptOptimizer` (optimizers/nlopt), over the crate `nlopt_min`.
pub mod nlopt_optimizer;

/// The libnest2d pieces Arrange.cpp's helpers call, with `RawShape = Slic3r::ExPolygon`,
/// `Point = Slic3r::Point` (int32 coordinates), `TCompute<Point> = int64_t`
/// (geometry_traits.hpp:76) and `boost::rational<LargeInt>` (Arrange.cpp:25-32, `LargeInt` is
/// `boost::multiprecision::int128_t` on Apple, `__int128` elsewhere) as [`Rational`].
pub mod libnest2d {
    use std::cell::RefCell;
    use std::rc::Rc;

    use crate::clipper_utils::{offset_ex_expolygon_clib, OffsetJoinType};
    use crate::geometry::{ExPolygon, Point};
    use crate::libslic3r::EPSILON;
    use crate::Coord;

    /// common.hpp:99 `const double BP2D_CONSTEXPR Pi = 3.141592653589793238463;`
    pub const PI: f64 = 3.141592653589793238463;
    /// common.hpp:100 `const double BP2D_CONSTEXPR Pi_2 = 2*Pi;`
    pub const PI_2: f64 = 2.0 * PI;
    /// nester.hpp:12 `#define LARGE_COST_TO_REJECT 1e7`
    pub const LARGE_COST_TO_REJECT: f64 = 1e7;
    /// nester.hpp:19 `static const constexpr int BIN_ID_UNSET = -2;`
    pub const BIN_ID_UNSET: i32 = -2;

    /// nester.hpp:15 `#define MIN_SEPARATION scale_(1.0)`: a double, `1.0 / SCALING_FACTOR`.
    #[inline]
    pub fn min_separation() -> f64 {
        1.0 / crate::libslic3r::scaling_factor()
    }

    // ------------------------------------------------------------------------
    // boost::rational<LargeInt>
    // ------------------------------------------------------------------------

    /// `boost::bad_rational`, thrown by `rational::operator/=` on a zero divisor.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct BadRational;

    impl std::fmt::Display for BadRational {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            // boost/rational.hpp: `bad_rational() : std::domain_error("bad rational: zero denominator")`
            f.write_str("bad rational: zero denominator")
        }
    }

    impl std::error::Error for BadRational {}

    /// `boost::rational<int128>`: kept normalized (lowest terms, positive denominator) by every
    /// operation, as boost does.
    #[derive(Debug, Clone, Copy)]
    pub struct Rational {
        num: i128,
        den: i128,
    }

    /// `boost::integer::gcd`: the non-negative greatest common divisor.
    #[inline]
    fn gcd_i128(a: i128, b: i128) -> i128 {
        let (mut a, mut b) = (a.abs(), b.abs());
        while b != 0 {
            let t = a % b;
            a = b;
            b = t;
        }
        a
    }

    impl Rational {
        /// `rational(const T& n)`: `num(n), den(1)`.
        #[inline]
        pub fn from_int(n: i128) -> Self {
            Rational { num: n, den: 1 }
        }

        /// boost/rational.hpp `rational& operator/= (const T& i)`.
        pub fn div_int(mut self, i: i128) -> Result<Self, BadRational> {
            // Avoid repeated construction
            let zero: i128 = 0;

            if i == zero {
                return Err(BadRational);
            }
            if self.num == zero {
                return Ok(self);
            }

            // Avoid overflow and preserve normalization
            let gcd = gcd_i128(self.num, i);
            self.num /= gcd;
            self.den *= i / gcd;

            if self.den < zero {
                self.num = -self.num;
                self.den = -self.den;
            }

            Ok(self)
        }

        /// boost/rational.hpp `rational& operator*= (const T& i)`.
        pub fn mul_int(mut self, i: i128) -> Self {
            // Avoid overflow and preserve normalization
            let gcd = gcd_i128(i, self.den);
            self.num *= i / gcd;
            self.den /= gcd;
            self
        }

        /// boost/rational.hpp `bool operator< (const rational& r) const`: the order by comparing the
        /// simple continued fractions of both values (no products, no overflow).
        pub fn lt(&self, r: &Rational) -> bool {
            // Avoid repeated construction
            let zero: i128 = 0;

            struct Cf {
                n: i128,
                d: i128,
                q: i128,
                r: i128,
            }
            let mut ts = Cf { n: self.num, d: self.den, q: self.num / self.den, r: self.num % self.den };
            let mut rs = Cf { n: r.num, d: r.den, q: r.num / r.den, r: r.num % r.den };
            let mut reverse: u32 = 0;

            // Normalize negative moduli by repeatedly adding the (positive) denominator
            // and decrementing the quotient.
            while ts.r < zero {
                ts.r += ts.d;
                ts.q -= 1;
            }
            while rs.r < zero {
                rs.r += rs.d;
                rs.q -= 1;
            }

            // Loop through and compare each variable's continued-fraction components
            loop {
                // The quotients of the current cycle are the continued-fraction components.
                if ts.q != rs.q {
                    // Since reciprocation changes the relative order of two variables,
                    // the less/greater-than test reverses after each index.
                    return if reverse != 0 { ts.q > rs.q } else { ts.q < rs.q };
                }

                // Prepare the next cycle
                reverse ^= 1;

                if ts.r == zero || rs.r == zero {
                    // At least one variable's c.f. expansion has ended
                    break;
                }

                ts.n = ts.d;
                ts.d = ts.r;
                ts.q = ts.n / ts.d;
                ts.r = ts.n % ts.d;
                rs.n = rs.d;
                rs.d = rs.r;
                rs.q = rs.n / rs.d;
                rs.r = rs.n % rs.d;
            }

            // Compare infinity-valued components for otherwise equal sequences
            if ts.r == rs.r {
                // Both remainders are zero: the sequences and their values are equal.
                false
            } else {
                // Exactly one of the remainders is zero.
                (ts.r != zero) != (reverse != 0)
            }
        }

        /// boost/rational.hpp `bool operator< (const T& i) const`.
        pub fn lt_int(&self, i: i128) -> bool {
            // Avoid repeated construction
            let zero: i128 = 0;

            // Break value into mixed-fraction form, w/ always-nonnegative remainder
            let mut q = self.num / self.den;
            let mut r = self.num % self.den;
            while r < zero {
                r += self.den;
                q -= 1;
            }

            // Compare with just the quotient, since the remainder always bumps the value up.
            q < i
        }

        /// boost/rational.hpp `bool operator== (const rational& r) const`.
        #[inline]
        pub fn eq(&self, r: &Rational) -> bool {
            self.num == r.num && self.den == r.den
        }

        /// boost::operators `x <= y` as `!(y < x)`.
        #[inline]
        pub fn le(&self, r: &Rational) -> bool {
            !r.lt(self)
        }

        /// boost::operators `x > y` as `y < x`.
        #[inline]
        pub fn gt(&self, r: &Rational) -> bool {
            r.lt(self)
        }
    }

    // ------------------------------------------------------------------------
    // geometry_traits.hpp:166-301 — PointPair, _Box, _Circle
    // ------------------------------------------------------------------------

    /// geometry_traits.hpp:171-222 `template<class P> class _Box: PointPair<P>` with `P = Slic3r::Point`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct _Box {
        p1: Point,
        p2: Point,
        /// geometry_traits.hpp:179 `bool defined = false;`
        pub defined: bool,
    }

    impl Default for _Box {
        /// geometry_traits.hpp:181-182 `_Box(const P& center = {0, 0}): _Box(0, 0, center)`.
        fn default() -> Self {
            _Box::with_size(0, 0, Point::new(0, 0))
        }
    }

    impl _Box {
        /// geometry_traits.hpp:184-185 `_Box(const P& p, const P& pp)`: `defined = true`.
        #[inline]
        pub fn new(p: Point, pp: Point) -> Self {
            _Box { p1: p, p2: pp, defined: true }
        }

        /// geometry_traits.hpp:487-493 `_Box(TCoord<P> width, TCoord<P> height, const P& center)`:
        /// `{center - P{width / 2, height / 2}, center + P{width / 2, height / 2} + P{width % 2, height % 2}}`,
        /// `defined` left at its default (false).
        pub fn with_size(width: i32, height: i32, center: Point) -> Self {
            let (cx, cy) = (center.x() as i32, center.y() as i32);
            _Box {
                p1: Point::new(cx.wrapping_sub(width / 2) as Coord, cy.wrapping_sub(height / 2) as Coord),
                p2: Point::new(
                    cx.wrapping_add(width / 2).wrapping_add(width % 2) as Coord,
                    cy.wrapping_add(height / 2).wrapping_add(height % 2) as Coord,
                ),
                defined: false,
            }
        }

        /// geometry_traits.hpp:190
        #[inline]
        pub fn min_corner(&self) -> Point {
            self.p1
        }

        /// geometry_traits.hpp:191
        #[inline]
        pub fn max_corner(&self) -> Point {
            self.p2
        }

        /// geometry_traits.hpp:193
        #[inline]
        pub fn min_corner_mut(&mut self) -> &mut Point {
            &mut self.p1
        }

        /// geometry_traits.hpp:194
        #[inline]
        pub fn max_corner_mut(&mut self) -> &mut Point {
            &mut self.p2
        }

        /// geometry_traits.hpp:426-430 `width()`: `x(maxCorner()) - x(minCorner())`, an int32.
        #[inline]
        pub fn width(&self) -> i32 {
            (self.p2.x() as i32).wrapping_sub(self.p1.x() as i32)
        }

        /// geometry_traits.hpp:432-436 `height()`: an int32.
        #[inline]
        pub fn height(&self) -> i32 {
            (self.p2.y() as i32).wrapping_sub(self.p1.y() as i32)
        }

        /// geometry_traits.hpp:509-523 `center()`: `getX(minc) / 2 + getX(maxc) / 2` per coordinate,
        /// integer divisions.
        pub fn center(&self) -> Point {
            let (minc, maxc) = (self.p1, self.p2);
            Point::new(
                ((minc.x() as i32) / 2).wrapping_add((maxc.x() as i32) / 2) as Coord,
                ((minc.y() as i32) / 2).wrapping_add((maxc.y() as i32) / 2) as Coord,
            )
        }

        /// geometry_traits.hpp:202-205 `area<Unit = TCompute<P>>()`: `Unit(width()) * height()`, an int64.
        #[inline]
        pub fn area(&self) -> i64 {
            (self.width() as i64).wrapping_mul(self.height() as i64)
        }

        /// geometry_traits.hpp:202-205 `area<double>()`: `double(width()) * height()`.
        #[inline]
        pub fn area_f64(&self) -> f64 {
            self.width() as f64 * self.height() as f64
        }

        /// geometry_traits.hpp:207-219 `_Box intersection(_Box other)`.
        pub fn intersection(&self, other: _Box) -> _Box {
            let mut inter = _Box::default();
            inter.p1.x = self.p1.x().max(other.p1.x());
            inter.p1.y = self.p1.y().max(other.p1.y());
            inter.p2.x = self.p2.x().min(other.p2.x());
            inter.p2.y = self.p2.y().min(other.p2.y());
            inter.defined = true;
            if inter.p2.y() < inter.p1.y() || inter.p2.x() < inter.p1.x() {
                inter.p2 = inter.p1;
                inter.defined = false;
            }
            inter
        }

        /// geometry_traits.hpp:495-507 `static _Box infinite(const P &center)`: corners strictly less
        /// than half of the int32 range away from the center; `defined` stays false.
        pub fn infinite(center: Point) -> _Box {
            let mut ret = _Box::default();

            // It is important for Mx and My to be strictly less than half of the
            // range of type C. width(), height() and area() will not overflow this way.
            let mx = (i32::MIN.wrapping_add(2i32.wrapping_mul(center.x() as i32)) as f64 / 4.01) as i32;
            let my = (i32::MIN.wrapping_add(2i32.wrapping_mul(center.y() as i32)) as f64 / 4.01) as i32;

            ret.p2 = Point::new(
                (center.x() as i32).wrapping_sub(mx) as Coord,
                (center.y() as i32).wrapping_sub(my) as Coord,
            );
            ret.p1 = Point::new(
                (center.x() as i32).wrapping_add(mx) as Coord,
                (center.y() as i32).wrapping_add(my) as Coord,
            );

            ret
        }
    }

    /// geometry_traits.hpp:228-253 `template<class P> class _Circle`.
    #[derive(Debug, Clone, Copy, PartialEq, Default)]
    pub struct _Circle {
        center_: Point,
        radius_: f64,
    }

    impl _Circle {
        /// geometry_traits.hpp:238 `_Circle(const P& center, double r)`
        #[inline]
        pub fn new(center: Point, r: f64) -> Self {
            _Circle { center_: center, radius_: r }
        }
        /// geometry_traits.hpp:240
        #[inline]
        pub fn center(&self) -> Point {
            self.center_
        }
        /// geometry_traits.hpp:241
        #[inline]
        pub fn set_center(&mut self, c: Point) {
            self.center_ = c;
        }
        /// geometry_traits.hpp:243
        #[inline]
        pub fn radius(&self) -> f64 {
            self.radius_
        }
        /// geometry_traits.hpp:244
        #[inline]
        pub fn set_radius(&mut self, r: f64) {
            self.radius_ = r;
        }
        /// geometry_traits.hpp:246-248 `area()`: `Pi_2 * radius_ * radius_`.
        #[inline]
        pub fn area(&self) -> f64 {
            PI_2 * self.radius_ * self.radius_
        }
    }

    // ------------------------------------------------------------------------
    // geometry_traits.hpp:306-380 — pointlike (Unit = int64 unless noted)
    // ------------------------------------------------------------------------

    /// geometry_traits.hpp:331-337 `squaredDistance<P, Unit = int64>(p1, p2)`.
    #[inline]
    pub fn squared_distance(p1: &Point, p2: &Point) -> i64 {
        let (x1, y1, x2, y2) = (p1.x() as i32 as i64, p1.y() as i32 as i64, p2.x() as i32 as i64, p2.y() as i32 as i64);
        let (a, b) = (x2.wrapping_sub(x1), y2.wrapping_sub(y1));
        a.wrapping_mul(a).wrapping_add(b.wrapping_mul(b))
    }

    /// geometry_traits.hpp:339-343 `distance(p1, p2)`: `sqrt(squaredDistance<P, double>(p1, p2))`;
    /// `a * a + b * b` in double contracts to `fma(a, a, b * b)`.
    #[inline]
    pub fn distance(p1: &Point, p2: &Point) -> f64 {
        let (x1, y1, x2, y2) = (p1.x() as i32 as f64, p1.y() as i32 as f64, p2.x() as i32 as f64, p2.y() as i32 as f64);
        let (a, b) = (x2 - x1, y2 - y1);
        a.mul_add(a, b * b).sqrt()
    }

    /// geometry_traits.hpp:346-349 `perp(p)`: `Pt(y(p), -x(p))`.
    #[inline]
    pub fn perp(p: &Point) -> Point {
        Point::new(p.y(), (p.x() as i32).wrapping_neg() as Coord)
    }

    /// geometry_traits.hpp:351-355 `dotperp<Pt, int64>(a, b)`.
    #[inline]
    pub fn dotperp(a: &Point, b: &Point) -> i64 {
        (a.x() as i64).wrapping_mul(b.y() as i64).wrapping_sub((a.y() as i64).wrapping_mul(b.x() as i64))
    }

    /// geometry_traits.hpp:358-362 `dot<Pt, int64>(a, b)`.
    #[inline]
    pub fn dot(a: &Point, b: &Point) -> i64 {
        (a.x() as i64).wrapping_mul(b.x() as i64).wrapping_add((a.y() as i64).wrapping_mul(b.y() as i64))
    }

    /// geometry_traits.hpp:365-369 `magnsq<Pt, int64>(p)`.
    #[inline]
    pub fn magnsq(p: &Point) -> i64 {
        (p.x() as i64).wrapping_mul(p.x() as i64).wrapping_add((p.y() as i64).wrapping_mul(p.y() as i64))
    }

    /// geometry_traits.hpp:365-369 `magnsq<Pt, long double>(p)` (long double is double on the
    /// arm64 reference build): `x * x + y * y` contracts to `fma(x, x, y * y)`.
    #[inline]
    pub fn magnsq_ld(p: &Point) -> f64 {
        let (x, y) = (p.x() as f64, p.y() as f64);
        x.mul_add(x, y * y)
    }

    /// geometries.hpp:30-42 `Point operator-(const Point& p1, const Point& p2)` (int32).
    #[inline]
    fn sub(a: &Point, b: &Point) -> Point {
        Point::new(
            (a.x() as i32).wrapping_sub(b.x() as i32) as Coord,
            (a.y() as i32).wrapping_sub(b.y() as i32) as Coord,
        )
    }

    /// geometries.hpp:24-28 `Point operator+(const Point& p1, const Point& p2)` (int32).
    #[inline]
    fn add(a: &Point, b: &Point) -> Point {
        Point::new(
            (a.x() as i32).wrapping_add(b.x() as i32) as Coord,
            (a.y() as i32).wrapping_add(b.y() as i32) as Coord,
        )
    }

    /// geometries.hpp:30-35 `Point operator -(const Point& p)` (int32).
    #[inline]
    fn neg(p: &Point) -> Point {
        Point::new((p.x() as i32).wrapping_neg() as Coord, (p.y() as i32).wrapping_neg() as Coord)
    }

    // ------------------------------------------------------------------------
    // shapelike, as the libslic3r backend (geometries.hpp, boost_alg.hpp) and the defaults of
    // geometry_traits.hpp give it for Slic3r::ExPolygon
    // ------------------------------------------------------------------------

    /// boost_alg.hpp:399-405 `boundingBox(const PathImpl& sh, const PathTag&)`: `bp2d::Box b;
    /// boost::geometry::envelope(sh, b);` — the min and max of the points, written through the box's
    /// corner accessors, so `defined` keeps the default constructor's `false`. An empty path leaves
    /// boost's inverse box (min at the largest coordinate, max at the lowest).
    pub fn bounding_box_path(points: &[Point]) -> _Box {
        let mut b = _Box::default();
        let (mut minx, mut miny, mut maxx, mut maxy) = (i32::MAX, i32::MAX, i32::MIN, i32::MIN);
        for p in points {
            let (x, y) = (p.x() as i32, p.y() as i32);
            if x < minx {
                minx = x;
            }
            if x > maxx {
                maxx = x;
            }
            if y < miny {
                miny = y;
            }
            if y > maxy {
                maxy = y;
            }
        }
        b.p1 = Point::new(minx as Coord, miny as Coord);
        b.p2 = Point::new(maxx as Coord, maxy as Coord);
        b
    }

    /// geometry_traits.hpp:914-918 `boundingBox(const S& poly, const PolygonTag&)`: the box of the
    /// contour.
    #[inline]
    pub fn bounding_box(sh: &ExPolygon) -> _Box {
        bounding_box_path(&sh.contour.points)
    }

    /// geometry_traits.hpp:926-939 `boundingBox(const Circle& circ, const CircleTag&)`.
    pub fn bounding_box_circle(circ: &_Circle) -> _Box {
        let pmin = Point::new(
            (circ.center().x() as f64 - circ.radius()) as i32 as Coord,
            (circ.center().y() as f64 - circ.radius()) as i32 as Coord,
        );
        let pmax = Point::new(
            (circ.center().x() as f64 + circ.radius()) as i32 as Coord,
            (circ.center().y() as f64 + circ.radius()) as i32 as Coord,
        );
        _Box::new(pmin, pmax)
    }

    /// geometry_traits.hpp:949-965 `boundingBox(const _Box<P>& bb1, const _Box<P>& bb2)`.
    pub fn bounding_box_of_boxes(bb1: &_Box, bb2: &_Box) -> _Box {
        if !bb1.defined {
            return *bb2;
        }
        if !bb2.defined {
            return *bb1;
        }
        let (pminc, pmaxc) = (bb1.min_corner(), bb1.max_corner());
        let (iminc, imaxc) = (bb2.min_corner(), bb2.max_corner());
        let minc = Point::new(pminc.x().min(iminc.x()), pminc.y().min(iminc.y()));
        let maxc = Point::new(pmaxc.x().max(imaxc.x()), pmaxc.y().max(imaxc.y()));
        _Box::new(minc, maxc)
    }

    /// geometry_traits.hpp:987-1003 `area<Cntr, Unit = double>(const Cntr& poly, const PathTag&)`
    /// for `Slic3r::Polygon` (OrientationType COUNTER_CLOCKWISE, so the sign is flipped);
    /// `a += (xj + xi) * (yj - yi)` contracts to `fma(xj + xi, yj - yi, a)`.
    pub fn area_path(poly: &[Point]) -> f64 {
        if poly.len() < 3 {
            return 0.0;
        }

        let mut a: f64 = 0.0;
        let mut j = poly.len() - 1;
        for i in 0..poly.len() {
            let (xj, yj) = (poly[j].x() as f64, poly[j].y() as f64);
            let (xi, yi) = (poly[i].x() as f64, poly[i].y() as f64);
            a = (xj + xi).mul_add(yj - yi, a);
            j = i;
        }
        a /= 2.0;
        // is_clockwise<Slic3r::Polygon>() is false (geometries.hpp:101-104).
        -a
    }

    /// geometry_traits.hpp:1005-1013 `area(const S& poly, const PolygonTag&)`: the contour's area
    /// plus each hole's, accumulated in order.
    pub fn area(sh: &ExPolygon) -> f64 {
        let mut a = area_path(&sh.contour.points);
        for h in &sh.holes {
            a += area_path(&h.points);
        }
        a
    }

    /// MultiPoint.hpp:31 `rotate(double angle)` -> MultiPoint.cpp:27-35 `rotate(cos, sin)`:
    /// `coord_t(round(cos_angle * cur_x - sin_angle * cur_y))` and
    /// `coord_t(round(cos_angle * cur_y + sin_angle * cur_x))`, each contracted to an fma of its
    /// first product.
    fn rotate_points(points: &mut [Point], angle: f64) {
        let (cos_angle, sin_angle) = (angle.cos(), angle.sin());
        for pt in points.iter_mut() {
            let cur_x = pt.x() as f64;
            let cur_y = pt.y() as f64;
            let x = cos_angle.mul_add(cur_x, -(sin_angle * cur_y)).round() as i32;
            let y = cos_angle.mul_add(cur_y, sin_angle * cur_x).round() as i32;
            *pt = Point::new(x as Coord, y as Coord);
        }
    }

    /// geometries.hpp:226-230 `rotate(Slic3r::ExPolygon& sh, const Radians& rads)`:
    /// `sh.rotate(rads)` (ExPolygon.cpp:38-43, contour then holes).
    pub fn rotate(sh: &mut ExPolygon, rads: f64) {
        rotate_points(&mut sh.contour.points, rads);
        for hole in &mut sh.holes {
            rotate_points(&mut hole.points, rads);
        }
    }

    /// geometries.hpp:219-223 `translate(Slic3r::ExPolygon& sh, const Slic3r::Point& offs)`:
    /// `sh.translate(offs)` (ExPolygon.cpp:31-36), int32 additions.
    pub fn translate(sh: &mut ExPolygon, offs: &Point) {
        for p in sh.contour.points.iter_mut() {
            *p = add(p, offs);
        }
        for hole in &mut sh.holes {
            for p in hole.points.iter_mut() {
                *p = add(p, offs);
            }
        }
    }

    /// geometries.hpp:129-135 `offset(Slic3r::ExPolygon& sh, coord_t distance, const PolygonTag&)`:
    /// `Slic3r::offset_ex(sh, distance, jtSquare)` (the float delta, the default miter limit 3) and
    /// the first result, if any, replaces the shape.
    pub fn offset(sh: &mut ExPolygon, distance: Coord) {
        let res = offset_ex_expolygon_clib(sh, (distance as i32 as f32) as f64, OffsetJoinType::Square, 3.0);
        if !res.is_empty() {
            *sh = res[0].clone();
        }
    }

    /// geometry_traits.hpp:1270-1275 `offset(Box& bb, TCoord<Box> d, const BoxTag&)`.
    pub fn offset_box(bb: &mut _Box, d: i32) {
        let md = Point::new(d as Coord, d as Coord);
        bb.p1 = sub(&bb.p1, &md);
        bb.p2 = add(&bb.p2, &md);
    }

    /// geometry_traits.hpp:1277-1280 `offset(C& circ, TCoord<C> d, const CircleTag&)`.
    pub fn offset_circle(circ: &mut _Circle, d: i32) {
        circ.set_radius(circ.radius() + d as f64);
    }

    /// geometry_traits.hpp:1127-1132 `isInside(const TP& point, const TC& circ, PointTag, CircleTag)`:
    /// `squaredDistance(point, circ.center()) < r * r` (the int64 distance compared as a double).
    #[inline]
    pub fn is_inside_point_circle(point: &Point, circ: &_Circle) -> bool {
        let r = circ.radius();
        (squared_distance(point, &circ.center()) as f64) < r * r
    }

    /// geometry_traits.hpp:1135-1146 `isInside(const TP& point, const TB& box, PointTag, BoxTag)`.
    pub fn is_inside_point_box(point: &Point, b: &_Box) -> bool {
        let (px, py) = (point.x(), point.y());
        let (minx, miny) = (b.min_corner().x(), b.min_corner().y());
        let (maxx, maxy) = (b.max_corner().x(), b.max_corner().y());
        px > minx && px < maxx && py > miny && py < maxy
    }

    /// geometry_traits.hpp:1149-1156 `isInside(const S& sh, const TC& circ, PolygonTag, CircleTag)`:
    /// every contour vertex inside the circle.
    pub fn is_inside_shape_circle(sh: &ExPolygon, circ: &_Circle) -> bool {
        sh.contour.points.iter().all(|p| is_inside_point_circle(p, circ))
    }

    /// geometry_traits.hpp:1159-1165 `isInside(const TB& box, const TC& circ, BoxTag, CircleTag)`.
    pub fn is_inside_box_circle(b: &_Box, circ: &_Circle) -> bool {
        is_inside_point_circle(&b.min_corner(), circ) && is_inside_point_circle(&b.max_corner(), circ)
    }

    /// geometry_traits.hpp:1167-1182 `isInside(const TBGuest& ibb, const TBHost& box, BoxTag, BoxTag)`.
    pub fn is_inside_box_box(ibb: &_Box, b: &_Box) -> bool {
        let (imin_x, imax_x) = (ibb.min_corner().x(), ibb.max_corner().x());
        let (imin_y, imax_y) = (ibb.min_corner().y(), ibb.max_corner().y());
        let (min_x, max_x) = (b.min_corner().x(), b.max_corner().x());
        let (min_y, max_y) = (b.min_corner().y(), b.max_corner().y());
        imin_x >= min_x && imax_x <= max_x && imin_y >= min_y && imax_y <= max_y
    }

    /// geometry_traits.hpp:1184-1189 `isInside(const S& poly, const TB& box, PolygonTag, BoxTag)`:
    /// the shape's bounding box inside the box.
    pub fn is_inside_shape_box(sh: &ExPolygon, b: &_Box) -> bool {
        is_inside_box_box(&bounding_box(sh), b)
    }

    // ------------------------------------------------------------------------
    // utils/rotcalipers.hpp
    // ------------------------------------------------------------------------

    /// rotcalipers.hpp:14-46 `template<class Pt, class Unit = TCompute<Pt>> class RotatedBox`.
    #[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
    pub struct RotatedBox {
        axis_: Point,
        bottom_: i64,
        right_: i64,
    }

    impl RotatedBox {
        /// rotcalipers.hpp:20-21 `RotatedBox(const Pt& axis, Unit b, Unit r)`
        #[inline]
        pub fn new(axis: Point, b: i64, r: i64) -> Self {
            RotatedBox { axis_: axis, bottom_: b, right_: r }
        }

        /// rotcalipers.hpp:23-26 `long double area() const` (long double is double on arm64).
        #[inline]
        pub fn area(&self) -> f64 {
            let asq = magnsq_ld(&self.axis_);
            self.bottom_ as f64 * self.right_ as f64 / asq
        }

        /// rotcalipers.hpp:28-30 `long double width() const`.
        #[inline]
        pub fn width(&self) -> f64 {
            self.bottom_.wrapping_abs() as f64 / magnsq_ld(&self.axis_).sqrt()
        }

        /// rotcalipers.hpp:32-34 `long double height() const`.
        #[inline]
        pub fn height(&self) -> f64 {
            self.right_.wrapping_abs() as f64 / magnsq_ld(&self.axis_).sqrt()
        }

        /// rotcalipers.hpp:36
        #[inline]
        pub fn bottom_extent(&self) -> i64 {
            self.bottom_
        }

        /// rotcalipers.hpp:37
        #[inline]
        pub fn right_extent(&self) -> i64 {
            self.right_
        }

        /// rotcalipers.hpp:38
        #[inline]
        pub fn axis(&self) -> Point {
            self.axis_
        }

        /// rotcalipers.hpp:40-46 `Radians angleToX() const`.
        pub fn angle_to_x(&self) -> f64 {
            let mut ret = (self.axis_.y() as f64).atan2(self.axis_.x() as f64);
            // horizontal or vertical up-right rectangles are not distinguished, but we need to get the horizontal one
            if ret.abs() < EPSILON && self.bottom_.wrapping_abs() < self.right_.wrapping_abs() {
                ret += PI / 2.0;
            }
            let s = ret.is_sign_negative();
            if s {
                ret += PI_2;
            }
            -ret
        }
    }

    /// rotcalipers.hpp:49-71 `removeCollinearPoints(const Poly& sh, Unit eps = 0)` for a contour.
    pub fn remove_collinear_points(sh: &[Point], eps: i64) -> Vec<Point> {
        let mut ret: Vec<Point> = Vec::with_capacity(sh.len());

        let eprev0 = sub(&sh[0], &sh[sh.len() - 1]);
        let mut eprev = eprev0;

        let mut it = 0usize;
        let mut itx = 1usize;
        if itx != sh.len() {
            while it != sh.len() {
                let enext = sub(&sh[itx], &sh[it]);

                let dp = dotperp(&eprev, &enext);
                if dp.wrapping_abs() > eps {
                    ret.push(sh[it]);
                }

                eprev = enext;
                itx += 1;
                if itx == sh.len() {
                    itx = 0;
                }
                it += 1;
            }
        }

        ret
    }

    /// rotcalipers.hpp:95-102 `rectarea<Pt, Unit, R>(const Pt& w, const Unit& a, const Unit& b)`
    /// with `R = boost::rational<LargeInt>`: `R m = R(a) / magnsq(w); m = m * b;`.
    pub fn rectarea(w: &Point, a: i64, b: i64) -> Result<Rational, BadRational> {
        let m = Rational::from_int(a as i128).div_int(magnsq(w) as i128)?;
        Ok(m.mul_int(b as i128))
    }

    /// rotcalipers.hpp:104-108 `rectarea<R>(const RotatedBox<Pt, Unit> &rb)`.
    #[inline]
    pub fn rectarea_box(rb: &RotatedBox) -> Result<Rational, BadRational> {
        rectarea(&rb.axis(), rb.bottom_extent(), rb.right_extent())
    }

    /// rotcalipers.hpp:112-286 `rotcalipers<RawShape, Unit, Ratio>(const RawShape& sh, VisitFn&& visitfn)`
    /// for `RawShape = ExPolygon` (the contour), `Unit = int64`, `Ratio = boost::rational<LargeInt>`.
    /// A zero divisor in the rational arithmetic (a zero-length edge) is boost's `bad_rational`
    /// exception, returned as `Err`.
    ///
    /// This function is only applicable to counter-clockwise oriented convex polygons where only
    /// two points can be collinear witch each other.
    pub fn rotcalipers<F: FnMut(&RotatedBox) -> bool>(sh: &ExPolygon, mut visitfn: F) -> Result<(), BadRational> {
        let src: &[Point] = &sh.contour.points;
        if src.is_empty() {
            // `std::prev(sl::cend(sh))` of an empty contour is undefined behaviour in the C++.
            return Ok(());
        }

        // Get the first and the last vertex iterator
        let mut first = 0usize;
        let mut last = src.len() - 1;

        // Check conditions and return undefined box if input is not sane.
        if last == first {
            return Ok(());
        }
        if src[first].x() == src[last].x() && src[first].y() == src[last].y() {
            last -= 1;
        }
        if (last as isize) - (first as isize) < 2 {
            return Ok(());
        }

        let mut shcpy: Vec<Point> = Vec::new(); // empty at this point
        let mut use_copy = false;
        {
            let (p, q, r) = (src[first], src[first + 1], src[last]);

            // Determine orientation from first 3 vertex (should be consistent)
            let d: i64 = ((q.y() as i64).wrapping_sub(p.y() as i64))
                .wrapping_mul((r.x() as i64).wrapping_sub(p.x() as i64))
                .wrapping_sub(
                    ((q.x() as i64).wrapping_sub(p.x() as i64)).wrapping_mul((r.y() as i64).wrapping_sub(p.y() as i64)),
                );

            if d > 0 {
                // The polygon is clockwise. A flip is needed (for now)
                shcpy.reserve(last - first);
                let mut it = last;
                while it != first {
                    shcpy.push(src[it]);
                    it -= 1;
                }
                shcpy.push(src[first]);
                use_copy = true;
            }
        }
        let pts: &[Point] = if use_copy {
            first = 0;
            last = shcpy.len() - 1;
            &shcpy
        } else {
            src
        };

        // Cyclic iterator increment
        let inc = |it: &mut usize| {
            if *it == last {
                *it = first;
            } else {
                *it += 1;
            }
        };

        // Cyclic previous iterator
        let prev = |it: usize| -> usize {
            if it == first {
                last
            } else {
                it - 1
            }
        };

        // Cyclic next iterator
        let next = |it: usize| -> usize {
            if it == last {
                first
            } else {
                it + 1
            }
        };

        // Establish initial (axis aligned) rectangle support verices by determining
        // polygon extremes:

        let mut it = first;
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (it, it, it, it);

        loop {
            // Linear walk through the vertices and save the extreme positions
            let v = pts[it];
            let mut d = sub(&v, &pts[min_x]);
            if d.x() < 0 || (d.x() == 0 && d.y() < 0) {
                min_x = it;
            }

            d = sub(&v, &pts[max_x]);
            if d.x() > 0 || (d.x() == 0 && d.y() > 0) {
                max_x = it;
            }

            d = sub(&v, &pts[min_y]);
            if d.y() < 0 || (d.y() == 0 && d.x() > 0) {
                min_y = it;
            }

            d = sub(&v, &pts[max_y]);
            if d.y() > 0 || (d.y() == 0 && d.x() < 0) {
                max_y = it;
            }

            it += 1;
            if it == last + 1 {
                break;
            }
        }

        // Update the vertices defining the bounding rectangle. The rectangle with
        // the smallest rotation is selected and the supporting vertices are
        // returned in the 'rect' argument.
        let update = |w: &Point, rect: &mut [usize; 4]| -> Result<bool, BadRational> {
            let (bb, bn) = (rect[0], next(rect[0]));
            let (rr, rn) = (rect[1], next(rect[1]));
            let (tt, tn) = (rect[2], next(rect[2]));
            let (ll, ln) = (rect[3], next(rect[3]));

            let b = sub(&pts[bn], &pts[bb]);
            let r = sub(&pts[rn], &pts[rr]);
            let t = sub(&pts[tn], &pts[tt]);
            let l = sub(&pts[ln], &pts[ll]);
            let pw = perp(w);

            let dotwpb = dot(w, &b);
            let dotwpr = dot(&neg(&pw), &r);
            let dotwpt = dot(&neg(w), &t);
            let dotwpl = dot(&pw, &l);
            let dw = magnsq(w);

            let angles: [Rational; 4] = [
                Rational::from_int(dotwpb as i128).div_int(magnsq(&b) as i128)?.mul_int(dotwpb as i128),
                Rational::from_int(dotwpr as i128).div_int(magnsq(&r) as i128)?.mul_int(dotwpr as i128),
                Rational::from_int(dotwpt as i128).div_int(magnsq(&t) as i128)?.mul_int(dotwpt as i128),
                Rational::from_int(dotwpl as i128).div_int(magnsq(&l) as i128)?.mul_int(dotwpl as i128),
            ];

            // using AngleIndex = std::pair<Ratio, size_t>;
            let mut a: Vec<(Rational, usize)> = Vec::with_capacity(4);

            let (mut i, mut j) = (3usize, 0usize);
            while j < 4 {
                if rect[i] != rect[j] && angles[i].lt_int(dw as i128) {
                    let iv = (angles[i], i);
                    // std::lower_bound with `ai.first > aj.first`: the first element that is not
                    // greater than iv.
                    let pos = a.partition_point(|ai| ai.0.gt(&iv.0));
                    a.insert(pos, iv);
                }
                i = j;
                j += 1;
            }

            // The polygon is supposed to be a rectangle.
            if a.is_empty() {
                return Ok(false);
            }

            let amin = a[0].0;
            let imin = a[0].1;
            for ai in &a {
                if ai.0.eq(&amin) {
                    inc(&mut rect[ai.1]);
                }
            }

            rect.rotate_left(imin);

            Ok(true)
        };

        let mut w = Point::new(1, 0);
        let mut rect: [usize; 4] = [min_y, max_x, max_y, min_x];

        {
            let a = dot(&w, &sub(&pts[rect[1]], &pts[rect[3]]));
            let b = dot(&neg(&perp(&w)), &sub(&pts[rect[2]], &pts[rect[0]]));
            if !visitfn(&RotatedBox::new(w, a, b)) {
                return Ok(());
            }
        }

        // An edge might be examined twice in which case the algorithm terminates.
        let (mut c, count) = (0usize, last - first + 1);
        let mut edgemask: Vec<bool> = vec![false; count];

        while {
            let go = c < count;
            c += 1;
            go
        } {
            // Update the support vertices, if cannot be updated, break the cycle.
            if !update(&w, &mut rect)? {
                break;
            }

            let eidx = rect[0] - first;

            if edgemask[eidx] {
                break;
            }
            edgemask[eidx] = true;

            // get the unnormalized direction vector
            w = sub(&pts[rect[0]], &pts[prev(rect[0])]);

            let a = dot(&w, &sub(&pts[rect[1]], &pts[rect[3]]));
            let b = dot(&neg(&perp(&w)), &sub(&pts[rect[2]], &pts[rect[0]]));
            if !visitfn(&RotatedBox::new(w, a, b)) {
                break;
            }
        }

        Ok(())
    }

    /// rotcalipers.hpp:288-310 `minAreaBoundingBox<S, Unit, Ratio>(const S& sh)`.
    pub fn min_area_bounding_box(sh: &ExPolygon) -> Result<RotatedBox, BadRational> {
        let mut minbox = RotatedBox::default();
        let mut minarea = Rational::from_int(i64::MAX as i128);
        let mut err: Option<BadRational> = None;
        let minfn = |rbox: &RotatedBox| -> bool {
            match rectarea_box(rbox) {
                Ok(area) => {
                    if area.le(&minarea) {
                        minarea = area;
                        minbox = *rbox;
                    }
                    true // continue search
                }
                Err(e) => {
                    // The exception leaves the visitor and the calipers.
                    err = Some(e);
                    false
                }
            }
        };

        rotcalipers(sh, minfn)?;
        if let Some(e) = err {
            return Err(e);
        }

        Ok(minbox)
    }

    /// rotcalipers.hpp:312-315 `minAreaBoundingBoxRotation(const RawShape& sh)`.
    pub fn min_area_bounding_box_rotation(sh: &ExPolygon) -> Result<f64, BadRational> {
        Ok(min_area_bounding_box(sh)?.angle_to_x())
    }

    /// rotcalipers.hpp:326-370 `fitIntoBoxRotation<S, Unit, Ratio>(const S &shape, const _Box<TPoint<S>> &box, Radians eps = 1e-4)`.
    ///
    /// Note (as in the C++): `prev_rbox` is never updated by the visitor, so `lower_prev` compares
    /// the aspect ratio of a default box (0 / 0) and is always false.
    pub fn fit_into_box_rotation(shape: &ExPolygon, bx: &_Box, eps: f64) -> Result<f64, BadRational> {
        fit_into_box_rotation_by(shape, bx, eps, RotatedBox::angle_to_x)
    }

    /// The same with the engine's `RotatedBox::angleToX()` (rotcalipers.hpp:39-46).
    pub fn fit_into_box_rotation_by(shape: &ExPolygon, bx: &_Box, eps: f64, angle_to_x: fn(&RotatedBox) -> f64) -> Result<f64, BadRational> {
        // constexpr auto get_aspect_r = [](const auto &b) -> double { return double(b.width()) / b.height(); };
        let get_aspect_r_box = |b: &_Box| -> f64 { b.width() as f64 / b.height() as f64 };
        let get_aspect_r_rbox = |b: &RotatedBox| -> f64 { b.width() / b.height() };

        let aspect_r = get_aspect_r_box(bx);

        let prev_rbox = RotatedBox::default();
        let (mut a_from, mut a_to) = (0.0_f64, 0.0_f64);
        let visitfn = |rbox: &RotatedBox| -> bool {
            let lower_prev = get_aspect_r_rbox(&prev_rbox) < aspect_r;
            let lower_current = get_aspect_r_rbox(rbox) < aspect_r;

            if lower_prev != lower_current {
                a_from = angle_to_x(&prev_rbox);
                a_to = angle_to_x(rbox);
                return false;
            }

            true
        };

        rotcalipers(shape, visitfn)?;

        let rot_shape_bb = |r: f64| -> _Box {
            let mut s = shape.clone();
            rotate(&mut s, r);
            bounding_box(&s)
        };

        let rot_aspect_r = |r: f64| -> f64 { get_aspect_r_box(&rot_shape_bb(r)) };

        // Lets bisect the retrieved interval where the correct aspect ratio is.
        let mut ar_from = rot_aspect_r(a_from);
        let would_fit = |b: &_Box| -> bool { b.width() < bx.width() && b.height() < bx.height() };

        let mut middle = (a_from + a_to) / 2.0;
        let mut box_middle = rot_shape_bb(middle);
        while !would_fit(&box_middle) && (a_to - a_from).abs() > eps {
            let ar_middle = get_aspect_r_box(&box_middle);
            if (ar_from < aspect_r) != (ar_middle < aspect_r) {
                a_to = middle;
            } else {
                a_from = middle;
            }

            ar_from = rot_aspect_r(a_from);
            middle = (a_from + a_to) / 2.0;
            box_middle = rot_shape_bb(middle);
        }

        Ok(middle)
    }

    // ------------------------------------------------------------------------
    // nester.hpp:32-523 — template<class RawShape> class _Item (RawShape = Slic3r::ExPolygon)
    // ------------------------------------------------------------------------

    /// The `mutable` caches of `_Item` (nester.hpp:59-85).
    #[derive(Debug, Clone, Default)]
    struct ItemCache {
        tr_cache_: ExPolygon,
        tr_cache_valid_: bool,
        area_cache_: f64,
        area_cache_valid_: bool,
        inflate_cache_: ExPolygon,
        inflate_cache_valid_: bool,
        expected_infl_trans_cache_: ExPolygon,
        expected_infl_trans_valid_: bool,
        expected_infl_: Coord,
        rmt_: usize,
        lmb_: usize,
        rmt_valid_: bool,
        lmb_valid_: bool,
        bb_cache_bb: _Box,
        bb_cache_valid: bool,
    }

    /// nester.hpp:32-523 `template<class RawShape> class _Item` with `RawShape = Slic3r::ExPolygon`:
    /// the shape, its transformation, the caches and the BBS item attributes.
    ///
    /// Ported here: the constructors, the bin / priority / id accessors, `area`, the vertex
    /// accessors, `isInside` for a box and a circle, the transformation setters and getters,
    /// `transformedShape`, `rawShape`, `resetTransformation`, `boundingBox`, the reference
    /// vertices and the expected-inflation shape. Not ported: `isContourConvex` (`sl::isConvex`),
    /// `isInside` against a point or a polygon and `intersects` / `touches` (boost::geometry
    /// `within`, `intersects`, `touches`), and `toString`.
    #[derive(Debug, Clone)]
    pub struct _Item {
        // The original shape that gets encapsulated.
        sh_: ExPolygon,

        // Transformation data
        translation_: Point,
        rotation_: f64,
        inflation_: Coord,

        // Info about whether the transformations will have to take place
        has_rotation_: bool,
        has_translation_: bool,
        has_inflation_: bool,

        // BBS: true when _trypack degraded this item's bed contour to raw.
        use_raw_shape_: bool,

        cache: RefCell<ItemCache>,

        binid_: i32,
        priority_: i32,
        fixed_: bool,

        /// nester.hpp:91
        pub itemid_: i32,
        /// nester.hpp:92 extrude id to filament type
        pub extrude_id_filament_types: std::collections::BTreeMap<i32, String>,
        /// The same of OrcaSlicer and Snapmaker Orca: `std::vector<int> extrude_ids`
        pub extrude_ids: Vec<i32>,
        /// nester.hpp:93 -1 means unset. otherwise should be one of FilamentTempType ie {0,1,2}
        pub filament_temp_type: i32,
        /// nester.hpp:94
        pub height: f64,
        /// nester.hpp:95
        pub print_temp: f64,
        /// nester.hpp:96
        pub bed_temp: f64,
        /// nester.hpp:97 vitrify temperature
        pub vitrify_temp: f64,
        /// nester.hpp:98
        pub name: String,
        /// nester.hpp:100 BBS: virtual object to mark unprintable region on heatbed
        pub is_virt_object: bool,
        /// nester.hpp:101
        pub is_wipe_tower: bool,
        /// nester.hpp:102
        pub is_extrusion_cali_object: bool,
        /// nester.hpp:103
        pub has_tried_without_extrusion_cali_obj: bool,
        /// nester.hpp:104 `std::vector<std::pair<double, Coord>> allowed_rotations{{0., 0.}}; // <rotation, inflation>`
        pub allowed_rotations: Vec<(f64, Coord)>,
    }

    impl _Item {
        /// nester.hpp:137 `explicit _Item(const RawShape& sh): sh_(sh) {}` (and the move variant).
        pub fn new(sh: ExPolygon) -> Self {
            _Item {
                sh_: sh,
                translation_: Point::new(0, 0),
                rotation_: 0.0,
                inflation_: 0,
                has_rotation_: false,
                has_translation_: false,
                has_inflation_: false,
                use_raw_shape_: false,
                cache: RefCell::new(ItemCache::default()),
                binid_: BIN_ID_UNSET,
                priority_: 0,
                fixed_: false,
                itemid_: 0,
                extrude_id_filament_types: std::collections::BTreeMap::new(),
                extrude_ids: Vec::new(),
                filament_temp_type: -1,
                height: 0.0,
                print_temp: 0.0,
                bed_temp: 0.0,
                vitrify_temp: 0.0,
                name: String::new(),
                is_virt_object: false,
                is_wipe_tower: false,
                is_extrusion_cali_object: false,
                has_tried_without_extrusion_cali_obj: false,
                allowed_rotations: vec![(0.0, 0)],
            }
        }

        /// nester.hpp:153-155 `_Item(const TContour<RawShape>& contour, const THolesContainer<RawShape>& holes = {})`:
        /// `sh_(sl::create<RawShape>(contour, holes))` (geometries.hpp:174-182).
        pub fn from_contour(contour: crate::geometry::Polygon, holes: Vec<crate::geometry::Polygon>) -> Self {
            _Item::new(ExPolygon { contour, holes })
        }

        /// nester.hpp:161
        #[inline]
        pub fn is_fixed(&self) -> bool {
            self.fixed_
        }

        /// nester.hpp:162-166
        #[inline]
        pub fn mark_as_fixed_in_bin(&mut self, binid: i32) {
            self.fixed_ = binid >= 0;
            self.binid_ = binid;
        }

        /// nester.hpp:168 `void binId(int idx)`
        #[inline]
        pub fn set_bin_id(&mut self, idx: i32) {
            self.binid_ = idx;
        }

        /// nester.hpp:169 `int binId() const`
        #[inline]
        pub fn bin_id(&self) -> i32 {
            self.binid_
        }

        /// nester.hpp:171 `void priority(int p)`
        #[inline]
        pub fn set_priority(&mut self, p: i32) {
            self.priority_ = p;
        }

        /// nester.hpp:172 `int priority() const`
        #[inline]
        pub fn priority(&self) -> i32 {
            self.priority_
        }

        /// nester.hpp:174 `void itemId(int idx)`
        #[inline]
        pub fn set_item_id(&mut self, idx: i32) {
            self.itemid_ = idx;
        }

        /// nester.hpp:175 `int itemId() const`
        #[inline]
        pub fn item_id(&self) -> i32 {
            self.itemid_
        }

        /// nester.hpp:220-223 `Vertex vertex(unsigned long idx) const`: of the raw contour.
        #[inline]
        pub fn vertex(&self, idx: usize) -> Point {
            self.sh_.contour.points[idx]
        }

        /// nester.hpp:234-238 `void setVertex(unsigned long idx, const Vertex& v)`
        pub fn set_vertex(&mut self, idx: usize, v: Point) {
            self.invalidate_cache();
            self.sh_.contour.points[idx] = v;
        }

        /// nester.hpp:248-257 `double area() const`: the area of the inflated shape, cached.
        pub fn area(&self) -> f64 {
            {
                let c = self.cache.borrow();
                if c.area_cache_valid_ {
                    return c.area_cache_;
                }
            }
            let ret = area(&self.infalted_shape());
            let mut c = self.cache.borrow_mut();
            c.area_cache_ = ret;
            c.area_cache_valid_ = true;
            ret
        }

        /// nester.hpp:283-285
        #[inline]
        pub fn vertex_count(&self) -> usize {
            self.sh_.contour.points.len()
        }

        /// nester.hpp:287-289
        #[inline]
        pub fn hole_count(&self) -> usize {
            self.sh_.holes.len()
        }

        /// nester.hpp:508-511 `bool isInside(const _Box<TPoint<RawShape>>& box) const`:
        /// `sl::isInside(boundingBox(), box)`.
        pub fn is_inside_box(&self, b: &_Box) -> bool {
            is_inside_box_box(&self.bounding_box(), b)
        }

        /// nester.hpp:513-516 `bool isInside(const _Circle<TPoint<RawShape>>& circ) const`.
        pub fn is_inside_circle(&self, circ: &_Circle) -> bool {
            is_inside_shape_circle(&self.transformed_shape(), circ)
        }

        /// nester.hpp:314-317 `void translate(const Vertex& d)`
        pub fn translate(&mut self, d: &Point) {
            let t = add(&self.translation(), d);
            self.set_translation(t);
        }

        /// nester.hpp:319-322 `void rotate(const Radians& rads)`
        pub fn rotate(&mut self, rads: f64) {
            let r = self.rotation() + rads;
            self.set_rotation(r);
        }

        /// nester.hpp:324-329 `void inflation(Coord distance)`
        pub fn set_inflation(&mut self, distance: Coord) {
            self.inflation_ = distance;
            self.has_inflation_ = true;
            self.invalidate_cache();
        }

        /// nester.hpp:331-333 `Coord inflation() const`
        #[inline]
        pub fn inflation(&self) -> Coord {
            self.inflation_
        }

        /// nester.hpp:338 `void useRawShape(bool b)`
        #[inline]
        pub fn set_use_raw_shape(&mut self, b: bool) {
            self.use_raw_shape_ = b;
        }

        /// nester.hpp:339 `bool useRawShape() const`
        #[inline]
        pub fn use_raw_shape(&self) -> bool {
            self.use_raw_shape_
        }

        /// nester.hpp:344-348 `const RawShape& cacheExpectedInflTransShape(Coord expected_infl) const`
        pub fn cache_expected_infl_trans_shape(&self, expected_infl: Coord) -> ExPolygon {
            self.cache.borrow_mut().expected_infl_ = expected_infl;
            self.rebuild_expected_infl_trans_shape()
        }

        /// nester.hpp:354-357 `const RawShape& expectedInflTransShape() const`
        pub fn expected_infl_trans_shape(&self) -> ExPolygon {
            {
                let c = self.cache.borrow();
                if c.expected_infl_trans_valid_ {
                    return c.expected_infl_trans_cache_.clone();
                }
            }
            self.rebuild_expected_infl_trans_shape()
        }

        /// nester.hpp:359-362 `void inflate(Coord distance)`
        pub fn inflate(&mut self, distance: Coord) {
            let d = (self.inflation() as i32).wrapping_add(distance as i32) as Coord;
            self.set_inflation(d);
        }

        /// nester.hpp:364-367 `Radians rotation() const`
        #[inline]
        pub fn rotation(&self) -> f64 {
            self.rotation_
        }

        /// nester.hpp:369-372 `TPoint<RawShape> translation() const`
        #[inline]
        pub fn translation(&self) -> Point {
            self.translation_
        }

        /// nester.hpp:374-382 `void rotation(Radians rot)`
        pub fn set_rotation(&mut self, rot: f64) {
            if self.rotation_ != rot {
                self.rotation_ = rot;
                self.has_rotation_ = true;
                let c = self.cache.get_mut();
                c.tr_cache_valid_ = false;
                c.expected_infl_trans_valid_ = false;
                c.rmt_valid_ = false;
                c.lmb_valid_ = false;
                c.bb_cache_valid = false;
            }
        }

        /// nester.hpp:384-391 `void translation(const TPoint<RawShape>& tr)`
        pub fn set_translation(&mut self, tr: Point) {
            if self.translation_ != tr {
                self.translation_ = tr;
                self.has_translation_ = true;
                let c = self.cache.get_mut();
                c.tr_cache_valid_ = false;
                c.expected_infl_trans_valid_ = false;
                //bb_cache_.valid = false;
            }
        }

        /// nester.hpp:393-404 `const RawShape& transformedShape() const`
        pub fn transformed_shape(&self) -> ExPolygon {
            {
                let c = self.cache.borrow();
                if c.tr_cache_valid_ {
                    return c.tr_cache_.clone();
                }
            }

            let mut cpy = self.infalted_shape();
            if self.has_rotation_ {
                rotate(&mut cpy, self.rotation_);
            }
            if self.has_translation_ {
                translate(&mut cpy, &self.translation_);
            }
            let mut c = self.cache.borrow_mut();
            c.tr_cache_ = cpy.clone();
            c.tr_cache_valid_ = true;
            c.rmt_valid_ = false;
            c.lmb_valid_ = false;

            cpy
        }

        /// nester.hpp:411-414 `const RawShape& rawShape() const`
        #[inline]
        pub fn raw_shape(&self) -> &ExPolygon {
            &self.sh_
        }

        /// nester.hpp:416-420 `void resetTransformation()`
        pub fn reset_transformation(&mut self) {
            self.has_translation_ = false;
            self.has_rotation_ = false;
            self.has_inflation_ = false;
            self.invalidate_cache();
        }

        /// nester.hpp:422-437 `Box boundingBox() const`: the cached box of the inflated (and
        /// rotated) shape, shifted by the translation.
        pub fn bounding_box(&self) -> _Box {
            let valid = self.cache.borrow().bb_cache_valid;
            if !valid {
                let bb = if !self.has_rotation_ {
                    bounding_box(&self.infalted_shape())
                } else {
                    // TODO make sure this works
                    let mut rotsh = self.infalted_shape();
                    rotate(&mut rotsh, self.rotation_);
                    bounding_box(&rotsh)
                };
                let mut c = self.cache.borrow_mut();
                c.bb_cache_bb = bb;
                c.bb_cache_valid = true;
            }

            let c = self.cache.borrow();
            let (bb, tr) = (&c.bb_cache_bb, &self.translation_);
            _Box::new(add(&bb.min_corner(), tr), add(&bb.max_corner(), tr))
        }

        /// nester.hpp:439-441 `Vertex referenceVertex() const`
        #[inline]
        pub fn reference_vertex(&self) -> Point {
            self.rightmost_top_vertex()
        }

        /// nester.hpp:443-450 `Vertex rightmostTopVertex() const`: `std::max_element` with `vsort`
        /// (the first of equal maxima).
        pub fn rightmost_top_vertex(&self) -> Point {
            let need = {
                let c = self.cache.borrow();
                !c.rmt_valid_ || !c.tr_cache_valid_
            };
            let tsh = self.transformed_shape();
            if need {
                // find max x and max y vertex
                let pts = &tsh.contour.points;
                let mut largest = 0usize;
                for i in 1..pts.len() {
                    if Self::vsort(&pts[largest], &pts[i]) {
                        largest = i;
                    }
                }
                let mut c = self.cache.borrow_mut();
                c.rmt_ = largest;
                c.rmt_valid_ = true;
            }
            tsh.contour.points[self.cache.borrow().rmt_]
        }

        /// nester.hpp:452-459 `Vertex leftmostBottomVertex() const`: `std::min_element` with `vsort`
        /// (the first of equal minima).
        pub fn leftmost_bottom_vertex(&self) -> Point {
            let need = {
                let c = self.cache.borrow();
                !c.lmb_valid_ || !c.tr_cache_valid_
            };
            let tsh = self.transformed_shape();
            if need {
                // find min x and min y vertex
                let pts = &tsh.contour.points;
                let mut smallest = 0usize;
                for i in 1..pts.len() {
                    if Self::vsort(&pts[i], &pts[smallest]) {
                        smallest = i;
                    }
                }
                let mut c = self.cache.borrow_mut();
                c.lmb_ = smallest;
                c.lmb_valid_ = true;
            }
            tsh.contour.points[self.cache.borrow().lmb_]
        }

        /// nester.hpp:477-485 `const RawShape& rebuildExpectedInflTransShape() const`
        fn rebuild_expected_infl_trans_shape(&self) -> ExPolygon {
            let mut cpy = self.sh_.clone();
            let expected_infl = self.cache.borrow().expected_infl_;
            if expected_infl > 0 {
                offset(&mut cpy, expected_infl);
            }
            if self.has_rotation_ {
                rotate(&mut cpy, self.rotation_);
            }
            if self.has_translation_ {
                translate(&mut cpy, &self.translation_);
            }
            let mut c = self.cache.borrow_mut();
            c.expected_infl_trans_cache_ = cpy.clone();
            c.expected_infl_trans_valid_ = true;
            cpy
        }

        /// nester.hpp:487-497 `const RawShape& infaltedShape() const`
        fn infalted_shape(&self) -> ExPolygon {
            if self.has_inflation_ {
                {
                    let c = self.cache.borrow();
                    if c.inflate_cache_valid_ {
                        return c.inflate_cache_.clone();
                    }
                }

                let mut inflated = self.sh_.clone();
                offset(&mut inflated, self.inflation_);
                let mut c = self.cache.borrow_mut();
                c.inflate_cache_ = inflated.clone();
                c.inflate_cache_valid_ = true;
                return inflated;
            }
            self.sh_.clone()
        }

        /// nester.hpp:499-508 `void invalidateCache() const`
        fn invalidate_cache(&self) {
            let mut c = self.cache.borrow_mut();
            c.tr_cache_valid_ = false;
            c.expected_infl_trans_valid_ = false;
            c.lmb_valid_ = false;
            c.rmt_valid_ = false;
            c.area_cache_valid_ = false;
            c.inflate_cache_valid_ = false;
            c.bb_cache_valid = false;
        }

        /// nester.hpp:510-515 `static bool vsort(const Vertex& v1, const Vertex& v2)`
        fn vsort(v1: &Point, v2: &Point) -> bool {
            let (x1, x2) = (v1.x(), v2.x());
            let (y1, y2) = (v1.y(), v2.y());
            if y1 == y2 {
                x1 < x2
            } else {
                y1 < y2
            }
        }
    }

    // ------------------------------------------------------------------------
    // placers/nfpplacer.hpp:29-142 — template<class RawShape> struct NfpPConfig
    // ------------------------------------------------------------------------

    /// nfpplacer.hpp:34-43 `enum class Alignment`
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum NfpPConfigAlignment {
        Center,
        BottomLeft,
        BottomRight,
        TopLeft,
        TopRight,
        /// Warning: parts may end up outside the bin with the default object function.
        DontAlign,
        UserDefined,
    }

    /// nfpplacer.hpp:29-142 `template<class RawShape> struct NfpPConfig` with `RawShape = ExPolygon`.
    ///
    /// The callbacks take the item groups (`std::vector<std::reference_wrapper<_Item>>`) as slices of
    /// item references. `m_excluded_items` (an item group the placer fills) is not carried: nothing
    /// ported here reads or writes it.
    #[derive(Clone)]
    pub struct NfpPConfig {
        /// Which angles to try out for better results.
        pub rotations: Vec<f64>,
        /// Where to align the resulting packed pile.
        pub alignment: NfpPConfigAlignment,
        /// Where to start putting objects in the bin.
        pub starting_point: NfpPConfigAlignment,
        /// nfpplacer.hpp:54
        pub best_object_pos: Point,
        /// scaled bed shrink in x and y direction
        pub bed_shrink: Point,
        /// nfpplacer.hpp:76 the fitting function of the placement optimization.
        pub object_function: Option<Rc<dyn Fn(&_Item, &[&_Item]) -> f64>>,
        /// nfpplacer.hpp:83 `float accuracy = 0.65f;`
        pub accuracy: f32,
        /// nfpplacer.hpp:92
        pub explore_holes: bool,
        /// nfpplacer.hpp:97
        pub parallel: bool,
        /// nfpplacer.hpp:99
        pub save_svg: bool,
        /// nfpplacer.hpp:123-126 (merged pile, packed items, remaining items)
        pub before_packing: Option<Rc<dyn Fn(&[ExPolygon], &[&_Item], &[&_Item])>>,
        /// nfpplacer.hpp:128
        pub on_preload: Option<Rc<dyn Fn(&[&_Item], &mut NfpPConfig)>>,
        /// nfpplacer.hpp:131 BBS: sort function for selector
        pub sortfunc: Option<Rc<dyn Fn(&_Item, &_Item) -> bool>>,
        /// nfpplacer.hpp:133
        pub progress_func: Option<Rc<dyn Fn(&str)>>,
        /// nfpplacer.hpp:136 BBS: excluded region for V4 bed
        pub m_excluded_regions: Vec<_Item>,
        /// nfpplacer.hpp:138
        pub m_nonprefered_regions: Vec<_Item>,
    }

    impl Default for NfpPConfig {
        /// nfpplacer.hpp:140-141 `NfpPConfig(): rotations({0.0, Pi/2.0, Pi, 3*Pi/2}),
        /// alignment(Alignment::CENTER), starting_point(Alignment::CENTER) {}`
        fn default() -> Self {
            NfpPConfig {
                rotations: vec![0.0, PI / 2.0, PI, 3.0 * PI / 2.0],
                alignment: NfpPConfigAlignment::Center,
                starting_point: NfpPConfigAlignment::Center,
                best_object_pos: Point::new(0, 0),
                bed_shrink: Point::new(0, 0),
                object_function: None,
                accuracy: 0.65,
                explore_holes: false,
                parallel: true,
                save_svg: false,
                before_packing: None,
                on_preload: None,
                sortfunc: None,
                progress_func: None,
                m_excluded_regions: Vec::new(),
                m_nonprefered_regions: Vec::new(),
            }
        }
    }
}

// ============================================================================
// Arrange.hpp:107-185 — struct ArrangeParams
// ============================================================================

/// Arrange.hpp:107-185 `struct ArrangeParams`.
#[derive(Clone)]
pub struct ArrangeParams {
    /// The minimum distance which is allowed for any
    /// pair of items on the print bed in any direction.
    pub min_obj_distance: Coord,

    /// Optional lower bound for per-item inflation when min_obj_distance == 0.
    /// 0 means disabled (legacy behavior).
    pub min_inflation_floor: Coord,

    /// The accuracy of optimization.
    /// Goes from 0.0 to 1.0 and scales performance as well
    pub accuracy: f32,

    /// Allow parallel execution.
    pub parallel: bool,

    /// Arrange.hpp:128
    pub allow_rotations: bool,

    /// Arrange.hpp:130
    pub do_final_align: bool,

    //BBS: add specific arrange params
    /// Arrange.hpp:133
    pub allow_multi_materials_on_same_plate: bool,
    /// Arrange.hpp:134
    pub avoid_extrusion_cali_region: bool,
    /// Arrange.hpp:135
    pub is_seq_print: bool,
    /// Arrange.hpp:136
    pub align_to_y_axis: bool,
    /// Arrange.hpp:137
    pub save_svg: bool,
    /// Arrange.hpp:138
    pub plate_has_tree_support: bool,
    /// Arrange.hpp:139
    pub brim_max: f64,
    /// Arrange.hpp:140
    pub bed_shrink_x: f32,
    /// Arrange.hpp:141
    pub bed_shrink_y: f32,
    /// Arrange.hpp:142
    pub brim_skirt_distance: f32,
    /// Arrange.hpp:143
    pub clearance_height_to_rod: f32,
    /// Arrange.hpp:144
    pub clearance_height_to_lid: f32,
    /// Arrange.hpp:145
    pub cleareance_radius: f32,
    /// Arrange.hpp:146
    pub nozzle_height: f32,
    /// Arrange.hpp:147 `float printable_height = 256.0;`
    pub printable_height: f32,
    /// Arrange.hpp:148 `Vec2d align_center{ 0.5,0.5 };`
    pub align_center: crate::geometry::Vec2d,

    /// regions cant't be used
    pub excluded_regions: ArrangePolygons,
    /// regions can be used but not prefered
    pub nonprefered_regions: ArrangePolygons,

    /// Progress indicator callback called when an object gets packed.
    /// The unsigned argument is the number of items remaining to pack.
    pub progressind: Option<Rc<dyn Fn(u32, &str)>>,

    /// Arrange.hpp:159
    pub on_packed: Option<Rc<dyn Fn(&ArrangePolygon)>>,

    /// A predicate returning true if abort is needed.
    pub stopcondition: Option<Rc<dyn Fn() -> bool>>,
}

impl Default for ArrangeParams {
    /// Arrange.hpp:164 `ArrangeParams() = default;` with the member initializers.
    fn default() -> Self {
        ArrangeParams {
            min_obj_distance: 0,
            min_inflation_floor: 0,
            accuracy: 1.0,
            parallel: true,
            allow_rotations: false,
            do_final_align: true,
            allow_multi_materials_on_same_plate: true,
            avoid_extrusion_cali_region: true,
            is_seq_print: false,
            align_to_y_axis: false,
            save_svg: false,
            plate_has_tree_support: false,
            brim_max: 0.0,
            bed_shrink_x: 0.0,
            bed_shrink_y: 0.0,
            brim_skirt_distance: 0.0,
            clearance_height_to_rod: 0.0,
            clearance_height_to_lid: 0.0,
            cleareance_radius: 0.0,
            nozzle_height: 0.0,
            printable_height: 256.0,
            align_center: crate::geometry::Vec2d::new(0.5, 0.5),
            excluded_regions: Vec::new(),
            nonprefered_regions: Vec::new(),
            // Arrange.hpp:154-156
            progressind: Some(Rc::new(|st: u32, str: &str| {
                log::debug!("st={}, {}", st, str);
            })),
            on_packed: None,
            stopcondition: None,
        }
    }
}

impl ArrangeParams {
    /// Arrange.hpp:165 `explicit ArrangeParams(coord_t md) : min_obj_distance(md) {}`
    pub fn with_min_obj_distance(md: Coord) -> Self {
        ArrangeParams { min_obj_distance: md, ..ArrangeParams::default() }
    }

    /// Arrange.hpp:166-184 `std::string to_json() const`: `std::to_string` of each value (a bool
    /// as the int it promotes to, a float as `%f`); the string is left open after the last comma,
    /// as the C++ leaves it.
    pub fn to_json(&self) -> String {
        let b = |v: bool| if v { "1" } else { "0" };
        let f = |v: f32| format!("{:.6}", v as f64);
        let mut ret = String::from("{");
        ret += &format!("\"min_obj_distance\":{},", self.min_obj_distance as i32);
        ret += &format!("\"accuracy\":{},", f(self.accuracy));
        ret += &format!("\"parallel\":{},", b(self.parallel));
        ret += &format!("\"allow_rotations\":{},", b(self.allow_rotations));
        ret += &format!("\"do_final_align\":{},", b(self.do_final_align));
        ret += &format!("\"allow_multi_materials_on_same_plate\":{},", b(self.allow_multi_materials_on_same_plate));
        ret += &format!("\"avoid_extrusion_cali_region\":{},", b(self.avoid_extrusion_cali_region));
        ret += &format!("\"is_seq_print\":{},", b(self.is_seq_print));
        ret += &format!("\"bed_shrink_x\":{},", f(self.bed_shrink_x));
        ret += &format!("\"bed_shrink_y\":{},", f(self.bed_shrink_y));
        ret += &format!("\"brim_skirt_distance\":{},", f(self.brim_skirt_distance));
        ret += &format!("\"clearance_height_to_rod\":{},", f(self.clearance_height_to_rod));
        ret += &format!("\"clearance_height_to_lid\":{},", f(self.clearance_height_to_lid));
        ret += &format!("\"cleareance_radius\":{},", f(self.cleareance_radius));
        ret += &format!("\"printable_height\":{},", f(self.printable_height));
        ret
    }
}

// ============================================================================
// PrintConfig.cpp:11558-11658 — the skirt distance the arrange reserves
// ============================================================================

/// PrintConfig.cpp:11558-11658: `has_skirt`, `skirt_expansion_params`,
/// `skirt_nozzle_diameter_for_filament`, `skirt_flow_from_config` and the three
/// `get_real_skirt_dist` overloads, which `update_arrange_params` calls
/// (Arrange.cpp:97). They are PrintConfig.cpp functions; the crate's `print_config.rs` does not
/// carry them, so they are ported here, beside their only caller.
pub mod print_config_skirt {
    //! The skirt helpers of PrintConfig.cpp (11558-11674) as this file has called them; since R947 they call the
    //! paired port in print_config.rs (`config_def`), verified against the pin and bit-equal to the copy that was
    //! here (tests/print_config_skirt_native_parity.rs, `arrange_copy_of_the_skirt_helpers_matches`).
    use crate::config::ConfigOptionResolver;
    use crate::flow::Flow;
    use crate::print_config::config_def as pc;

    /// PrintConfig.cpp:11558-11565 `bool has_skirt(const ConfigBase& cfg)`
    pub fn has_skirt(cfg: &(impl ConfigOptionResolver + ?Sized)) -> bool {
        pc::has_skirt(cfg)
    }

    /// PrintConfig.cpp:11566-11588 `static bool skirt_expansion_params(const ConfigBase &cfg, int &skirt_loops, float &skirt_distance)`
    pub fn skirt_expansion_params(
        cfg: &(impl ConfigOptionResolver + ?Sized),
        skirt_loops: &mut i32,
        skirt_distance: &mut f32,
    ) -> bool {
        pc::skirt_expansion_params(cfg, skirt_loops, skirt_distance)
    }

    /// PrintConfig.cpp:11590-11613 `static float skirt_nozzle_diameter_for_filament(const ConfigBase &cfg, unsigned int filament_id)`
    pub fn skirt_nozzle_diameter_for_filament(cfg: &(impl ConfigOptionResolver + ?Sized), filament_id: u32) -> f32 {
        pc::skirt_nozzle_diameter_for_filament(cfg, filament_id)
    }

    /// PrintConfig.cpp:11615-11635 `static Flow skirt_flow_from_config(const ConfigBase &cfg, unsigned int filament_id)`
    pub fn skirt_flow_from_config(cfg: &(impl ConfigOptionResolver + ?Sized), filament_id: u32) -> Flow {
        pc::skirt_flow_from_config(cfg, filament_id)
    }

    /// PrintConfig.cpp:11637-11647 `float get_real_skirt_dist(const ConfigBase& cfg, const Flow &flow)`
    pub fn get_real_skirt_dist(cfg: &(impl ConfigOptionResolver + ?Sized), flow: &Flow) -> f32 {
        pc::get_real_skirt_dist(cfg, flow)
    }

    /// The overloads of `get_real_skirt_dist` past the first.
    pub mod overloads {
        use super::*;

        /// PrintConfig.cpp:11649-11669 `float get_real_skirt_dist(const ConfigBase& cfg, const std::vector<unsigned int> &filament_ids)`
        pub fn get_real_skirt_dist(cfg: &(impl ConfigOptionResolver + ?Sized), filament_ids: &[u32]) -> f32 {
            pc::get_real_skirt_dist_overloads::get_real_skirt_dist(cfg, filament_ids)
        }

        /// The third overload.
        pub mod no_filaments {
            use super::super::*;

            /// PrintConfig.cpp:11671-11674 `float get_real_skirt_dist(const ConfigBase& cfg)`
            pub fn get_real_skirt_dist(cfg: &(impl ConfigOptionResolver + ?Sized)) -> f32 {
                pc::get_real_skirt_dist_overloads::no_filaments::get_real_skirt_dist(cfg)
            }
        }
    }
}

// ============================================================================
// Arrange.cpp:81-82 — constants
// ============================================================================

// Arrange.cpp:81  const double BIG_ITEM_TRESHOLD = 0.02;
// A coefficient used in separating bigger items and smaller items.
pub const BIG_ITEM_TRESHOLD: f64 = 0.02;

// Arrange.cpp:82  #define VITRIFY_TEMP_DIFF_THRSH 15
// bed temp can be higher than vitrify temp, but not higher than this thresh
pub const VITRIFY_TEMP_DIFF_THRSH: i32 = 15;

/// Print.hpp:45 `#define MAX_OUTER_NOZZLE_RADIUS 4`
const MAX_OUTER_NOZZLE_RADIUS: i32 = 4;

// ============================================================================
// Arrange.cpp:84-196 — arrange parameters from the print config
// ============================================================================

/// Arrange.cpp:84-121 `void update_arrange_params(ArrangeParams& params, const DynamicPrintConfig & print_cfg, const ArrangePolygons& selected)`
pub fn update_arrange_params(params: &mut ArrangeParams, print_cfg: &DynamicPrintConfig, selected: &ArrangePolygons) {
    // Note: skirt_distance is now defined between outermost brim and skirt, not the object and skirt.
    // So we can't do max but do adding instead.
    // Feed the filaments of the arranged items into the estimation so that it follows the same
    // "widest spacing wins" rule as Print::skirt_flow(), which drives both the real skirt and the
    // sequential print collision check.
    let mut used_filaments: Vec<u32> = Vec::new();
    for ap in selected {
        for (first, _) in &ap.extrude_id_filament_types {
            if *first > 0 {
                used_filaments.push(*first as u32);
            }
        }
    }
    // sort_remove_duplicates(used_filaments)
    used_filaments.sort();
    used_filaments.dedup();
    params.brim_skirt_distance = print_config_skirt::overloads::get_real_skirt_dist(print_cfg, &used_filaments);
    params.bed_shrink_x += params.brim_skirt_distance;
    params.bed_shrink_y += params.brim_skirt_distance;
    if params.is_seq_print {
        // set obj distance for auto seq_print
        let nozzle_height = params.nozzle_height;
        let all_objects_are_short = selected.iter().all(|ap| ap.height < nozzle_height as f64);
        if all_objects_are_short {
            params.min_obj_distance = params.min_obj_distance.max(scaled_f64(MAX_OUTER_NOZZLE_RADIUS as f64 + 0.001));
        } else {
            // +0.001mm to avoid clearance check fail due to rounding error
            params.min_obj_distance = params.min_obj_distance.max(scaled_f64(params.cleareance_radius as f64 + 0.001));
        }

        // Add per-object skirt expansion on top of clearance-based distance.
        let skirt_extra: f32 = params.brim_skirt_distance;
        if skirt_extra > 0.0 {
            // Two constraints:
            //   1) print-head clearance when nozzle is at skirt edge: gap >= clearance + skirt_extra
            //   2) prevent skirt line overlap on the bed:             gap >= 2 * skirt_extra
            // Ensuring base >= skirt_extra before adding it satisfies both:
            //   result = max(clearance, skirt_extra) + skirt_extra
            params.min_obj_distance = params.min_obj_distance.max(scaled_f64(skirt_extra as f64 + 0.001));
            params.min_obj_distance =
                (params.min_obj_distance as i32).wrapping_add(scaled_f64(skirt_extra as f64 + 0.001) as i32) as Coord;
        }
    }
}

/// Arrange.cpp:123-145 `void update_selected_items_inflation(ArrangePolygons& selected, const DynamicPrintConfig & print_cfg, ArrangeParams& params)`
pub fn update_selected_items_inflation(selected: &mut ArrangePolygons, print_cfg: &DynamicPrintConfig, params: &mut ArrangeParams) {
    // do not inflate brim_width. Objects are allowed to have overlapped brim.
    let bedpts: Points = get_shrink_bedpts(print_cfg, params);
    let _bedbb: BoundingBox = BoundingBox::from_points(&Polygon::from_points(bedpts).points);
    params.brim_max = 0.0;
    params.plate_has_tree_support = false;
    for ap in selected.iter() {
        params.brim_max = params.brim_max.max(ap.brim_width);
        if ap.has_tree_support {
            params.plate_has_tree_support = true;
        }
    }
    for ap in selected.iter_mut() {
        // 1. if user input a distance, use it
        // 2. if there is an object with tree support, all objects use the max tree branch radius (brim_max=branch diameter)
        // 3. otherwise, use each object's own brim width
        ap.inflation = if params.min_obj_distance != 0 {
            ((params.min_obj_distance as i32) / 2) as Coord
        } else if params.plate_has_tree_support {
            scaled_f64(params.brim_max / 2.0)
        } else {
            scaled_f64(ap.brim_width)
        };
        // STUDIO: callers may ask for a minimum visible gap through params.min_inflation_floor;
        // only in the automatic case (no explicit min_obj_distance). 0 = off.
        if params.min_obj_distance == 0 && params.min_inflation_floor > 0 {
            ap.inflation = ap.inflation.max(params.min_inflation_floor);
        }
    }
    params.brim_skirt_distance = params.brim_skirt_distance.max(params.brim_max as f32);
}

/// Arrange.cpp:147-168 `void update_unselected_items_inflation(ArrangePolygons& unselected, const DynamicPrintConfig & print_cfg, const ArrangeParams& params)`
pub fn update_unselected_items_inflation(
    unselected: &mut ArrangePolygons,
    _print_cfg: &DynamicPrintConfig,
    params: &ArrangeParams,
) {
    let mut exclusion_gap: Coord = scale_(1.0f32 as f64) as i32 as Coord;
    if params.is_seq_print {
        // bed_shrink_x is typically (-params.min_obj_distance / 2+5) for seq_print
        // +1mm gap so the exclusion region is not too close
        exclusion_gap = exclusion_gap.max(
            ((params.min_obj_distance as i32) / 2).wrapping_add(scaled_f32(params.bed_shrink_x + 1.0f32) as i32) as Coord,
        );
        // dont forget to move the excluded region
        for region in unselected.iter_mut() {
            if region.is_virt_object {
                // ExPolygon::translate(double x, double y): Point(coord_t(x), coord_t(y))
                region.poly.translate(Point::new(
                    scaled_f32(params.bed_shrink_x + 1.0f32),
                    scaled_f32(params.bed_shrink_y + 1.0f32),
                ));
            }
        }
    }
    // For occlusion regions, inflation should be larger to prevent generating brim on them.
    // However, extrusion cali regions are exceptional, since we can allow brim overlaps them.
    for ap in unselected.iter_mut() {
        ap.inflation = if !ap.is_virt_object {
            if params.min_obj_distance == 0 {
                scaled_f64(ap.brim_width)
            } else {
                ((params.min_obj_distance as i32) / 2) as Coord
            }
        } else if ap.is_wipe_tower && params.plate_has_tree_support {
            scaled_f64(params.brim_max / 2.0)
        } else if ap.is_extrusion_cali_object {
            0
        } else {
            exclusion_gap
        };
    }
}

/// Arrange.cpp:170-196 `Points get_shrink_bedpts(const DynamicPrintConfig & print_cfg, const ArrangeParams& params)`:
/// it will be accurate after call update_params.
pub fn get_shrink_bedpts(print_cfg: &DynamicPrintConfig, params: &ArrangeParams) -> Points {
    // PrintConfig.hpp:2062 `get_bed_shape(const DynamicPrintConfig &cfg, bool use_share = true)`
    let mut bedpts: Points = get_bed_shape(print_cfg, true);
    // shrink bed by moving to center by dist
    let shrink_fun = |bedpts: &mut Points, dist: f64, direction: usize| {
        // #define SGN(x) ((x) >= 0 ? 1 : -1)
        let sgn = |x: i32| -> i32 {
            if x >= 0 {
                1
            } else {
                -1
            }
        };
        let bb = BoundingBox::from_points(bedpts);
        // BoundingBox.cpp:232-235 `(this->min + this->max) / 2`, int32 vector arithmetic
        let center = [
            ((bb.min.x as i32).wrapping_add(bb.max.x as i32) / 2),
            ((bb.min.y as i32).wrapping_add(bb.max.y as i32) / 2),
        ];
        for pt in bedpts.iter_mut() {
            let c = if direction == 0 { pt.x as i32 } else { pt.y as i32 };
            // pt[direction] += dist * SGN(center[direction] - pt[direction]);
            let v = dist.mul_add(sgn(center[direction].wrapping_sub(c)) as f64, c as f64) as i32 as Coord;
            if direction == 0 {
                pt.x = v;
            } else {
                pt.y = v;
            }
        }
    };

    let mut params_copy = params.clone();
    if params.is_seq_print {
        // for sequential print, we need to inflate the bed because cleareance_radius is so large
        params_copy.bed_shrink_x =
            (params_copy.bed_shrink_x as f64 - unscale_(((params_copy.min_obj_distance as i32) / 2) as f64)) as f32;
        params_copy.bed_shrink_y =
            (params_copy.bed_shrink_y as f64 - unscale_(((params_copy.min_obj_distance as i32) / 2) as f64)) as f32;
    } else {
        // for non-seq print, we need to shrink the bed so the first layer of support won't exceed the bed
        params_copy.bed_shrink_x = params_copy.bed_shrink_x.max(params_copy.brim_skirt_distance / 2.0);
        params_copy.bed_shrink_y = params_copy.bed_shrink_y.max(params_copy.brim_skirt_distance / 2.0);
    }
    shrink_fun(&mut bedpts, scaled_f32(params_copy.bed_shrink_x) as f64, 0);
    shrink_fun(&mut bedpts, scaled_f32(params_copy.bed_shrink_y) as f64, 1);
    bedpts
}

// ============================================================================
// Arrange.cpp:198-283 — placer configuration and the overfit penalties
// ============================================================================

/// Arrange.cpp:198-246 `template<class PConf> void fill_config(PConf& pcfg, const ArrangeParams &params)`:
/// Fill in the placer algorithm configuration with values carefully chosen for Slic3r.
pub fn fill_config(pcfg: &mut libnest2d::NfpPConfig, params: &ArrangeParams) {
    if params.is_seq_print {
        // Start placing the items from the center of the print bed
        pcfg.starting_point = NfpPConfigAlignment::BottomLeft;
    } else {
        // Start placing the items from the center of the print bed
        pcfg.starting_point = NfpPConfigAlignment::TopRight;
    }

    if params.do_final_align {
        // Align the arranged pile into the center of the bin
        pcfg.alignment = NfpPConfigAlignment::Center;
    } else {
        pcfg.alignment = NfpPConfigAlignment::DontAlign;
    }

    // Try 4 angles (45 degree step) and find the one with min cost
    let pi = std::f64::consts::PI;
    if params.allow_rotations {
        pcfg.rotations = vec![0.0, pi / 4.0, pi / 2.0, 3.0 * pi / 4.0];
    } else {
        pcfg.rotations = vec![0.0];
    }

    // Point(double x, double y): coord_t(lrint(x)), coord_t(lrint(y)) (Point.hpp:179)
    pcfg.bed_shrink = Point::new(
        scale_(params.bed_shrink_x as f64).round_ties_even() as i32 as Coord,
        scale_(params.bed_shrink_y as f64).round_ties_even() as i32 as Coord,
    );

    // The accuracy of optimization.
    // Goes from 0.0 to 1.0 and scales performance as well
    pcfg.accuracy = params.accuracy;

    // Allow parallel execution.
    pcfg.parallel = params.parallel;
    pcfg.save_svg = params.save_svg;

    // BBS: excluded regions in BBS bed
    for poly in &params.excluded_regions {
        process_arrangeable(poly, &mut pcfg.m_excluded_regions);
    }
    // BBS: nonprefered regions in BBS bed
    for poly in &params.nonprefered_regions {
        process_arrangeable(poly, &mut pcfg.m_nonprefered_regions);
    }
    for itm in pcfg.m_excluded_regions.iter_mut() {
        itm.mark_as_fixed_in_bin(0);
        itm.inflate(scaled_f64(-2.0 * EPSILON));
    }
}

/// Arrange.cpp:248-258 `static double fixed_overfit(const std::tuple<double, Box>& result, const Box &binbb)`:
/// Apply penalty to object function result. This is used only when alignment after arrange is
/// explicitly disabled (PConfig::Alignment::DONT_ALIGN). Also, this will only work well for Box
/// shaped beds. (The penalty itself is commented out in the C++: the score is returned as is.)
pub fn fixed_overfit(result: &(f64, _Box), _binbb: &_Box) -> f64 {
    let score = result.0;
    //Box pilebb  = std::get<1>(result);
    //Box fullbb  = sl::boundingBox(pilebb, binbb);
    //auto diff = double(fullbb.area()) - binbb.area();
    //if(diff > 0) score += diff;

    score
}

/// Arrange.cpp:260-283 `static double fixed_overfit_topright_sliding(const std::tuple<double, Box> &result, const Box &binbb, const std::vector<Box> &excluded_boxes)`:
/// useful for arranging big circle objects.
pub fn fixed_overfit_topright_sliding(result: &(f64, _Box), binbb: &_Box, excluded_boxes: &[_Box]) -> f64 {
    let mut score = result.0;
    let mut pilebb = result.1;

    let shift_x = (binbb.max_corner().x() as i32).wrapping_sub(pilebb.max_corner().x() as i32);
    let shift_y = (binbb.max_corner().y() as i32).wrapping_sub(pilebb.max_corner().y() as i32);
    let shift_x = 0.max(shift_x); // do not allow left shift
    let shift_y = 0.max(shift_y); // do not allow bottom shift
    {
        let m = pilebb.min_corner_mut();
        *m = Point::new((m.x as i32).wrapping_add(shift_x) as Coord, (m.y as i32).wrapping_add(shift_y) as Coord);
    }
    {
        let m = pilebb.max_corner_mut();
        *m = Point::new((m.x as i32).wrapping_add(shift_x) as Coord, (m.y as i32).wrapping_add(shift_y) as Coord);
    }

    let fullbb = libnest2d::bounding_box_of_boxes(&pilebb, binbb);
    let diff = fullbb.area() as f64 - binbb.area() as f64;
    if diff > 0.0 {
        score += diff;
    }

    // excluded regions and nonprefered regions should not intersect the translated pilebb
    for bb in excluded_boxes {
        let area_ = pilebb.intersection(*bb).area();
        if area_ > 0 {
            score += area_ as f64;
        }
    }

    score
}

// ============================================================================
// Arrange.cpp:883-914 — item filtering and rotations
// ============================================================================

/// The bins `remove_large_items` is written for: `sl::isInside(shape, bin)` for a box
/// (geometry_traits.hpp:1184-1189) and a circle (geometry_traits.hpp:1149-1156). A polygon bin
/// (`boost::geometry::within`, boost_alg.hpp:378-382) is not ported.
pub trait NestBinInside {
    /// `sl::isInside(sh, bin)`
    fn is_inside_bin(&self, sh: &ExPolygon) -> bool;
}

impl NestBinInside for _Box {
    fn is_inside_bin(&self, sh: &ExPolygon) -> bool {
        libnest2d::is_inside_shape_box(sh, self)
    }
}

impl NestBinInside for _Circle {
    fn is_inside_bin(&self, sh: &ExPolygon) -> bool {
        libnest2d::is_inside_shape_circle(sh, self)
    }
}

/// Arrange.cpp:883-894 `template<class Bin> void remove_large_items(std::vector<Item> &items, Bin &&bin)`
pub fn remove_large_items<B: NestBinInside>(items: &mut Vec<_Item>, bin: &B) {
    let mut it = 0usize;
    while it != items.len() {
        //BBS: skip virtual object
        if !items[it].is_virt_object && !bin.is_inside_bin(&items[it].transformed_shape()) {
            items.remove(it);
        } else {
            it += 1;
        }
    }
}

/// Arrange.cpp:896-908 `template<class S> Radians min_area_boundingbox_rotation(const S &sh)`:
/// the calipers' minimum-area box angle, 0 when the rational arithmetic throws (min_area_boundingbox_rotation
/// may throw exception of dividing 0 if the object is already perfectly aligned to X).
pub fn min_area_boundingbox_rotation(sh: &ExPolygon) -> f64 {
    match libnest2d::min_area_bounding_box(sh) {
        Ok(rbox) => rbox.angle_to_x(),
        Err(e) => {
            log::error!("arranging min_area_boundingbox_rotation fails, msg={}", e);
            0.0
        }
    }
}

/// Arrange.cpp:910-914 `template<class S> Radians fit_into_box_rotation(const S &sh, const _Box<TPoint<S>> &box)`:
/// `fitIntoBoxRotation<S, TCompute<S>, boost::rational<LargeInt>>(sh, box)` with the default
/// `eps = 1e-4`. The C++ lets boost's `bad_rational` escape; it is the `Err` here.
pub fn fit_into_box_rotation(sh: &ExPolygon, bx: &_Box) -> Result<f64, libnest2d::BadRational> {
    libnest2d::fit_into_box_rotation(sh, bx, 1e-4)
}

// ============================================================================
// Arrange.cpp:1101-1104 — to_nestbin
// ============================================================================

/// Arrange.cpp:1101-1104 `to_nestbin`: the libnest2d bin of each bed type, one overload per bed.
pub trait ToNestbin {
    /// The libnest2d bin type.
    type Bin;
    /// `to_nestbin(bed)`
    fn to_nestbin(&self) -> Self::Bin;
}

impl ToNestbin for BoundingBox {
    type Bin = _Box;
    /// Arrange.cpp:1101 `inline Box to_nestbin(const BoundingBox &bb) { return Box{{bb.min(X), bb.min(Y)}, {bb.max(X), bb.max(Y)}};}`
    fn to_nestbin(&self) -> _Box {
        _Box::new(Point::new(self.min.x, self.min.y), Point::new(self.max.x, self.max.y))
    }
}

impl ToNestbin for CircleBed {
    type Bin = _Circle;
    /// Arrange.cpp:1102 `inline Circle to_nestbin(const CircleBed &c) { return Circle({c.center()(0), c.center()(1)}, c.radius()); }`
    fn to_nestbin(&self) -> _Circle {
        _Circle::new(Point::new(self.center().x, self.center().y), self.radius())
    }
}

impl ToNestbin for Polygon {
    type Bin = ExPolygon;
    /// Arrange.cpp:1103 `inline ExPolygon to_nestbin(const Polygon &p) { return ExPolygon{p}; }`
    fn to_nestbin(&self) -> ExPolygon {
        ExPolygon::new(self.clone())
    }
}

impl ToNestbin for InfiniteBed {
    type Bin = _Box;
    /// Arrange.cpp:1104 `inline Box to_nestbin(const InfiniteBed &bed) { return Box::infinite({bed.center.x(), bed.center.y()}); }`
    fn to_nestbin(&self) -> _Box {
        _Box::infinite(Point::new(self.center.x, self.center.y))
    }
}

// ============================================================================
// Arrange.cpp:1106-1140 — free helpers on BoundingBox and points
// ============================================================================

/// Arrange.cpp:1106 `inline coord_t width(const BoundingBox& box) { return box.max.x() - box.min.x(); }`
/// (int32 subtraction: `coord_t` is `int32_t`, libslic3r.h:40).
#[inline]
pub fn width(box_: &BoundingBox) -> Coord {
    (box_.max.x() as i32).wrapping_sub(box_.min.x() as i32) as Coord
}

/// Arrange.cpp:1107 `inline coord_t height(const BoundingBox& box) { return box.max.y() - box.min.y(); }`
#[inline]
pub fn height(box_: &BoundingBox) -> Coord {
    (box_.max.y() as i32).wrapping_sub(box_.min.y() as i32) as Coord
}

/// Arrange.cpp:1108 `inline double area(const BoundingBox& box) { return double(width(box)) * height(box); }`
#[inline]
pub fn area(box_: &BoundingBox) -> f64 {
    width(box_) as f64 * height(box_) as f64
}

/// Polygon.cpp:49-61 `double Polygon::area(const Points &points)`, the signed area, with
/// Point.hpp:86-89 `cross2(v1, v2) = v1.x() * v2.y() - v1.y() * v2.x()` contracted to
/// `fma(v1.x, v2.y, -(v1.y * v2.x))`; the sum `a += cross2(...)` is not fused (a call apart).
fn polygon_area_points(points: &Points) -> f64 {
    let mut a = 0.0_f64;
    if points.len() >= 3 {
        let back = points[points.len() - 1];
        let (mut p1x, mut p1y) = (back.x() as f64, back.y() as f64);
        for p in points {
            let (p2x, p2y) = (p.x() as f64, p.y() as f64);
            a += p1x.mul_add(p2y, -(p1y * p2x));
            p1x = p2x;
            p1y = p2y;
        }
    }
    0.5 * a
}

/// Arrange.cpp:1109 `inline double poly_area(const Points &pts) { return std::abs(Polygon::area(pts)); }`
#[inline]
pub fn poly_area(pts: &Points) -> f64 {
    polygon_area_points(pts).abs()
}

/// Arrange.cpp:1110-1115 `inline double distance_to(const Point& p1, const Point& p2)`:
/// int32 differences as doubles, `sqrt(dx*dx + dy*dy)` with the sum contracted to `fma(dx, dx, dy*dy)`.
#[inline]
pub fn distance_to(p1: &Point, p2: &Point) -> f64 {
    // Arrange.cpp:1112
    let dx = (p2.x() as i32).wrapping_sub(p1.x() as i32) as f64;
    // Arrange.cpp:1113
    let dy = (p2.y() as i32).wrapping_sub(p1.y() as i32) as f64;
    // Arrange.cpp:1114
    dx.mul_add(dx, dy * dy).sqrt()
}

/// Arrange.cpp:1117-1140 `static CircleBed to_circle(const Point &center, const Points& points)`
pub fn to_circle(center: &Point, points: &Points) -> CircleBed {
    // Arrange.cpp:1118
    let mut vertex_distances: Vec<f64> = Vec::new();
    // Arrange.cpp:1119
    let mut avg_dist: f64 = 0.0;

    // Arrange.cpp:1121-1126
    for pt in points.iter() {
        let distance = distance_to(center, pt);
        vertex_distances.push(distance);
        avg_dist += distance;
    }

    // Arrange.cpp:1128
    avg_dist /= vertex_distances.len() as f64;

    // Arrange.cpp:1130
    let mut ret = CircleBed::with_center_radius(*center, avg_dist);
    // Arrange.cpp:1131-1137
    for el in vertex_distances.iter().copied() {
        if (el - avg_dist).abs() > 10.0 * scaled_epsilon() {
            // Arrange.cpp:1134  ret = {};
            ret = CircleBed::new();
            break;
        }
    }

    // Arrange.cpp:1139
    ret
}

// ============================================================================
// Arrange.cpp:1142-1193 — items from arrangeables, the bed dispatch
// ============================================================================

/// Arrange.cpp:1142-1174 `static void process_arrangeable(const ArrangePolygon &arrpoly, std::vector<Item> &outp)`:
/// Create Item from Arrangeable.
pub fn process_arrangeable(arrpoly: &ArrangePolygon, outp: &mut Vec<_Item>) {
    let mut p: Polygon = arrpoly.poly.contour.clone();
    let offs = arrpoly.translation;
    let rotation = arrpoly.rotation;

    if p.is_counter_clockwise() {
        p.reverse();
    }

    if p.points.len() < 3 {
        return;
    }

    outp.push(_Item::from_contour(p, Vec::new()));
    let item = outp.last_mut().unwrap();
    item.set_rotation(rotation);
    item.set_translation(Point::new(offs.x, offs.y));
    item.set_bin_id(arrpoly.bed_idx);
    item.set_priority(arrpoly.priority);
    item.set_item_id(arrpoly.itemid);
    item.extrude_id_filament_types = arrpoly.extrude_id_filament_types.clone();
    item.height = arrpoly.height;
    item.name = arrpoly.name.clone();
    //BBS: add virtual object logic
    item.is_virt_object = arrpoly.is_virt_object;
    item.is_wipe_tower = arrpoly.is_wipe_tower;
    item.is_extrusion_cali_object = arrpoly.is_extrusion_cali_object;
    item.bed_temp = arrpoly.first_bed_temp as f64;
    item.print_temp = arrpoly.print_temp as f64;
    item.vitrify_temp = arrpoly.vitrify_temp as f64;
    item.set_inflation((arrpoly.inflation as i32).max(libnest2d::min_separation() as i32) as Coord);
    item.filament_temp_type = arrpoly.filament_temp_type;
}

/// The bed `call_with_bed` hands to its function: the C++ calls a generic lambda with an
/// `InfiniteBed`, a `BoundingBox`, a `CircleBed` or a `Polygon`; here it is one of these variants.
#[derive(Debug, Clone)]
pub enum ArrangeBed {
    /// `fn(InfiniteBed{...})`
    Infinite(InfiniteBed),
    /// `fn(bb)`
    Box(BoundingBox),
    /// `fn(circ)`
    Circle(CircleBed),
    /// `fn(Polygon(bed))`
    Polygon(Polygon),
}

/// Arrange.cpp:1176-1193 `template<class Fn> auto call_with_bed(const Points &bed, Fn &&fn)`:
/// an infinite bed for no or one point, else a box when the points fill their bounding box (to
/// 1e-3), a circle when they are equidistant from its center, a polygon otherwise.
pub fn call_with_bed<R>(bed: &Points, f: impl FnOnce(ArrangeBed) -> R) -> R {
    if bed.is_empty() {
        f(ArrangeBed::Infinite(InfiniteBed::default()))
    } else if bed.len() == 1 {
        f(ArrangeBed::Infinite(InfiniteBed::new(bed[0])))
    } else {
        let bb = BoundingBox::from_points(bed);
        let circ = to_circle(&bb.center(), bed);
        let parea = poly_area(bed);

        if (1.0 - parea / area(&bb)) < 1e-3 {
            f(ArrangeBed::Box(bb))
        } else if !circ.radius().is_nan() {
            f(ArrangeBed::Circle(circ))
        } else {
            f(ArrangeBed::Polygon(Polygon::from_points(bed.clone())))
        }
    }
}

#[allow(unused_imports)]
use crate::config::ConfigOptionResolver as _;

// Keep the imported-but-only-in-signatures names referenced.
#[allow(dead_code)]
fn _config_traits_in_scope(_: &dyn ConfigOption, _: ConfigOptionType) {}

#[cfg(test)]
mod tests {
    use super::libnest2d::*;
    use super::*;
    use crate::geometry::Point;

    #[test]
    fn test_bbox_width_height_area() {
        // Arrange.cpp:1106-1108
        let bb = BoundingBox::from_points_minmax(Point::new(0, 0), Point::new(10, 20));
        assert_eq!(width(&bb), 10);
        assert_eq!(height(&bb), 20);
        assert_eq!(super::area(&bb), 200.0);
    }

    #[test]
    fn test_distance_to() {
        // Arrange.cpp:1110-1115
        let a = Point::new(0, 0);
        let b = Point::new(3, 4);
        assert!((distance_to(&a, &b) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn test_poly_area_square() {
        // Arrange.cpp:1109 — unsigned area of a 10x10 square is 100.
        let pts = vec![Point::new(0, 0), Point::new(10, 0), Point::new(10, 10), Point::new(0, 10)];
        assert!((poly_area(&pts) - 100.0).abs() < 1e-9);
    }

    #[test]
    fn test_to_circle_regular() {
        // Arrange.cpp:1117-1140 — points equidistant from center => a CircleBed
        // whose radius is that distance (no vertex exceeds 10*SCALED_EPSILON).
        let center = Point::new(0, 0);
        let r = 1_000_000;
        let pts = vec![Point::new(r, 0), Point::new(0, r), Point::new(-r, 0), Point::new(0, -r)];
        let c = to_circle(&center, &pts);
        assert!((c.radius() - r as f64).abs() < 1.0);
    }

    #[test]
    fn test_to_circle_non_circular() {
        // A very irregular point set yields a reset (NaN radius) CircleBed.
        let center = Point::new(0, 0);
        let pts = vec![Point::new(1_000_000, 0), Point::new(0, 10), Point::new(-50, 0), Point::new(0, -2_000_000)];
        let c = to_circle(&center, &pts);
        assert!(c.radius().is_nan());
    }

    #[test]
    fn test_rational_order_matches_values() {
        // boost::rational's continued-fraction order agrees with the exact order.
        let a = Rational::from_int(1).div_int(3).unwrap();
        let b = Rational::from_int(2).div_int(6).unwrap();
        let c = Rational::from_int(-7).div_int(2).unwrap();
        assert!(a.eq(&b));
        assert!(!a.lt(&b) && !b.lt(&a));
        assert!(c.lt(&a));
        assert!(c.lt_int(-3));
        assert!(!c.lt_int(-4));
        assert_eq!(Rational::from_int(5).div_int(0).unwrap_err(), BadRational);
    }

    #[test]
    fn test_box_infinite_and_center() {
        // geometry_traits.hpp:495-523
        let b = _Box::infinite(Point::new(0, 0));
        assert!(!b.defined);
        assert!(b.min_corner().x() < 0 && b.max_corner().x() > 0);
        let b2 = _Box::new(Point::new(-3, -5), Point::new(7, 9));
        assert_eq!(b2.center(), Point::new(-1 + 3, -2 + 4));
        assert_eq!(b2.area(), 10 * 14);
    }

    #[test]
    fn test_min_area_bbox_rotated_square() {
        // A square rotated by 30 degrees: the calipers find the 30 degree axis.
        let mut sq = ExPolygon::new(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(1_000_000, 0),
            Point::new(1_000_000, 1_000_000),
            Point::new(0, 1_000_000),
        ]));
        libnest2d::rotate(&mut sq, 30f64.to_radians());
        let a = min_area_boundingbox_rotation(&sq);
        let deg = a.to_degrees().rem_euclid(90.0);
        assert!((deg - 60.0).abs() < 0.01 || (deg - 30.0).abs() < 0.01, "{deg}");
    }

    #[test]
    fn test_call_with_bed_dispatch() {
        let r = 1_000_000;
        let square = vec![Point::new(0, 0), Point::new(r, 0), Point::new(r, r), Point::new(0, r)];
        assert!(matches!(call_with_bed(&square, |b| b), ArrangeBed::Box(_)));
        assert!(matches!(call_with_bed(&vec![], |b| b), ArrangeBed::Infinite(_)));
        // Arrange.cpp:1117-1139, 1184-1190: the corners of a right isosceles triangle are all at the
        // same distance from the centre of its bounding box, so `to_circle` takes it for a circle.
        let tri = vec![Point::new(0, 0), Point::new(r, 0), Point::new(0, r)];
        assert!(matches!(call_with_bed(&tri, |b| b), ArrangeBed::Circle(_)));
        let scalene = vec![Point::new(0, 0), Point::new(r, 0), Point::new(r / 4, r)];
        assert!(matches!(call_with_bed(&scalene, |b| b), ArrangeBed::Polygon(_)));
    }

    #[test]
    fn test_process_arrangeable_orientation_and_inflation() {
        let mut ap = ArrangePolygon::default();
        ap.poly = ExPolygon::new(Polygon::from_points(vec![
            Point::new(0, 0),
            Point::new(1_000_000, 0),
            Point::new(1_000_000, 1_000_000),
            Point::new(0, 1_000_000),
        ]));
        let mut out = Vec::new();
        process_arrangeable(&ap, &mut out);
        assert_eq!(out.len(), 1);
        // the contour is made clockwise
        assert!(!out[0].raw_shape().contour.is_counter_clockwise());
        // MIN_SEPARATION = scale_(1.0) truncated: 99999
        assert_eq!(out[0].inflation(), 99_999);
    }
}

/// libnest2d's no-fit polygon of two convex polygons (geometry_traits_nfp.hpp), as the arrangement uses
/// it (Arrange.cpp:42-48: `NfpImpl<S, NfpLevel::CONVEX_ONLY>` is `nfpConvexOnly<S, boost::rational<LargeInt>>`).
/// The backend's polygon is counter-clockwise and open (backends/libslic3r/geometries.hpp:103-121).
pub mod nfp {
    use super::libnest2d::{dot, dotperp, magnsq, Rational};
    use crate::geometry::{ExPolygon, Point, Polygon};

    /// geometries.hpp `Point operator-` / `operator+`: int32 coordinates, wrapping.
    #[inline]
    fn psub(a: &Point, b: &Point) -> Point {
        Point::new((a.x as i32).wrapping_sub(b.x as i32) as i64, (a.y as i32).wrapping_sub(b.y as i32) as i64)
    }
    #[inline]
    fn padd(a: &Point, b: &Point) -> Point {
        Point::new((a.x as i32).wrapping_add(b.x as i32) as i64, (a.y as i32).wrapping_add(b.y as i32) as i64)
    }

    /// geometry_traits_nfp.hpp:15-20 `_vsort`: y first, then x.
    #[inline]
    fn vsort(v1: &Point, v2: &Point) -> bool {
        if v1.y == v2.y {
            v1.x < v2.x
        } else {
            v1.y < v2.y
        }
    }

    /// The sort key of geometry_traits_nfp.hpp:319-380 for one edge vector: its quadrant and the signed
    /// `lcos^2 / l^2` the comparator compares within a quadrant.
    fn quadrant(p: &Point) -> (usize, i64, i64) {
        let ax = Point::new(1, 0);
        // geometry_traits_nfp.hpp:343
        let quadrants = [0usize, 3, 1, 2];
        // geometry_traits_nfp.hpp:347-348
        let lcos = dot(p, &ax);
        let lsin = -dotperp(p, &ax);
        // geometry_traits_nfp.hpp:351-354
        let q = if lcos == 0 {
            if lsin > 0 {
                1
            } else {
                3
            }
        } else if lsin == 0 {
            if lcos > 0 {
                0
            } else {
                2
            }
        } else {
            quadrants[(((lcos < 0) as usize) << 1) + (lsin < 0) as usize]
        };
        (q, lcos, lsin)
    }

    /// geometry_traits_nfp.hpp:319-380, the edge comparator of a counter-clockwise shape.
    fn edge_less(e1: &(Point, Point), e2: &(Point, Point)) -> bool {
        // geometry_traits_nfp.hpp:325-326
        let p1 = psub(&e1.1, &e1.0);
        let p2 = psub(&e2.1, &e2.0);
        let (q0, lcos0, _) = quadrant(&p1);
        let (q1, lcos1, _) = quadrant(&p2);
        if q0 == q1 {
            // geometry_traits_nfp.hpp:357-372
            let lsq1 = magnsq(&p1);
            let lsq2 = magnsq(&p2);
            let sign: i128 = if q0 == 1 || q0 == 2 { -1 } else { 1 };
            // `Ratio(lcos[0]) / lsq1 * sign * lcos[0]`; the edges have a positive length, so no division by zero.
            let pcos1 = Rational::from_int(lcos0 as i128).div_int(lsq1 as i128).expect("edge of positive length").mul_int(sign).mul_int(lcos0 as i128);
            let pcos2 = Rational::from_int(lcos1 as i128).div_int(lsq2 as i128).expect("edge of positive length").mul_int(sign).mul_int(lcos1 as i128);
            // geometry_traits_nfp.hpp:367-370, not clockwise
            return if q0 < 2 { pcos1.gt(&pcos2) } else { pcos1.lt(&pcos2) };
        }
        // geometry_traits_nfp.hpp:373-377, not clockwise
        q0 < q1
    }

    /// geometry_traits_nfp.hpp:30-68 `__nfp::buildPolygon(edgelist, rpoly, top_nfp)`.
    pub fn build_polygon(edgelist: &[(Point, Point)], rpoly: &mut ExPolygon, top_nfp: &mut Point) {
        let rsh = &mut rpoly.contour.points;
        // geometry_traits_nfp.hpp:39
        rsh.reserve(2 * edgelist.len());
        // geometry_traits_nfp.hpp:41-43
        rsh.push(edgelist[0].0);
        rsh.push(edgelist[0].1);
        // geometry_traits_nfp.hpp:48-49 `*std::max_element(begin, end, _vsort)`: the first of the largest.
        let mut top = rsh[0];
        for p in rsh.iter().skip(1) {
            if vsort(&top, p) {
                top = *p;
            }
        }
        // geometry_traits_nfp.hpp:51-67
        let mut tmp = 1usize;
        for e in &edgelist[1..] {
            let d = psub(&rsh[tmp], &e.0);
            let p = padd(&e.1, &d);
            rsh.push(p);
            if vsort(&top, &p) {
                top = p;
            }
            tmp += 1;
        }
        *top_nfp = top;
    }

    /// geometry_traits_nfp.hpp:270-385 `nfpConvexOnly<RawShape, Ratio>(sh, other)` with
    /// `Ratio = boost::rational<LargeInt>`: the NFP of the stationary `sh` and the orbiting `other`
    /// (both strictly convex) and its reference vertex.
    pub fn nfp_convex_only(sh: &ExPolygon, other: &ExPolygon) -> (ExPolygon, Point) {
        let mut rsh = ExPolygon::new(Polygon::new());
        let mut top_nfp = Point::new(0, 0);
        let mut edgelist: Vec<(Point, Point)> = Vec::new();
        let s = &sh.contour.points;
        let o = &other.contour.points;
        // geometry_traits_nfp.hpp:281-285
        edgelist.reserve(s.len() + o.len());
        // geometry_traits_nfp.hpp:286-290: an edge of zero length is not added
        let mut add_edge = |v1: Point, v2: Point| {
            if magnsq(&psub(&v2, &v1)) > 0 {
                edgelist.push((v1, v2));
            }
        };
        // geometry_traits_nfp.hpp:292-304, the backend is open: the closing edge added last
        if !s.is_empty() {
            for k in 0..s.len() - 1 {
                if s[k] != s[k + 1] {
                    add_edge(s[k], s[k + 1]);
                }
            }
            add_edge(s[s.len() - 1], s[0]);
        }
        // geometry_traits_nfp.hpp:306-317: the orbiting shape's edges reversed
        if !o.is_empty() {
            for k in 0..o.len() - 1 {
                if o[k] != o[k + 1] {
                    add_edge(o[k + 1], o[k]);
                }
            }
            add_edge(o[0], o[o.len() - 1]);
        }
        // geometry_traits_nfp.hpp:319-380 `std::sort` (libc++)
        crate::clipper::libcxx_sort(&mut edgelist, |a, b| edge_less(a, b));
        // geometry_traits_nfp.hpp:382
        build_polygon(&edgelist, &mut rsh, &mut top_nfp);
        (rsh, top_nfp)
    }

    /// geometries.hpp:257-261 `nfp::merge(shapes)`: `Slic3r::union_ex(shapes)` (ClipperUtils.cpp:815-816: one
    /// NonZero union to Paths and one into a PolyTree, which `union_ex_clib` runs) over the contours and
    /// holes.
    pub fn merge(shapes: &[ExPolygon]) -> Vec<ExPolygon> {
        let mut loops: Vec<Polygon> = Vec::new();
        for e in shapes {
            loops.push(e.contour.clone());
            loops.extend(e.holes.iter().cloned());
        }
        crate::clipper_utils::union_ex_clib(&loops, 1)
    }

    /// geometries.hpp:264 `nfp::subtract(outerBinNfp, shapes)`: `Slic3r::diff_ex(outerBinNfp, shapes)`
    /// (ClipperUtils.cpp:755-756, `difference_clib`).
    pub fn subtract(outer_bin_nfp: &[ExPolygon], shapes: &[ExPolygon]) -> Vec<ExPolygon> {
        crate::clipper_utils::difference_clib(outer_bin_nfp, shapes)
    }

    /// geometry_traits_nfp.hpp:150-159 `leftmostDownVertex(sh)`: `std::min_element` over the contour
    /// with `_vsort` (the first of equal minima); a default point for an empty shape.
    pub fn leftmost_down_vertex(sh: &ExPolygon) -> Point {
        let pts = &sh.contour.points;
        if pts.is_empty() {
            return Point::new(0, 0);
        }
        let mut smallest = 0usize;
        for i in 1..pts.len() {
            if vsort(&pts[i], &pts[smallest]) {
                smallest = i;
            }
        }
        pts[smallest]
    }

    /// geometry_traits_nfp.hpp:166-175 `rightmostUpVertex(sh)`: `std::max_element` over the contour
    /// with `_vsort` (the first of equal maxima); a default point for an empty shape.
    pub fn rightmost_up_vertex(sh: &ExPolygon) -> Point {
        let pts = &sh.contour.points;
        if pts.is_empty() {
            return Point::new(0, 0);
        }
        let mut largest = 0usize;
        for i in 1..pts.len() {
            if vsort(&pts[largest], &pts[i]) {
                largest = i;
            }
        }
        pts[largest]
    }

    /// geometry_traits_nfp.hpp:182-191 `leftmostBottomVertex(sh)`: the body of `leftmostDownVertex`.
    #[inline]
    pub fn leftmost_bottom_vertex(sh: &ExPolygon) -> Point {
        leftmost_down_vertex(sh)
    }

    /// geometry_traits_nfp.hpp:200-204 `referenceVertex(sh)`: `rightmostUpVertex(sh)`.
    #[inline]
    pub fn reference_vertex(sh: &ExPolygon) -> Point {
        rightmost_up_vertex(sh)
    }

    /// geometry_traits_nfp.hpp:205-247 `nfpInnerRectBed<RawBox, RawShape>(bed, other)`: the rectangle the
    /// reference vertex (`rightmostUpVertex`) of `other` may take inside `bed`, as a closed five-point
    /// contour, and the reference point `{0, 0}`; an empty shape when `other` is wider or taller than the
    /// bed by more than one unit (the BBS check against `TCompute<RawShape>(1)`, an int64). The offsets and
    /// corners are int32 (`coord_t`).
    pub fn nfp_inner_rect_bed(bed: &super::libnest2d::_Box, other: &ExPolygon) -> (ExPolygon, Point) {
        // geometry_traits_nfp.hpp:211-219
        let sbox = super::libnest2d::bounding_box(other);
        let sheight = sbox.height();
        let sliding_top = rightmost_up_vertex(other);
        let left_offset = (sliding_top.x as i32).wrapping_sub(sbox.min_corner().x as i32);
        let right_offset = (sliding_top.x as i32).wrapping_sub(sbox.max_corner().x as i32);
        let top_offset = 0i32;
        let bottom_offset = sheight;
        // geometry_traits_nfp.hpp:225-228
        let bed_minx = bed.min_corner().x as i32;
        let bed_miny = bed.min_corner().y as i32;
        let bed_maxx = bed.max_corner().x as i32;
        let bed_maxy = bed.max_corner().y as i32;
        // geometry_traits_nfp.hpp:230-233
        let left = bed_minx.wrapping_add(left_offset);
        let right = bed_maxx.wrapping_add(right_offset);
        let top = bed_maxy.wrapping_add(top_offset);
        let bottom = bed_miny.wrapping_add(bottom_offset);
        // geometry_traits_nfp.hpp:235-241
        let eps: i64 = 1;
        if left as i64 > right as i64 + eps || bottom as i64 > top as i64 + eps {
            return (ExPolygon::new(Polygon::new()), Point::new(0, 0));
        }
        // geometry_traits_nfp.hpp:243-247
        let (l, r, t, b) = (left as i64, right as i64, top as i64, bottom as i64);
        let mut contour = Polygon::new();
        contour.points = vec![Point::new(l, t), Point::new(r, t), Point::new(r, b), Point::new(l, b), Point::new(l, t)];
        (ExPolygon::new(contour), Point::new(0, 0))
    }

    /// What nfpplacer.hpp:359-405's two `correctNfpPosition` overloads read from the stationary shape: its
    /// leftmost bottom vertex, of an `_Item` (`stationary.leftmostBottomVertex()`, :381) or of a raw shape
    /// (`nfp::leftmostBottomVertex(stationary)`, :400).
    pub trait NfpStationary {
        fn stationary_leftmost_bottom_vertex(&self) -> Point;
    }

    impl NfpStationary for ExPolygon {
        fn stationary_leftmost_bottom_vertex(&self) -> Point {
            leftmost_bottom_vertex(self)
        }
    }

    impl NfpStationary for super::libnest2d::_Item {
        fn stationary_leftmost_bottom_vertex(&self) -> Point {
            self.leftmost_bottom_vertex()
        }
    }

    /// nfpplacer.hpp:358-405 `correctNfpPosition(nfp, stationary, orbiter)` (both overloads; the `#else`
    /// arm the pin compiles): moves the NFP so that its leftmost bottom vertex touches the stationary
    /// shape's (int32 differences and additions). The orbiter is not read by that arm.
    pub fn correct_nfp_position<S: NfpStationary + ?Sized>(nfp: &mut (ExPolygon, Point), stationary: &S, _orbiter: &super::libnest2d::_Item) {
        let touch_sh = stationary.stationary_leftmost_bottom_vertex();
        let touch_nfp = leftmost_bottom_vertex(&nfp.0);
        let dnfp = psub(&touch_sh, &touch_nfp);
        super::libnest2d::translate(&mut nfp.0, &dnfp);
    }
}

/// libnest2d placers/nfpplacer.hpp: the pieces of `_NofitPolyPlacer` (not on the live path).
pub mod nfpplacer {
    use super::libnest2d::{distance, _Box, _Item};
    use super::nfp::{correct_nfp_position, nfp_convex_only, nfp_inner_rect_bed, rightmost_up_vertex, subtract};
    use crate::geometry::{ExPolygon, Point, Polygon, Polyline};
    use std::cell::RefCell;

    /// nfpplacer.hpp:613-702 `calcnfp(trsh, bed, Lvl<NfpLevel::CONVEX_ONLY>)`: the NFPs of the item `trsh`
    /// around each placed item (`items`, `items_` of the placer), re-anchored for a bed-flush item, cut out
    /// of the inner NFP of the box bed; the degenerate inner NFP (a point or a segment) as the BBS code
    /// handles it. (The point-collapse test uses `sl::isInside(point, nfp)`, boost::geometry::within.)
    pub fn calcnfp(items: &[&_Item], trsh: &_Item, bed: &_Box) -> Vec<ExPolygon> {
        let mut nfps: Vec<ExPolygon> = Vec::with_capacity(items.len());
        // nfpplacer.hpp:633-646
        for sh in items {
            // bed-flush items use the inflated contour for part-vs-part spacing
            let fixedp = if sh.use_raw_shape() { sh.expected_infl_trans_shape() } else { sh.transformed_shape() };
            let orbp = if trsh.use_raw_shape() { trsh.expected_infl_trans_shape() } else { trsh.transformed_shape() };
            let mut subnfp_r = nfp_convex_only(&fixedp, &orbp);
            correct_nfp_position(&mut subnfp_r, &fixedp, trsh);
            nfps.push(subnfp_r.0);
        }
        // nfpplacer.hpp:648-656: re-anchor to the raw contour's rightmost top vertex
        if trsh.use_raw_shape() {
            let raw_rmt = trsh.rightmost_top_vertex();
            let infl_rmt = rightmost_up_vertex(&trsh.expected_infl_trans_shape());
            let offset = Point::new(
                (raw_rmt.x as i32).wrapping_sub(infl_rmt.x as i32) as i64,
                (raw_rmt.y as i32).wrapping_sub(infl_rmt.y as i32) as i64,
            );
            for nfp in nfps.iter_mut() {
                super::libnest2d::translate(nfp, &offset);
            }
        }
        // nfpplacer.hpp:658-661
        let inner_nfp = nfp_inner_rect_bed(bed, &trsh.transformed_shape()).0;
        if inner_nfp.contour.points.is_empty() {
            return Vec::new();
        }
        // nfpplacer.hpp:663-699: degenerate inner NFP (ExPolygon::area() == 0)
        let mut a = inner_nfp.contour.area();
        for hole in &inner_nfp.holes {
            a -= -hole.area();
        }
        if a == 0.0 {
            let inner_bb = super::libnest2d::bounding_box(&inner_nfp);
            let (min_corner, max_corner) = (inner_bb.min_corner(), inner_bb.max_corner());
            // NFP collapsed to a single point
            if min_corner.x == max_corner.x && min_corner.y == max_corner.y {
                for nfp in &nfps {
                    if point_within(&min_corner, nfp) {
                        return Vec::new();
                    }
                }
                return vec![inner_nfp];
            }
            // NFP collapsed to a segment: the parts of it outside the NFPs, offset into a thin band
            // ExPolygonsProvider: each contour, then its holes
            let mut clip: Vec<Polygon> = Vec::new();
            for e in &nfps {
                clip.push(e.contour.clone());
                clip.extend(e.holes.iter().cloned());
            }
            let lines = crate::clipper_utils::diff_pl_clib(&[Polyline::from_points(vec![min_corner, max_corner])], &clip);
            // `float(SCALED_EPSILON) / 10.f`, SCALED_EPSILON = scale_(EPSILON) (libslic3r.h:84)
            let band_delta = ((crate::libslic3r::EPSILON / crate::libslic3r::scaling_factor()) as f32 / 10.0f32) as f64;
            let mut out = Vec::with_capacity(lines.len());
            for line in &lines {
                if line.points.len() < 2 {
                    continue;
                }
                if line.points[0] == line.points[line.points.len() - 1] {
                    continue;
                }
                for p in crate::clipper_utils::offset_polyline(line, band_delta) {
                    if p.points.len() < 3 {
                        continue;
                    }
                    out.push(ExPolygon::new(p));
                }
            }
            return out;
        }
        // nfpplacer.hpp:701
        subtract(&[inner_nfp], &nfps)
    }

    /// geometry_traits.hpp:1047-1112 `convexHull(const S& sh, const PathTag&)` (Andrew's monotone chain over
    /// the int64 orientation `dir`) for the backend's counter-clockwise open contour, and :1115-1124 the
    /// multi-shape overload, which first concatenates the contours.
    pub fn convex_hull_path(sh: &[Point]) -> Vec<Point> {
        let edges = sh.len();
        if edges < 3 {
            return Vec::new();
        }
        let mut closed = false;
        let mut pts: Vec<Point> = sh.to_vec();
        let (fpt, lpt) = (pts[0], pts[pts.len() - 1]);
        if fpt.x == lpt.x && fpt.y == lpt.y {
            closed = true;
            pts.pop();
        }
        crate::clipper::libcxx_sort(pts.as_mut_slice(), |v1: &Point, v2: &Point| {
            let (x1, x2, y1, y2) = (v1.x as i32 as i64, v2.x as i32 as i64, v1.y as i32 as i64, v2.y as i32 as i64);
            if x1 == x2 {
                y1 < y2
            } else {
                x1 < x2
            }
        });
        let dir = |p: &Point, q: &Point, r: &Point| -> i64 {
            let (px, py, qx, qy, rx, ry) =
                (p.x as i32 as i64, p.y as i32 as i64, q.x as i32 as i64, q.y as i32 as i64, r.x as i32 as i64, r.y as i32 as i64);
            (qy - py).wrapping_mul(rx - px).wrapping_sub((qx - px).wrapping_mul(ry - py))
        };
        let mut u: Vec<Point> = Vec::with_capacity(1 + edges / 2);
        let mut l: Vec<Point> = Vec::with_capacity(1 + edges / 2);
        for ik in &pts {
            while u.len() > 1 && dir(&u[u.len() - 2], &u[u.len() - 1], ik) <= 0 {
                u.pop();
            }
            while l.len() > 1 && dir(&l[l.len() - 2], &l[l.len() - 1], ik) >= 0 {
                l.pop();
            }
            u.push(*ik);
            l.push(*ik);
        }
        let mut ret: Vec<Point> = Vec::with_capacity(u.len() + l.len());
        // not clockwise (the backend's OrientationType is COUNTER_CLOCKWISE)
        for it in &l[..l.len() - 1] {
            ret.push(*it);
        }
        for it in u.iter().rev().take(u.len() - 1) {
            ret.push(*it);
        }
        if closed {
            ret.push(u[0]);
        }
        ret
    }

    /// geometry_traits.hpp:1115-1124 `convexHull(const RawShapes& sh, const MultiPolygonTag&)`: the hull of all
    /// contour points (via the polygon overload, which hulls the contour).
    pub fn convex_hull_shapes(sh: &[ExPolygon]) -> ExPolygon {
        let mut cntr: Vec<Point> = Vec::new();
        for poly in sh {
            cntr.extend(poly.contour.points.iter().copied());
        }
        ExPolygon::new(Polygon::from_points(convex_hull_path(&cntr)))
    }

    /// The bin of the placer: `_NofitPolyPlacer<ExPolygon, TBin>` with `TBin` = `Box`, `_Circle` or the
    /// irregular bed `ExPolygon` (Arrange.cpp 1101-1104 `to_nestbin`).
    #[derive(Debug, Clone)]
    pub enum NestBin {
        Box(_Box),
        Circle(super::libnest2d::_Circle),
        Polygon(ExPolygon),
    }

    impl NestBin {
        /// geometry_traits.hpp `sl::boundingBox(bin)` for each bin kind.
        pub fn bounding_box(&self) -> _Box {
            match self {
                NestBin::Box(b) => *b,
                NestBin::Circle(c) => super::libnest2d::bounding_box_circle(c),
                NestBin::Polygon(p) => super::libnest2d::bounding_box(p),
            }
        }
        /// geometry_traits.hpp `sl::area(bin)`: `box.area<double>()`, `Pi_2 * r * r` (geometry_traits.hpp
        /// 246-248, as the pin has it), the polygon's area.
        pub fn area(&self) -> f64 {
            match self {
                NestBin::Box(b) => b.width() as f64 * b.height() as f64,
                NestBin::Circle(c) => c.area(),
                NestBin::Polygon(p) => super::libnest2d::area(p),
            }
        }
    }

    /// Exact orientation of `c` against the line `a`-`b` (sign of the cross product).
    fn orient_i128(a: &Point, b: &Point, c: &Point) -> i128 {
        (b.x as i128 - a.x as i128) * (c.y as i128 - a.y as i128) - (b.y as i128 - a.y as i128) * (c.x as i128 - a.x as i128)
    }

    fn on_segment(a: &Point, b: &Point, p: &Point) -> bool {
        orient_i128(a, b, p) == 0 && p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x) && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y)
    }

    /// Point against a closed ring: Some(true) inside, Some(false) outside, None on the boundary.
    fn ring_location(pts: &[Point], p: &Point) -> Option<bool> {
        let n = pts.len();
        if n < 3 {
            return Some(false);
        }
        let mut inside = false;
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            if on_segment(&a, &b, p) {
                return None;
            }
            if (a.y > p.y) != (b.y > p.y) {
                let o = orient_i128(&a, &b, p);
                if (b.y > a.y && o > 0) || (b.y < a.y && o < 0) {
                    inside = !inside;
                }
            }
        }
        Some(inside)
    }

    /// Point against an ExPolygon: Some(true) inside, Some(false) outside, None on a boundary.
    pub fn expolygon_location(sh: &ExPolygon, p: &Point) -> Option<bool> {
        match ring_location(&sh.contour.points, p) {
            Some(true) => {}
            other => return other,
        }
        for h in &sh.holes {
            match ring_location(&h.points, p) {
                Some(false) => {}
                Some(true) => return Some(false),
                None => return None,
            }
        }
        Some(true)
    }

    thread_local! {
        /// A C++ exception the pin would throw in an object function evaluation (boost's numeric_cast inside
        /// `sl::isInside`), pending until the optimizer call that ran the evaluation looks at it.
        static PIN_EXCEPTION: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    }

    /// The object function threw (see `PIN_EXCEPTION`).
    pub fn raise_pin_exception() {
        PIN_EXCEPTION.with(|e| e.set(true));
    }

    /// Takes the pending exception: true when an evaluation since the last call threw.
    pub fn take_pin_exception() -> bool {
        PIN_EXCEPTION.with(|e| e.replace(false))
    }

    /// Faithful gate ARRANGE_POLYGON_BED_PIN: an irregular bed is arranged as the pin arranges it, with the
    /// exceptions boost::geometry::within throws in the object function and their effect (`boost_within_throws`,
    /// `_trypack`); off, `arrange` refuses an irregular bed.
    pub fn arrange_polygon_bed_pin() -> bool {
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| crate::faithful_gate("ARRANGE_POLYGON_BED_PIN"))
    }

    /// Whether the pin's `boost::geometry::within(A, B)` (boost_alg.hpp:378-382) throws for these two ExPolygons, which
    /// the backend registers as counter-clockwise open polygons of `int32_t` (coord_t) points. Within for two areal
    /// geometries computes the turns of A against B (relate, get_turns: every edge of A against every edge of B's
    /// rings, iterated reversed because the declared order is counter-clockwise); for each pair whose ranges overlap
    /// and that crosses (boost 1.90 strategies/cartesian/intersection.hpp `unified`, 395-529) the intersection point
    /// is computed (`segment_intersection_info::calculate` / `assign`, 158-245): Cramer's determinants in the
    /// coordinate type (`int32_t`, wrapping), the ratio normalised by sign, then
    /// `numeric_cast<int32_t>(math::divide<int64_t>(numerator * dx, denominator))`, which throws
    /// `boost::numeric::negative_overflow` / `positive_overflow` when the quotient leaves `int32_t`.
    pub fn boost_within_throws(a: &ExPolygon, b: &ExPolygon) -> bool {
        let mut rings_b: Vec<&[Point]> = vec![&b.contour.points];
        for h in &b.holes {
            rings_b.push(&h.points);
        }
        let ra = &a.contour.points;
        let na = ra.len();
        for i in 0..na {
            // reversed iteration: the edge (p[i] -> p[i+1]) is walked as (p[i+1] -> p[i])
            let (p1, p2) = (ra[(i + 1) % na], ra[i]);
            for r in &rings_b {
                let nr = r.len();
                for j in 0..nr {
                    let (q1, q2) = (r[(j + 1) % nr], r[j]);
                    if boost_segments_intersection_throws(&p1, &p2, &q1, &q2) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// strategies/cartesian/intersection.hpp `cartesian_segments::apply` / `unified` with the relate policy for
    /// segments p (p1, p2) and q (q1, q2) of `int32_t` points: true when the policy's `segments_crosses` computes the
    /// intersection point and the cast back to `int32_t` throws.
    fn boost_segments_intersection_throws(p1: &Point, p2: &Point, q1: &Point, q2: &Point) -> bool {
        let pt = |p: &Point| (p.x as i32, p.y as i32);
        let (p1, p2, q1, q2) = (pt(p1), pt(p2), pt(q1), pt(q2));
        // 290-293: the differences in the calculation type (int32_t)
        let dx_a = p2.0.wrapping_sub(p1.0);
        let dx_b = q2.0.wrapping_sub(q1.0);
        let dy_a = p2.1.wrapping_sub(p1.1);
        let dy_b = q2.1.wrapping_sub(q1.1);
        let p_is_point = p1 == p2;
        let q_is_point = q1 == q2;
        if p_is_point && q_is_point {
            return false; // degenerate or disjoint, no intersection point computed
        }
        // disjoint_by_range<0>, <1>
        let disjoint_by_range = |a1: i32, a2: i32, b1: i32, b2: i32| {
            let (mut minp, mut maxp, mut minq, mut maxq) = (a1, a2, b1, b2);
            if minp > maxp {
                std::mem::swap(&mut minp, &mut maxp);
            }
            if minq > maxq {
                std::mem::swap(&mut minq, &mut maxq);
            }
            maxp < minq || maxq < minp
        };
        if disjoint_by_range(p1.0, p2.0, q1.0, q2.0) || disjoint_by_range(p1.1, p2.1, q1.1, q2.1) {
            return false;
        }
        // side_by_triangle with all-integral coordinates: the differences in int32_t, the determinant in int64_t
        let side = |s1: (i32, i32), s2: (i32, i32), p: (i32, i32)| -> i32 {
            let dx = s2.0.wrapping_sub(s1.0) as i64;
            let dy = s2.1.wrapping_sub(s1.1) as i64;
            let dpx = p.0.wrapping_sub(s1.0) as i64;
            let dpy = p.1.wrapping_sub(s1.1) as i64;
            let v = dx.wrapping_mul(dpy).wrapping_sub(dy.wrapping_mul(dpx));
            v.signum() as i32
        };
        let (s0a, s0b) = (side(q1, q2, p1), side(q1, q2, p2));
        if s0a * s0b == 1 {
            return false;
        }
        let (s1a, s1b) = (side(p1, p2, q1), side(p1, p2, q2));
        if s1a * s1b == 1 {
            return false;
        }
        let mut collinear = s0a == 0 && s0b == 0 && s1a == 0 && s1b == 0;
        // determinant<int32_t>(ux, uy, vx, vy) = ux * vy - uy * vx, wrapping
        let det32 = |ux: i32, uy: i32, vx: i32, vy: i32| ux.wrapping_mul(vy).wrapping_sub(uy.wrapping_mul(vx));
        let (mut nom_a, mut den_a, mut nom_b, mut den_b) = (0i32, 1i32, 0i32, 1i32);
        if !collinear {
            nom_a = det32(dx_b, dy_b, p1.0.wrapping_sub(q1.0), p1.1.wrapping_sub(q1.1));
            den_a = det32(dx_a, dy_a, dx_b, dy_b);
            nom_b = det32(dx_a, dy_a, q1.0.wrapping_sub(p1.0), q1.1.wrapping_sub(p1.1));
            den_b = det32(dx_b, dy_b, dx_a, dy_a);
            if den_a == 0 || den_b == 0 {
                collinear = true;
            }
        }
        if collinear {
            // relate_collinear (is_x_more_significant(...).second holds unless both segments are points): no point
            // calculation
            return false;
        }
        if p1 == q1 || p1 == q2 || p2 == q1 || p2 == q2 {
            return false; // segments_share_common_point: the point is the shared one
        }
        // segment_ratio<int32_t>::initialize: 1/-4 => -1/4; the approximation in double, scale 1e6
        let ratio = |n: i32, d: i32| -> (i32, i32, f64) {
            let (n, d) = if d < 0 { (n.wrapping_neg(), d.wrapping_neg()) } else { (n, d) };
            let approx = if d == 0 { 0.0 } else { n as f64 * 1_000_000.0 / d as f64 };
            (n, d, approx)
        };
        let ra = ratio(nom_a, den_a);
        let rb = ratio(nom_b, den_b);
        let edge_value = |r: &(i32, i32, f64)| -> f64 {
            let v = 2.0 * (0.5 - r.2 / 1_000_000.0).abs();
            if v > 1.0 {
                1.0
            } else {
                v
            }
        };
        // comparable_length_a/b (137-145): `dx * dx + dy * dy` in int32_t, returned as double. A sum of squares cannot
        // be negative unless it overflowed (undefined behaviour), so clang converts its low 32 bits as unsigned
        // (uitofp); the pin's values are those bits read as an unsigned integer (checked against the pin's
        // segment_intersection_info by a probe: 2,270,005,328 where the signed bits read -2,024,961,968).
        let cla = dx_a.wrapping_mul(dx_a).wrapping_add(dy_a.wrapping_mul(dy_a)) as u32 as f64;
        let clb = dx_b.wrapping_mul(dx_b).wrapping_add(dy_b.wrapping_mul(dy_b)) as u32 as f64;
        // detail_usage::use_a<true> (76-102); `mev * eva + mrcl * rcla` contracted by clang
        let use_a = {
            let clm = if cla < clb { clb } else { cla };
            if clm <= 0.0 {
                true
            } else {
                let rcla = 1.0 - cla / clm;
                let rclb = 1.0 - clb / clm;
                5.0f64.mul_add(edge_value(&ra), 1.0 * rcla) > 5.0f64.mul_add(edge_value(&rb), 1.0 * rclb)
            }
        };
        let (dx, dy, r) = if use_a { (dx_a, dy_a, ra) } else { (dx_b, dy_b, rb) };
        // assign (158-182): calc_type = promote_integral<int32_t> = int64_t; math::divide rounds to nearest
        let divide = |n: i64, d: i64| -> i64 {
            if n == 0 {
                0
            } else if n < 0 {
                if d < 0 {
                    (n + (-d + 1) / 2) / d + 1
                } else {
                    (n + (d + 1) / 2) / d - 1
                }
            } else if d < 0 {
                (n - (-d + 1) / 2) / d - 1
            } else {
                (n - (d + 1) / 2) / d + 1
            }
        };
        let (numerator, denominator) = (r.0 as i64, r.1 as i64);
        let qx = divide(numerator * dx as i64, denominator);
        if qx < i32::MIN as i64 || qx > i32::MAX as i64 {
            return true; // numeric_cast<int32_t>: negative_overflow / positive_overflow
        }
        let qy = divide(numerator * dy as i64, denominator);
        qy < i32::MIN as i64 || qy > i32::MAX as i64
    }

    /// Whether a ring turns one way only, once around.
    fn is_convex(ring: &[Point]) -> bool {
        let n = ring.len();
        let turns = |sign: i128| (0..n).all(|i| orient_i128(&ring[i], &ring[(i + 1) % n], &ring[(i + 2) % n]) * sign >= 0);
        // A star turns one way too, but it goes left and right more than once.
        let goes_right = |i: usize| ring[(i + 1) % n].x > ring[i % n].x;
        n >= 3 && (turns(1) || turns(-1)) && (0..n).filter(|&i| goes_right(i) != goes_right(i + 1)).count() <= 2
    }

    /// boost::geometry::within(polygon A, polygon B) (boost_alg.hpp:378-382, `sl::isInside(sh1, sh2)`) for a
    /// convex A (the arrangement passes convex hulls): no point of A outside B and A's interior meeting B's:
    /// every vertex of A inside or on B, no edge of A properly crossing an edge of B, no vertex of B strictly
    /// inside A, and the midpoint of every edge of A inside or on B. Decided with exact integer orientations.
    pub fn shape_within(a: &ExPolygon, b: &ExPolygon) -> bool {
        let ap = &a.contour.points;
        if ap.len() < 3 {
            return false;
        }
        let mut any_inside = false;
        for v in ap {
            match expolygon_location(b, v) {
                Some(false) => return false,
                Some(true) => any_inside = true,
                None => {}
            }
        }
        // No corner of A is outside. In a convex B without holes nothing of A is then, and a corner inside is all it takes.
        if any_inside && b.holes.is_empty() && is_convex(&b.contour.points) {
            return true;
        }
        let mut rings: Vec<&[Point]> = vec![&b.contour.points];
        for h in &b.holes {
            rings.push(&h.points);
        }
        // a vertex of B strictly inside A puts part of A outside B
        if rings.iter().flat_map(|r| r.iter()).any(|q| ring_location(ap, q) == Some(true)) {
            return false;
        }
        let twice = |ring: &Polygon| Polygon::from_points(ring.points.iter().map(|q| Point::new(2 * q.x, 2 * q.y)).collect());
        let doubled = ExPolygon { contour: twice(&b.contour), holes: b.holes.iter().map(twice).collect() };
        let na = ap.len();
        for i in 0..na {
            let (p1, p2) = (ap[i], ap[(i + 1) % na]);
            for r in &rings {
                let nr = r.len();
                for j in 0..nr {
                    let (q1, q2) = (r[j], r[(j + 1) % nr]);
                    // edges whose boxes are apart do not cross
                    if p1.x.max(p2.x) < q1.x.min(q2.x) || q1.x.max(q2.x) < p1.x.min(p2.x) || p1.y.max(p2.y) < q1.y.min(q2.y) || q1.y.max(q2.y) < p1.y.min(p2.y) {
                        continue;
                    }
                    let d1 = orient_i128(&p1, &p2, &q1).signum();
                    let d2 = orient_i128(&p1, &p2, &q2).signum();
                    let d3 = orient_i128(&q1, &q2, &p1).signum();
                    let d4 = orient_i128(&q1, &q2, &p2).signum();
                    if d1 * d2 < 0 && d3 * d4 < 0 {
                        return false;
                    }
                }
            }
            // the edge's midpoint (doubled coordinates to stay exact)
            let mid2 = Point::new(p1.x + p2.x, p1.y + p2.y);
            match expolygon_location(&doubled, &mid2) {
                Some(false) => return false,
                Some(true) => any_inside = true,
                None => {}
            }
        }
        if !any_inside {
            // all of A on B's boundary: within only if A's interior is in B's interior (centroid test)
            let n = ap.len() as i64;
            let (sx, sy) = ap.iter().fold((0i64, 0i64), |acc, q| (acc.0 + q.x, acc.1 + q.y));
            let scaled = ExPolygon {
                contour: Polygon::from_points(b.contour.points.iter().map(|q| Point::new(n * q.x, n * q.y)).collect()),
                holes: b.holes.iter().map(|h| Polygon::from_points(h.points.iter().map(|q| Point::new(n * q.x, n * q.y)).collect())).collect(),
            };
            return expolygon_location(&scaled, &Point::new(sx, sy)) == Some(true);
        }
        true
    }

    /// nfpplacer.hpp:407-458 `minimizeCircle(sh)` / :460-463 `boundingCircle(sh)`: the smallest circle around the
    /// contour found by the subplex optimizer (30 evaluations, relative score difference 1e-3) over the
    /// offset of the centre from the bounding box's, in units of the box diagonal; the radius is the score.
    pub fn bounding_circle(sh: &ExPolygon) -> super::libnest2d::_Circle {
        use crate::arrange::nlopt_optimizer::{bound, NloptOptimizer, StopCriteria};
        let ctr = &sh.contour.points;
        if ctr.is_empty() {
            return super::libnest2d::_Circle::new(Point::new(0, 0), 0.0);
        }
        let bb = super::libnest2d::bounding_box(sh);
        let capprx = bb.center();
        let rapprx = distance(&bb.min_corner(), &bb.max_corner());
        let mut solver = NloptOptimizer::subplex(StopCriteria { max_iterations: 30, relative_score_difference: 1e-3, ..Default::default() });
        let centre = |xf: f64, yf: f64| -> Point {
            // `getX(capprx) + rapprx*xf`: contracted, fma(rapprx, xf, x)
            let xt = rapprx.mul_add(xf, capprx.x as i32 as f64).round() as i32;
            let yt = rapprx.mul_add(yf, capprx.y as i32 as f64).round() as i32;
            Point::new(xt as i64, yt as i64)
        };
        let mut f = |x: &[f64]| -> f64 {
            let centr = centre(x[0], x[1]);
            // std::max_element: the first largest
            let mut mx = f64::MIN;
            let mut first = true;
            for v in ctr {
                let d = distance(v, &centr);
                if first || mx < d {
                    mx = d;
                    first = false;
                }
            }
            mx
        };
        let result = solver.optimize(&mut f, &[0.0, 0.0], &[bound(-1.0, 1.0), bound(-1.0, 1.0)]);
        let cc = centre(result.optimum[0], result.optimum[1]);
        super::libnest2d::_Circle::new(cc, result.score)
    }

    /// placer_boilerplate.hpp:25-49 `class PackResult`: the placed item's translation and rotation (when it
    /// fits), the overfit and the score.
    #[derive(Clone)]
    pub struct PackResult {
        pub item: Option<_Item>,
        pub move_: Point,
        pub rot_: f64,
        pub overfit_: f64,
        pub score_: f64,
    }

    impl PackResult {
        /// placer_boilerplate.hpp:34-38 `PackResult(Item&)`.
        fn of_item(item: &_Item) -> Self {
            PackResult { item: Some(item.clone()), move_: item.translation(), rot_: item.rotation(), overfit_: 1.0, score_: -1.11 }
        }
        /// placer_boilerplate.hpp:40-41 `PackResult(double overfit)`.
        fn of_overfit(overfit: f64) -> Self {
            PackResult { item: None, move_: Point::new(0, 0), rot_: 0.0, overfit_: overfit, score_: -1.11 }
        }
        /// `operator bool()`.
        pub fn ok(&self) -> bool {
            self.item.is_some()
        }
    }

    /// nfpplacer.hpp:760-768 `struct Optimum`.
    #[derive(Debug, Clone, Copy)]
    struct Optimum {
        relpos: f64,
        nfpidx: usize,
        hidx: i32,
    }

    /// boost_alg.hpp:405-412 `boundingBox(const Shapes&, MultiPolygonTag)`: `boost::geometry::envelope` of
    /// the exterior rings; `defined` stays false.
    pub fn bounding_box_shapes(shapes: &[ExPolygon]) -> _Box {
        let mut pts: Vec<Point> = Vec::new();
        for s in shapes {
            pts.extend(s.contour.points.iter().copied());
        }
        super::libnest2d::bounding_box_path(&pts)
    }

    /// nfpplacer.hpp:539-549 `overfit(const Box& bb, const Box& bin)`: the widths and heights the box
    /// exceeds the bin by (int64 differences).
    pub fn overfit_box_box(bb: &_Box, bin: &_Box) -> f64 {
        let wdiff = bb.width() as i64 - bin.width() as i64;
        let hdiff = bb.height() as i64 - bin.height() as i64;
        let mut diff = 0.0;
        if wdiff > 0 {
            diff += wdiff as f64;
        }
        if hdiff > 0 {
            diff += hdiff as f64;
        }
        diff
    }

    /// nfpplacer.hpp:459-1405 `template<class RawShape, class TBin> class _NofitPolyPlacer` for a box bin
    /// (`TBin = Box`), as far as `_trypack` reaches. The placed items are held by value (the C++ holds
    /// references to the caller's items).
    pub struct NofitPolyPlacer {
        /// `sl::boundingBox(bin_)`, which the placer uses for the NFPs and the placement (for a box bin, the bin).
        pub bin_: _Box,
        /// The bin itself.
        pub nest_bin: NestBin,
        pub items_: Vec<_Item>,
        pub config_: super::libnest2d::NfpPConfig,
        pub norm_: f64,
        pub score_: f64,
        pub merged_pile_: Vec<ExPolygon>,
    }

    impl NofitPolyPlacer {
        /// nfpplacer.hpp:493-500 the constructor: `norm_ = sqrt(abs(sl::area(bin)))`, the area of the box as
        /// an int64.
        pub fn new(bin: _Box) -> Self {
            let area = bin.width() as i64 * bin.height() as i64;
            NofitPolyPlacer {
                bin_: bin,
                nest_bin: NestBin::Box(bin),
                items_: Vec::new(),
                config_: super::libnest2d::NfpPConfig::default(),
                norm_: (area.abs() as f64).sqrt(),
                score_: 0.0,
                merged_pile_: Vec::new(),
            }
        }

        /// nfpplacer.hpp:493-500 the constructor for any bin: `norm_ = sqrt(abs(sl::area(bin)))`.
        pub fn new_bin(bin: NestBin) -> Self {
            if let NestBin::Box(b) = bin {
                return Self::new(b);
            }
            let norm = bin.area().abs().sqrt();
            NofitPolyPlacer {
                bin_: bin.bounding_box(),
                nest_bin: bin,
                items_: Vec::new(),
                config_: super::libnest2d::NfpPConfig::default(),
                norm_: norm,
                score_: 0.0,
                merged_pile_: Vec::new(),
            }
        }

        /// placer_boilerplate.hpp:62-64 `configure(config)`.
        pub fn configure(&mut self, config: super::libnest2d::NfpPConfig) {
            self.config_ = config;
        }

        /// nfpplacer.hpp:601-605 / placer_boilerplate.hpp:72-75 `preload(packeditems)`.
        pub fn preload(&mut self, packeditems: &[_Item]) {
            self.items_.extend(packeditems.iter().cloned());
            // nfpplacer.hpp:603-604
            if let Some(on_preload) = self.config_.on_preload.clone() {
                let refs: Vec<&_Item> = packeditems.iter().collect();
                on_preload(&refs, &mut self.config_);
            }
        }

        /// nfpplacer.hpp:577-585 `accept(r)`.
        pub fn accept(&mut self, r: &PackResult) {
            if let Some(it) = &r.item {
                let mut item = it.clone();
                item.set_translation(r.move_);
                item.set_rotation(r.rot_);
                self.merged_pile_ = {
                    let mut all = self.merged_pile_.clone();
                    all.push(item.transformed_shape());
                    super::nfp::merge(&all)
                };
                self.items_.push(item);
                self.score_ += r.score_;
            }
        }

        /// nfpplacer.hpp:1215-1363 `finalAlign(Box bbin)`: the translation that aligns the pile of placed items
        /// with the bin (CENTER, the corners or the user-defined point), corrected so the pile's convex hull
        /// stays inside the bin and clear of the fixed items. Applied to the placer's items that are not
        /// virtual objects; returned so the caller can move its own items (the C++ placer holds references).
        /// None when the items are not moved.
        pub fn final_align(&mut self) -> Option<Point> {
            use super::libnest2d::{bounding_box, bounding_box_of_boxes, NfpPConfigAlignment};
            // nfpplacer.hpp:1201-1213 `finalAlign(_Circle cbin)`: the pile's bounding circle onto the bin's centre
            // (every item, virtual or not); nfpplacer.hpp:1196-1199 the polygon bin aligns to its bounding box.
            if let NestBin::Circle(cbin) = &self.nest_bin {
                if self.items_.is_empty() || self.config_.alignment == NfpPConfigAlignment::DontAlign {
                    return None;
                }
                let m: Vec<ExPolygon> = self.items_.iter().map(|i| i.transformed_shape()).collect();
                let c = bounding_circle(&convex_hull_shapes(&m));
                let d = Point::new(
                    (cbin.center().x as i32).wrapping_sub(c.center().x as i32) as i64,
                    (cbin.center().y as i32).wrapping_sub(c.center().y as i32) as i64,
                );
                for item in self.items_.iter_mut() {
                    item.translate(&d);
                }
                return Some(d);
            }
            use super::nfp::{correct_nfp_position, nfp_convex_only, nfp_inner_rect_bed, rightmost_up_vertex, subtract};
            let bbin = self.bin_;
            if self.items_.is_empty() || self.config_.alignment == NfpPConfigAlignment::DontAlign {
                return None;
            }
            let mut bb = _Box::default();
            for item in &self.items_ {
                if !item.is_virt_object {
                    bb = bounding_box_of_boxes(&item.bounding_box(), &bb);
                }
            }
            let (ci, cb) = match self.config_.alignment {
                NfpPConfigAlignment::Center => (bb.center(), bbin.center()),
                NfpPConfigAlignment::BottomLeft => (bb.min_corner(), bbin.min_corner()),
                NfpPConfigAlignment::BottomRight => (
                    Point::new(bb.max_corner().x, bb.min_corner().y),
                    Point::new(bbin.max_corner().x, bbin.min_corner().y),
                ),
                NfpPConfigAlignment::TopLeft => (
                    Point::new(bb.min_corner().x, bb.max_corner().y),
                    Point::new(bbin.min_corner().x, bbin.max_corner().y),
                ),
                NfpPConfigAlignment::TopRight => (bb.max_corner(), bbin.max_corner()),
                NfpPConfigAlignment::UserDefined => (bb.center(), self.config_.best_object_pos),
                NfpPConfigAlignment::DontAlign => (Point::new(0, 0), Point::new(0, 0)),
            };
            let sub = |a: &Point, b: &Point| {
                Point::new((a.x as i32).wrapping_sub(b.x as i32) as i64, (a.y as i32).wrapping_sub(b.y as i32) as i64)
            };
            let add = |a: &Point, b: &Point| {
                Point::new((a.x as i32).wrapping_add(b.x as i32) as i64, (a.y as i32).wrapping_add(b.y as i32) as i64)
            };
            let mut d = sub(&cb, &ci);
            // BBS make sure the item won't clash with excluded regions
            let mut objs_bed: Vec<ExPolygon> = Vec::new();
            let mut objs_excl: Vec<ExPolygon> = Vec::new();
            let mut excludes: Vec<ExPolygon> = Vec::new();
            for item in &self.items_ {
                if item.is_fixed() {
                    excludes.push(item.transformed_shape());
                    continue;
                }
                objs_bed.push(item.transformed_shape());
                objs_excl.push(if item.use_raw_shape() { item.expected_infl_trans_shape() } else { item.transformed_shape() });
            }
            if objs_bed.is_empty() {
                return None;
            }
            {
                let hull_bed = convex_hull_shapes(&objs_bed);
                let hull_excl = convex_hull_shapes(&objs_excl);
                // calcExclNfp
                let mut nfps: Vec<ExPolygon> = Vec::with_capacity(excludes.len());
                let sliding_item = _Item::new(hull_excl.clone());
                for stationary in &excludes {
                    let mut subnfp_r = nfp_convex_only(stationary, &hull_excl);
                    correct_nfp_position(&mut subnfp_r, stationary, &sliding_item);
                    nfps.push(subnfp_r.0);
                }
                if !nfps.is_empty() {
                    let offset = sub(&rightmost_up_vertex(&hull_bed), &rightmost_up_vertex(&hull_excl));
                    for nfp in nfps.iter_mut() {
                        super::libnest2d::translate(nfp, &offset);
                    }
                }
                let inner_nfp = nfp_inner_rect_bed(&bbin, &hull_bed).0;
                if inner_nfp.contour.points.is_empty() {
                    return None;
                }
                let mut a = inner_nfp.contour.area();
                for hole in &inner_nfp.holes {
                    a -= -hole.area();
                }
                if a == 0.0 {
                    let inner_bb = bounding_box(&inner_nfp);
                    let (min_corner, max_corner) = (inner_bb.min_corner(), inner_bb.max_corner());
                    if min_corner.x == max_corner.x && min_corner.y == max_corner.y {
                        for nfp in &nfps {
                            if point_within(&min_corner, nfp) {
                                return None;
                            }
                        }
                        nfps = vec![inner_nfp];
                    } else {
                        let mut clip: Vec<Polygon> = Vec::new();
                        for e in &nfps {
                            clip.push(e.contour.clone());
                            clip.extend(e.holes.iter().cloned());
                        }
                        let lines = crate::clipper_utils::diff_pl_clib(&[Polyline::from_points(vec![min_corner, max_corner])], &clip);
                        let band_delta = ((crate::libslic3r::EPSILON / crate::libslic3r::scaling_factor()) as f32 / 10.0f32) as f64;
                        let mut out = Vec::with_capacity(lines.len());
                        for line in &lines {
                            if line.points.len() < 2 || line.points[0] == line.points[line.points.len() - 1] {
                                continue;
                            }
                            for p in crate::clipper_utils::offset_polyline(line, band_delta) {
                                if p.points.len() < 3 {
                                    continue;
                                }
                                out.push(ExPolygon::new(p));
                            }
                        }
                        nfps = out;
                    }
                } else {
                    nfps = subtract(&[inner_nfp], &nfps);
                }
                if nfps.is_empty() {
                    return None;
                }
                let hull_bed_item = _Item::new(hull_bed.clone());
                let hull_bed_ref = hull_bed_item.reference_vertex();
                let diff = sub(&hull_bed_ref, &bounding_box(&hull_bed).center());
                let ref_aligned = add(&cb, &diff);
                let ref_aligned_is_ok = nfps.iter().any(|nfp| point_within(&ref_aligned, nfp));
                if !ref_aligned_is_ok {
                    let ref_projected = crate::ex_polygon::projection_onto(&nfps, &ref_aligned);
                    d = add(&d, &sub(&ref_projected, &ref_aligned));
                }
            }
            for item in self.items_.iter_mut() {
                if !item.is_virt_object {
                    item.translate(&d);
                }
            }
            Some(d)
        }

        /// nfpplacer.hpp:1407-1417 `placeOutsideOfBin(item)`: moves the item's bounding box to the right of
        /// the bin's top right corner (int32 coordinates).
        fn place_outside_of_bin(&self, item: &mut _Item) {
            let bb = item.bounding_box();
            let binbb = self.bin_;
            let v = Point::new(bb.max_corner().x, bb.min_corner().y);
            let dx = (binbb.max_corner().x as i32).wrapping_sub(v.x as i32);
            let dy = (binbb.max_corner().y as i32).wrapping_sub(v.y as i32);
            item.translate(&Point::new(dx as i64, dy as i64));
        }

        /// nfpplacer.hpp:793-1061 `_trypack(item, remaining)` (the remaining items reach
        /// `config_.before_packing`; the progress messages and SVG output are left out). The optimizer runs
        /// sequentially, as `__parallel::enumerate` does with the deferred policy; with `parallel` the C++ runs
        /// the same independent calls on threads, with the same results.
        pub fn _trypack(&mut self, item: &mut _Item, remaining: &[_Item]) -> PackResult {
            use super::libnest2d::{bounding_box_of_boxes, distance, is_inside_box_box, NfpPConfigAlignment};
            use crate::arrange::nlopt_optimizer::{bound, NloptOptimizer, OptResult, StopCriteria};

            let mut can_pack = false;
            let mut global_score = f64::MAX;

            let initial_tr = item.translation();
            let initial_rot = item.rotation();
            let initial_infl = item.inflation();
            let mut final_tr = Point::new(0, 0);
            let mut final_rot = initial_rot;
            let mut final_infl = item.inflation();
            let mut final_use_raw_shape = false;

            let bin = self.bin_;
            let norm = self.norm_;
            let pbb = bounding_box_shapes(&self.merged_pile_);
            let binbb = self.bin_;
            let mut origin = binbb.center();
            if self.config_.alignment == NfpPConfigAlignment::BottomLeft {
                origin = binbb.min_corner();
            }
            let alignment = self.config_.alignment;
            let object_function = self.config_.object_function.clone();
            let items_refs: Vec<_Item> = self.items_.clone();

            // nfpplacer.hpp:826-867 the kernel of the object function
            let objfunc = |item: &_Item| -> f64 {
                if let Some(of) = &object_function {
                    let refs: Vec<&_Item> = items_refs.iter().collect();
                    return of(item, &refs);
                }
                let ibb = item.bounding_box();
                let fullbb = bounding_box_of_boxes(&pbb, &ibb);
                let mut score = distance(&ibb.center(), &origin);
                if alignment == NfpPConfigAlignment::BottomLeft {
                    score = ((ibb.center().y as i32).wrapping_sub(origin.y as i32)).abs() as f64;
                }
                score /= norm;
                // ins_check
                score += if alignment == NfpPConfigAlignment::DontAlign {
                    if !is_inside_box_box(&fullbb, &binbb) {
                        norm
                    } else {
                        0.0
                    }
                } else {
                    let mut miss = overfit_box_box(&fullbb, &bin);
                    miss = if miss > 0.0 { miss } else { 0.0 };
                    miss.powf(2.0)
                };
                score
            };

            // nfpplacer.hpp:872 `Pile merged_pile = merged_pile_;`
            let merged_pile = self.merged_pile_.clone();
            let allowed: Vec<(f64, crate::Coord)> = item.allowed_rotations.clone();
            for (rot, infl) in allowed {
                // nfpplacer.hpp:876-892
                item.set_inflation(infl);
                item.set_translation(initial_tr);
                item.set_rotation(initial_rot + rot);
                item.set_use_raw_shape(infl == 0 && initial_infl > 0);
                let _ = item.bounding_box();
                self.place_outside_of_bin(item);
                if item.use_raw_shape() {
                    item.cache_expected_infl_trans_shape(initial_infl);
                }
                let refs: Vec<&_Item> = self.items_.iter().collect();
                let nfps = calcnfp(&refs, item, &binbb);
                if nfps.is_empty() {
                    continue;
                }
                let iv = item.reference_vertex();
                let startpos = item.translation();
                let mut ecache: Vec<EdgeCache> = Vec::with_capacity(nfps.len());
                for nfp in &nfps {
                    let mut ec = EdgeCache::new(nfp);
                    ec.accuracy(self.config_.accuracy as f64);
                    ecache.push(ec);
                }
                // rawobjfunc: d = (v - iv) + startpos
                let rawobjfunc = |v: Point, itm: &mut _Item| -> f64 {
                    let d = Point::new(
                        ((v.x as i32).wrapping_sub(iv.x as i32)).wrapping_add(startpos.x as i32) as i64,
                        ((v.y as i32).wrapping_sub(iv.y as i32)).wrapping_add(startpos.y as i32) as i64,
                    );
                    itm.set_translation(d);
                    objfunc(itm)
                };
                let get_nfp_point = |opt: &Optimum| -> Point {
                    if opt.hidx < 0 {
                        ecache[opt.nfpidx].coords(opt.relpos)
                    } else {
                        ecache[opt.nfpidx].coords_hole(opt.hidx as usize, opt.relpos)
                    }
                };
                let mut optimum = Optimum { relpos: 0.0, nfpidx: 0, hidx: -1 };
                let mut best_score = f64::MAX;
                // nfpplacer.hpp:927-928
                if let Some(before_packing) = &self.config_.before_packing {
                    let refs: Vec<&_Item> = self.items_.iter().collect();
                    let rem: Vec<&_Item> = remaining.iter().collect();
                    before_packing(&merged_pile, &refs, &rem);
                }
                let accuracy = self.config_.accuracy;
                // nfpplacer.hpp:770-778 `Optimizer(accuracy)`
                let solver_for = || {
                    NloptOptimizer::subplex(StopCriteria {
                        max_iterations: (1000.0f32 * accuracy).floor() as u32,
                        relative_score_difference: 1e-20,
                        ..Default::default()
                    })
                };
                for ch in 0..ecache.len() {
                    let corners = ecache[ch].corners();
                    let mut results = Vec::with_capacity(corners.len());
                    for pos in &corners {
                        let mut solver = solver_for();
                        let mut itemcpy = item.clone();
                        let mut contour_ofn = |x: &[f64]| -> f64 {
                            let op = Optimum { relpos: x[0], nfpidx: ch, hidx: -1 };
                            rawobjfunc(get_nfp_point(&op), &mut itemcpy)
                        };
                        take_pin_exception();
                        let r = solver.optimize(&mut contour_ofn, &[*pos], &[bound(0.0, 1.0)]);
                        // nfpplacer.hpp:962-968: an exception from the object function reaches NLopt's C++ wrapper
                        // (nlopt.hpp myfunc: forced stop with NLOPT_FAILURE, then mythrow: std::runtime_error), passes
                        // the boilerplate (it catches nlopt::forced_stop only) and is caught here: results[n] stays
                        // the value-initialized OptResult (score 0, optimum 0)
                        results.push(if take_pin_exception() { OptResult { resultcode: 0, optimum: vec![0.0], score: 0.0 } } else { r });
                    }
                    // std::min_element: the first of the smallest scores
                    let mut mr = 0usize;
                    for k in 1..results.len() {
                        if results[k].score < results[mr].score {
                            mr = k;
                        }
                    }
                    if !results.is_empty() && results[mr].score < best_score {
                        optimum = Optimum { relpos: results[mr].optimum[0], nfpidx: ch, hidx: -1 };
                        best_score = results[mr].score;
                    }
                    for hidx in 0..ecache[ch].hole_count() {
                        let hcorners = ecache[ch].corners_hole(hidx);
                        let mut results = Vec::with_capacity(hcorners.len());
                        for pos in &hcorners {
                            let mut solver = solver_for();
                            let mut itmcpy = item.clone();
                            let mut hole_ofn = |x: &[f64]| -> f64 {
                                let op = Optimum { relpos: x[0], nfpidx: ch, hidx: hidx as i32 };
                                rawobjfunc(get_nfp_point(&op), &mut itmcpy)
                            };
                            take_pin_exception();
                            let r = solver.optimize(&mut hole_ofn, &[*pos], &[bound(0.0, 1.0)]);
                            // nfpplacer.hpp:1006-1015, as for the contour
                            results.push(if take_pin_exception() { OptResult { resultcode: 0, optimum: vec![0.0], score: 0.0 } } else { r });
                        }
                        let mut hmr = 0usize;
                        for k in 1..results.len() {
                            if results[k].score < results[hmr].score {
                                hmr = k;
                            }
                        }
                        if !results.is_empty() && results[hmr].score < best_score {
                            optimum = Optimum { relpos: results[hmr].optimum[0], nfpidx: ch, hidx: hidx as i32 };
                            best_score = results[hmr].score;
                        }
                    }
                }
                if best_score < global_score {
                    let p = get_nfp_point(&optimum);
                    final_tr = Point::new(
                        ((p.x as i32).wrapping_sub(iv.x as i32)).wrapping_add(startpos.x as i32) as i64,
                        ((p.y as i32).wrapping_sub(iv.y as i32)).wrapping_add(startpos.y as i32) as i64,
                    );
                    final_rot = initial_rot + rot;
                    final_infl = infl;
                    final_use_raw_shape = item.use_raw_shape();
                    can_pack = true;
                    global_score = best_score;
                }
            }

            // nfpplacer.hpp:1039-1061
            if can_pack {
                item.set_inflation(final_infl);
                item.set_translation(final_tr);
                item.set_rotation(final_rot);
                item.set_use_raw_shape(final_use_raw_shape);
                if item.use_raw_shape() {
                    item.cache_expected_infl_trans_shape(initial_infl);
                }
                let mut ret = PackResult::of_item(item);
                ret.score_ = global_score;
                ret
            } else {
                item.set_inflation(initial_infl);
                item.set_translation(initial_tr);
                item.set_rotation(initial_rot);
                item.set_use_raw_shape(false);
                PackResult::of_overfit(f64::MAX)
            }
        }
    }

    /// boost::geometry::within(point, polygon) for the backend's counter-clockwise open ExPolygon
    /// (boost_alg.hpp:371-375): strictly inside the contour and outside every hole (a point on an edge is
    /// not within), decided with exact integer orientation tests.
    fn point_within(p: &Point, sh: &ExPolygon) -> bool {
        fn ring(pts: &[Point], p: &Point) -> Option<bool> {
            // Some(true) inside, Some(false) outside, None on the boundary
            let n = pts.len();
            if n < 3 {
                return Some(false);
            }
            let mut inside = false;
            for i in 0..n {
                let a = pts[i];
                let b = pts[(i + 1) % n];
                let cross = (b.x as i128 - a.x as i128) * (p.y as i128 - a.y as i128) - (b.y as i128 - a.y as i128) * (p.x as i128 - a.x as i128);
                if cross == 0 && p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x) && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y) {
                    return None;
                }
                if (a.y > p.y) != (b.y > p.y) {
                    let lhs = (p.x as i128 - a.x as i128) * (b.y as i128 - a.y as i128);
                    let rhs = (b.x as i128 - a.x as i128) * (p.y as i128 - a.y as i128);
                    let left = if b.y > a.y { lhs < rhs } else { lhs > rhs };
                    if left {
                        inside = !inside;
                    }
                }
            }
            Some(inside)
        }
        match ring(&sh.contour.points, p) {
            Some(true) => {}
            _ => return false,
        }
        for h in &sh.holes {
            match ring(&h.points, p) {
                Some(false) => {}
                _ => return false,
            }
        }
        true
    }


    /// nfpplacer.hpp:160-165 `struct ContourCache`.
    #[derive(Debug, Clone, Default)]
    pub struct ContourCache {
        pub corners: RefCell<Vec<f64>>,
        pub emap: Vec<(Point, Point)>,
        pub distances: Vec<f64>,
        pub full_distance: f64,
    }

    /// nfpplacer.hpp:155-353 `template<class RawShape> class EdgeCache`: the edges of a shape's contour and
    /// holes with their running lengths, the starting points ("corners") of the optimizer sampled by
    /// `accuracy`, and the point at a relative distance along a contour.
    #[derive(Debug, Clone)]
    pub struct EdgeCache {
        contour_: ContourCache,
        holes_: Vec<ContourCache>,
        accuracy_: f64,
    }

    impl Default for EdgeCache {
        fn default() -> Self {
            EdgeCache { contour_: ContourCache::default(), holes_: Vec::new(), accuracy_: 1.0 }
        }
    }

    /// nfpplacer.hpp:171-174 `length(e)`: `sqrt(e.sqlength<double>())` (geometry_traits.hpp:333-339, the
    /// first product contracted into the addition, as `libnest2d::distance`).
    #[inline]
    fn length(e: &(Point, Point)) -> f64 {
        distance(&e.0, &e.1)
    }

    /// geometry_traits.hpp:455-468 `_Segment::angleToXaxis()`: `atan2(dy, dx)` of the int32 differences,
    /// plus 2*Pi when negative (signbit).
    fn angle_to_xaxis(e: &(Point, Point)) -> f64 {
        let dx = (e.1.x as i32).wrapping_sub(e.0.x as i32);
        let dy = (e.1.y as i32).wrapping_sub(e.0.y as i32);
        let mut a = (dy as f64).atan2(dx as f64);
        if a.is_sign_negative() {
            a += 2.0 * std::f64::consts::PI; // Pi_2 (common.hpp:100)
        }
        a
    }

    /// nfpplacer.hpp:176-217 the contour part of `createCache`: the edges between consecutive points and,
    /// when the first and last points differ, the closing edge.
    fn create_contour_cache(pts: &[Point]) -> ContourCache {
        let mut cc = ContourCache::default();
        cc.distances.reserve(pts.len());
        for k in 1..pts.len() {
            cc.emap.push((pts[k - 1], pts[k]));
            cc.full_distance += length(cc.emap.last().expect("edge"));
            cc.distances.push(cc.full_distance);
        }
        // `*sl::cbegin(sh) != *sl::rcbegin(sh)` (undefined for an empty contour in the C++)
        if !pts.is_empty() && pts[0] != pts[pts.len() - 1] {
            cc.emap.push((pts[pts.len() - 1], pts[0]));
            cc.full_distance += length(cc.emap.last().expect("edge"));
            cc.distances.push(cc.full_distance);
        }
        cc
    }

    impl EdgeCache {
        /// nfpplacer.hpp:303-306 `EdgeCache(const RawShape&)` (and :298-301 for an item's transformed shape).
        pub fn new(sh: &ExPolygon) -> Self {
            let mut ec = EdgeCache::default();
            ec.create_cache(sh);
            ec
        }

        /// nfpplacer.hpp:176-217 `createCache(sh)`.
        fn create_cache(&mut self, sh: &ExPolygon) {
            self.contour_ = create_contour_cache(&sh.contour.points);
            for h in &sh.holes {
                self.holes_.push(create_contour_cache(&h.points));
            }
        }

        /// nfpplacer.hpp:219-226 `stride(N)`: `round(N / pow(N, pow(accuracy, 1/3)))`, cast to `Coord` (int32).
        fn stride(&self, n: usize) -> usize {
            let nf = n as f64;
            ((nf / nf.powf(self.accuracy_.powf(1.0 / 3.0))).round() as i32) as usize
        }

        /// nfpplacer.hpp:228-256 `fetchCorners` / `fetchHoleCorners`: 0 and every S-th running length but the
        /// last, relative to the full length.
        fn fetch_corners_of(&self, cache: &ContourCache) {
            if !cache.corners.borrow().is_empty() {
                return;
            }
            let n = cache.distances.len();
            let s = self.stride(n);
            let mut corners = cache.corners.borrow_mut();
            corners.reserve(n / s + 1);
            corners.push(0.0);
            let n_1 = n.wrapping_sub(1);
            let mut i = 0usize;
            while i < n_1 {
                corners.push(cache.distances[i] / cache.full_distance);
                i += s;
            }
        }

        /// nfpplacer.hpp:258-289 `coords(cache, distance)`.
        fn coords_of(cache: &ContourCache, mut distance: f64) -> Point {
            if cache.distances.is_empty() || cache.emap.is_empty() {
                return Point::new(0, 0);
            }
            // Zero-perimeter contour: the only well-defined point is that single point itself.
            if cache.full_distance <= 0.0 {
                return cache.emap[0].0;
            }
            if distance > 1.0 {
                distance %= 1.0; // std::fmod
            }
            // distance is from 0.0 to 1.0, scaled up to the full length of the circumference
            let d = distance * cache.full_distance;
            let distances = &cache.distances;
            // std::lower_bound
            let idx = distances.partition_point(|v| *v < d);
            let edge = cache.emap[idx];
            // the remaining distance on the target edge
            let ed = d - if idx > 0 { distances[idx - 1] } else { 0.0 };
            let angle = angle_to_xaxis(&edge);
            let ret = edge.0;
            let ox = (ed * angle.cos()).round() as i32;
            let oy = (ed * angle.sin()).round() as i32;
            Point::new((ret.x as i32).wrapping_add(ox) as i64, (ret.y as i32).wrapping_add(oy) as i64)
        }

        /// nfpplacer.hpp:309 `accuracy(a)`.
        pub fn accuracy(&mut self, a: f64) {
            self.accuracy_ = a;
        }

        /// nfpplacer.hpp:320-322 `coords(distance)` on the contour.
        pub fn coords(&self, distance: f64) -> Point {
            Self::coords_of(&self.contour_, distance)
        }

        /// nfpplacer.hpp:324-327 `coords(hidx, distance)` on a hole.
        pub fn coords_hole(&self, hidx: usize, distance: f64) -> Point {
            Self::coords_of(&self.holes_[hidx], distance)
        }

        /// nfpplacer.hpp:329-331 `circumference()`.
        pub fn circumference(&self) -> f64 {
            self.contour_.full_distance
        }

        /// nfpplacer.hpp:333-335 `circumference(hidx)`.
        pub fn circumference_hole(&self, hidx: usize) -> f64 {
            self.holes_[hidx].full_distance
        }

        /// nfpplacer.hpp:338-341 `corners()`.
        pub fn corners(&self) -> Vec<f64> {
            self.fetch_corners_of(&self.contour_);
            self.contour_.corners.borrow().clone()
        }

        /// nfpplacer.hpp:344-348 `corners(holeidx)`.
        pub fn corners_hole(&self, holeidx: usize) -> Vec<f64> {
            self.fetch_corners_of(&self.holes_[holeidx]);
            self.holes_[holeidx].corners.borrow().clone()
        }

        /// nfpplacer.hpp:351 `holeCount()`.
        pub fn hole_count(&self) -> usize {
            self.holes_.len()
        }
    }
}

/// Arrange.cpp:286-801 `template<class TBin> class AutoArranger` for a box bed (`TBin = Box`): the state the
/// object function reads (filled by the `before_packing` hook before each placement), the object function
/// itself and the hooks it installs into the placer's configuration. Not on the live path.
///
/// The two R-trees (`bgi::rtree<std::pair<Box, unsigned>, bgi::rstar<16, 4>>`, Arrange.cpp:76-77) are the
/// R*-trees of boost_rtree_rstar.rs (faithful gate ARRANGE_RSTAR_TREE), whose query order the object function
/// sums in. The earlier arm keeps them as insertion-ordered lists, which agree with the trees up to 16
/// elements (one leaf node, insertion order) only.
pub mod auto_arranger {
    use super::libnest2d::{bounding_box_of_boxes, distance, NfpPConfig, NfpPConfigAlignment, _Box, _Item, LARGE_COST_TO_REJECT};
    use super::{fill_config, fixed_overfit, ArrangeParams, BIG_ITEM_TRESHOLD};
    use crate::geometry::{ExPolygon, Point};
    use std::cell::RefCell;
    use std::rc::Rc;

    /// Arrange.cpp:76 `using SpatElement = std::pair<Box, unsigned>`.
    pub type SpatElement = (_Box, u32);

    /// The mutable members of Arrange.cpp:286-321 the hooks write and the object function reads.
    #[derive(Clone)]
    pub struct AutoArranger {
        /// `sl::boundingBox(m_bin)` (for a box bed, the bin).
        pub m_bin: _Box,
        /// The bin itself (`TBin` = `Box`, `Circle` or `ExPolygon`).
        pub m_nest_bin: super::nfpplacer::NestBin,
        pub m_bin_area: f64,
        pub m_norm: f64,
        pub m_rtree: Vec<SpatElement>,
        pub m_smallsrtree: Vec<SpatElement>,
        /// The same two indexes as the pin's R*-trees (boost_rtree_rstar.rs), filled in the same order;
        /// queried instead of the insertion-ordered lists under the faithful gate ARRANGE_RSTAR_TREE.
        pub m_rtree_rs: crate::boost_rtree_rstar::RStarTree<u32>,
        pub m_smallsrtree_rs: crate::boost_rtree_rstar::RStarTree<u32>,
        pub m_merged_pile: Vec<ExPolygon>,
        pub m_pilebb: _Box,
        pub m_remaining: Vec<_Item>,
        pub m_items: Vec<_Item>,
        pub m_excluded_and_extru_cali_regions: Vec<_Box>,
        pub m_item_count: usize,
        pub params: ArrangeParams,
        pub starting_point: NfpPConfigAlignment,
    }

    /// boost::geometry::intersects of two closed boxes (`bgi::intersects(ibb)`): touching counts.
    fn boxes_intersect(a: &_Box, b: &_Box) -> bool {
        let (amin, amax, bmin, bmax) = (a.min_corner(), a.max_corner(), b.min_corner(), b.max_corner());
        !(amax.x < bmin.x || bmax.x < amin.x || amax.y < bmin.y || bmax.y < amin.y)
    }

    /// `rtree::query(bgi::intersects(ibb))` of a one-leaf R*-tree: the elements whose box intersects `ibb`, in
    /// insertion order.
    fn query_intersects(index: &[SpatElement], ibb: &_Box) -> Vec<SpatElement> {
        index.iter().filter(|e| boxes_intersect(&e.0, ibb)).copied().collect()
    }

    /// `rtree::query(bgi::intersects(ibb), std::back_inserter(result))` (Arrange.cpp 454-460, 571-575) on the
    /// R*-tree itself (boost_rtree_rstar.rs): the elements in the order the tree's nodes hold them, which
    /// beyond 16 elements is not the insertion order. The boxes are `_Box<Slic3r::Point>` with `int32_t`
    /// coordinates in the pin.
    fn query_intersects_rstar(index: &crate::boost_rtree_rstar::RStarTree<u32>, ibb: &_Box) -> Vec<SpatElement> {
        index
            .query_intersects(&to_rbox(ibb))
            .into_iter()
            .map(|(b, i)| {
                let mut bb = _Box::default();
                *bb.min_corner_mut() = Point::new(b.min[0] as i64, b.min[1] as i64);
                *bb.max_corner_mut() = Point::new(b.max[0] as i64, b.max[1] as i64);
                (bb, i)
            })
            .collect()
    }

    /// A box with the pin's `coord_t` (`int32_t`) coordinates.
    fn to_rbox(b: &_Box) -> crate::boost_rtree_rstar::RBox {
        crate::boost_rtree_rstar::RBox::new(
            [b.min_corner().x as i32, b.min_corner().y as i32],
            [b.max_corner().x as i32, b.max_corner().y as i32],
        )
    }

    /// Faithful gate ARRANGE_RSTAR_TREE: query the R*-trees (boost_rtree_rstar.rs) rather than the
    /// insertion-ordered lists, which agree with them up to 16 elements only.
    fn arrange_rstar_tree() -> bool {
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| crate::faithful_gate("ARRANGE_RSTAR_TREE"))
    }

    /// `rtree::bounds()`: the box of all elements.
    fn rtree_bounds(index: &[SpatElement]) -> _Box {
        let mut minx = i64::MAX;
        let mut miny = i64::MAX;
        let mut maxx = i64::MIN;
        let mut maxy = i64::MIN;
        for (b, _) in index {
            minx = minx.min(b.min_corner().x);
            miny = miny.min(b.min_corner().y);
            maxx = maxx.max(b.max_corner().x);
            maxy = maxy.max(b.max_corner().y);
        }
        let mut bb = _Box::default();
        *bb.min_corner_mut() = Point::new(minx, miny);
        *bb.max_corner_mut() = Point::new(maxx, maxy);
        bb
    }

    impl AutoArranger {
        /// Arrange.cpp:323-326 `norm(val)`: `double(val) / m_norm`.
        pub fn norm(&self, val: f64) -> f64 {
            val / self.m_norm
        }

        /// Arrange.cpp:333-347 `dist_for_BOTTOM_LEFT(ibb, origin_pack)`.
        pub fn dist_for_bottom_left(&self, ibb: &_Box, origin_pack: &Point) -> f64 {
            let dist_corner_y = ((ibb.min_corner().y as i32).wrapping_sub(origin_pack.y as i32)) as f64;
            let dist_corner_x = ((ibb.min_corner().x as i32).wrapping_sub(origin_pack.x as i32)) as f64;
            // occupy as few rows as possible if we have rotations
            let mut bindist = ((ibb.max_corner().y as i32).wrapping_sub(ibb.min_corner().y as i32)) as f64;
            if dist_corner_x >= 0.0 && dist_corner_y >= 0.0 {
                // `dist_corner_y + 1 * dist_corner_x` (the product by 1 contracted: exact)
                bindist += 1.0f64.mul_add(dist_corner_x, dist_corner_y);
            } else {
                if dist_corner_x < 0.0 {
                    bindist = 10.0f64.mul_add(-dist_corner_x, bindist);
                }
                if dist_corner_y < 0.0 {
                    bindist = 10.0f64.mul_add(-dist_corner_y, bindist);
                }
            }
            self.norm(bindist)
        }

        /// Arrange.cpp:349-360 `dist_to_bin(ibb, origin_pack, starting_point_alignment)`.
        pub fn dist_to_bin(&self, ibb: &_Box, origin_pack: &Point, starting_point_alignment: NfpPConfigAlignment) -> f64 {
            if starting_point_alignment == NfpPConfigAlignment::BottomLeft {
                self.norm(distance(&ibb.min_corner(), origin_pack))
            } else if starting_point_alignment == NfpPConfigAlignment::TopRight {
                self.norm(distance(&ibb.max_corner(), origin_pack))
            } else {
                self.norm(distance(&ibb.center(), origin_pack))
            }
        }

        /// Arrange.cpp:367-636 `objfunc(item, origin_pack)`: the score and the full bounding box. clang
        /// contracts `a*b + c*d` into `fma(a, b, c*d)` and `s += a*b` into `fma(a, b, s)`; the same here.
        pub fn objfunc(&self, item: &_Item, origin_pack: &Point) -> (f64, _Box) {
            let bin_area = self.m_bin_area;
            let spatindex = &self.m_rtree;
            let smalls_spatindex = &self.m_smallsrtree;
            let is_big = |a: f64| a / bin_area > BIG_ITEM_TRESHOLD;

            let ibb = item.bounding_box();
            let fullbb = bounding_box_of_boxes(&self.m_pilebb, &ibb);
            let bigbb = if spatindex.is_empty() { fullbb } else { rtree_bounds(spatindex) };

            let mut score;
            let item_area = item.area();
            let bigitems = is_big(item_area) || spatindex.is_empty();
            #[derive(PartialEq)]
            enum Case {
                BigItem,
                LastBigItem,
                SmallItem,
            }
            let compute_case = if !self.params.is_seq_print && bigitems && !self.m_remaining.is_empty() {
                Case::BigItem
            } else if bigitems && self.m_remaining.is_empty() {
                Case::LastBigItem
            } else {
                Case::SmallItem
            };

            match compute_case {
                Case::BigItem => {
                    let minc = ibb.min_corner();
                    let maxc = ibb.max_corner();
                    let top_left = Point::new(minc.x, maxc.y);
                    let bottom_right = Point::new(maxc.x, minc.y);
                    let cc = fullbb.center();
                    let dists = [
                        distance(&minc, &cc),
                        distance(&maxc, &cc),
                        distance(&ibb.center(), &cc),
                        distance(&top_left, &cc),
                        distance(&bottom_right, &cc),
                    ];
                    // std::min_element: the first smallest
                    let mut mn = dists[0];
                    for d in &dists[1..] {
                        if *d < mn {
                            mn = *d;
                        }
                    }
                    let mut dist = self.norm(mn);
                    if self.starting_point == NfpPConfigAlignment::BottomLeft {
                        let bindist = self.dist_for_bottom_left(&ibb, origin_pack);
                        score = 0.2f64.mul_add(dist, 0.8 * bindist);
                    } else {
                        dist = self.dist_to_bin(&ibb, origin_pack, self.starting_point);
                        let mut alignment_score = 1.0;
                        let index = if is_big(item_area) { spatindex } else { smalls_spatindex };
                        let result = if arrange_rstar_tree() {
                            query_intersects_rstar(if is_big(item_area) { &self.m_rtree_rs } else { &self.m_smallsrtree_rs }, &ibb)
                        } else {
                            query_intersects(index, &ibb)
                        };
                        for e in &result {
                            let p = &self.m_items[e.1 as usize];
                            let parea = p.area();
                            if (1.0 - parea / item_area).abs() < 1e-6 {
                                let bb = bounding_box_of_boxes(&p.bounding_box(), &ibb);
                                // `bb.area()`: `_Box::area<TCompute>()`, an int64 product
                                let bbarea = (bb.width() as i64 * bb.height() as i64) as f64;
                                let ascore = 1.0 - (item_area + parea) / bbarea;
                                if ascore < alignment_score {
                                    alignment_score = ascore;
                                }
                            }
                        }
                        let density = (self.norm(fullbb.width() as f64) * self.norm(fullbb.height() as f64)).sqrt();
                        let r = self.m_remaining.len() as f64 / self.m_item_count as f64;
                        let ibb_area = (ibb.width() as i64 * ibb.height() as i64) as f64;
                        let alignment_weight = f64::max(0.3, 0.6 * item_area / ibb_area);
                        if result.is_empty() {
                            score = 0.50f64.mul_add(dist, 0.50 * density);
                        } else {
                            // ((1 - 0.2 - aw) * dist + (1 - R) * 0.2 * density) + aw * ascore
                            let t = (1.0 - 0.2 - alignment_weight).mul_add(dist, (1.0 - r) * 0.20 * density);
                            score = alignment_weight.mul_add(alignment_score, t);
                        }
                    }
                }
                Case::LastBigItem => {
                    if self.starting_point == NfpPConfigAlignment::BottomLeft {
                        score = self.dist_for_bottom_left(&ibb, origin_pack);
                    } else if self.m_pilebb.defined {
                        score = 0.5 * self.norm(distance(&ibb.center(), &self.m_pilebb.center()));
                    } else {
                        score = 0.5 * self.norm(distance(&ibb.center(), origin_pack));
                    }
                }
                Case::SmallItem => {
                    if self.starting_point == NfpPConfigAlignment::BottomLeft {
                        score = self.dist_for_bottom_left(&ibb, origin_pack);
                    } else {
                        let a = self.norm(distance(&ibb.center(), &bigbb.center()));
                        let b = self.norm(distance(&ibb.center(), origin_pack));
                        score = 0.8f64.mul_add(a, 0.2 * b);
                    }
                }
            }

            if self.params.is_seq_print {
                let clearance_height_to_lid = self.params.clearance_height_to_lid as f64;
                let clearance_height_to_rod = self.params.clearance_height_to_rod as f64;
                let mut has_row_height_conflict = false;
                let mut has_lid_height_conflict = false;
                let ibb2 = item.bounding_box();
                let (iy1, iy2, ix1) = (ibb2.min_corner().y, ibb2.max_corner().y, ibb2.min_corner().x);
                for p in &self.m_items {
                    if p.is_virt_object {
                        continue;
                    }
                    let pbb = p.bounding_box();
                    let (px1, py1, py2) = (pbb.min_corner().x, pbb.min_corner().y, pbb.max_corner().y);
                    let inter_min = iy1.max(py1);
                    let inter_max = iy2.min(py2);
                    if iy2 < py1 {
                        has_row_height_conflict |= item.height > clearance_height_to_rod;
                    } else if inter_max - inter_min > 0 {
                        let h = if ix1 < px1 { item.height } else { p.height };
                        has_row_height_conflict |= h > clearance_height_to_rod;
                    }
                    has_lid_height_conflict |= p.height > clearance_height_to_lid;
                }
                let lambda3 = LARGE_COST_TO_REJECT * 1.1;
                let lambda4 = LARGE_COST_TO_REJECT * 1.2;
                for p in &self.m_items {
                    if p.is_virt_object {
                        continue;
                    }
                    if !crate::print::Print::is_filaments_compatible(&[item.filament_temp_type, p.filament_temp_type]) {
                        score += lambda3;
                    }
                }
                // `score += lambda4 * row + lambda4 * lid`: fma(lambda4, row, lambda4 * lid), then the addition
                score += lambda4.mul_add(has_row_height_conflict as i32 as f64, lambda4 * has_lid_height_conflict as i32 as f64);
            } else {
                let mut height_score = 0.0;
                let height_weight: f64 = 0.1;
                let index = if is_big(item_area) { spatindex } else { smalls_spatindex };
                let result = if arrange_rstar_tree() {
                    query_intersects_rstar(if is_big(item_area) { &self.m_rtree_rs } else { &self.m_smallsrtree_rs }, &ibb)
                } else {
                    query_intersects(index, &ibb)
                };
                for e in &result {
                    let p = &self.m_items[e.1 as usize];
                    let n = self.norm(distance(&ibb.center(), &p.bounding_box().center()));
                    height_score = ((item.height - p.height).abs() / self.params.printable_height as f64).mul_add(n, height_score);
                }
                if !result.is_empty() {
                    height_score /= result.len() as f64;
                    score = (1.0 - height_weight).mul_add(score, height_weight * height_score);
                }
                for p in &self.m_items {
                    if p.is_virt_object {
                        continue;
                    }
                    if !crate::print::Print::is_filaments_compatible(&[item.filament_temp_type, p.filament_temp_type]) {
                        score += LARGE_COST_TO_REJECT;
                        break;
                    }
                }
            }

            let mut extruder_id_types: std::collections::BTreeMap<i32, String> = std::collections::BTreeMap::new();
            let mut tpu_extruder_ids: std::collections::BTreeSet<i32> = std::collections::BTreeSet::new();
            for p in &self.m_items {
                if p.is_virt_object {
                    continue;
                }
                // std::map::insert keeps an existing key's value
                for (k, v) in &p.extrude_id_filament_types {
                    extruder_id_types.entry(*k).or_insert_with(|| v.clone());
                }
                for (k, v) in &p.extrude_id_filament_types {
                    if v == "TPU" {
                        tpu_extruder_ids.insert(*k);
                    }
                }
            }
            for (k, v) in &item.extrude_id_filament_types {
                if v == "TPU" {
                    tpu_extruder_ids.insert(*k);
                }
            }
            if tpu_extruder_ids.len() > 1 {
                score += LARGE_COST_TO_REJECT;
            } else if !self.params.allow_multi_materials_on_same_plate {
                let first_object = extruder_id_types.is_empty();
                // std::includes over the (key, value) pairs of two sorted maps
                let same_color_with_previous_items =
                    item.extrude_id_filament_types.iter().all(|(k, v)| extruder_id_types.get(k).map(|w| w == v).unwrap_or(false));
                if !(first_object || same_color_with_previous_items) {
                    score += LARGE_COST_TO_REJECT * 1.3;
                }
            }
            let last_extruder_cnt = extruder_id_types.len() as i32;
            for (k, v) in &item.extrude_id_filament_types {
                extruder_id_types.entry(*k).or_insert_with(|| v.clone());
            }
            let new_extruder_cnt = extruder_id_types.len() as i32;
            if !self.params.is_seq_print {
                score += (1 * (new_extruder_cnt - last_extruder_cnt)) as f64;
            }
            (score, fullbb)
        }

        /// Arrange.cpp:673-701 the `before_packing` hook: the packed items, the merged pile and its box, the
        /// remaining items, and the R-trees (big items and all items) rebuilt in item order.
        pub fn before_packing(&mut self, merged_pile: &[ExPolygon], items: &[&_Item], remaining: &[&_Item]) {
            self.m_items = items.iter().map(|i| (*i).clone()).collect();
            self.m_merged_pile = merged_pile.to_vec();
            self.m_remaining = remaining.iter().map(|i| (*i).clone()).collect();
            self.m_pilebb.defined = false;
            if !merged_pile.is_empty() {
                self.m_pilebb = super::nfpplacer::bounding_box_shapes(merged_pile);
                self.m_pilebb.defined = true;
            }
            self.m_rtree.clear();
            self.m_smallsrtree.clear();
            self.m_rtree_rs.clear();
            self.m_smallsrtree_rs.clear();
            let bin_area = self.m_bin_area;
            let is_big = |a: f64| a / bin_area > BIG_ITEM_TRESHOLD;
            for (idx, itm) in items.iter().enumerate() {
                if itm.is_virt_object {
                    continue;
                }
                if is_big(itm.area()) {
                    self.m_rtree.push((itm.bounding_box(), idx as u32));
                    self.m_rtree_rs.insert(to_rbox(&itm.bounding_box()), idx as u32);
                }
                self.m_smallsrtree.push((itm.bounding_box(), idx as u32));
                self.m_smallsrtree_rs.insert(to_rbox(&itm.bounding_box()), idx as u32);
            }
        }
    }

    /// Arrange.cpp:641-760 the constructor's configuration for a box bed: `m_bin_area`, `m_norm`,
    /// `fill_config`, the user-defined alignment, the excluded and calibration regions, the `before_packing`,
    /// `object_function` (`get_objfn`, Arrange.cpp:795-823) and `on_preload` hooks, and the BBS sort function.
    pub fn auto_arranger_config(bin: _Box, params: &ArrangeParams) -> (Rc<RefCell<AutoArranger>>, NfpPConfig) {
        auto_arranger_config_bin(super::nfpplacer::NestBin::Box(bin), params)
    }

    /// `auto_arranger_config` for any bin kind (`AutoArranger<Box>`, `<Circle>`, `<ExPolygon>`).
    pub fn auto_arranger_config_bin(nest_bin: super::nfpplacer::NestBin, params: &ArrangeParams) -> (Rc<RefCell<AutoArranger>>, NfpPConfig) {
        // `abs(sl::area(bin))`: `box.area<double>()` (geometry_traits.hpp:976-979), the circle's, the polygon's
        let bin_area = nest_bin.area().abs();
        let bin = nest_bin.bounding_box();
        let mut pconf = NfpPConfig::default();
        fill_config(&mut pconf, params);
        if (params.align_center.x - 0.5).abs() > 0.001 || (params.align_center.y - 0.5).abs() > 0.001 {
            let binbb = bin;
            let off = Point::new(
                (binbb.width() as f64 * params.align_center.x).round_ties_even() as i32 as i64,
                (binbb.height() as f64 * params.align_center.y).round_ties_even() as i32 as i64,
            );
            pconf.best_object_pos = Point::new(
                (binbb.min_corner().x as i32).wrapping_add(off.x as i32) as i64,
                (binbb.min_corner().y as i32).wrapping_add(off.y as i32) as i64,
            );
            pconf.alignment = NfpPConfigAlignment::UserDefined;
        }
        let mut excluded: Vec<_Box> = Vec::new();
        for region in &pconf.m_excluded_regions {
            excluded.push(region.bounding_box());
        }
        for region in &pconf.m_nonprefered_regions {
            excluded.push(region.bounding_box());
        }
        let state = Rc::new(RefCell::new(AutoArranger {
            m_bin: bin,
            m_nest_bin: nest_bin.clone(),
            m_bin_area: bin_area,
            m_norm: (2.0 * bin_area).sqrt(),
            m_rtree: Vec::new(),
            m_smallsrtree: Vec::new(),
            m_rtree_rs: crate::boost_rtree_rstar::RStarTree::new(),
            m_smallsrtree_rs: crate::boost_rtree_rstar::RStarTree::new(),
            m_merged_pile: Vec::new(),
            m_pilebb: _Box::default(),
            m_remaining: Vec::new(),
            m_items: Vec::new(),
            m_excluded_and_extru_cali_regions: excluded,
            m_item_count: 0,
            params: params.clone(),
            starting_point: pconf.starting_point,
        }));
        {
            let st = state.clone();
            pconf.before_packing = Some(Rc::new(move |merged_pile: &[ExPolygon], items: &[&_Item], remaining: &[&_Item]| {
                st.borrow_mut().before_packing(merged_pile, items, remaining);
            }));
        }
        pconf.object_function = Some(AutoArranger::get_objfn(&state, &pconf));
        // Arrange.cpp:733-756 the BBS sort of the items (priority, then single-colour objects first, bed
        // temperature, filament types, height, area; sequential printing: bed temperature, height, area).
        {
            let params = params.clone();
            pconf.sortfunc = Some(Rc::new(move |i1: &_Item, i2: &_Item| -> bool {
                let (p1, p2) = (i1.priority(), i2.priority());
                if p1 != p2 {
                    return p1 > p2;
                }
                let first_key = |i: &_Item| i.extrude_id_filament_types.keys().next().copied().unwrap_or(0);
                if params.is_seq_print {
                    if i1.bed_temp != i2.bed_temp {
                        i1.bed_temp > i2.bed_temp
                    } else if i1.height != i2.height {
                        i1.height < i2.height
                    } else if (i1.area() / i2.area() - 1.0).abs() > 0.2 {
                        i1.area() > i2.area()
                    } else {
                        first_key(i1) < first_key(i2)
                    }
                } else if i1.extrude_id_filament_types.len() != i2.extrude_id_filament_types.len() {
                    if i1.extrude_id_filament_types.len() == 1 || i2.extrude_id_filament_types.len() == 1 {
                        i1.extrude_id_filament_types.len() == 1
                    } else {
                        i1.extrude_id_filament_types.len() > i2.extrude_id_filament_types.len()
                    }
                } else if i1.bed_temp != i2.bed_temp {
                    i1.bed_temp > i2.bed_temp
                } else if i1.extrude_id_filament_types != i2.extrude_id_filament_types {
                    first_key(i1) < first_key(i2)
                } else if (i1.height / params.printable_height as f64 - i2.height / params.printable_height as f64).abs() > 0.05 {
                    i1.height > i2.height
                } else {
                    i1.area() > i2.area()
                }
            }));
        }
        {
            let st = state.clone();
            pconf.on_preload = Some(Rc::new(move |items: &[&_Item], cfg: &mut NfpPConfig| {
                if items.is_empty() {
                    return;
                }
                let binbb = st.borrow().m_bin;
                let starting_point = match cfg.starting_point {
                    NfpPConfigAlignment::BottomLeft => binbb.min_corner(),
                    NfpPConfigAlignment::TopRight => binbb.max_corner(),
                    _ => binbb.center(),
                };
                let st2 = st.clone();
                cfg.object_function = Some(Rc::new(move |item: &_Item, _packed: &[&_Item]| {
                    fixed_overfit(&st2.borrow().objfunc(item, &starting_point), &binbb)
                }));
            }));
        }
        (state, pconf)
    }

    /// Arrange.cpp:795-823 `AutoArranger<Box>::get_objfn()`: the object function with the overfit penalty
    /// (`score += miss * miss`, contracted) and the cap at 1.5 * LARGE_COST_TO_REJECT.
    impl AutoArranger {
    pub fn get_objfn(state: &Rc<RefCell<AutoArranger>>, pconf: &NfpPConfig) -> Rc<dyn Fn(&_Item, &[&_Item]) -> f64> {
        use super::nfpplacer::{bounding_circle, convex_hull_shapes, shape_within, NestBin};
        let nest_bin = state.borrow().m_nest_bin.clone();
        match nest_bin {
            NestBin::Box(_) => {}
            NestBin::Circle(circ) => {
                // Arrange.cpp:825-850 `AutoArranger<Circle>::get_objfn()`
                let bb = state.borrow().m_bin;
                let origin_pack = if pconf.starting_point == NfpPConfigAlignment::Center { bb.center() } else { bb.min_corner() };
                let st = state.clone();
                return Rc::new(move |item: &_Item, _packed: &[&_Item]| {
                    let s = st.borrow();
                    let (mut score, _fullbb) = s.objfunc(item, &origin_pack);
                    if item.area() / s.m_bin_area > BIG_ITEM_TRESHOLD {
                        let mut mp = s.m_merged_pile.clone();
                        mp.push(item.transformed_shape());
                        let chull = convex_hull_shapes(&mp);
                        // Placer::overfit(chull, Circle) (nfpplacer.hpp:557-562)
                        let mut miss = bounding_circle(&chull).radius() - circ.radius();
                        if miss < 0.0 {
                            miss = 0.0;
                        }
                        score = miss.mul_add(miss, score);
                    }
                    score
                });
            }
            NestBin::Polygon(poly) => {
                // Arrange.cpp:852-883 `AutoArranger<ExPolygon>::get_objfn()`
                let bb = state.borrow().m_bin;
                let origin_pack = if pconf.starting_point == NfpPConfigAlignment::Center { bb.center() } else { bb.min_corner() };
                let starting_point = pconf.starting_point;
                let st = state.clone();
                return Rc::new(move |itm: &_Item, _packed: &[&_Item]| {
                    let s = st.borrow();
                    let (mut score, _fullbb) = s.objfunc(itm, &origin_pack);
                    let mut mp = s.m_merged_pile.clone();
                    mp.push(itm.transformed_shape());
                    let chull = convex_hull_shapes(&mp);
                    if starting_point == NfpPConfigAlignment::BottomLeft {
                        if super::nfpplacer::arrange_polygon_bed_pin() && super::nfpplacer::boost_within_throws(&chull, &poly) {
                            // sl::isInside throws (Arrange.cpp 869): the evaluation ends here; NLopt's wrapper returns HUGE_VAL
                            super::nfpplacer::raise_pin_exception();
                            return f64::INFINITY;
                        }
                        if !shape_within(&chull, &poly) {
                            score += LARGE_COST_TO_REJECT;
                        }
                    } else {
                        // Placer::overfit(chull, bin) (nfpplacer.hpp:523-530): the hull moved onto the bin's box
                        // centre, -1 inside, 1 outside
                        let bbch = super::libnest2d::bounding_box(&chull);
                        let bbin = super::libnest2d::bounding_box(&poly);
                        let (cb, cc) = (bbin.center(), bbch.center());
                        let d = Point::new(
                            (cb.x as i32).wrapping_sub(cc.x as i32) as i64,
                            (cb.y as i32).wrapping_sub(cc.y as i32) as i64,
                        );
                        let mut chullcpy = chull.clone();
                        super::libnest2d::translate(&mut chullcpy, &d);
                        if super::nfpplacer::arrange_polygon_bed_pin() && super::nfpplacer::boost_within_throws(&chullcpy, &poly) {
                            // sl::isInside in Placer::overfit throws (nfpplacer.hpp 527): as above
                            super::nfpplacer::raise_pin_exception();
                            return f64::INFINITY;
                        }
                        let mut miss: f64 = if shape_within(&chullcpy, &poly) { -1.0 } else { 1.0 };
                        miss = if miss > 0.0 { miss } else { 0.0 };
                        score = miss.mul_add(miss, score);
                    }
                    score
                });
            }
        }
        let bin = state.borrow().m_bin;
        let origin_pack = match pconf.starting_point {
            NfpPConfigAlignment::Center => bin.center(),
            NfpPConfigAlignment::TopRight => bin.max_corner(),
            _ => bin.min_corner(),
        };
        let st = state.clone();
        Rc::new(move |itm: &_Item, _packed: &[&_Item]| {
            let s = st.borrow();
            let (mut score, fullbb) = s.objfunc(itm, &origin_pack);
            let mut miss = super::nfpplacer::overfit_box_box(&fullbb, &s.m_bin);
            miss = if miss > 0.0 { miss } else { 0.0 };
            score = miss.mul_add(miss, score);
            if score > LARGE_COST_TO_REJECT {
                score = 1.5 * LARGE_COST_TO_REJECT;
            }
            score
        })
    }

    /// Arrange.cpp:771-778 `preload(fixeditems)`: marks the fixed items as fixed in their bins and counts them.
    pub fn preload(&mut self, fixeditems: &mut [_Item]) {
        for itm in fixeditems.iter_mut() {
            let b = itm.bin_id();
            itm.mark_as_fixed_in_bin(b);
        }
        self.m_item_count += fixeditems.len();
    }

    /// Arrange.cpp:762-767 `operator()(from, to)`: clears the big-item R-tree, counts the items and runs the
    /// nester (`m_pck.execute`, nester.hpp:911-926, with the bin and `params.min_obj_distance` the
    /// constructor gave it and the configuration `m_pck.configure(m_pconf)`).
    pub fn call(state: &Rc<RefCell<AutoArranger>>, pconf: &NfpPConfig, items: &mut [_Item]) -> usize {
        let (bin, min_obj_distance) = {
            let mut st = state.borrow_mut();
            st.m_rtree.clear();
            st.m_rtree_rs.clear();
            st.m_item_count += items.len();
            (st.m_nest_bin.clone(), st.params.min_obj_distance)
        };
        let n = super::nester::execute(items, bin, min_obj_distance, pconf);
        state.borrow_mut().m_item_count = 0;
        n
    }
    }
}

/// libnest2d nester.hpp `_Nester<_NofitPolyPlacer<ExPolygon, Box>, _FirstFitSelection<ExPolygon>>` (not on the
/// live path).
pub mod nester {
    use super::libnest2d::{NfpPConfig, _Item};
    use crate::Coord;

    /// nester.hpp:911-926 `_Nester::execute(from, to)`: inflates every item by half the minimal object
    /// distance (rounded up), packs them with the first-fit selection and deflates them again; returns the
    /// number of bins.
    pub fn execute(items: &mut [_Item], bin: super::nfpplacer::NestBin, min_obj_distance: Coord, pconfig: &NfpPConfig) -> usize {
        let infl = (min_obj_distance as f64 / 2.0).ceil() as i32 as Coord;
        if infl > 0 {
            for item in items.iter_mut() {
                item.inflate(infl);
            }
        }
        let packed = super::firstfit::pack_items(items, bin, pconfig);
        if min_obj_distance > 0 {
            for item in items.iter_mut() {
                item.inflate(-infl);
            }
        }
        packed.len()
    }
}

/// libnest2d selections/firstfit.hpp `_FirstFitSelection<ExPolygon>` (not on the live path).
pub mod firstfit {
    use super::libnest2d::{NfpPConfig, _Item, LARGE_COST_TO_REJECT};
    use super::nfpplacer::{NofitPolyPlacer, PackResult};

    /// common.hpp:14 `MAX_NUM_PLATES`.
    pub const MAX_NUM_PLATES: usize = 36;
    /// nester.hpp:13 `COST_OF_NEW_PLATE`.
    pub const COST_OF_NEW_PLATE: f64 = 0.1;
    /// nester.hpp:20 `BIN_ID_UNFIT`.
    pub const BIN_ID_UNFIT: i32 = -1;

    /// One placer of the selection with the caller's items it holds (the C++ placer holds references to
    /// them; here `members[k]` is the caller's index of `placer.items_[k]`).
    struct Plate {
        placer: NofitPolyPlacer,
        members: Vec<usize>,
        plate_id: i32,
    }

    impl Plate {
        /// nester.hpp:720-728 `getPackedSize()`: the items that are not fixed.
        fn packed_size(&self) -> usize {
            self.placer.items_.iter().filter(|i| !i.is_fixed()).count()
        }

        /// nfpplacer.hpp:591-600 `clearItems(...)` / the destructor: `finalAlign(bin_)` and its translation applied
        /// to the caller's items too.
        fn final_align(&mut self, items: &mut [_Item]) {
            let circle = matches!(self.placer.nest_bin, super::nfpplacer::NestBin::Circle(_));
            if let Some(d) = self.placer.final_align() {
                for (k, idx) in self.members.iter().enumerate() {
                    // finalAlign(_Circle) moves every item, finalAlign(Box) the non-virtual ones
                    if circle || !self.placer.items_[k].is_virt_object {
                        items[*idx].translate(&d);
                    }
                }
            }
        }
    }

    /// firstfit.hpp:31-237 `packItems(first, last, bin, pconfig)`: the BBS sort, the plates (placers) tried in
    /// order with the cost of a new plate, the fixed items preloaded into their plate, the extrusion
    /// calibration retry, the unfit items; at the end each plate's `finalAlign` (the placers' destructors).
    /// Returns the caller's indices of the items on each plate (`packed_bins_`).
    pub fn pack_items(items: &mut [_Item], bin: super::nfpplacer::NestBin, pconfig: &NfpPConfig) -> Vec<Vec<usize>> {
        let mut store: Vec<usize> = Vec::with_capacity(items.len());
        let mut fixed_bins: Vec<Vec<usize>> = Vec::new();
        for (idx, itm) in items.iter_mut().enumerate() {
            if itm.is_fixed() {
                if itm.bin_id() < 0 {
                    itm.set_bin_id(0);
                }
                let binidx = itm.bin_id() as usize;
                while fixed_bins.len() <= binidx {
                    fixed_bins.push(Vec::new());
                }
                fixed_bins[binidx].push(idx);
            } else {
                store.push(idx);
            }
        }
        // firstfit.hpp:70-84 the sort (libc++ std::sort with the comparator)
        {
            let items_ro: &[_Item] = items;
            match &pconfig.sortfunc {
                Some(sortfunc) => crate::clipper::libcxx_sort(store.as_mut_slice(), |a: &usize, b: &usize| sortfunc(&items_ro[*a], &items_ro[*b])),
                None => crate::clipper::libcxx_sort(store.as_mut_slice(), |a: &usize, b: &usize| {
                    let (i1, i2) = (&items_ro[*a], &items_ro[*b]);
                    let (p1, p2) = (i1.priority(), i2.priority());
                    if p1 != p2 {
                        return p1 > p2;
                    }
                    if i1.bed_temp != i2.bed_temp {
                        i1.bed_temp > i2.bed_temp
                    } else if i1.height != i2.height {
                        i1.height < i2.height
                    } else {
                        i1.area() > i2.area()
                    }
                }),
            }
        }
        let mut plates: Vec<Plate> = Vec::new();
        let mut packed_bins: Vec<Vec<usize>> = Vec::new();
        let mut item_id = 0i32;
        for si in 0..store.len() {
            let it = store[si];
            if items[it].bin_id() == BIN_ID_UNFIT {
                continue;
            }
            let mut was_packed = false;
            let mut best_bed_id: i64 = -1;
            let mut bed_id_firstfit: i64 = -1;
            let mut best_score = LARGE_COST_TO_REJECT + 1.0;
            let mut score = LARGE_COST_TO_REJECT + 1.0;
            let mut score_all_plates;
            let mut score_all_plates_best = f64::MAX;
            let mut result_best: Option<PackResult> = None;
            let mut result_firstfit: Option<PackResult> = None;
            let _ = score;
            let mut j = 0usize;
            let remaining: Vec<_Item> = store[si + 1..].iter().map(|i| items[*i].clone()).collect();
            while !was_packed && plates.len() <= MAX_NUM_PLATES {
                while j < plates.len() && !was_packed && j < MAX_NUM_PLATES {
                    if items[it].is_wipe_tower && items[it].bin_id() != plates[j].plate_id {
                        j += 1;
                        continue;
                    }
                    let result = plates[j].placer._trypack(&mut items[it], &remaining);
                    score = result.score_;
                    score_all_plates = score + COST_OF_NEW_PLATE * j as f64;
                    for p in &plates {
                        score_all_plates += p.placer.score_;
                    }
                    if score >= 0.0 && score < LARGE_COST_TO_REJECT {
                        if bed_id_firstfit == -1 {
                            bed_id_firstfit = j as i64;
                            result_firstfit = Some(result.clone());
                        }
                        if score_all_plates < score_all_plates_best {
                            best_score = score;
                            score_all_plates_best = score_all_plates;
                            best_bed_id = j as i64;
                            result_best = Some(result.clone());
                        }
                    }
                    j += 1;
                }
                if best_bed_id == MAX_NUM_PLATES as i64 {
                    if bed_id_firstfit == MAX_NUM_PLATES as i64 {
                        items[it].set_bin_id(BIN_ID_UNFIT);
                        break;
                    } else {
                        best_bed_id = bed_id_firstfit;
                        result_best = result_firstfit.clone();
                    }
                }
                if best_bed_id >= 0 {
                    was_packed = true;
                    j = best_bed_id as usize;
                    items[it].set_bin_id(j as i32);
                    items[it].set_item_id(item_id);
                    item_id += 1;
                    // accept(result_best): the caller's item takes the result's translation and rotation and
                    // keeps the inflation the last trial left (nfpplacer.hpp:577-585)
                    let rb = result_best.clone().expect("best result");
                    items[it].set_translation(rb.move_);
                    items[it].set_rotation(rb.rot_);
                    let mut r = rb.clone();
                    r.item = Some(items[it].clone());
                    plates[j].placer.accept(&r);
                    plates[j].members.push(it);
                    // makeProgress: packed_bins_[j] = placer.getItems()
                    packed_bins[j] = plates[j].members.clone();
                }
                let _ = best_score;
                // firstfit.hpp:192-201 retry without the extrusion calibration object
                let placer_not_packed = !was_packed && j > 0 && j == plates.len() && plates[j - 1].packed_size() == 0;
                if placer_not_packed && !items[it].has_tried_without_extrusion_cali_obj {
                    items[it].has_tried_without_extrusion_cali_obj = true;
                    let pl = &mut plates[j - 1];
                    pl.final_align(items);
                    let mut keep_items = Vec::new();
                    let mut keep_members = Vec::new();
                    for (k, m) in pl.members.iter().enumerate() {
                        if !pl.placer.items_[k].is_extrusion_cali_object {
                            keep_items.push(pl.placer.items_[k].clone());
                            keep_members.push(*m);
                        }
                    }
                    pl.placer.items_ = keep_items;
                    pl.members = keep_members;
                    j -= 1;
                    continue;
                }
                if !was_packed {
                    if !plates.is_empty() && plates.last().expect("plate").packed_size() == 0 {
                        items[it].set_bin_id(BIN_ID_UNFIT);
                        if plates.len() > 1 {
                            let mut last = plates.pop().expect("plate");
                            last.final_align(items);
                        }
                        break;
                    }
                    if plates.len() < MAX_NUM_PLATES {
                        let mut placer = NofitPolyPlacer::new_bin(bin.clone());
                        let plate_id = plates.len() as i32;
                        placer.configure(pconfig.clone());
                        let mut members = Vec::new();
                        if fixed_bins.len() > plates.len() {
                            let fixed: Vec<_Item> = fixed_bins[plates.len()].iter().map(|i| items[*i].clone()).collect();
                            placer.preload(&fixed);
                            members = fixed_bins[plates.len()].clone();
                        }
                        plates.push(Plate { placer, members, plate_id });
                        packed_bins.push(Vec::new());
                        j = plates.len() - 1;
                    } else {
                        items[it].set_bin_id(BIN_ID_UNFIT);
                        break;
                    }
                }
            }
        }
        // the placers' destructors (libc++ destroys a vector's elements from the last): finalAlign each plate
        while let Some(mut pl) = plates.pop() {
            pl.final_align(items);
        }
        packed_bins
    }
}

/// Arrange.cpp:915-1099 `_arrange<Box>(shapes, excludes, bin, params, progressfn, stopfn)` for a box bin: each
/// item's allowed rotations and the inflation each rotation leaves room for (the pre-screen against the pure
/// bin, the min-area rotation rescue, `align_to_y_axis`), the AutoArranger with `min_obj_distance = 0` (the
/// items are inflated already), the fixed items preloaded and appended, the inflation reset, and the
/// sequential-print edge clamp. Not on the live path.
pub fn _arrange(shapes: &mut Vec<_Item>, excludes: &mut Vec<_Item>, bin: &_Box, params: &ArrangeParams) {
    _arrange_bin(shapes, excludes, &nfpplacer::NestBin::Box(*bin), params)
}

/// Arrange.cpp:915-1099 `_arrange<BinT>` for every bin kind: the rotation and inflation pre-screen and the edge
/// clamp exist only for a box bin (`if constexpr (std::is_same_v<BinT, Box>)`).
pub fn _arrange_bin(shapes: &mut Vec<_Item>, excludes: &mut Vec<_Item>, nest_bin: &nfpplacer::NestBin, params: &ArrangeParams) {
    let mut mod_params = params.clone();
    mod_params.min_obj_distance = 0; // items are already inflated
    let pi = std::f64::consts::PI;
    let is_box = matches!(nest_bin, nfpplacer::NestBin::Box(_));
    let bin = &nest_bin.bounding_box();
    for itm in shapes.iter_mut() {
        if !is_box {
            break;
        }
        // If the item is too big, try to find a rotation that makes it fit
        let mut allowed_angles: Vec<f64> = vec![0.0];
        let bb = itm.bounding_box();
        let mut pure_bin_width = bin.width() as f64 + scale_(params.bed_shrink_x as f64) * 2.0;
        let mut pure_bin_height = bin.height() as f64 + scale_(params.bed_shrink_y as f64) * 2.0;
        if params.is_seq_print {
            pure_bin_width -= params.min_obj_distance as f64;
            pure_bin_height -= params.min_obj_distance as f64;
        }
        let infl0 = itm.inflation() as i32;
        let pure_item_width = bb.width().wrapping_sub(infl0.wrapping_mul(2));
        let pure_item_height = bb.height().wrapping_sub(infl0.wrapping_mul(2));
        if params.allow_rotations {
            let angle = min_area_boundingbox_rotation(&itm.transformed_shape());
            if angle.abs() < EPSILON {
                allowed_angles = vec![0.0, pi * 0.25, pi * 0.5, pi * 0.75];
            } else {
                allowed_angles = vec![0.0, angle, angle + pi * 0.25, angle + pi * 0.5, angle + pi * 0.75];
            }
            // Fall back to the min-area-bbox rescue angle only if every candidate above is still oversized.
            let mut any_candidate_fits = false;
            for cand in &allowed_angles {
                let mut rotsh = itm.raw_shape().clone();
                libnest2d::rotate(&mut rotsh, *cand);
                let cand_bb = libnest2d::bounding_box(&rotsh);
                let cand_item_width = cand_bb.width().wrapping_sub(infl0.wrapping_mul(2));
                let cand_item_height = cand_bb.height().wrapping_sub(infl0.wrapping_mul(2));
                if cand_item_width as f64 <= pure_bin_width && cand_item_height as f64 <= pure_bin_height {
                    any_candidate_fits = true;
                    break;
                }
            }
            if !any_candidate_fits {
                allowed_angles.push(angle);
            }
        } else if pure_item_width as f64 > pure_bin_width || pure_item_height as f64 > pure_bin_height {
            let angle = min_area_boundingbox_rotation(&itm.transformed_shape());
            allowed_angles.push(angle);
        } else if params.align_to_y_axis {
            // only rotate the object if its long axis is significanly larger than its short axis (more than 10%)
            if let Ok(bbox) = libnest2d::min_area_bounding_box(&itm.transformed_shape()) {
                let (w, h) = (bbox.width(), bbox.height());
                if w > h * 1.1 || h > w * 1.1 {
                    if (bbox.angle_to_x() + pi / 2.0).abs() > EPSILON {
                        allowed_angles = vec![bbox.angle_to_x() + pi / 2.0, 0.0];
                    } else {
                        allowed_angles = vec![0.0];
                    }
                }
            }
        }
        itm.allowed_rotations.clear();
        itm.allowed_rotations.reserve(allowed_angles.len());
        let original_infl = itm.inflation();
        for angle in allowed_angles {
            let mut rotsh = itm.raw_shape().clone();
            libnest2d::rotate(&mut rotsh, angle);
            let bb = libnest2d::bounding_box(&rotsh);
            let mut infl: Coord;
            if params.is_seq_print {
                if bb.width() as f64 > pure_bin_width + 1.0 || bb.height() as f64 > pure_bin_height + 1.0 {
                    continue;
                }
                infl = original_infl;
            } else {
                let room = f64::min(pure_bin_width - bb.width() as f64, pure_bin_height - bb.height() as f64);
                infl = std::cmp::min(original_infl, ((room.floor() / 2.0) as i32) as Coord);
                // check and correct the inflation
                if infl > 0 && infl < original_infl {
                    libnest2d::offset(&mut rotsh, infl);
                    let bx = libnest2d::bounding_box(&rotsh);
                    let diff_w = bx.width() as f64 - pure_bin_width;
                    let diff_h = bx.height() as f64 - pure_bin_height;
                    if diff_w > 1.0 || diff_h > 1.0 {
                        infl -= (f64::max(diff_w, diff_h) as i32) as Coord;
                    }
                }
                if infl >= 0 && params.bed_shrink_x < 0.0 {
                    infl = std::cmp::max(infl, (scale_(-(params.bed_shrink_x as f64)) as i32) as Coord);
                }
            }
            if infl >= 0 {
                itm.allowed_rotations.push((angle, infl));
            }
        }
    }

    // Integer ceiling the min distance from the bed perimeters
    let md = (params.min_obj_distance as i32 / 2) as Coord;
    let corrected_bin = nest_bin.clone();
    let (state, pconf) = auto_arranger::auto_arranger_config_bin(corrected_bin, &mod_params);
    // If there is something on the plate
    if !excludes.is_empty() {
        state.borrow_mut().preload(excludes);
    }
    let n_shapes = shapes.len();
    let mut inp: Vec<_Item> = Vec::with_capacity(shapes.len() + excludes.len());
    inp.append(shapes);
    inp.append(excludes);
    auto_arranger::AutoArranger::call(&state, &pconf, &mut inp);
    for itm in inp.iter_mut() {
        itm.set_inflation(0);
    }
    // Per-item edge clamp for placer rounding drift (sequential printing only, box bins).
    if is_box && params.is_seq_print {
        let k_edge_clamp_max: i32 = (0.05f64 / crate::libslic3r::scaling_factor()) as i32;
        let raw_min = Point::new((bin.min_corner().x as i32).wrapping_add(md as i32) as Coord, (bin.min_corner().y as i32).wrapping_add(md as i32) as Coord);
        let raw_max = Point::new((bin.max_corner().x as i32).wrapping_sub(md as i32) as Coord, (bin.max_corner().y as i32).wrapping_sub(md as i32) as Coord);
        for itm in inp.iter_mut() {
            if itm.bin_id() < 0 {
                continue;
            }
            let bb = itm.bounding_box();
            let (mut dx, mut dy) = (0i32, 0i32);
            let d = (raw_min.x as i32).wrapping_sub(bb.min_corner().x as i32);
            let d2 = (bb.max_corner().x as i32).wrapping_sub(raw_max.x as i32);
            if d > 0 && d <= k_edge_clamp_max {
                dx = d;
            } else if d2 > 0 && d2 <= k_edge_clamp_max {
                dx = -d2;
            }
            let d = (raw_min.y as i32).wrapping_sub(bb.min_corner().y as i32);
            let d2 = (bb.max_corner().y as i32).wrapping_sub(raw_max.y as i32);
            if d > 0 && d <= k_edge_clamp_max {
                dy = d;
            } else if d2 > 0 && d2 <= k_edge_clamp_max {
                dy = -d2;
            }
            if dx != 0 || dy != 0 {
                itm.translate(&Point::new(dx as Coord, dy as Coord));
            }
        }
    }
    let rest = inp.split_off(n_shapes);
    *shapes = inp;
    *excludes = rest;
}

/// `arrangement::arrange` of the engine.
pub fn arrange(arrangables: &mut ArrangePolygons, excludes: &ArrangePolygons, bed: &Points, params: &ArrangeParams) {
    crate::engine::engine().arrange(arrangables, excludes, bed, params);
}

/// Bambu Studio's steps before its command line arranges a plate (cli_plate_arrange.cpp:938-941).
pub fn update_params_and_items_bambu(
    config: &DynamicPrintConfig, selected: &mut ArrangePolygons, unselected: &mut ArrangePolygons, params: &mut ArrangeParams,
) -> Points {
    update_arrange_params(params, config, selected);
    update_selected_items_inflation(selected, config, params);
    update_unselected_items_inflation(unselected, config, params);
    get_shrink_bedpts(config, params)
}

/// Arrange.cpp:1195-1236 `arrange(arrangables, excludes, bed, params)`: the bed dispatch (`call_with_bed`) and
/// the template body for a box bed (an infinite bed is a box bin too): the items and fixed items from the
/// arrangeables, the fixed items deflated by 2 * EPSILON, `_arrange`, and the translation, rotation, plate
/// and order written back. Infinite, rectangular (box bins) and circular beds (`_Circle`) are equal to the pin end
/// to end. For an irregular bed (`ExPolygon`) the bin is ported (`_arrange_bin`) but not equal to the pin: there
/// the pin's boost::geometry::within throws boost::numeric::negative_overflow on some hulls (its cartesian
/// intersection strategy casts an int64 product that wrapped back to int32), NLopt's wrapper turns that into a
/// failure and libnest2d's `_trypack` keeps a value-initialized optimizer result; `arrange` returns false for
/// an irregular bed and leaves the arrangeables as they are.
pub fn arrange_bambu(arrangables: &mut ArrangePolygons, excludes: &ArrangePolygons, bed: &Points, params: &ArrangeParams) -> bool {
    let bin = match call_with_bed(bed, |b| match b {
        ArrangeBed::Infinite(ib) => Some(nfpplacer::NestBin::Box(ib.to_nestbin())),
        ArrangeBed::Box(bb) => Some(nfpplacer::NestBin::Box(bb.to_nestbin())),
        ArrangeBed::Circle(c) => Some(nfpplacer::NestBin::Circle(c.to_nestbin())),
        // Arrange.cpp 1101-1103: an irregular bed is an ExPolygon bin; under ARRANGE_POLYGON_BED_PIN arranged as the
        // pin does (the object function's within exceptions included), refused otherwise
        ArrangeBed::Polygon(p) => {
            if nfpplacer::arrange_polygon_bed_pin() {
                Some(nfpplacer::NestBin::Polygon(p.to_nestbin()))
            } else {
                None
            }
        }
    }) {
        Some(b) => b,
        None => return false,
    };
    let mut items: Vec<_Item> = Vec::with_capacity(arrangables.len());
    let mut fixeditems: Vec<_Item> = Vec::new();
    for arrangeable in arrangables.iter() {
        process_arrangeable(arrangeable, &mut items);
    }
    for fixed in excludes {
        process_arrangeable(fixed, &mut fixeditems);
    }
    for itm in fixeditems.iter_mut() {
        itm.inflate(scaled_f64(-2.0 * EPSILON));
    }
    _arrange_bin(&mut items, &mut fixeditems, &bin, params);
    for (i, item) in items.iter().enumerate() {
        let tr = item.translation();
        arrangables[i].translation = Point::new(tr.x as i32 as Coord, tr.y as i32 as Coord);
        arrangables[i].rotation = item.rotation();
        arrangables[i].bed_idx = item.bin_id();
        arrangables[i].itemid = item.item_id();
    }
    true
}
