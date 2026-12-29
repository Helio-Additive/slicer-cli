//! PrintConfig.hpp `enum InfillPattern`, its predicates, and the enumerations of the options that go with the patterns.

/// The infill patterns of OrcaSlicer in the order of its enumeration, which is the number an option of this type holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum InfillPattern {
    Monotonic,
    MonotonicLine,
    Rectilinear,
    AlignedRectilinear,
    ZigZag,
    CrossZag,
    LockedZag,
    Line,
    Grid,
    Triangles,
    Stars,
    Cubic,
    AdaptiveCubic,
    QuarterCubic,
    SupportCubic,
    Lightning,
    Honeycomb,
    Honeycomb3D,
    LateralHoneycomb,
    LateralLattice,
    CrossHatch,
    TpmsD,
    TpmsFK,
    Gyroid,
    Concentric,
    SpiralInset,
    HilbertCurve,
    ArchimedeanChords,
    OctagramSpiral,
    SupportBase,
    ConcentricInternal,
}

impl InfillPattern {
    const ALL: [InfillPattern; 31] = [
        InfillPattern::Monotonic,
        InfillPattern::MonotonicLine,
        InfillPattern::Rectilinear,
        InfillPattern::AlignedRectilinear,
        InfillPattern::ZigZag,
        InfillPattern::CrossZag,
        InfillPattern::LockedZag,
        InfillPattern::Line,
        InfillPattern::Grid,
        InfillPattern::Triangles,
        InfillPattern::Stars,
        InfillPattern::Cubic,
        InfillPattern::AdaptiveCubic,
        InfillPattern::QuarterCubic,
        InfillPattern::SupportCubic,
        InfillPattern::Lightning,
        InfillPattern::Honeycomb,
        InfillPattern::Honeycomb3D,
        InfillPattern::LateralHoneycomb,
        InfillPattern::LateralLattice,
        InfillPattern::CrossHatch,
        InfillPattern::TpmsD,
        InfillPattern::TpmsFK,
        InfillPattern::Gyroid,
        InfillPattern::Concentric,
        InfillPattern::SpiralInset,
        InfillPattern::HilbertCurve,
        InfillPattern::ArchimedeanChords,
        InfillPattern::OctagramSpiral,
        InfillPattern::SupportBase,
        InfillPattern::ConcentricInternal,
    ];

    /// The pattern an option of this type holds.
    pub fn from_int(value: i32) -> Self {
        usize::try_from(value).ok().and_then(|i| Self::ALL.get(i).copied()).unwrap_or_else(|| panic!("{value} is no InfillPattern"))
    }
}

/// PrintConfig.hpp:139-173 `inline bool is_separable_infill_pattern(InfillPattern pattern)`
pub fn is_separable_infill_pattern(pattern: InfillPattern) -> bool {
    use InfillPattern::*;
    matches!(
        pattern,
        Monotonic
            | MonotonicLine
            | Rectilinear
            | AlignedRectilinear
            | ZigZag
            | CrossZag
            | LockedZag
            | Line
            | Grid
            | Triangles
            | Stars // tri-hexagon
            | Cubic
            | QuarterCubic
            | Honeycomb
            | Honeycomb3D
            | LateralHoneycomb
            | LateralLattice
            | CrossHatch
            | TpmsD
            | TpmsFK
            | Gyroid
            | HilbertCurve
            | ArchimedeanChords
            | OctagramSpiral
    )
}

/// PrintConfig.hpp:176. Orca: Infill patterns laid out by an octree, which each connected body always gets of its own.
pub fn is_octree_infill_pattern(pattern: InfillPattern) -> bool {
    matches!(pattern, InfillPattern::AdaptiveCubic | InfillPattern::SupportCubic)
}

/// PrintConfig.hpp:178. Orca: Infill patterns graded by the "adaptive_infill_mode" option.
pub fn is_adaptive_infill_pattern(pattern: InfillPattern) -> bool {
    matches!(pattern, InfillPattern::Gyroid | InfillPattern::TpmsD | InfillPattern::TpmsFK)
}

/// PrintConfig.hpp:183-202. Orca: Infill patterns that round their corners by the "sparse_infill_smooth_factor" option.
/// Grid, Triangles and Tri-hexagon only do so in their trapezoidal form, which is generated with more than one line per
/// infill wall; a single line makes them plain crossing lines with nothing to round.
pub fn is_smoothable_infill_pattern(pattern: InfillPattern, multiline: i32) -> bool {
    use InfillPattern::*;
    match pattern {
        HilbertCurve | OctagramSpiral | Lightning | Honeycomb | Honeycomb3D | Concentric | CrossHatch => true,
        Grid | Triangles | Stars | Cubic => multiline > 1,
        _ => false,
    }
}

/// PrintConfig.hpp:213. Smallest usable ironing line spacing. Anything tighter yields an unprintable number of lines, and
/// zero stops the fillers from making progress.
pub const IRONING_SPACING_MIN: f64 = 0.05;

/// The enumerations of options, in the order of their numbers.
macro_rules! option_enum {
    ($(#[$doc:meta])* $name:ident { $($value:ident),+ $(,)? }) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
        #[repr(i32)]
        pub enum $name {
            $($value),+
        }

        impl $name {
            /// The value an option of this type holds.
            pub fn from_int(value: i32) -> Self {
                const ALL: &[$name] = &[$($name::$value),+];
                usize::try_from(value).ok().and_then(|i| ALL.get(i).copied()).unwrap_or_else(|| panic!("{value} is no {}", stringify!($name)))
            }
        }
    };
}

option_enum!(
    /// PrintConfig.hpp:99-103 `enum class CenterOfSurfacePattern`
    CenterOfSurfacePattern { EachSurface, EachModel, EachAssembly }
);
option_enum!(
    /// PrintConfig.hpp:283-289 `enum class SurfaceFillOrder`
    SurfaceFillOrder { Default, Outward, Inward }
);
option_enum!(
    /// PrintConfig.hpp:291-302 `enum class AdaptiveInfillMode`
    AdaptiveInfillMode { Disabled, DistanceWarp, SmoothBlend, SteppedShells, Lobes, NormalZ, NormalY, NormalX }
);
option_enum!(
    /// PrintConfig.hpp:304-309 `enum class AdaptiveInfillGradient`
    AdaptiveInfillGradient { Linear, Quadratic, Exponential }
);
