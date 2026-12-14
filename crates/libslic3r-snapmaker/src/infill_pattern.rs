//! PrintConfig.hpp:67-78 `enum InfillPattern`.

/// The infill patterns of Snapmaker Orca in the order of its enumeration, which is the number an option of this type holds.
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
    HilbertCurve,
    ArchimedeanChords,
    OctagramSpiral,
    SupportBase,
    ConcentricInternal,
}

impl InfillPattern {
    const ALL: [InfillPattern; 30] = [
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
