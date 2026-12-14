//! The enums of Snapmaker Orca's PrintConfig.hpp that are not Bambu Studio's, with their key maps
//! (PrintConfig.cpp). Written by scripts/parity/engine_options.py; do not edit.

use libslic3r::config::t_config_enum_values;
use libslic3r::print_config::enums::keys_map;
use libslic3r::{config_option_enum_define_static_maps, cpp_enum};
use std::sync::LazyLock;

cpp_enum! {
    /// PrintConfig.hpp:32 `enum GCodeFlavor`
    GCodeFlavor {
        GcfMarlinLegacy = 0,
        GcfKlipper = 1,
        GcfRepRapFirmware = 2,
        GcfMarlinFirmware = 3,
        GcfRepRapSprinter = 4,
        GcfRepetier = 5,
        GcfTeacup = 6,
        GcfMakerWare = 7,
        GcfSailfish = 8,
        GcfMach3 = 9,
        GcfMachinekit = 10,
        GcfSmoothie = 11,
        GcfNoExtrusion = 12,
    }
}

/// PrintConfig.cpp:102
#[allow(non_upper_case_globals)]
pub static s_keys_map_GCodeFlavor: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("marlin", GCodeFlavor::GcfMarlinLegacy as i32),
        ("klipper", GCodeFlavor::GcfKlipper as i32),
        ("reprapfirmware", GCodeFlavor::GcfRepRapFirmware as i32),
        ("marlin2", GCodeFlavor::GcfMarlinFirmware as i32),
        ("reprap", GCodeFlavor::GcfRepRapSprinter as i32),
        ("repetier", GCodeFlavor::GcfRepetier as i32),
        ("teacup", GCodeFlavor::GcfTeacup as i32),
        ("makerware", GCodeFlavor::GcfMakerWare as i32),
        ("sailfish", GCodeFlavor::GcfSailfish as i32),
        ("mach3", GCodeFlavor::GcfMach3 as i32),
        ("machinekit", GCodeFlavor::GcfMachinekit as i32),
        ("smoothie", GCodeFlavor::GcfSmoothie as i32),
        ("no-extrusion", GCodeFlavor::GcfNoExtrusion as i32),
    ])
});
config_option_enum_define_static_maps!(GCodeFlavor, s_keys_map_GCodeFlavor, s_keys_names_GCodeFlavor);

cpp_enum! {
    /// PrintConfig.hpp:38 `enum FuzzySkinType`
    FuzzySkinType {
        None = 0,
        External = 1,
        All = 2,
        AllWalls = 3,
    }
}

/// PrintConfig.cpp:119
#[allow(non_upper_case_globals)]
pub static s_keys_map_FuzzySkinType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("none", FuzzySkinType::None as i32),
        ("external", FuzzySkinType::External as i32),
        ("all", FuzzySkinType::All as i32),
        ("allwalls", FuzzySkinType::AllWalls as i32),
    ])
});
config_option_enum_define_static_maps!(FuzzySkinType, s_keys_map_FuzzySkinType, s_keys_names_FuzzySkinType);

cpp_enum! {
    /// PrintConfig.hpp:59 `enum PrintHostType`
    PrintHostType {
        HtPrusaLink = 0,
        HtPrusaConnect = 1,
        HtOctoPrint = 2,
        HtDuet = 3,
        HtFlashAir = 4,
        HtAstroBox = 5,
        HtRepetier = 6,
        HtMKS = 7,
        HtESP3D = 8,
        HtCrealityPrint = 9,
        HtObico = 10,
        HtFlashforge = 11,
        HtSimplyPrint = 12,
        HtElegooLink = 13,
        HtMoonRaker_mqtt = 14,
        HtMoonRaker = 15,
    }
}

/// PrintConfig.cpp:78
#[allow(non_upper_case_globals)]
pub static s_keys_map_PrintHostType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("prusalink", PrintHostType::HtPrusaLink as i32),
        ("prusaconnect", PrintHostType::HtPrusaConnect as i32),
        ("octoprint", PrintHostType::HtOctoPrint as i32),
        ("duet", PrintHostType::HtDuet as i32),
        ("flashair", PrintHostType::HtFlashAir as i32),
        ("astrobox", PrintHostType::HtAstroBox as i32),
        ("repetier", PrintHostType::HtRepetier as i32),
        ("mks", PrintHostType::HtMKS as i32),
        ("esp3d", PrintHostType::HtESP3D as i32),
        ("crealityprint", PrintHostType::HtCrealityPrint as i32),
        ("obico", PrintHostType::HtObico as i32),
        ("flashforge", PrintHostType::HtFlashforge as i32),
        ("simplyprint", PrintHostType::HtSimplyPrint as i32),
        ("elegoolink", PrintHostType::HtElegooLink as i32),
    ])
});
config_option_enum_define_static_maps!(PrintHostType, s_keys_map_PrintHostType, s_keys_names_PrintHostType);

cpp_enum! {
    /// PrintConfig.hpp:67 `enum InfillPattern`
    InfillPattern {
        IpMonotonic = 0,
        IpMonotonicLine = 1,
        IpRectilinear = 2,
        IpAlignedRectilinear = 3,
        IpZigZag = 4,
        IpCrossZag = 5,
        IpLockedZag = 6,
        IpLine = 7,
        IpGrid = 8,
        IpTriangles = 9,
        IpStars = 10,
        IpCubic = 11,
        IpAdaptiveCubic = 12,
        IpQuarterCubic = 13,
        IpSupportCubic = 14,
        IpLightning = 15,
        IpHoneycomb = 16,
        Ip3DHoneycomb = 17,
        IpLateralHoneycomb = 18,
        IpLateralLattice = 19,
        IpCrossHatch = 20,
        IpTpmsD = 21,
        IpTpmsFK = 22,
        IpGyroid = 23,
        IpConcentric = 24,
        IpHilbertCurve = 25,
        IpArchimedeanChords = 26,
        IpOctagramSpiral = 27,
        IpSupportBase = 28,
        IpConcentricInternal = 29,
        IpCount = 30,
    }
}

/// PrintConfig.cpp:143
#[allow(non_upper_case_globals)]
pub static s_keys_map_InfillPattern: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("monotonic", InfillPattern::IpMonotonic as i32),
        ("monotonicline", InfillPattern::IpMonotonicLine as i32),
        ("rectilinear", InfillPattern::IpRectilinear as i32),
        ("alignedrectilinear", InfillPattern::IpAlignedRectilinear as i32),
        ("zigzag", InfillPattern::IpZigZag as i32),
        ("crosszag", InfillPattern::IpCrossZag as i32),
        ("lockedzag", InfillPattern::IpLockedZag as i32),
        ("line", InfillPattern::IpLine as i32),
        ("grid", InfillPattern::IpGrid as i32),
        ("triangles", InfillPattern::IpTriangles as i32),
        ("tri-hexagon", InfillPattern::IpStars as i32),
        ("cubic", InfillPattern::IpCubic as i32),
        ("adaptivecubic", InfillPattern::IpAdaptiveCubic as i32),
        ("quartercubic", InfillPattern::IpQuarterCubic as i32),
        ("supportcubic", InfillPattern::IpSupportCubic as i32),
        ("lightning", InfillPattern::IpLightning as i32),
        ("honeycomb", InfillPattern::IpHoneycomb as i32),
        ("3dhoneycomb", InfillPattern::Ip3DHoneycomb as i32),
        ("lateral-honeycomb", InfillPattern::IpLateralHoneycomb as i32),
        ("lateral-lattice", InfillPattern::IpLateralLattice as i32),
        ("crosshatch", InfillPattern::IpCrossHatch as i32),
        ("tpmsd", InfillPattern::IpTpmsD as i32),
        ("tpmsfk", InfillPattern::IpTpmsFK as i32),
        ("gyroid", InfillPattern::IpGyroid as i32),
        ("concentric", InfillPattern::IpConcentric as i32),
        ("hilbertcurve", InfillPattern::IpHilbertCurve as i32),
        ("archimedeanchords", InfillPattern::IpArchimedeanChords as i32),
        ("octagramspiral", InfillPattern::IpOctagramSpiral as i32),
    ])
});
config_option_enum_define_static_maps!(InfillPattern, s_keys_map_InfillPattern, s_keys_names_InfillPattern);

cpp_enum! {
    /// PrintConfig.hpp:107 `enum WallDirection`
    WallDirection {
        Auto = 0,
        CounterClockwise = 1,
        Clockwise = 2,
        Count = 3,
    }
}

/// PrintConfig.cpp:204
#[allow(non_upper_case_globals)]
pub static s_keys_map_WallDirection: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("auto", WallDirection::Auto as i32),
        ("ccw", WallDirection::CounterClockwise as i32),
        ("cw", WallDirection::Clockwise as i32),
    ])
});
config_option_enum_define_static_maps!(WallDirection, s_keys_map_WallDirection, s_keys_names_WallDirection);

cpp_enum! {
    /// PrintConfig.hpp:123 `enum PrintOrder`
    PrintOrder {
        Default = 0,
        AsObjectList = 1,
        Count = 2,
    }
}

/// PrintConfig.cpp:218
#[allow(non_upper_case_globals)]
pub static s_keys_map_PrintOrder: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", PrintOrder::Default as i32),
        ("as_obj_list", PrintOrder::AsObjectList as i32),
    ])
});
config_option_enum_define_static_maps!(PrintOrder, s_keys_map_PrintOrder, s_keys_names_PrintOrder);

cpp_enum! {
    /// PrintConfig.hpp:147 `enum SupportMaterialStyle`
    SupportMaterialStyle {
        SmsDefault = 0,
        SmsGrid = 1,
        SmsSnug = 2,
        SmsTreeSlim = 3,
        SmsTreeStrong = 4,
        SmsTreeHybrid = 5,
        SmsTreeOrganic = 6,
    }
}

/// PrintConfig.cpp:241
#[allow(non_upper_case_globals)]
pub static s_keys_map_SupportMaterialStyle: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", SupportMaterialStyle::SmsDefault as i32),
        ("grid", SupportMaterialStyle::SmsGrid as i32),
        ("snug", SupportMaterialStyle::SmsSnug as i32),
        ("tree_slim", SupportMaterialStyle::SmsTreeSlim as i32),
        ("tree_strong", SupportMaterialStyle::SmsTreeStrong as i32),
        ("tree_hybrid", SupportMaterialStyle::SmsTreeHybrid as i32),
        ("organic", SupportMaterialStyle::SmsTreeOrganic as i32),
    ])
});
config_option_enum_define_static_maps!(SupportMaterialStyle, s_keys_map_SupportMaterialStyle, s_keys_names_SupportMaterialStyle);

cpp_enum! {
    /// PrintConfig.hpp:179 `enum SeamPosition`
    SeamPosition {
        SpNearest = 0,
        SpAligned = 1,
        SpAlignedBack = 2,
        SpRear = 3,
        SpRandom = 4,
    }
}

/// PrintConfig.cpp:269
#[allow(non_upper_case_globals)]
pub static s_keys_map_SeamPosition: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("nearest", SeamPosition::SpNearest as i32),
        ("aligned", SeamPosition::SpAligned as i32),
        ("aligned_back", SeamPosition::SpAlignedBack as i32),
        ("back", SeamPosition::SpRear as i32),
        ("random", SeamPosition::SpRandom as i32),
    ])
});
config_option_enum_define_static_maps!(SeamPosition, s_keys_map_SeamPosition, s_keys_names_SeamPosition);

cpp_enum! {
    /// PrintConfig.hpp:191 `enum EnsureVerticalShellThickness`
    EnsureVerticalShellThickness {
        EvstNone = 0,
        EvstCriticalOnly = 1,
        EvstModerate = 2,
        EvstAll = 3,
    }
}

/// PrintConfig.cpp:287
#[allow(non_upper_case_globals)]
pub static s_keys_map_EnsureVerticalShellThickness: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("none", EnsureVerticalShellThickness::EvstNone as i32),
        ("ensure_critical_only", EnsureVerticalShellThickness::EvstCriticalOnly as i32),
        ("ensure_moderate", EnsureVerticalShellThickness::EvstModerate as i32),
        ("ensure_all", EnsureVerticalShellThickness::EvstAll as i32),
    ])
});
config_option_enum_define_static_maps!(EnsureVerticalShellThickness, s_keys_map_EnsureVerticalShellThickness, s_keys_names_EnsureVerticalShellThickness);

cpp_enum! {
    /// PrintConfig.hpp:199 `enum InternalBridgeFilter`
    InternalBridgeFilter {
        IbfDisabled = 0,
        IbfLimited = 1,
        IbfNofilter = 2,
    }
}

/// PrintConfig.cpp:296
#[allow(non_upper_case_globals)]
pub static s_keys_map_InternalBridgeFilter: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", InternalBridgeFilter::IbfDisabled as i32),
        ("limited", InternalBridgeFilter::IbfLimited as i32),
        ("nofilter", InternalBridgeFilter::IbfNofilter as i32),
    ])
});
config_option_enum_define_static_maps!(InternalBridgeFilter, s_keys_map_InternalBridgeFilter, s_keys_names_InternalBridgeFilter);

cpp_enum! {
    /// PrintConfig.hpp:204 `enum EnableExtraBridgeLayer`
    EnableExtraBridgeLayer {
        EblDisabled = 0,
        EblExternalBridgeOnly = 1,
        EblInternalBridgeOnly = 2,
        EblApplyToAll = 3,
    }
}

/// PrintConfig.cpp:303
#[allow(non_upper_case_globals)]
pub static s_keys_map_EnableExtraBridgeLayer: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", EnableExtraBridgeLayer::EblDisabled as i32),
        ("external_bridge_only", EnableExtraBridgeLayer::EblExternalBridgeOnly as i32),
        ("internal_bridge_only", EnableExtraBridgeLayer::EblInternalBridgeOnly as i32),
        ("apply_to_all", EnableExtraBridgeLayer::EblApplyToAll as i32),
    ])
});
config_option_enum_define_static_maps!(EnableExtraBridgeLayer, s_keys_map_EnableExtraBridgeLayer, s_keys_names_EnableExtraBridgeLayer);

cpp_enum! {
    /// PrintConfig.hpp:209 `enum GapFillTarget`
    GapFillTarget {
        GftEverywhere = 0,
        GftTopBottom = 1,
        GftNowhere = 2,
    }
}

/// PrintConfig.cpp:312
#[allow(non_upper_case_globals)]
pub static s_keys_map_GapFillTarget: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("everywhere", GapFillTarget::GftEverywhere as i32),
        ("topbottom", GapFillTarget::GftTopBottom as i32),
        ("nowhere", GapFillTarget::GftNowhere as i32),
    ])
});
config_option_enum_define_static_maps!(GapFillTarget, s_keys_map_GapFillTarget, s_keys_names_GapFillTarget);

cpp_enum! {
    /// PrintConfig.hpp:239 `enum BrimType`
    BrimType {
        BtAutoBrim = 0,
        BtEar = 1,
        BtPainted = 2,
        BtOuterOnly = 3,
        BtInnerOnly = 4,
        BtOuterAndInner = 5,
        BtNoBrim = 6,
    }
}

/// PrintConfig.cpp:338
#[allow(non_upper_case_globals)]
pub static s_keys_map_BrimType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("auto_brim", BrimType::BtAutoBrim as i32),
        ("brim_ears", BrimType::BtEar as i32),
        ("painted", BrimType::BtPainted as i32),
        ("outer_only", BrimType::BtOuterOnly as i32),
        ("inner_only", BrimType::BtInnerOnly as i32),
        ("outer_and_inner", BrimType::BtOuterAndInner as i32),
        ("no_brim", BrimType::BtNoBrim as i32),
    ])
});
config_option_enum_define_static_maps!(BrimType, s_keys_map_BrimType, s_keys_names_BrimType);

cpp_enum! {
    /// PrintConfig.hpp:254 `enum SkirtType`
    SkirtType {
        StCombined = 0,
        StPerObject = 1,
    }
}

/// PrintConfig.cpp:356
#[allow(non_upper_case_globals)]
pub static s_keys_map_SkirtType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("combined", SkirtType::StCombined as i32),
        ("perobject", SkirtType::StPerObject as i32),
    ])
});
config_option_enum_define_static_maps!(SkirtType, s_keys_map_SkirtType, s_keys_names_SkirtType);

cpp_enum! {
    /// PrintConfig.hpp:258 `enum DraftShield`
    DraftShield {
        DsDisabled = 0,
        DsEnabled = 1,
    }
}

/// PrintConfig.cpp:362
#[allow(non_upper_case_globals)]
pub static s_keys_map_DraftShield: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", DraftShield::DsDisabled as i32),
        ("enabled", DraftShield::DsEnabled as i32),
    ])
});
config_option_enum_define_static_maps!(DraftShield, s_keys_map_DraftShield, s_keys_names_DraftShield);

cpp_enum! {
    /// PrintConfig.hpp:282 `enum BedType`
    BedType {
        BtDefault = 0,
        BtPC = 1,
        BtEP = 2,
        BtPEI = 3,
        BtPTE = 4,
        BtPCT = 5,
        BtGESP = 6,
        BtSuperTack = 7,
        BtCount = 8,
    }
}

/// PrintConfig.cpp:386
#[allow(non_upper_case_globals)]
pub static s_keys_map_BedType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("Default Plate", BedType::BtDefault as i32),
        ("Cool Plate", BedType::BtPC as i32),
        ("Engineering Plate", BedType::BtEP as i32),
        ("High Temp Plate", BedType::BtPEI as i32),
        ("Textured PEI Plate", BedType::BtPTE as i32),
        ("Textured Cool Plate", BedType::BtPCT as i32),
        ("Graphic Effect Plate", BedType::BtGESP as i32),
        ("Supertack Plate", BedType::BtSuperTack as i32),
    ])
});
config_option_enum_define_static_maps!(BedType, s_keys_map_BedType, s_keys_names_BedType);

cpp_enum! {
    /// PrintConfig.hpp:301 `enum NozzleType`
    NozzleType {
        NtUndefine = 0,
        NtHardenedSteel = 1,
        NtStainlessSteel = 2,
        NtBrass = 3,
        NtCount = 4,
    }
}

/// PrintConfig.cpp:419
#[allow(non_upper_case_globals)]
pub static s_keys_map_NozzleType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("undefine", NozzleType::NtUndefine as i32),
        ("hardened_steel", NozzleType::NtHardenedSteel as i32),
        ("stainless_steel", NozzleType::NtStainlessSteel as i32),
        ("brass", NozzleType::NtBrass as i32),
    ])
});
config_option_enum_define_static_maps!(NozzleType, s_keys_map_NozzleType, s_keys_names_NozzleType);

cpp_enum! {
    /// PrintConfig.hpp:354 `enum RetractLiftEnforceType`
    RetractLiftEnforceType {
        RletAllSurfaces = 0,
        RletTopOnly = 1,
        RletBottomOnly = 2,
        RletTopAndBottom = 3,
    }
}

/// PrintConfig.cpp:450
#[allow(non_upper_case_globals)]
pub static s_keys_map_RetractLiftEnforceType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("All Surfaces", RetractLiftEnforceType::RletAllSurfaces as i32),
        ("Top Only", RetractLiftEnforceType::RletTopOnly as i32),
        ("Bottom Only", RetractLiftEnforceType::RletBottomOnly as i32),
        ("Top and Bottom", RetractLiftEnforceType::RletTopAndBottom as i32),
    ])
});
config_option_enum_define_static_maps!(RetractLiftEnforceType, s_keys_map_RetractLiftEnforceType, s_keys_names_RetractLiftEnforceType);

cpp_enum! {
    /// PrintConfig.hpp:371 `enum FilamentVolumeType`
    FilamentVolumeType {
        FvtStandard = 0,
        FvtHighFlow = 1,
    }
}

/// PrintConfig.cpp:482
#[allow(non_upper_case_globals)]
pub static s_keys_map_FilamentVolumeType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("standard", FilamentVolumeType::FvtStandard as i32),
        ("high_flow", FilamentVolumeType::FvtHighFlow as i32),
    ])
});
config_option_enum_define_static_maps!(FilamentVolumeType, s_keys_map_FilamentVolumeType, s_keys_names_FilamentVolumeType);

cpp_enum! {
    /// PrintConfig.hpp:412 `enum GCodeThumbnailsFormat`
    GCodeThumbnailsFormat {
        PNG = 0,
        JPG = 1,
        QOI = 2,
        BTT_TFT = 3,
        ColPic = 4,
    }
}

/// PrintConfig.cpp:458
#[allow(non_upper_case_globals)]
pub static s_keys_map_GCodeThumbnailsFormat: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("PNG", GCodeThumbnailsFormat::PNG as i32),
        ("JPG", GCodeThumbnailsFormat::JPG as i32),
        ("QOI", GCodeThumbnailsFormat::QOI as i32),
        ("BTT_TFT", GCodeThumbnailsFormat::BTT_TFT as i32),
        ("COLPIC", GCodeThumbnailsFormat::ColPic as i32),
    ])
});
config_option_enum_define_static_maps!(GCodeThumbnailsFormat, s_keys_map_GCodeThumbnailsFormat, s_keys_names_GCodeThumbnailsFormat);

cpp_enum! {
    /// PrintConfig.hpp:420 `enum WipeTowerWallType`
    WipeTowerWallType {
        WtwRectangle = 0,
        WtwCone = 1,
        WtwRib = 2,
    }
}

/// PrintConfig.cpp:474
#[allow(non_upper_case_globals)]
pub static s_keys_map_WipeTowerWallType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("rectangle", WipeTowerWallType::WtwRectangle as i32),
        ("cone", WipeTowerWallType::WtwCone as i32),
        ("rib", WipeTowerWallType::WtwRib as i32),
    ])
});
config_option_enum_define_static_maps!(WipeTowerWallType, s_keys_map_WipeTowerWallType, s_keys_names_WipeTowerWallType);
