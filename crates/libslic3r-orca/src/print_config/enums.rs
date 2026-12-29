//! The enums of OrcaSlicer's PrintConfig.hpp that are not Bambu Studio's, with their key maps
//! (PrintConfig.cpp). Written by scripts/parity/engine_options.py; do not edit.

use libslic3r::config::t_config_enum_values;
use libslic3r::print_config::enums::keys_map;
use libslic3r::{config_option_enum_define_static_maps, cpp_enum};
use std::sync::LazyLock;

cpp_enum! {
    /// CommonDefs.hpp:12 `enum NozzleType`
    NozzleType {
        NtUndefine = 0,
        NtHardenedSteel = 1,
        NtStainlessSteel = 2,
        NtTungstenCarbide = 3,
        NtBrass = 4,
        NtE3D = 5,
        NtCount = 6,
    }
}

/// PrintConfig.cpp:638
#[allow(non_upper_case_globals)]
pub static s_keys_map_NozzleType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("undefine", NozzleType::NtUndefine as i32),
        ("hardened_steel", NozzleType::NtHardenedSteel as i32),
        ("stainless_steel", NozzleType::NtStainlessSteel as i32),
        ("tungsten_carbide", NozzleType::NtTungstenCarbide as i32),
        ("brass", NozzleType::NtBrass as i32),
    ])
});
config_option_enum_define_static_maps!(NozzleType, s_keys_map_NozzleType, s_keys_names_NozzleType);

cpp_enum! {
    /// PrintConfig.hpp:52 `enum GCodeFlavor`
    GCodeFlavor {
        GcfMarlinLegacy = 0,
        GcfKlipper = 1,
        GcfRepRapFirmware = 2,
        GcfRepetier = 3,
        GcfMarlinFirmware = 4,
        GcfRepRapSprinter = 5,
        GcfTeacup = 6,
        GcfMakerWare = 7,
        GcfSailfish = 8,
        GcfMach3 = 9,
        GcfMachinekit = 10,
        GcfSmoothie = 11,
        GcfNoExtrusion = 12,
    }
}

/// PrintConfig.cpp:238
#[allow(non_upper_case_globals)]
pub static s_keys_map_GCodeFlavor: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("marlin", GCodeFlavor::GcfMarlinLegacy as i32),
        ("klipper", GCodeFlavor::GcfKlipper as i32),
        ("reprapfirmware", GCodeFlavor::GcfRepRapFirmware as i32),
        ("repetier", GCodeFlavor::GcfRepetier as i32),
        ("marlin2", GCodeFlavor::GcfMarlinFirmware as i32),
        ("reprap", GCodeFlavor::GcfRepRapSprinter as i32),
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
    /// PrintConfig.hpp:76 `enum FuzzySkinType`
    FuzzySkinType {
        None = 0,
        External = 1,
        Hole = 2,
        All = 3,
        AllWalls = 4,
        Disabled_fuzzy = 5,
    }
}

/// PrintConfig.cpp:283
#[allow(non_upper_case_globals)]
pub static s_keys_map_FuzzySkinType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("none", FuzzySkinType::None as i32),
        ("external", FuzzySkinType::External as i32),
        ("hole", FuzzySkinType::Hole as i32),
        ("all", FuzzySkinType::All as i32),
        ("allwalls", FuzzySkinType::AllWalls as i32),
        ("disabled_fuzzy", FuzzySkinType::Disabled_fuzzy as i32),
    ])
});
config_option_enum_define_static_maps!(FuzzySkinType, s_keys_map_FuzzySkinType, s_keys_names_FuzzySkinType);

cpp_enum! {
    /// PrintConfig.hpp:92 `enum TopSurfaceExpansionDirection`
    TopSurfaceExpansionDirection {
        InwardAndOutward = 0,
        Inward = 1,
        Outward = 2,
    }
}

/// PrintConfig.cpp:317
#[allow(non_upper_case_globals)]
pub static s_keys_map_TopSurfaceExpansionDirection: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("inward_and_outward", TopSurfaceExpansionDirection::InwardAndOutward as i32),
        ("inward", TopSurfaceExpansionDirection::Inward as i32),
        ("outward", TopSurfaceExpansionDirection::Outward as i32),
    ])
});
config_option_enum_define_static_maps!(TopSurfaceExpansionDirection, s_keys_map_TopSurfaceExpansionDirection, s_keys_names_TopSurfaceExpansionDirection);

cpp_enum! {
    /// PrintConfig.hpp:98 `enum CenterOfSurfacePattern`
    CenterOfSurfacePattern {
        Each_Surface = 0,
        Each_Model = 1,
        Each_Assembly = 2,
    }
}

/// PrintConfig.cpp:277
#[allow(non_upper_case_globals)]
pub static s_keys_map_CenterOfSurfacePattern: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("each_surface", CenterOfSurfacePattern::Each_Surface as i32),
        ("each_model", CenterOfSurfacePattern::Each_Model as i32),
        ("each_assembly", CenterOfSurfacePattern::Each_Assembly as i32),
    ])
});
config_option_enum_define_static_maps!(CenterOfSurfacePattern, s_keys_map_CenterOfSurfacePattern, s_keys_names_CenterOfSurfacePattern);

cpp_enum! {
    /// PrintConfig.hpp:104 `enum NoiseType`
    NoiseType {
        Classic = 0,
        Perlin = 1,
        Billow = 2,
        RidgedMulti = 3,
        Voronoi = 4,
        Ripple = 5,
    }
}

/// PrintConfig.cpp:293
#[allow(non_upper_case_globals)]
pub static s_keys_map_NoiseType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("classic", NoiseType::Classic as i32),
        ("perlin", NoiseType::Perlin as i32),
        ("billow", NoiseType::Billow as i32),
        ("ridgedmulti", NoiseType::RidgedMulti as i32),
        ("voronoi", NoiseType::Voronoi as i32),
        ("ripple", NoiseType::Ripple as i32),
    ])
});
config_option_enum_define_static_maps!(NoiseType, s_keys_map_NoiseType, s_keys_names_NoiseType);

cpp_enum! {
    /// PrintConfig.hpp:113 `enum WipeTowerType`
    WipeTowerType {
        Type1 = 0,
        Type2 = 1,
    }
}

/// PrintConfig.cpp:303
#[allow(non_upper_case_globals)]
pub static s_keys_map_WipeTowerType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("type1", WipeTowerType::Type1 as i32),
        ("type2", WipeTowerType::Type2 as i32),
    ])
});
config_option_enum_define_static_maps!(WipeTowerType, s_keys_map_WipeTowerType, s_keys_names_WipeTowerType);

cpp_enum! {
    /// PrintConfig.hpp:118 `enum PrintHostType`
    PrintHostType {
        HtPrusaLink = 0,
        HtPrusaConnect = 1,
        HtOctoPrint = 2,
        HtDuet = 3,
        HtUltiMaker = 4,
        HtFlashAir = 5,
        HtAstroBox = 6,
        HtRepetier = 7,
        HtMKS = 8,
        HtESP3D = 9,
        HtCrealityPrint = 10,
        HtObico = 11,
        HtFlashforge = 12,
        HtSimplyPrint = 13,
        HtElegooLink = 14,
        Ht3DPrinterOS = 15,
        HtMoonraker = 16,
    }
}

/// PrintConfig.cpp:211
#[allow(non_upper_case_globals)]
pub static s_keys_map_PrintHostType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("prusalink", PrintHostType::HtPrusaLink as i32),
        ("prusaconnect", PrintHostType::HtPrusaConnect as i32),
        ("octoprint", PrintHostType::HtOctoPrint as i32),
        ("duet", PrintHostType::HtDuet as i32),
        ("ultimaker", PrintHostType::HtUltiMaker as i32),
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
        ("3dprinteros", PrintHostType::Ht3DPrinterOS as i32),
        ("moonraker", PrintHostType::HtMoonraker as i32),
    ])
});
config_option_enum_define_static_maps!(PrintHostType, s_keys_map_PrintHostType, s_keys_names_PrintHostType);

cpp_enum! {
    /// PrintConfig.hpp:126 `enum InfillPattern`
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
        IpSpiralInset = 25,
        IpHilbertCurve = 26,
        IpArchimedeanChords = 27,
        IpOctagramSpiral = 28,
        IpSupportBase = 29,
        IpConcentricInternal = 30,
        IpCount = 31,
    }
}

/// PrintConfig.cpp:324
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
        ("spiralinset", InfillPattern::IpSpiralInset as i32),
        ("hilbertcurve", InfillPattern::IpHilbertCurve as i32),
        ("archimedeanchords", InfillPattern::IpArchimedeanChords as i32),
        ("octagramspiral", InfillPattern::IpOctagramSpiral as i32),
    ])
});
config_option_enum_define_static_maps!(InfillPattern, s_keys_map_InfillPattern, s_keys_names_InfillPattern);

cpp_enum! {
    /// PrintConfig.hpp:231 `enum PowerLossRecoveryMode`
    PowerLossRecoveryMode {
        PrinterConfiguration = 0,
        Enable = 1,
        Disable = 2,
    }
}

/// PrintConfig.cpp:262
#[allow(non_upper_case_globals)]
pub static s_keys_map_PowerLossRecoveryMode: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("printer_configuration", PowerLossRecoveryMode::PrinterConfiguration as i32),
        ("enable", PowerLossRecoveryMode::Enable as i32),
        ("disable", PowerLossRecoveryMode::Disable as i32),
    ])
});
config_option_enum_define_static_maps!(PowerLossRecoveryMode, s_keys_map_PowerLossRecoveryMode, s_keys_names_PowerLossRecoveryMode);

cpp_enum! {
    /// PrintConfig.hpp:238 `enum ArcFittingMode`
    ArcFittingMode {
        Disabled = 0,
        Enabled = 1,
        SparseInfill = 2,
    }
}

/// PrintConfig.cpp:270
#[allow(non_upper_case_globals)]
pub static s_keys_map_ArcFittingMode: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", ArcFittingMode::Disabled as i32),
        ("enabled", ArcFittingMode::Enabled as i32),
        ("sparse_infill", ArcFittingMode::SparseInfill as i32),
    ])
});
config_option_enum_define_static_maps!(ArcFittingMode, s_keys_map_ArcFittingMode, s_keys_names_ArcFittingMode);

cpp_enum! {
    /// PrintConfig.hpp:253 `enum WallDirection`
    WallDirection {
        CounterClockwise = 0,
        Clockwise = 1,
        Count = 2,
    }
}

/// PrintConfig.cpp:386
#[allow(non_upper_case_globals)]
pub static s_keys_map_WallDirection: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("ccw", WallDirection::CounterClockwise as i32),
        ("cw", WallDirection::Clockwise as i32),
    ])
});
config_option_enum_define_static_maps!(WallDirection, s_keys_map_WallDirection, s_keys_names_WallDirection);

cpp_enum! {
    /// PrintConfig.hpp:262 `enum ImexToolLayout`
    ImexToolLayout {
        FrontLeft = 0,
        FrontRight = 1,
        RearLeft = 2,
        RearRight = 3,
        Count = 4,
    }
}

/// PrintConfig.cpp:765
#[allow(non_upper_case_globals)]
pub static s_keys_map_ImexToolLayout: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("front-left", ImexToolLayout::FrontLeft as i32),
        ("front-right", ImexToolLayout::FrontRight as i32),
        ("rear-left", ImexToolLayout::RearLeft as i32),
        ("rear-right", ImexToolLayout::RearRight as i32),
    ])
});
config_option_enum_define_static_maps!(ImexToolLayout, s_keys_map_ImexToolLayout, s_keys_names_ImexToolLayout);

cpp_enum! {
    /// PrintConfig.hpp:272 `enum ImexVizTheme`
    ImexVizTheme {
        Standard = 0,
        Deuteranopia = 1,
        Tritanopia = 2,
        HighContrast = 3,
        Count = 4,
    }
}

/// PrintConfig.cpp:773
#[allow(non_upper_case_globals)]
pub static s_keys_map_ImexVizTheme: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("standard", ImexVizTheme::Standard as i32),
        ("deuteranopia", ImexVizTheme::Deuteranopia as i32),
        ("tritanopia", ImexVizTheme::Tritanopia as i32),
        ("high_contrast", ImexVizTheme::HighContrast as i32),
    ])
});
config_option_enum_define_static_maps!(ImexVizTheme, s_keys_map_ImexVizTheme, s_keys_names_ImexVizTheme);

cpp_enum! {
    /// PrintConfig.hpp:282 `enum SurfaceFillOrder`
    SurfaceFillOrder {
        Default = 0,
        Outward = 1,
        Inward = 2,
        Count = 3,
    }
}

/// PrintConfig.cpp:393
#[allow(non_upper_case_globals)]
pub static s_keys_map_SurfaceFillOrder: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", SurfaceFillOrder::Default as i32),
        ("outward", SurfaceFillOrder::Outward as i32),
        ("inward", SurfaceFillOrder::Inward as i32),
    ])
});
config_option_enum_define_static_maps!(SurfaceFillOrder, s_keys_map_SurfaceFillOrder, s_keys_names_SurfaceFillOrder);

cpp_enum! {
    /// PrintConfig.hpp:290 `enum AdaptiveInfillMode`
    AdaptiveInfillMode {
        Disabled = 0,
        DistanceWarp = 1,
        SmoothBlend = 2,
        SteppedShells = 3,
        Lobes = 4,
        NormalZ = 5,
        NormalY = 6,
        NormalX = 7,
        Count = 8,
    }
}

/// PrintConfig.cpp:401
#[allow(non_upper_case_globals)]
pub static s_keys_map_AdaptiveInfillMode: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", AdaptiveInfillMode::Disabled as i32),
        ("distance_warp", AdaptiveInfillMode::DistanceWarp as i32),
        ("smooth_blend", AdaptiveInfillMode::SmoothBlend as i32),
        ("stepped_shells", AdaptiveInfillMode::SteppedShells as i32),
        ("lobes", AdaptiveInfillMode::Lobes as i32),
        ("normal_z", AdaptiveInfillMode::NormalZ as i32),
        ("normal_y", AdaptiveInfillMode::NormalY as i32),
        ("normal_x", AdaptiveInfillMode::NormalX as i32),
    ])
});
config_option_enum_define_static_maps!(AdaptiveInfillMode, s_keys_map_AdaptiveInfillMode, s_keys_names_AdaptiveInfillMode);

cpp_enum! {
    /// PrintConfig.hpp:303 `enum AdaptiveInfillGradient`
    AdaptiveInfillGradient {
        Linear = 0,
        Quadratic = 1,
        Exponential = 2,
    }
}

/// PrintConfig.cpp:413
#[allow(non_upper_case_globals)]
pub static s_keys_map_AdaptiveInfillGradient: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("linear", AdaptiveInfillGradient::Linear as i32),
        ("quadratic", AdaptiveInfillGradient::Quadratic as i32),
        ("exponential", AdaptiveInfillGradient::Exponential as i32),
    ])
});
config_option_enum_define_static_maps!(AdaptiveInfillGradient, s_keys_map_AdaptiveInfillGradient, s_keys_names_AdaptiveInfillGradient);

cpp_enum! {
    /// PrintConfig.hpp:317 `enum PrintOrder`
    PrintOrder {
        Default = 0,
        AsObjectList = 1,
        BestOfStrategies = 2,
        Snake = 3,
        Count = 4,
    }
}

/// PrintConfig.cpp:427
#[allow(non_upper_case_globals)]
pub static s_keys_map_PrintOrder: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", PrintOrder::Default as i32),
        ("as_obj_list", PrintOrder::AsObjectList as i32),
        ("best_of", PrintOrder::BestOfStrategies as i32),
        ("snake", PrintOrder::Snake as i32),
    ])
});
config_option_enum_define_static_maps!(PrintOrder, s_keys_map_PrintOrder, s_keys_names_PrintOrder);

cpp_enum! {
    /// PrintConfig.hpp:340 `enum BeltRotationAxis`
    BeltRotationAxis {
        None = 0,
        X = 1,
        Y = 2,
        Z = 3,
    }
}

/// PrintConfig.cpp:442
#[allow(non_upper_case_globals)]
pub static s_keys_map_BeltRotationAxis: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("none", BeltRotationAxis::None as i32),
        ("x", BeltRotationAxis::X as i32),
        ("y", BeltRotationAxis::Y as i32),
        ("z", BeltRotationAxis::Z as i32),
    ])
});
config_option_enum_define_static_maps!(BeltRotationAxis, s_keys_map_BeltRotationAxis, s_keys_names_BeltRotationAxis);

cpp_enum! {
    /// PrintConfig.hpp:348 `enum RemapAxis`
    RemapAxis {
        PosX = 0,
        PosY = 1,
        PosZ = 2,
        NegX = 3,
        NegY = 4,
        NegZ = 5,
        RevX = 6,
        RevY = 7,
        RevZ = 8,
    }
}

/// PrintConfig.cpp:450
#[allow(non_upper_case_globals)]
pub static s_keys_map_RemapAxis: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("pos_x", RemapAxis::PosX as i32),
        ("pos_y", RemapAxis::PosY as i32),
        ("pos_z", RemapAxis::PosZ as i32),
        ("neg_x", RemapAxis::NegX as i32),
        ("neg_y", RemapAxis::NegY as i32),
        ("neg_z", RemapAxis::NegZ as i32),
        ("rev_x", RemapAxis::RevX as i32),
        ("rev_y", RemapAxis::RevY as i32),
        ("rev_z", RemapAxis::RevZ as i32),
    ])
});
config_option_enum_define_static_maps!(RemapAxis, s_keys_map_RemapAxis, s_keys_names_RemapAxis);

cpp_enum! {
    /// PrintConfig.hpp:362 `enum SupportMaterialStyle`
    SupportMaterialStyle {
        SmsDefault = 0,
        SmsGrid = 1,
        SmsSnug = 2,
        SmsTreeOrganic = 3,
        SmsTreeSlim = 4,
        SmsTreeStrong = 5,
        SmsTreeHybrid = 6,
    }
}

/// PrintConfig.cpp:473
#[allow(non_upper_case_globals)]
pub static s_keys_map_SupportMaterialStyle: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", SupportMaterialStyle::SmsDefault as i32),
        ("grid", SupportMaterialStyle::SmsGrid as i32),
        ("snug", SupportMaterialStyle::SmsSnug as i32),
        ("organic", SupportMaterialStyle::SmsTreeOrganic as i32),
        ("tree_slim", SupportMaterialStyle::SmsTreeSlim as i32),
        ("tree_strong", SupportMaterialStyle::SmsTreeStrong as i32),
        ("tree_hybrid", SupportMaterialStyle::SmsTreeHybrid as i32),
    ])
});
config_option_enum_define_static_maps!(SupportMaterialStyle, s_keys_map_SupportMaterialStyle, s_keys_names_SupportMaterialStyle);

cpp_enum! {
    /// PrintConfig.hpp:373 `enum SupportMaterialInterfacePattern`
    SupportMaterialInterfacePattern {
        SmipAuto = 0,
        SmipRectilinear = 1,
        SmipConcentric = 2,
        SmipSpiralInset = 3,
        SmipRectilinearInterlaced = 4,
        SmipGrid = 5,
    }
}

/// PrintConfig.cpp:484
#[allow(non_upper_case_globals)]
pub static s_keys_map_SupportMaterialInterfacePattern: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("auto", SupportMaterialInterfacePattern::SmipAuto as i32),
        ("rectilinear", SupportMaterialInterfacePattern::SmipRectilinear as i32),
        ("concentric", SupportMaterialInterfacePattern::SmipConcentric as i32),
        ("spiralinset", SupportMaterialInterfacePattern::SmipSpiralInset as i32),
        ("rectilinear_interlaced", SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32),
        ("grid", SupportMaterialInterfacePattern::SmipGrid as i32),
    ])
});
config_option_enum_define_static_maps!(SupportMaterialInterfacePattern, s_keys_map_SupportMaterialInterfacePattern, s_keys_names_SupportMaterialInterfacePattern);

cpp_enum! {
    /// PrintConfig.hpp:394 `enum SeamPosition`
    SeamPosition {
        SpNearest = 0,
        SpAligned = 1,
        SpAlignedBack = 2,
        SpRear = 3,
        SpRandom = 4,
    }
}

/// PrintConfig.cpp:502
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
    /// PrintConfig.hpp:406 `enum EnsureVerticalShellThickness`
    EnsureVerticalShellThickness {
        EvstNone = 0,
        EvstCriticalOnly = 1,
        EvstModerate = 2,
        EvstAll = 3,
    }
}

/// PrintConfig.cpp:520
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
    /// PrintConfig.hpp:414 `enum InternalBridgeFilter`
    InternalBridgeFilter {
        IbfDisabled = 0,
        IbfLimited = 1,
        IbfNofilter = 2,
    }
}

/// PrintConfig.cpp:529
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
    /// PrintConfig.hpp:419 `enum EnableExtraBridgeLayer`
    EnableExtraBridgeLayer {
        EblDisabled = 0,
        EblExternalBridgeOnly = 1,
        EblInternalBridgeOnly = 2,
        EblApplyToAll = 3,
    }
}

/// PrintConfig.cpp:536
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
    /// PrintConfig.hpp:424 `enum GapFillTarget`
    GapFillTarget {
        GftEverywhere = 0,
        GftTopBottom = 1,
        GftNowhere = 2,
    }
}

/// PrintConfig.cpp:545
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
    /// PrintConfig.hpp:454 `enum BrimType`
    BrimType {
        BtAutoBrim = 0,
        BtEar = 1,
        BtPainted = 2,
        BtOuterOnly = 3,
        BtInnerOnly = 4,
        BtOuterAndInner = 5,
        BtNoBrim = 6,
        BtLeadingEdgeOnly = 7,
    }
}

/// PrintConfig.cpp:571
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
        ("leading_edge_only", BrimType::BtLeadingEdgeOnly as i32),
    ])
});
config_option_enum_define_static_maps!(BrimType, s_keys_map_BrimType, s_keys_names_BrimType);

cpp_enum! {
    /// PrintConfig.hpp:473 `enum SkirtType`
    SkirtType {
        StCombined = 0,
        StPerObject = 1,
    }
}

/// PrintConfig.cpp:590
#[allow(non_upper_case_globals)]
pub static s_keys_map_SkirtType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("combined", SkirtType::StCombined as i32),
        ("perobject", SkirtType::StPerObject as i32),
    ])
});
config_option_enum_define_static_maps!(SkirtType, s_keys_map_SkirtType, s_keys_names_SkirtType);

cpp_enum! {
    /// PrintConfig.hpp:477 `enum DraftShield`
    DraftShield {
        DsDisabled = 0,
        DsEnabled = 1,
    }
}

/// PrintConfig.cpp:596
#[allow(non_upper_case_globals)]
pub static s_keys_map_DraftShield: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("disabled", DraftShield::DsDisabled as i32),
        ("enabled", DraftShield::DsEnabled as i32),
    ])
});
config_option_enum_define_static_maps!(DraftShield, s_keys_map_DraftShield, s_keys_names_DraftShield);

cpp_enum! {
    /// PrintConfig.hpp:490 `enum ToolChangeOrderingType`
    ToolChangeOrderingType {
        Default = 0,
        Cyclic = 1,
    }
}

/// PrintConfig.cpp:687
#[allow(non_upper_case_globals)]
pub static s_keys_map_ToolChangeOrderingType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("default", ToolChangeOrderingType::Default as i32),
        ("cyclic", ToolChangeOrderingType::Cyclic as i32),
    ])
});
config_option_enum_define_static_maps!(ToolChangeOrderingType, s_keys_map_ToolChangeOrderingType, s_keys_names_ToolChangeOrderingType);

cpp_enum! {
    /// PrintConfig.hpp:507 `enum BedType`
    BedType {
        BtDefault = 0,
        BtPC = 1,
        BtEP = 2,
        BtPEI = 3,
        BtPTE = 4,
        BtPCT = 5,
        BtSuperTack = 6,
        BtCount = 7,
    }
}

/// PrintConfig.cpp:620
#[allow(non_upper_case_globals)]
pub static s_keys_map_BedType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("Default Plate", BedType::BtDefault as i32),
        ("Cool Plate", BedType::BtPC as i32),
        ("Engineering Plate", BedType::BtEP as i32),
        ("High Temp Plate", BedType::BtPEI as i32),
        ("Textured PEI Plate", BedType::BtPTE as i32),
        ("Textured Cool Plate", BedType::BtPCT as i32),
        ("Supertack Plate", BedType::BtSuperTack as i32),
    ])
});
config_option_enum_define_static_maps!(BedType, s_keys_map_BedType, s_keys_names_BedType);

cpp_enum! {
    /// PrintConfig.hpp:565 `enum InputShaperType`
    InputShaperType {
        Default = 0,
        MZV = 1,
        ZV = 2,
        ZVD = 3,
        ZVDD = 4,
        ZVDDD = 5,
        EI = 6,
        EI2 = 7,
        TwoHumpEI = 8,
        EI3 = 9,
        ThreeHumpEI = 10,
        DAA = 11,
        Disable = 12,
    }
}

/// PrintConfig.cpp:664
#[allow(non_upper_case_globals)]
pub static s_keys_map_InputShaperType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("Default", InputShaperType::Default as i32),
        ("MZV", InputShaperType::MZV as i32),
        ("ZV", InputShaperType::ZV as i32),
        ("ZVD", InputShaperType::ZVD as i32),
        ("ZVDD", InputShaperType::ZVDD as i32),
        ("ZVDDD", InputShaperType::ZVDDD as i32),
        ("EI", InputShaperType::EI as i32),
        ("EI2", InputShaperType::EI2 as i32),
        ("2HUMP_EI", InputShaperType::TwoHumpEI as i32),
        ("EI3", InputShaperType::EI3 as i32),
        ("3HUMP_EI", InputShaperType::ThreeHumpEI as i32),
        ("DAA", InputShaperType::DAA as i32),
        ("Disable", InputShaperType::Disable as i32),
    ])
});
config_option_enum_define_static_maps!(InputShaperType, s_keys_map_InputShaperType, s_keys_names_InputShaperType);

cpp_enum! {
    /// PrintConfig.hpp:590 `enum RetractLiftEnforceType`
    RetractLiftEnforceType {
        RletAllSurfaces = 0,
        RletTopOnly = 1,
        RletBottomOnly = 2,
        RletTopAndBottom = 3,
    }
}

/// PrintConfig.cpp:701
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
    /// PrintConfig.hpp:597 `enum GCodeThumbnailsFormat`
    GCodeThumbnailsFormat {
        PNG = 0,
        JPG = 1,
        QOI = 2,
        BTT_TFT = 3,
        ColPic = 4,
    }
}

/// PrintConfig.cpp:709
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
    /// PrintConfig.hpp:605 `enum WipeTowerWallType`
    WipeTowerWallType {
        WtwRectangle = 0,
        WtwCone = 1,
        WtwRib = 2,
    }
}

/// PrintConfig.cpp:725
#[allow(non_upper_case_globals)]
pub static s_keys_map_WipeTowerWallType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("rectangle", WipeTowerWallType::WtwRectangle as i32),
        ("cone", WipeTowerWallType::WtwCone as i32),
        ("rib", WipeTowerWallType::WtwRib as i32),
    ])
});
config_option_enum_define_static_maps!(WipeTowerWallType, s_keys_map_WipeTowerWallType, s_keys_names_WipeTowerWallType);

cpp_enum! {
    /// PrintConfig.hpp:618 `enum NozzleVolumeType`
    NozzleVolumeType {
        NvtStandard = 0,
        NvtHighFlow = 1,
        NvtHybrid = 2,
        NvtTPUHighFlow = 3,
        NvtE3DHighFlow = 5,
        NvtExtraHighFlow = 6,
    }
}

/// PrintConfig.cpp:738
#[allow(non_upper_case_globals)]
pub static s_keys_map_NozzleVolumeType: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("Standard", NozzleVolumeType::NvtStandard as i32),
        ("High Flow", NozzleVolumeType::NvtHighFlow as i32),
        ("Hybrid", NozzleVolumeType::NvtHybrid as i32),
        ("TPU High Flow", NozzleVolumeType::NvtTPUHighFlow as i32),
        ("E3D High Flow", NozzleVolumeType::NvtE3DHighFlow as i32),
        ("Extra High Flow", NozzleVolumeType::NvtExtraHighFlow as i32),
    ])
});
config_option_enum_define_static_maps!(NozzleVolumeType, s_keys_map_NozzleVolumeType, s_keys_names_NozzleVolumeType);

cpp_enum! {
    /// PrintConfig.hpp:632 `enum FilamentMapMode`
    FilamentMapMode {
        FmmAutoForFlush = 0,
        FmmAutoForMatch = 1,
        FmmManual = 2,
        FmmNozzleManual = 3,
        FmmDefault = 4,
    }
}

/// PrintConfig.cpp:748
#[allow(non_upper_case_globals)]
pub static s_keys_map_FilamentMapMode: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("Auto For Flush", FilamentMapMode::FmmAutoForFlush as i32),
        ("Auto For Match", FilamentMapMode::FmmAutoForMatch as i32),
        ("Manual", FilamentMapMode::FmmManual as i32),
        ("Nozzle Manual", FilamentMapMode::FmmNozzleManual as i32),
    ])
});
config_option_enum_define_static_maps!(FilamentMapMode, s_keys_map_FilamentMapMode, s_keys_names_FilamentMapMode);

cpp_enum! {
    /// PrintConfig.hpp:642 `enum BedExcludeVolumeMode`
    BedExcludeVolumeMode {
        Shared = 0,
        ToolheadOffset = 1,
        PerExtruder = 2,
    }
}

/// PrintConfig.cpp:756
#[allow(non_upper_case_globals)]
pub static s_keys_map_BedExcludeVolumeMode: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("shared", BedExcludeVolumeMode::Shared as i32),
        ("toolhead_offset", BedExcludeVolumeMode::ToolheadOffset as i32),
        ("per_extruder", BedExcludeVolumeMode::PerExtruder as i32),
    ])
});
config_option_enum_define_static_maps!(BedExcludeVolumeMode, s_keys_map_BedExcludeVolumeMode, s_keys_names_BedExcludeVolumeMode);

cpp_enum! {
    /// PrintConfig.hpp of libslic3r/orcaslicer-pellet `enum PelletERSRampProfile`
    PelletERSRampProfile {
        Linear = 0,
        Sqrt = 1,
        Exponential = 2,
    }
}

/// PrintConfig.cpp of libslic3r/orcaslicer-pellet
#[allow(non_upper_case_globals)]
pub static s_keys_map_PelletERSRampProfile: LazyLock<t_config_enum_values> = LazyLock::new(|| {
    keys_map(&[
        ("linear", PelletERSRampProfile::Linear as i32),
        ("sqrt", PelletERSRampProfile::Sqrt as i32),
        ("exponential", PelletERSRampProfile::Exponential as i32),
    ])
});
config_option_enum_define_static_maps!(PelletERSRampProfile, s_keys_map_PelletERSRampProfile, s_keys_names_PelletERSRampProfile);
