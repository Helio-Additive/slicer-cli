// The settings of a pellet printer, from GingerSlicer (https://github.com/gingeradditive/GingerSlicer,
// AGPL-3.0, commit 0df904f1), src/libslic3r/PrintConfig.cpp. Included at the end of
// PrintConfigDef::init_fff_params(). Read only where pellet_modded_printer is set.

    def = this->add("pellet_ers_mode", coBool);
    def->label = L("Pellet extruder mode");
    def->tooltip = L(
        "Enable this for pellet/screw extruders.\n\n"
        "When enabled, Extrusion Rate Smoothing is applied across ALL flow transitions, "
        "including travel moves, retracts, and any discontinuity in the extrusion path. "
        "The standard ERS only smooths within continuous extrusion segments and assumes "
        "pressure drops to zero after a travel move > 3mm.\n\n"
        "Pellet extruders have high mechanical inertia in the screw and molten material "
        "in the barrel, so pressure persists through gaps. This mode removes the 3mm gap "
        "limit and treats the entire layer as one continuous flow segment.\n\n"
        "Enabling this unlocks additional pellet-specific settings:\n"
        "• ERS travel threshold — minimum travel distance that triggers ramp-up/down\n"
        "• ERS ramp profile — feedrate curve shape (Linear, Sqrt, Exponential)\n"
        "• ERS deceleration slope — separate slope for ramp-down\n"
        "• ERS minimum flow rate — volumetric rate at ramp boundaries\n\n"
        "Requires 'Extrusion rate smoothing' > 0 to have any effect."
    );
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionBool(false));

    def = this->add("pellet_ers_travel_threshold_mm", coFloat);
    def->label = L("ERS travel threshold");
    def->tooltip = L(
        "Minimum travel move length (in mm) that triggers ramp-up/ramp-down in Pellet ERS mode.\n\n"
        "Travel moves shorter than this threshold are treated as continuous extrusion - "
        "no ramp-up or ramp-down is applied because the extruder pressure hasn't decayed significantly. "
        "This prevents unnecessary feedrate variations on small gaps between infill lines or close features.\n\n"
        "Recommended values:\n"
        "• 0mm: Always apply ramp-up/down (safest for large pressure changes)\n"
        "• 3-5mm: Good balance for most pellet extruders (default)\n"
        "• 10mm+: Aggressive - only ramp on large travels (requires fast pressure response)\n\n"
        "Only affects Pellet ERS mode."
    );
    def->sidetext = L("mm");
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(3.0));
    def->min = 0;
    def->max = 100;

    def = this->add("pellet_ers_ramp_profile", coEnum);
    def->label = L("ERS ramp profile");
    def->tooltip = L(
        "Shape of the feedrate curve during ramp-up and ramp-down in Pellet ERS mode.\n\n"
        "• Sqrt (recommended): kinematic law v² = v₀² + 2as — the ONLY profile with "
        "constant flow acceleration, exactly equal to the configured slope, along the "
        "whole ramp. Shortest possible ramp that respects the slope limit, and the only "
        "shape for which the pressure time constant compensation is exact. Use this for "
        "both calibration and production.\n\n"
        "• Linear: linear feedrate over distance. The effective slope is halved "
        "internally to keep the instantaneous peak within the configured limit, so ramps "
        "are ~2x longer than Sqrt. Keep as a control experiment only.\n\n"
        "• Exponential: not recommended — even with the internal 3x slope reduction the "
        "local peak still exceeds the configured limit, and the ramp never exactly "
        "reaches the target rate.\n\n"
        "Only affects Pellet ERS mode."
    );
    def->enum_keys_map = &ConfigOptionEnum<PelletERSRampProfile>::get_enum_values();
    def->enum_values.push_back("linear");
    def->enum_values.push_back("sqrt");
    def->enum_values.push_back("exponential");
    def->enum_labels.push_back(L("Linear"));
    def->enum_labels.push_back(L("Sqrt (kinematic)"));
    def->enum_labels.push_back(L("Exponential"));
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionEnum<PelletERSRampProfile>(PelletERSRampProfile::Sqrt));

    def = this->add("pellet_ers_deceleration_slope", coFloat);
    def->label = L("ERS deceleration slope");
    def->tooltip = L(
        "Separate volumetric extrusion rate slope for ALL flow decelerations: boundary "
        "ramp-downs before travels AND internal slowdowns (overhangs, slower features, "
        "width changes).\n\n"
        "When set to 0, decelerations use the same slope as accelerations "
        "(the main 'Extrusion rate smoothing' value).\n\n"
        "The pressurize/release asymmetry is a property of the screw: residual pressure "
        "in the barrel makes the flow decay slower than it builds up, so the deceleration "
        "slope is typically LOWER than the main slope.\n\n"
        "Reference values:\n"
        "• 0: symmetric response (start here, sweep only if the seam shows residual "
        "defects with a calibrated main slope)\n"
        "• 0.3–0.7 × main slope: typical range for screw extruders\n\n"
        "Only affects Pellet ERS mode."
    );
    def->sidetext = u8"mm³/s²";
    def->min = 0;
    def->max = 500;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(0));

    def = this->add("pellet_ers_min_rate", coFloat);
    def->label = L("ERS minimum flow rate");
    def->tooltip = L(
        "Minimum volumetric extrusion rate at the start of a ramp-up "
        "and at the end of a ramp-down, in mm³/s.\n\n"
        "This is the flow rate the extruder starts from after a travel move "
        "(ramp-up) or decelerates to before a travel move (ramp-down). "
        "A higher value reduces the initial slow phase but may cause blobs "
        "if set above the extruder's minimum reliable flow.\n\n"
        "Only affects Pellet ERS mode."
    );
    def->sidetext = u8"mm³/s";
    def->min = 0.1;
    def->max = 50;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(0.5));

    def = this->add("pellet_ers_rampup_flow", coPercent);
    def->label = L("ERS ramp-up flow");
    def->tooltip = L(
        "Extrusion amount multiplier applied along the ERS ramp-up zones (Pellet mode).\n\n"
        "The feedrate ramp alone cannot rebuild the screw pressure: while the commanded flow "
        "rises, part of the extruded material charges the melt reservoir instead of forming "
        "the bead, leaving the start of the path under-extruded (visible at the seam).\n"
        "Values above 100% feed extra material during ramp-up so the pressure builds faster "
        "and the bead stays at nominal volume.\n\n"
        "With the Sqrt ramp profile the flow acceleration is constant along the ramp, so a "
        "constant percentage is the physically correct compensation.\n\n"
        "Reference values:\n"
        "• 100%: no trim (recommended starting point — calibrate the pressure time "
        "constant τ first, this trim is only for the residual)\n"
        "• 105–130%: typical trim if some under-extrusion remains at path starts after "
        "calibrating τ\n"
        "• >150%: suspicious — usually means τ is set too low, recalibrate τ instead\n\n"
        "Requires relative extruder addressing. 100% = no compensation."
    );
    def->sidetext = "%";
    def->min = 10;
    def->max = 300;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionPercent(100));

    def = this->add("pellet_ers_rampdown_flow", coPercent);
    def->label = L("ERS ramp-down flow");
    def->tooltip = L(
        "Extrusion amount multiplier applied along the ERS ramp-down zones (Pellet mode).\n\n"
        "During ramp-down the melt reservoir keeps pushing material out while the commanded "
        "flow decreases, leaving the end of the path over-extruded (visible at the seam).\n"
        "Values below 100% feed less material during ramp-down, letting the stored pressure "
        "supply the missing volume so the bead stays nominal.\n\n"
        "With the Sqrt ramp profile the flow deceleration is constant along the ramp, so a "
        "constant percentage is the physically correct compensation.\n\n"
        "Reference values:\n"
        "• 100%: no trim (recommended starting point — calibrate the pressure time "
        "constant τ first, this trim is only for the residual)\n"
        "• 60–90%: typical trim if some over-extrusion remains at path ends after "
        "calibrating τ\n"
        "• <50%: suspicious — usually means τ is set too low, recalibrate τ instead\n\n"
        "Requires relative extruder addressing. 100% = no compensation."
    );
    def->sidetext = "%";
    def->min = 10;
    def->max = 300;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionPercent(100));

    def = this->add("pellet_ers_pressure_tau", coFloat);
    def->label = L("ERS pressure time constant");
    def->tooltip = L(
        "Time constant τ of the melt pressure reservoir (screw + barrel + nozzle), in seconds. "
        "0 = disabled.\n\n"
        "When set, the extruded amount inside ERS ramps is compensated point by point with "
        "the first-order model: E_scale = 1 ± τ·slope/Q. During ramp-up extra material "
        "charges the reservoir, during ramp-down the stored pressure supplies part of the "
        "bead. The compensation automatically adapts to the configured slope and to the "
        "position along the ramp (stronger near the minimum flow rate).\n\n"
        "τ is a physical property of the machine/material/nozzle: calibrate it once per "
        "nozzle (expect it to grow steeply as the nozzle gets smaller) and it stays valid "
        "for any slope. The ramp-up/ramp-down flow percentages act as an additional trim "
        "on top of this compensation for what the linear model does not capture "
        "(shear-thinning, screw feed non-linearity).\n\n"
        "Reference values:\n"
        "• 0: disabled (no compensation)\n"
        "• 0.05–0.15 s: typical starting range for large nozzles (4–8 mm); the ORNL BAAM "
        "extruder was measured at τ ≈ 0.06–0.09 s\n"
        "• 0.2–1 s: expected range for small nozzles (1–2 mm), where the flow resistance "
        "is much higher\n"
        "Calibration: sweep 0 → 0.5 s (step 0.005) on a seam tower and pick the height "
        "where the seam under/over-extrusion disappears.\n\n"
        "Physical limit: when τ × slope exceeds the ERS minimum flow rate, the ramp-down "
        "tail would require negative extrusion (suction) and the compensation saturates. "
        "Keep τ ≤ min_rate/slope, or raise the minimum flow rate / lower the slope.\n\n"
        "Requires relative extruder addressing. Only affects Pellet ERS mode."
    );
    def->sidetext = "s";
    def->min = 0;
    def->max = 10;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(0));

    def             = this->add("single_path_mode", coBool);
    def->label      = L("Single path");
    def->category   = L("Others");
    def->tooltip    = L("Pellet travel-minimization mode (similar to Cura's \"Connect Infill Lines\", taken further). "
                        "When enabled: (1) connectable line-based infill (Rectilinear, Grid, Triangles, Lightning, ...) "
                        "is joined into one continuous path along the inner wall, with no internal travel; (2) the inner "
                        "wall ends exactly where the infill begins, so there is no wall-to-infill travel; (3) on islands "
                        "with no connectable infill, the wall seam is placed at the point closest to where the previous "
                        "island ended, minimizing the unavoidable travel between separate islands. Critical for pellet "
                        "printers, where long travel moves degrade the melt. The infill-connect part (1) only applies to "
                        "line-based patterns; the wall and inter-island seam optimization (2,3) applies to any pattern and "
                        "even at 0% infill.");
    def->mode       = comAdvanced;
    def->set_default_value(new ConfigOptionBool(false));

    def             = this->add("single_path_wall_ribs", coBool);
    def->label      = L("Wall rib connectors");
    def->category   = L("Others");
    def->tooltip    = L("Merge all wall loops of an island (outer wall and hole walls) into one continuous "
                        "extrusion path by adding short rib connectors at their closest approach: two touching "
                        "beads side by side, like a thin internal rib. Eliminates the travel moves between the "
                        "outer wall and each hole wall at the cost of a small amount of extra material, and adds "
                        "stiffness. Only walls printed as closed loops with the same role and width are merged. "
                        "Requires Single path mode.");
    def->mode       = comAdvanced;
    def->set_default_value(new ConfigOptionBool(false));

    def             = this->add("single_path_wall_rib_max_length", coFloat);
    def->label      = L("Wall rib max length");
    def->category   = L("Others");
    def->tooltip    = L("Maximum length of a wall rib connector. Wall loops farther apart than this are not "
                        "merged: a very long rib would cross half the part (and everything below it), while "
                        "the travel it replaces is already minimized by Single path mode. Keep it in the range "
                        "of a sensible structural rib.");
    def->sidetext   = L("mm");
    def->min        = 0;
    def->mode       = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(20.));

    def = this->add("adaptive_layer_surface_step", coFloat);
    def->label = L("Surface step");
    def->category = L("Quality");
    def->tooltip = L("Maximum step height visible on sloped surfaces. "
        "Smaller values produce finer layers on overhangs.");
    def->sidetext = "mm";
    def->min = 0.01;
    def->max = 10.0;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(1.0));

    def = this->add("adaptive_layer_min_height", coFloat);
    def->label = L("Minimum layer height");
    def->category = L("Quality");
    def->tooltip = L("Minimum layer height when adaptive mode is active.");
    def->sidetext = "mm";
    def->min = 0.01;
    def->max = 1.0;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloat(0.08));

    def = this->add("volume_based_cooling", coBools);
    def->label = L("Volume-based cooling (Beta)");
    def->tooltip = L("BETA: When enabled, the minimum layer time is computed from the layer height squared "
                     "instead of using a fixed time threshold. "
                     "Required time = layer_height² (mm²) × cooling time per cross-section (s/mm²). "
                     "This replaces the fixed 'Layer time' slowdown setting and scales automatically "
                     "across different process and printer profiles.");
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionBools { false });

    def = this->add("cooling_time_per_cross_section", coFloats);
    def->label = L("Cooling time per cross-section");
    def->tooltip = L("Time in seconds required per mm² of layer_height² for the deposited bead to cool below "
                     "the glass transition temperature (Tg) so the next layer can be supported safely. "
                     "Minimum layer time is computed per-layer as: "
                     "min_time = layer_height² (mm²) × this value (s/mm²). "
                     "Width-independent by design: changing line_width or nozzle does not affect cooling time, "
                     "since the dominant heat-conduction path is vertical (through layer height). "
                     "Variable/adaptive layer heights are supported automatically: each layer is computed "
                     "with its own height extracted from the G-code.\n\n"
                     "Material-dependent. The coefficient k is derived from heat-conduction physics:\n"
                     "  k = -ln((T_target - T_amb) / (T_extrusion - T_amb)) × 0.405 / α_eff\n"
                     "where α_eff is the effective thermal diffusivity (mm²/s) and 0.405 ≈ 4/π². "
                     "α_eff is ~3× lower than nominal α due to natural convection limits and contact "
                     "with the hot underlying layer.\n\n"
                     "Default values empirically measured (T_amb = 25 °C, no heated chamber, T_target ≈ Tg):\n"
                     "  PLA ~27, PETG ~13, ABS ~7, ASA ~8, HIPS ~8, PP ~22 s/mm².\n"
                     "Reference data points: PLA h=1.5 mm reaches 50 °C in ~60 s; PETG h=1.5 mm reaches 80 °C in ~30 s.\n"
                     "For heated chambers, recompute k with chamber temperature as T_amb (the value decreases).\n\n"
                     "Note: a future refinement may add a width-correction factor for very wide beads "
                     "(min_time = h² × k × max(1, w/(2h))). Currently disabled — the simple h² model is "
                     "accurate for typical FDM/pellet geometries where width >= height.");
    def->sidetext = L("s/mm²");
    def->min = 0.01;
    def->max = 100.0;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionFloats { 26.7f });

    def          = this->add("use_extruder_rotation_volume", coBool);
    def->label   = L("Use extruder rotation volume");
    def->tooltip = L("Enable extruder rotation volume in material settings");
    def->mode    = comAdvanced;
    // GingerSlicer has this on. Off here: its command replaces the calibration of the printer.
    def->set_default_value(new ConfigOptionBool(false));

    def           = this->add("extruder_rotation_volume", coFloats);
    def->label    = L("Extruder rotation volume");
    def->tooltip  = L("The volume of material extruded (in mm³) for each full turn of the extruder motor. This parameter is crucial for configuring precise extrusion settings during printing.");
    def->sidetext = L("mm³");
    def->min      = 0;
    def->mode     = comSimple;
    def->set_default_value(new ConfigOptionFloats{456});

    def          = this->add("use_active_pellet_feeding", coBool);
    def->label   = L("Use forced pellet feeding");
    def->tooltip = L("Enable this option if your printer has active pellet feeding");
    def->mode    = comAdvanced;
    def->set_default_value(new ConfigOptionBool(false));

    def          = this->add("active_feeder_motor_name", coStrings);
    def->label   = L("Active feeder motor name");
    def->tooltip = "Name that identify the feeder motor";
    def->mode    = comAdvanced;
    def->set_default_value(new ConfigOptionStrings{""});

    def           = this->add("mixing_stepper_rotation_volume", coFloats);
    def->label    = L("Mixing stepper rotation volume");
    def->tooltip  = L("The value controlling how much material is actively fed into the extruder by the feeding mechanism. Used for fine-tuning the material flow in multi-material or pellet-based printing.");
    def->sidetext = L("mm³");
    def->min      = 0;
    def->mode     = comSimple;
    def->set_default_value(new ConfigOptionFloats{6000});

    def = this->add("exclusion_volumes", coStrings);
    def->label = L("Exclusion volumes");
    def->tooltip = L("Volumes of the build space the toolhead must not reach, for example because it would hit the frame. "
        "Each volume is given by the machine coordinates of two opposite corners, \"xmin,ymin,zmin,xmax,ymax,zmax\"; separate volumes with a semicolon. "
        "No move may end inside a volume; a point on a face is allowed. Objects inside a volume are not sliced. "
        "To close a face on the edge of the build volume, put it beyond the edge, e.g. -9999 or 9999. Leave empty to disable.");
    def->gui_flags = "serialized";
    def->full_width = true;
    def->mode = comAdvanced;
    def->set_default_value(new ConfigOptionStrings());

    def          = this->add("multi_zone", coBool);
    def->label   = L("Multi heating zone");
    def->tooltip = L("Enable this option if your printer uses multi heating zone");
    def->mode    = comAdvanced;
    def->set_default_value(new ConfigOptionBool(false));

    def          = this->add("multi_zone_number", coInt);
    def->label   = L("Zones");
    def->tooltip = L("Number of heating zones");
    def->mode    = comAdvanced;
    def->min     = 1;
    def->max     = 10;
    def->set_default_value(new ConfigOptionInt(1));

    for (int zone = 1; zone <= 10; zone++) {
        std::string zone_str = std::to_string(zone);

        def             = this->add("multi_zone_" + zone_str + "_initial_layer", coInts);
        def->label      = L("Initial layer");
        def->full_label = L("Initial layer Zone " + zone_str + " temperature");
        def->tooltip    = L("Zone " + zone_str + " temperature to print initial layer when using this filament");
        def->sidetext   = L("°C");
        def->min        = 0;
        def->max        = max_temp;
        def->set_default_value(new ConfigOptionInts{200});

        def             = this->add("multi_zone_" + zone_str + "_temperature", coInts);
        def->label      = L("Other layers");
        def->tooltip    = L("Zone " + zone_str + " temperature for layers after the initial one");
        def->sidetext   = L("°C");
        def->full_label = L("Zone " + zone_str + " temperature");
        def->min        = 0;
        def->max        = max_temp;
        def->set_default_value(new ConfigOptionInts{200});
    }
