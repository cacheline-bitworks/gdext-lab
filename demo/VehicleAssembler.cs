using Godot;
using GDExtensionBindgen;

// Maps a CarConfig (preset references) onto a VehicleBody + drivetrain +
// tires. Spawning, garage hot-swap and the editor preview all call this —
// no duplicated "apply" logic elsewhere.
public static class VehicleAssembler
{
	public static void ApplyAll(VehicleBody car, CarConfig cfg)
	{
		if (!cfg.IsMigrated)
		{
			GD.PushWarning($"[VehicleAssembler] '{cfg.DisplayName}' is not migrated — using legacy flat fields.");
			ApplyLegacy(car, cfg);
			InstallTires(car, cfg);
			return;
		}

		// IsMigrated checks all presets are non-null, but be defensive.
		// A hand-edited .tres can claim IsMigrated while a preset ref is
		// still null (e.g. the resource type no longer exists).
		if (cfg.Gearbox == null || cfg.Engine == null || cfg.Turbo == null ||
		    cfg.Chassis == null || cfg.Suspension == null || cfg.Tire == null)
		{
			GD.PushError($"[VehicleAssembler] '{cfg.DisplayName}' claims IsMigrated but has null presets. " +
				"Falling back to legacy path — presets will be ignored.");
			ApplyLegacy(car, cfg);
			InstallTires(car, cfg);
			return;
		}

		ApplyDrivetrain(car, cfg);
		ApplyBody(car, cfg);
		ApplyAssists(car, cfg);
		ApplySuspension(car, cfg.Suspension);
		ApplyFeel(car, cfg.Chassis);
		ApplyAero(car, cfg);
		ApplyLaunchControl(car, cfg);
		InstallTires(car, cfg);
	}

	// ---------- preset path ----------

	private static void ApplyDrivetrain(VehicleBody car, CarConfig cfg)
	{
		var gb = cfg.Gearbox!;
		var en = cfg.Engine!;
		var tb = cfg.Turbo!;

		DrivetrainMid? mid = null;
		if (gb.UseAdvancedDrivetrain)
		{
			mid = new DrivetrainMid();
			car.Call("set_drivetrain", mid);

			if (en.UsePhenomenologicalEngine)
			{
				var engine = new EnginePhenomenological();
				mid.Call("set_engine", engine);
				mid.Call("set_gear", 1);
				mid.Call("set_clutch", 1.0f);

				engine.Call("set_max_torque", en.EngineMaxTorque);
				engine.Call("set_idle_rpm", en.EngineIdleRpm);
				engine.Call("set_redline_rpm", en.EngineRedlineRpm);
				engine.Call("set_friction_base", en.EngineFrictionBase);
				engine.Call("set_friction_coeff", en.EngineFrictionCoeff);
				engine.Call("set_redline_recover_rpm", en.EngineRedlineRecover);

				engine.Call("set_torque_peak_rpm", en.TorquePeakRpm);
				engine.Call("set_torque_idle_mult", en.TorqueIdleMult);
				engine.Call("set_torque_redline_mult", en.TorqueRedlineMult);
				engine.Call("set_overrun_enter_rpm", en.OverrunEnterRpm);
				engine.Call("set_overrun_exit_rpm", en.OverrunExitRpm);

				engine.Call("set_max_turbo_rpm", tb.TurboMaxRpm);
				engine.Call("set_max_boost_bar", tb.TurboMaxBoost);
				engine.Call("set_turbo_tau", tb.TurboTau);
				engine.Call("set_boost_gain", tb.TurboBoostGain);
			}
			// If UsePhenomenologicalEngine is false, DrivetrainMid keeps its
			// default EngineSimple (300 Nm, 800 idle, 8000 redline). Engine
			// preset fields don't apply — that's the documented limitation of
			// the simple engine path. Use Phenomenological for full tuning.
		}

		if (mid != null)
		{
			mid.Call("set_forward_ratio", 0, gb.Gear1Ratio);
			mid.Call("set_forward_ratio", 1, gb.Gear2Ratio);
			mid.Call("set_forward_ratio", 2, gb.Gear3Ratio);
			mid.Call("set_forward_ratio", 3, gb.Gear4Ratio);
			mid.Call("set_forward_ratio", 4, gb.Gear5Ratio);
			mid.Call("set_forward_ratio", 5, gb.Gear6Ratio);
			mid.Call("set_reverse_ratio", gb.ReverseRatio);
			mid.Call("set_final_drive", gb.FinalDrive);
			mid.Call("set_efficiency", gb.DrivetrainEfficiency);
			mid.Call("set_diff_lock", gb.DiffLock);
			mid.Call("set_engine_inertia", gb.EngineInertia);
			mid.Call("set_engine_rpm_filter_tau", gb.EngineRpmFilterTau);
		}
	}

	private static void ApplyBody(VehicleBody car, CarConfig cfg)
	{
		var ch = cfg.Chassis!;
		car.SetMass(ch.Mass);
		car.SetBaseFriction(cfg.Tire!.Friction);
		car.SetAeroBalance(cfg.AeroBalance);
		car.SetDriveLayout(cfg.DriveLayout);

		if (car.HasMethod("set_brake_bias")) car.Call("set_brake_bias", cfg.BrakeBias);
		if (car.HasMethod("set_max_brake_torque")) car.Call("set_max_brake_torque", cfg.MaxBrakeTorque);
		if (car.HasMethod("set_max_handbrake_torque")) car.Call("set_max_handbrake_torque", cfg.MaxHandbrakeTorque);
		if (car.HasMethod("set_max_steer_angle")) car.Call("set_max_steer_angle", cfg.MaxSteerAngle);
	}

	private static void ApplyAssists(VehicleBody car, CarConfig cfg)
	{
		if (car.HasMethod("set_tcs_enabled")) car.Call("set_tcs_enabled", cfg.TcsEnabled);
		if (car.HasMethod("set_abs_enabled")) car.Call("set_abs_enabled", cfg.AbsEnabled);
		if (car.HasMethod("set_tcs_slip_threshold")) car.Call("set_tcs_slip_threshold", cfg.TcsSlipThreshold);
		if (car.HasMethod("set_abs_slip_threshold")) car.Call("set_abs_slip_threshold", cfg.AbsSlipThreshold);
	}

	private static void ApplySuspension(VehicleBody car, SuspensionPreset s)
	{
		if (car.HasMethod("set_suspension_front"))
			car.Call("set_suspension_front", s.SpringRateFront, s.DamperBumpFront, s.DamperReboundFront);
		if (car.HasMethod("set_suspension_rear"))
			car.Call("set_suspension_rear", s.SpringRateRear, s.DamperBumpRear, s.DamperReboundRear);
	}

	private static void ApplyFeel(VehicleBody car, ChassisPreset ch)
	{
		if (car.HasMethod("set_cg_height")) car.Call("set_cg_height", ch.BodyCgHeight);
		if (car.HasMethod("set_pitch_feel_multiplier")) car.Call("set_pitch_feel_multiplier", ch.PitchFeel);
		if (car.HasMethod("set_roll_feel_multiplier")) car.Call("set_roll_feel_multiplier", ch.RollFeel);
	}

	private static void ApplyAero(VehicleBody car, CarConfig cfg)
	{
		if (car.HasMethod("set_downforce_coefficient"))
		{
			car.Call("set_downforce_coefficient", cfg.DownforceCoefficient);
			car.Call("set_drag_coefficient", cfg.DragCoefficient);
			car.Call("set_frontal_area", cfg.FrontalArea);
		}
	}

	private static void ApplyLaunchControl(VehicleBody car, CarConfig cfg)
	{
		var dt = car.GetDrivetrain();
		if (dt != null && dt.HasMethod("set_launch_control_enabled"))
		{
			dt.Call("set_launch_control_enabled", cfg.UseLaunchControl);
			dt.Call("set_launch_target_rpm", cfg.LaunchTargetRpm);
			dt.Call("set_launch_torque_fraction", cfg.LaunchTorqueFraction);
			dt.Call("set_launch_exit_rpm", cfg.LaunchExitRpm);
		}
	}

	private static void InstallTires(VehicleBody car, CarConfig cfg)
	{
		// Match body tier explicitly: T1 and T2a are 2-corner bicycle models,
		// everything else is 4-corner. Previous check was `EffectiveTier >= 3`,
		// which left Tier 0 with 2 tires against a 4-corner T2c body (body
		// falls through to T2c in CreateBodyFromTier). Mixed tire compounds:
		// 2× V4 + 2× V2 default.
		int tier = cfg.EffectiveTier;
		int cornerCount = (tier == 1 || tier == 2) ? 2 : 4;
		float temp = cfg.EffectiveInitialTireTemp;
		for (int i = 0; i < cornerCount; i++)
		{
			var tire = new TireModelV4();
			tire.Call("set_temperature", temp);
			car.Call("set_corner_tire", i, tire);
		}
	}

	// ------- legacy fallback (flat CarConfig fields) ------
	// Removed once every config is migrated and the Legacy group is deleted.

	private static void ApplyLegacy(VehicleBody car, CarConfig cfg)
	{
		DrivetrainMid? mid = null;
		if (cfg.UseAdvancedDrivetrain)
		{
			mid = new DrivetrainMid();
			car.Call("set_drivetrain", mid);

			if (cfg.UsePhenomenologicalEngine)
			{
				var engine = new EnginePhenomenological();
				mid.Call("set_engine", engine);
				mid.Call("set_gear", 1);
				mid.Call("set_clutch", 1.0f);

				engine.Call("set_max_torque", cfg.EngineMaxTorque);
				engine.Call("set_idle_rpm", cfg.EngineIdleRpm);
				engine.Call("set_redline_rpm", cfg.EngineRedlineRpm);
				engine.Call("set_friction_base", cfg.EngineFrictionBase);
				engine.Call("set_friction_coeff", cfg.EngineFrictionCoeff);
				engine.Call("set_redline_recover_rpm", cfg.EngineRedlineRecover);
				engine.Call("set_max_turbo_rpm", cfg.TurboMaxRpm);
				engine.Call("set_max_boost_bar", cfg.TurboMaxBoost);
				engine.Call("set_turbo_tau", cfg.TurboTau);
				engine.Call("set_boost_gain", cfg.TurboBoostGain);
				engine.Call("set_torque_peak_rpm", cfg.TorquePeakRpm);
				engine.Call("set_torque_idle_mult", cfg.TorqueIdleMult);
				engine.Call("set_torque_redline_mult", cfg.TorqueRedlineMult);
				engine.Call("set_overrun_enter_rpm", cfg.OverrunEnterRpm);
				engine.Call("set_overrun_exit_rpm", cfg.OverrunExitRpm);
			}
		}

		if (mid != null)
		{
			mid.Call("set_forward_ratio", 0, cfg.Gear1Ratio);
			mid.Call("set_forward_ratio", 1, cfg.Gear2Ratio);
			mid.Call("set_forward_ratio", 2, cfg.Gear3Ratio);
			mid.Call("set_forward_ratio", 3, cfg.Gear4Ratio);
			mid.Call("set_forward_ratio", 4, cfg.Gear5Ratio);
			mid.Call("set_forward_ratio", 5, cfg.Gear6Ratio);
			mid.Call("set_reverse_ratio", cfg.ReverseRatio);
			mid.Call("set_final_drive", cfg.FinalDrive);
			mid.Call("set_efficiency", cfg.DrivetrainEfficiency);
			mid.Call("set_diff_lock", cfg.DiffLock);
			mid.Call("set_engine_inertia", cfg.EngineInertia);
			mid.Call("set_engine_rpm_filter_tau", cfg.EngineRpmFilterTau);
		}

		car.SetMass(cfg.Mass);
		car.SetBaseFriction(cfg.Friction);
		car.SetAeroBalance(cfg.AeroBalance);
		car.SetDriveLayout(cfg.DriveLayout);

		if (car.HasMethod("set_brake_bias")) car.Call("set_brake_bias", cfg.BrakeBias);
		if (car.HasMethod("set_max_brake_torque")) car.Call("set_max_brake_torque", cfg.MaxBrakeTorque);
		if (car.HasMethod("set_max_handbrake_torque")) car.Call("set_max_handbrake_torque", cfg.MaxHandbrakeTorque);
		if (car.HasMethod("set_max_steer_angle")) car.Call("set_max_steer_angle", cfg.MaxSteerAngle);

		if (car.HasMethod("set_tcs_enabled")) car.Call("set_tcs_enabled", cfg.TcsEnabled);
		if (car.HasMethod("set_abs_enabled")) car.Call("set_abs_enabled", cfg.AbsEnabled);
		if (car.HasMethod("set_tcs_slip_threshold")) car.Call("set_tcs_slip_threshold", cfg.TcsSlipThreshold);
		if (car.HasMethod("set_abs_slip_threshold")) car.Call("set_abs_slip_threshold", cfg.AbsSlipThreshold);

		if (car.HasMethod("set_suspension_front")) car.Call("set_suspension_front", cfg.SpringRateFront, cfg.DamperBumpFront, cfg.DamperReboundFront);
		if (car.HasMethod("set_suspension_rear")) car.Call("set_suspension_rear", cfg.SpringRateRear, cfg.DamperBumpRear, cfg.DamperReboundRear);

		if (car.HasMethod("set_cg_height")) car.Call("set_cg_height", cfg.BodyCgHeight);
		if (car.HasMethod("set_pitch_feel_multiplier")) car.Call("set_pitch_feel_multiplier", cfg.PitchFeel);
		if (car.HasMethod("set_roll_feel_multiplier")) car.Call("set_roll_feel_multiplier", cfg.RollFeel);

		if (car.HasMethod("set_downforce_coefficient"))
		{
			car.Call("set_downforce_coefficient", cfg.DownforceCoefficient);
			car.Call("set_drag_coefficient", cfg.DragCoefficient);
			car.Call("set_frontal_area", cfg.FrontalArea);
		}

		var dt = car.GetDrivetrain();
		if (dt != null && dt.HasMethod("set_launch_control_enabled"))
		{
			dt.Call("set_launch_control_enabled", cfg.UseLaunchControl);
			dt.Call("set_launch_target_rpm", cfg.LaunchTargetRpm);
			dt.Call("set_launch_torque_fraction", cfg.LaunchTorqueFraction);
			dt.Call("set_launch_exit_rpm", cfg.LaunchExitRpm);
		}
	}
}