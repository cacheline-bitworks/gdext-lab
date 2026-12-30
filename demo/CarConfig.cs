using System.Collections.Generic;
using Godot;

[GlobalClass]
public partial class CarConfig : Resource
{
	[ExportGroup("Assembly")]
	[Export] public string DisplayName = "Car";
	[Export] public PackedScene? VisualScene;

	[Export] public ChassisPreset? Chassis;
	[Export] public WheelPreset? Wheels;
	[Export] public TireCompoundPreset? Tire;
	[Export] public SuspensionPreset? Suspension;
	[Export] public EnginePreset? Engine;
	[Export] public TurboPreset? Turbo;
	[Export] public GearboxPreset? Gearbox;

	[ExportGroup("Car — Drivetrain Layout")]
	// 0=AWD, 1=RWD, 2=FWD
	[Export] public int DriveLayout = 0;

	[ExportGroup("Car — Brakes")]
	[Export] public float BrakeBias = 0.60f;
	[Export] public float MaxBrakeTorque = 6000f;
	[Export] public float MaxHandbrakeTorque = 12000f;

	[ExportGroup("Car — Steering")]
	[Export] public float MaxSteerAngle = 0.25f;

	[ExportGroup("Car — Assists")]
	[Export] public bool TcsEnabled = true;
	[Export] public bool AbsEnabled = true;
	[Export] public float TcsSlipThreshold = 0.15f;
	[Export] public float AbsSlipThreshold = 0.10f;

	[ExportGroup("Car — Aero")]
	[Export] public float AeroBalance = 0.45f;
	[Export] public float DownforceCoefficient = 2.5f;
	[Export] public float DragCoefficient = 0.35f;
	[Export] public float FrontalArea = 1.3f;

	[ExportGroup("Car — Launch Control")]
	[Export] public bool UseLaunchControl = true;
	[Export] public float LaunchTargetRpm = 4000f;
	[Export] public float LaunchTorqueFraction = 0.7f;
	[Export] public float LaunchExitRpm = 5500f;

	// Turbo is required even for naturally-aspirated engines — use a
	// TurboPreset with TurboBoostGain = 0 to disable boost. This is the
	// documented way to turn the turbo off (see EnginePhenomenological).
	public bool IsMigrated =>
		Chassis != null && Wheels != null && Tire != null &&
		Suspension != null && Engine != null && Turbo != null && Gearbox != null;

	// Effective accessors — gate on IsMigrated (all-or-nothing) to match
	// VehicleAssembler.ApplyAll. Without the gate, a partial migration
	// returns the preset's Tier for the body while ApplyAll falls into
	// ApplyLegacy for the tuning — body/tuning pair mismatch.
	public int EffectiveTier => IsMigrated ? Chassis!.Tier : Tier;
	public float EffectiveMass => IsMigrated ? Chassis!.Mass : Mass;
	public float EffectiveFriction => IsMigrated ? Tire!.Friction : Friction;
	public float EffectiveInitialTireTemp => IsMigrated ? Tire!.InitialTireTemp : InitialTireTemp;
	public int EffectiveShiftMode => IsMigrated ? Gearbox!.ShiftMode : ShiftMode;
	public float EffectiveUpShiftRpm => IsMigrated ? Gearbox!.UpShiftRpm : UpShiftRpm;
	public float EffectiveDownShiftRpm => IsMigrated ? Gearbox!.DownShiftRpm : DownShiftRpm;

	// 
	// Validation — rules learned the hard way (bunny hop, van sink…)
	// 
	public string[] Validate()
	{
		var w = new List<string>();

		if (!IsMigrated)
		{
			// Report each missing preset by name — "not migrated" alone
			// hides which preset is missing, and the designer has to
			// inspect all seven to find the culprit.
			if (Chassis == null) w.Add("Chassis preset missing.");
			if (Wheels == null) w.Add("Wheels preset missing.");
			if (Tire == null) w.Add("Tire preset missing.");
			if (Suspension == null) w.Add("Suspension preset missing.");
			if (Engine == null) w.Add("Engine preset missing.");
			if (Turbo == null) w.Add("Turbo preset missing — required even for NA " +
				"engines (set TurboBoostGain = 0 to disable boost).");
			if (Gearbox == null) w.Add("Gearbox preset missing.");
			if (w.Count == 0) w.Add("Not migrated.");
			return w.ToArray();
		}

		// --- Tier range ---
		if (Chassis!.Tier < 1 || Chassis.Tier > 5)
		{
			w.Add($"Tier {Chassis.Tier} out of range [1,5]. Body falls through to T2c, " +
				"but tier-specific validation below is skipped.");
		}

		// --- Suspension equilibrium ---
		if (Suspension != null)
		{
			double mass = Chassis.Mass;
			double wb = Chassis.WheelBase;
			double cgFront = wb * 0.5 - Chassis.CgOffsetX;
			double cgRear = wb - cgFront;
			double totalW = mass * 9.81;
			double scale = mass / 800.0;
			double kF = Suspension.SpringRateFront * scale;
			double kR = Suspension.SpringRateRear * scale;

			double compF, compR;
			if (Chassis.Tier == 2)
			{
				// T2a bicycle: one virtual axle spring carries whole axle load.
				compF = totalW * (cgRear / wb) / kF;
				compR = totalW * (cgFront / wb) / kR;
			}
			else if (Chassis.Tier >= 3)
			{
				double statF = totalW * (cgRear / wb) * 0.5;
				double statR = totalW * (cgFront / wb) * 0.5;
				compF = statF / kF;
				compR = statR / kR;
			}
			else
			{
				compF = compR = 0;
			}

			if (Chassis.Tier >= 2 && Chassis.SuspensionTravel > 0.01f)
			{
				double fracF = compF / Chassis.SuspensionTravel;
				double fracR = compR / Chassis.SuspensionTravel;
				if (fracF < 0.08 || fracF > 0.65)
					w.Add($"Front equilibrium compression {fracF:P0} of travel (want 10–60%). " +
						"Spring rate likely wrong for mass (van-sink class bug).");
				if (fracR < 0.08 || fracR > 0.65)
					w.Add($"Rear equilibrium compression {fracR:P0} of travel (want 10–60%).");
			}

			// --- Box bottom vs max-compression wheel bottom ---
			if (Wheels != null && Chassis.Tier >= 3)
			{
				float boxBottom = Chassis.BoxOffset.Y - Chassis.BoxHalfExtents.Y;
				float maxWheelBottom = Chassis.RideHeight + Chassis.SuspensionTravel - Wheels.WheelRadius;
				float diff = boxBottom - maxWheelBottom;
				if (System.Math.Abs(diff) > 0.04f)
					w.Add($"Box bottom ({boxBottom:F3}) != max-compression wheel bottom ({maxWheelBottom:F3}), " +
						$"diff {diff:F3} m. Box should sit at max-compression wheel bottom (anti-sink rule). " +
						$"Set BoxOffset.Y = {maxWheelBottom + Chassis.BoxHalfExtents.Y:F3}.");
			}
		}

		// --- Engine sanity ---
		if (Engine != null)
		{
			if (Engine.EngineIdleRpm >= Engine.EngineRedlineRpm - 50f)
				w.Add("Engine idle RPM must be below redline.");
			if (Engine.EngineRedlineRecover <= Engine.EngineIdleRpm ||
			    Engine.EngineRedlineRecover >= Engine.EngineRedlineRpm)
				w.Add("redline_recover_rpm must be between idle and redline (limiter hysteresis).");
			if (Engine.TorquePeakRpm <= Engine.EngineIdleRpm ||
			    Engine.TorquePeakRpm >= Engine.EngineRedlineRpm)
				w.Add("Torque peak RPM should sit between idle and redline.");
		}

		// --- Gearbox sanity ---
		if (Gearbox != null)
		{
			float[] r = { Gearbox.Gear1Ratio, Gearbox.Gear2Ratio, Gearbox.Gear3Ratio,
			              Gearbox.Gear4Ratio, Gearbox.Gear5Ratio, Gearbox.Gear6Ratio };
			for (int i = 0; i < 5; i++)
				if (r[i] <= r[i + 1])
					w.Add($"Gear ratios not decreasing at gear {i + 1}→{i + 2} ({r[i]}→{r[i + 1]}).");
			if (Gearbox.FinalDrive <= 0.01f)
				w.Add("Final drive must be > 0.");

			// 5-speed modeled as 6-slot gearbox with Gear6Ratio = 0.
			// The shift controller's MaxGear=6 allows shifting into 6th,
			// get_current_ratio() returns 0, torque = 0, car loses drive.
			if (Gearbox.Gear6Ratio <= 0f)
				w.Add("Gear6Ratio = 0 (5-speed modeled as 6-slot gearbox). " +
					"MaxGear = 6 in the shift controller allows shifting into 6th " +
					"even though the ratio is 0 — car loses drive. Either give " +
					"gear 6 a ratio or restrict MaxGear to 5.");
		}

		return w.ToArray();
	}

	// 
	// LEGACY — migrated by MigrateCarConfigs.cs, then removed.
	// Kept so existing .tres files still load until Phase B.
	// 
	[ExportGroup("Legacy (temporary — migrated)")]
	[Export] public int Tier = 4;
	[Export] public float Mass = 500f;
	[Export] public float Friction = 1.8f;
	[Export] public float InitialTireTemp = 90f;

	[Export] public float SpringRateFront = 35000f;
	[Export] public float SpringRateRear = 35000f;
	[Export] public float DamperBumpFront = 4500f;
	[Export] public float DamperReboundFront = 6000f;
	[Export] public float DamperBumpRear = 4500f;
	[Export] public float DamperReboundRear = 6000f;

	[Export] public float BodyCgHeight = 0f;
	[Export] public float PitchFeel = 1f;
	[Export] public float RollFeel = 1f;

	[Export] public bool UseAdvancedDrivetrain = true;
	[Export] public bool UsePhenomenologicalEngine = true;

	[Export] public float EngineMaxTorque = 300f;
	[Export] public float EngineIdleRpm = 800f;
	[Export] public float EngineRedlineRpm = 8000f;
	[Export] public float EngineFrictionBase = 15f;
	[Export] public float EngineFrictionCoeff = 0.006f;
	[Export] public float EngineRedlineRecover = 7700f;

	[Export] public float TurboMaxRpm = 150000f;
	[Export] public float TurboMaxBoost = 2.5f;
	[Export] public float TurboTau = 1.0f;
	[Export] public float TurboBoostGain = 2.0f;

	[Export] public float Gear1Ratio = 3.5f;
	[Export] public float Gear2Ratio = 2.1f;
	[Export] public float Gear3Ratio = 1.4f;
	[Export] public float Gear4Ratio = 1.0f;
	[Export] public float Gear5Ratio = 0.75f;
	[Export] public float Gear6Ratio = 0.6f;
	[Export] public float ReverseRatio = 3.5f;
	[Export] public float FinalDrive = 3.7f;
	[Export] public float DrivetrainEfficiency = 0.9f;
	[Export] public float DiffLock = 0f;
	[Export] public float EngineInertia = 0.25f;

	[Export] public int ShiftMode = 0;
	[Export] public float UpShiftRpm = 6500f;
	[Export] public float DownShiftRpm = 3000f;

	[Export] public float TorquePeakRpm = 3680f;
	[Export] public float TorqueIdleMult = 0.7f;
	[Export] public float TorqueRedlineMult = 0.6f;
	[Export] public float OverrunEnterRpm = 1500f;
	[Export] public float OverrunExitRpm = 1200f;
	[Export] public float EngineRpmFilterTau = 0.15f;
}