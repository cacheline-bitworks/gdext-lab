using System.Collections.Generic;
using Godot;

// One-shot migration: legacy flat CarConfig → preset references.
// Runs from SimulationManager._Ready() (editor only — OS.HasFeature("editor")
// gate there), or from MigrateCarConfigs EditorScript in editors that
// support running C# ones.
public static class CarConfigMigrator
{
	public static void Run()
	{
		var files = new List<string>();
		Scan("res://", files);

		int done = 0;
		foreach (var path in files)
		{
			if (!path.EndsWith(".tres")) continue;
			string file = path.Substring(path.LastIndexOf('/') + 1);
			if (!file.Contains("config")) continue;

			var res = ResourceLoader.Load(path);
			if (res is not CarConfig cfg) continue;
			if (cfg.IsMigrated)
			{
				GD.Print($"[Migrate] {path}: already migrated");
				continue;
			}

			MigrateOne(cfg, path);
			done++;
		}
		GD.Print($"[Migrate] Done — {done} config(s). Right-click res:// → Scan if the presets don't show yet.");
	}

	public static bool MigrateOneConfig(CarConfig cfg)
	{
		if (cfg == null || cfg.IsMigrated) return false;
		string path = cfg.ResourcePath;
		if (string.IsNullOrEmpty(path) || !path.StartsWith("res://"))
		{
			GD.PushWarning($"[Migrate] '{cfg.DisplayName}' has no res:// path — cannot save presets.");
			return false;
		}
		MigrateOne(cfg, path);
		return true;
	}

	private static void Scan(string dir, List<string> outFiles)
	{
		var d = DirAccess.Open(dir);
		if (d == null) return;
		d.ListDirBegin();
		while (true)
		{
			string f = d.GetNext();
			if (f == "") break;
			if (f == "." || f == "..") continue;
			string full = dir.TrimEnd('/') + "/" + f;
			if (d.CurrentIsDir())
			{
				if (f == ".godot" || f == "addons" || f == "godot-cpp") continue;
				Scan(full, outFiles);
			}
			else outFiles.Add(full);
		}
		d.ListDirEnd();
	}

	private static void MigrateOne(CarConfig cfg, string path)
	{
		string dir = path.Substring(0, path.LastIndexOf('/'));
		string file = path.Substring(path.LastIndexOf('/') + 1);
		string baseName = file.EndsWith(".tres") ? file.Substring(0, file.Length - 5) : file;
		string prefix = baseName.EndsWith("_config") ? baseName.Substring(0, baseName.Length - 7) : baseName;

		CarVisual? visual = null;
		Node? visualInst = null;
		if (cfg.VisualScene != null)
		{
			visualInst = cfg.VisualScene.Instantiate();
			visual = visualInst as CarVisual;
			if (visual == null)
				foreach (var child in visualInst.GetChildren())
					if (child is CarVisual cv) { visual = cv; break; }
		}

		cfg.Chassis = SaveLoad(new ChassisPreset
		{
			Tier = cfg.Tier,
			Mass = cfg.Mass,
			WheelBase = visual?.WheelBase ?? 2.62f,
			TrackWidth = visual?.TrackWidth ?? 1.56f,
			RideHeight = visual?.RideHeight ?? -0.35f,
			SuspensionTravel = visual?.SuspensionTravel ?? 0.3f,
			CgOffsetX = visual?.CgOffsetX ?? 0f,
			BoxHalfExtents = visual?.BoxHalfExtents ?? new Vector3(1.4f, 0.35f, 0.8f),
			BoxOffset = visual?.BoxOffset ?? new Vector3(0f, 0.1f, 0f),
			BodyCgHeight = cfg.BodyCgHeight,
			PitchFeel = cfg.PitchFeel,
			RollFeel = cfg.RollFeel,
		}, $"{dir}/{prefix}_chassis.tres");

		cfg.Wheels = SaveLoad(new WheelPreset
		{
			WheelRadius = visual?.WheelRadius ?? 0.34f,
			WheelScale = 1f,
			FL_WheelMeshEulerDeg = visual?.FL_WheelMeshEulerDeg ?? new Vector3(90, 180, 0),
			FR_WheelMeshEulerDeg = visual?.FR_WheelMeshEulerDeg ?? new Vector3(90, 0, 0),
			RL_WheelMeshEulerDeg = visual?.RL_WheelMeshEulerDeg ?? new Vector3(90, 180, 0),
			RR_WheelMeshEulerDeg = visual?.RR_WheelMeshEulerDeg ?? new Vector3(90, 0, 0),
		}, $"{dir}/{prefix}_wheels.tres");

		cfg.Tire = SaveLoad(new TireCompoundPreset
		{
			Friction = cfg.Friction,
			InitialTireTemp = cfg.InitialTireTemp,
		}, $"{dir}/{prefix}_tire.tres");

		cfg.Suspension = SaveLoad(new SuspensionPreset
		{
			SpringRateFront = cfg.SpringRateFront,
			SpringRateRear = cfg.SpringRateRear,
			DamperBumpFront = cfg.DamperBumpFront,
			DamperReboundFront = cfg.DamperReboundFront,
			DamperBumpRear = cfg.DamperBumpRear,
			DamperReboundRear = cfg.DamperReboundRear,
		}, $"{dir}/{prefix}_suspension.tres");

		cfg.Engine = SaveLoad(new EnginePreset
		{
			UsePhenomenologicalEngine = cfg.UsePhenomenologicalEngine,
			EngineMaxTorque = cfg.EngineMaxTorque,
			EngineIdleRpm = cfg.EngineIdleRpm,
			EngineRedlineRpm = cfg.EngineRedlineRpm,
			EngineFrictionBase = cfg.EngineFrictionBase,
			EngineFrictionCoeff = cfg.EngineFrictionCoeff,
			EngineRedlineRecover = cfg.EngineRedlineRecover,
			TorquePeakRpm = cfg.TorquePeakRpm,
			TorqueIdleMult = cfg.TorqueIdleMult,
			TorqueRedlineMult = cfg.TorqueRedlineMult,
			OverrunEnterRpm = cfg.OverrunEnterRpm,
			OverrunExitRpm = cfg.OverrunExitRpm,
		}, $"{dir}/{prefix}_engine.tres");

		cfg.Turbo = SaveLoad(new TurboPreset
		{
			TurboMaxRpm = cfg.TurboMaxRpm,
			TurboMaxBoost = cfg.TurboMaxBoost,
			TurboTau = cfg.TurboTau,
			TurboBoostGain = cfg.TurboBoostGain,
		}, $"{dir}/{prefix}_turbo.tres");

		cfg.Gearbox = SaveLoad(new GearboxPreset
		{
			UseAdvancedDrivetrain = cfg.UseAdvancedDrivetrain,
			Gear1Ratio = cfg.Gear1Ratio,
			Gear2Ratio = cfg.Gear2Ratio,
			Gear3Ratio = cfg.Gear3Ratio,
			Gear4Ratio = cfg.Gear4Ratio,
			Gear5Ratio = cfg.Gear5Ratio,
			Gear6Ratio = cfg.Gear6Ratio,
			ReverseRatio = cfg.ReverseRatio,
			FinalDrive = cfg.FinalDrive,
			DrivetrainEfficiency = cfg.DrivetrainEfficiency,
			DiffLock = cfg.DiffLock,
			EngineInertia = cfg.EngineInertia,
			EngineRpmFilterTau = cfg.EngineRpmFilterTau,
			ShiftMode = cfg.ShiftMode,
			UpShiftRpm = cfg.UpShiftRpm,
			DownShiftRpm = cfg.DownShiftRpm,
		}, $"{dir}/{prefix}_gearbox.tres");

		var err = ResourceSaver.Save(cfg, path);
		if (err != Error.Ok)
			GD.PushError($"[Migrate] Save {path} failed: {err}");

		GD.Print($"[Migrate] {path}: presets created (prefix '{prefix}')");

		visualInst?.Free();

		foreach (var msg in cfg.Validate())
			GD.PushWarning($"[Validate] {baseName}: {msg}");
	}

	// Save, then load back. CACHE_MODE_REPLACE ensures the load actually
	// re-reads the just-saved file rather than returning the pre-save
	// cached instance (which happens on re-runs when the editor holds the
	// .tres open — the "presets are shared external files" architecture
	// then silently breaks because the .tres is an in-memory copy that
	// never got saved).
	private static T SaveLoad<T>(T res, string path) where T : Resource
	{
		var err = ResourceSaver.Save(res, path);
		if (err != Error.Ok)
			GD.PushError($"[Migrate] Save {path} failed: {err}");

		var loaded = ResourceLoader.Load<T>(path, null, ResourceLoader.CacheMode.Replace);
		if (loaded == null)
		{
			GD.PushError($"[Migrate] Load {path} returned null after save. " +
				"Falling back to in-memory resource — presets may embed as " +
				"sub-resources instead of referencing the .tres file.");
			return res;
		}
		return loaded;
	}
}