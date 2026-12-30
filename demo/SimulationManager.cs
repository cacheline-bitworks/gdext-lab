using System.Collections.Generic;
using Godot;
using GDExtensionBindgen;

public partial class SimulationManager : Node3D
{
	[ExportGroup("Fleet")]
	[Export] public Godot.Collections.Array<CarConfig> CarConfigs = new();
	[Export] public Godot.Collections.Array<Vector3> SpawnOffsets = new()
	{
		Vector3.Zero,
		new Vector3(-5, 0, -2),
		new Vector3(-5, 0, 2),
	};
	[Export] public Node3D? SpawnMarker;
	// Optional: if the CarConfigs inspector array is empty, load these
	// resource paths instead. Set in the inspector — kept configurable so
	// no specific file names are hard-coded in the script.
	[Export] public Godot.Collections.Array<string> FallbackConfigPaths = new();

	[ExportGroup("AI")]
	[Export] public Path3D? TrackPath;
	[Export] public float AITargetSpeed = 30.0f;
	[Export] public float AILookaheadBase = 15.0f;
	[Export] public float AISteerGain = 2.5f;
	// Lateral accel budget for corner speed (m/s²). 11 = ~1.5-grip car.
	[Export] public float AICornerLatAccel = 11.0f;
	// Brake deceleration budget (m/s²). 6 = comfortable, 9 = aggressive.
	[Export] public float AIBrakeAccel = 6.0f;
	// PD derivative gain on yaw error rate. 0.3 damps oscillation well.
	[Export] public float AISteerDerivativeGain = 0.3f;
	// How far ahead to scan for corner braking (m).
	[Export] public float AIBrakeLookahead = 60.0f;
	// Corner lookahead reduction (0..1): 0.5 = half lookahead on hairpins.
	[Export] public float AICornerLookaheadScale = 0.5f;

	[ExportGroup("AI Templates")]
	// Configs that AI cars pick from. Press V to cycle; F5/F6/F8 spawn
	// the CURRENT template. If empty, falls back to CarConfigs.
	[Export] public Godot.Collections.Array<CarConfig> AITemplates = new();

	[ExportGroup("AI LOD — Ghost Mode")]
	[Export] public bool  EnableGhostMode = true;
	[Export] public float GhostEnterDistance = 80f;  // body → ghost beyond this (m)
	[Export] public float GhostExitDistance  = 50f;  // ghost → body within this (m)

	[ExportGroup("Stress Stats")]
	[Export] public bool  PrintStressStats = true;
	[Export] public float StressStatsInterval = 2.0f;

	[ExportGroup("Input Response")]
	[Export] public float ThrottleRampRate = 3.0f;
	[Export] public float BrakeRampRate = 10.0f;
	[Export] public float SteerRampRate = 4.0f;

	private Node? _scheduler;
	private HUD? _hud;
	private CameraFollow? _camera;
	private Node3D? _fleetRoot;
	private PathData? _pathData;

	private readonly List<VehicleBody> _fleet = new();
	private readonly List<CarVisual?> _visuals = new();
	private readonly List<CarConfig> _fleetConfigs = new();
	private readonly List<AIDriver?> _aiDrivers = new();
	private int _focusIndex = -1;

	private float _currentThrottle, _currentBrake, _currentSteer;
	private ShiftController? _shift_controller;

	private Vector3 _spawnPos = new Vector3(1f, 0f, 2f);
	private float _spawnYaw = 0f;

	private int _currentAITemplateIdx = 0;
	private float _stressTimer = 0f;

	private VehicleBody? FocusCar => _focusIndex >= 0 && _focusIndex < _fleet.Count ? _fleet[_focusIndex] : null;
	private CarVisual? FocusVisual => _focusIndex >= 0 && _focusIndex < _visuals.Count ? _visuals[_focusIndex] : null;
	private CarConfig? FocusConfig => _focusIndex >= 0 && _focusIndex < _fleetConfigs.Count ? _fleetConfigs[_focusIndex] : null;

	public override void _Ready()
	{
		_scheduler = GetNodeOrNull<Node>("SimulationScheduler") ?? FindChild("SimulationScheduler", true, false);
		_hud = GetNodeOrNull<HUD>("CanvasLayer") ?? GetNodeOrNull<HUD>("CanvasLayer/HUD") ?? FindChild("HUD", true, false) as HUD;
		_camera = GetNodeOrNull<CameraFollow>("Camera3D") ?? FindChild("Camera3D", true, false) as CameraFollow;

		if (SpawnMarker == null)
			SpawnMarker = GetTree().Root.FindChild("SpawnMarker", true, false) as Node3D ?? FindChild("SpawnMarker", true, false) as Node3D;

		if (SpawnMarker != null)
		{
			_spawnPos = SpawnMarker.GlobalPosition;
			Vector3 fwd = SpawnMarker.GlobalBasis.X; fwd.Y = 0f;
			if (fwd.LengthSquared() > 0.001f)
			{
				fwd = fwd.Normalized();
				_spawnYaw = Mathf.Atan2(-fwd.Z, fwd.X);
			}
		}

		ProcessPhysicsPriority = -10;
		float tickHz = Mathf.Max(1, Engine.PhysicsTicksPerSecond);
		if (_scheduler != null)
		{
			_scheduler.Call("set_max_frequency", tickHz);
			_scheduler.Call("set_min_frequency", 5.0f);
			_scheduler.Call("set_max_steps_per_tick", 4);
			_scheduler.Call("set_target_frame_time_ms", 1000.0f);
			_scheduler.Call("set_quality", 1.0f);
		}

		Engine.MaxFps = 60;
		var vp = GetViewport();
		if (vp != null) vp.Scaling3DScale = 0.60f;

		var oldRig = FindChild("CarVisuals", true, false) as CarVisual
			?? FindChild("CarVisual", true, false) as CarVisual;
		if (oldRig != null) oldRig.Visible = false;

		// Fallback: load configs from a configurable path list if the
		// inspector array is empty. Configure FallbackConfigPaths in the
		// inspector (or leave empty to skip the fallback).
		if (CarConfigs.Count == 0 && FallbackConfigPaths.Count > 0)
		{
			foreach (var p in FallbackConfigPaths)
			{
				if (string.IsNullOrEmpty(p)) continue;
				if (ResourceLoader.Exists(p))
				{
					var c = GD.Load<CarConfig>(p);
					if (c != null) CarConfigs.Add(c);
				}
				else
				{
					GD.PushWarning($"FallbackConfigPath not found: {p}");
				}
			}
		}

		// Bake shared path
		if (TrackPath != null)
		{
			_pathData = PathData.Bake(TrackPath);
			if (_pathData != null)
				GD.Print($"Path baked: {_pathData.Points.Length} points, {_pathData.TotalLength:F1} m long");
		}

		// One-shot migration for legacy flat configs. EDITOR-ONLY — in an
		// exported build res:// is read-only, so ResourceSaver.Save fails,
		// SaveLoad's null check kicks in, and the presets get embedded as
		// sub-resources instead of standalone .tres files. Silent
		// architecture break: the "shared preset" model goes away and every
		// car has its own duplicated preset copies embedded in its config.
		if (OS.HasFeature("editor"))
		{
			foreach (var cfg in CarConfigs)
				if (cfg != null && !cfg.IsMigrated)
					CarConfigMigrator.MigrateOneConfig(cfg);
			foreach (var cfg in AITemplates)
				if (cfg != null && !cfg.IsMigrated)
					CarConfigMigrator.MigrateOneConfig(cfg);
		}

		foreach (var cfg in CarConfigs)
			if (cfg != null)
				foreach (var msg in cfg.Validate())
					GD.PushWarning($"[Validate] {cfg.DisplayName}: {msg}");
		foreach (var cfg in AITemplates)
			if (cfg != null)
				foreach (var msg in cfg.Validate())
					GD.PushWarning($"[Validate] {cfg.DisplayName}: {msg}");

		_fleetRoot = new Node3D { Name = "Fleet" };
		AddChild(_fleetRoot);

		for (int i = 0; i < CarConfigs.Count; i++)
		{
			var cfg = CarConfigs[i];
			if (cfg == null) continue;
			SpawnCar(cfg, i, isAI: _pathData != null);
		}

		if (_fleet.Count > 0) SetFocus(0);
	}

	// 
	// Spawn
	// 
	private int SpawnCar(CarConfig cfg, int slotIndex, bool isAI)
	{
		var body = CreateBodyFromTier(cfg.EffectiveTier);

		CarVisual? visual = null;
		if (cfg.VisualScene != null)
		{
			visual = cfg.VisualScene.Instantiate<CarVisual>();
			if (visual != null) _fleetRoot!.AddChild(visual);
		}

		if (visual != null && cfg.Chassis != null && cfg.Wheels != null)
			visual.ApplyPresets(cfg.Chassis, cfg.Wheels);

		visual?.SetTarget(body);
		VehicleAssembler.ApplyAll(body, cfg);

		float spawnY = (cfg.EffectiveTier == 1 || visual == null) ? 0.4f : visual.WheelRadius - visual.RideHeight;
		Vector3 pos = ComputeSpawnPosition(slotIndex, spawnY);
		body.SetPosition(pos);
		body.Call("set_yaw", _spawnYaw);
		body.SetImportance(1.0f);

		var world = GetWorld3D();
		if (world != null) body.SetSpaceRid(world.Space);
		_scheduler?.Call("add_entity", body);

		visual?.SnapInterpolation();

		AIDriver? ai = null;
		if (isAI && _pathData != null)
		{
			ai = new AIDriver
			{
				Body = body,
				Path = _pathData,
				TargetSpeed = AITargetSpeed,
				LookaheadBase = AILookaheadBase,
				SteerGain = AISteerGain,
				GhostSpeed = AITargetSpeed,
				CornerLatAccel = AICornerLatAccel,
				BrakeAccel = AIBrakeAccel,
				SteerDerivativeGain = AISteerDerivativeGain,
				BrakeLookahead = AIBrakeLookahead,
				CornerLookaheadScale = AICornerLookaheadScale,
			};
			ai.BindShift(cfg.EffectiveUpShiftRpm, cfg.EffectiveDownShiftRpm);
		}

		_fleet.Add(body);
		_visuals.Add(visual);
		_fleetConfigs.Add(cfg);
		_aiDrivers.Add(ai);

		int idx = _fleet.Count - 1;

		// Wire traffic awareness. The fleet lists are references, so the
		// AI sees future spawns/despawns automatically.
		if (ai != null)
		{
			ai.AllCars = _fleet;
			ai.AllDrivers = _aiDrivers;
			ai.MyIndex = idx;
		}

		GD.Print($"Spawned {cfg.DisplayName} (Tier {cfg.EffectiveTier}) idx={idx} slot={slotIndex} ai={(ai != null ? "Y" : "N")}");
		return idx;
	}

	private void SpawnAIBatch(int count)
	{
		var pool = AITemplates.Count > 0 ? AITemplates : CarConfigs;
		if (pool.Count == 0) { GD.PushWarning("No AI templates and no CarConfigs."); return; }
		var cfg = pool[_currentAITemplateIdx % pool.Count];
		if (cfg == null) return;

		for (int i = 0; i < count; i++)
		{
			int slot = _fleet.Count;
			SpawnCar(cfg, slot, isAI: true);
		}
		GD.Print($"Spawned {count}× {cfg.DisplayName} (Tier {cfg.EffectiveTier})");
	}

	private void DespawnCar(int idx)
	{
		if (idx < 0 || idx >= _fleet.Count) return;
		if (idx == _focusIndex) return;

		var body = _fleet[idx];
		var visual = _visuals[idx];
		var ai = _aiDrivers[idx];

		// Only remove from scheduler if the body is actually registered there.
		// Ghost bodies were removed at EnterGhostMode; removing them again is
		// a harmless no-op in the scheduler, but skip it to be safe.
		if (ai == null || !ai.IsGhost)
			_scheduler?.Call("remove_entity", body);
		visual?.QueueFree();

		_fleet.RemoveAt(idx);
		_visuals.RemoveAt(idx);
		_fleetConfigs.RemoveAt(idx);
		_aiDrivers.RemoveAt(idx);

		if (_focusIndex > idx) _focusIndex--;

		// Recompute MyIndex for every surviving AI. Their AllCars/AllDrivers
		// references stay valid (same list objects), but the indices shifted.
		for (int i = idx; i < _aiDrivers.Count; i++)
		{
			var survivingAI = _aiDrivers[i];
			if (survivingAI != null) survivingAI.MyIndex = i;
		}
	}

	private void DespawnAllAI()
	{
		int keep = CarConfigs.Count;
		for (int i = _fleet.Count - 1; i >= keep; i--) DespawnCar(i);
		GD.Print($"Despawned all AI. Fleet: {_fleet.Count}");
	}

	// 
	// Body / config helpers
	// 
	private VehicleBody CreateBodyFromTier(int tier)
	{
		return tier switch
		{
			1 => new VehicleBodyT1(),
			2 => new VehicleBodyT2a(),
			3 => new VehicleBodyT2b(),
			4 => new VehicleBodyT2c(),
			5 => new VehicleBodyT3(),
			_ => new VehicleBodyT2c(),
		};
	}

	private void ApplyConfig(VehicleBody car, CarConfig cfg)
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

	private void InstallTires(VehicleBody body, CarConfig cfg)
	{
		int cornerCount = (cfg.Tier >= 3) ? 4 : 2;
		for (int i = 0; i < cornerCount; i++)
		{
			var tire = new TireModelV4();
			tire.Call("set_temperature", cfg.InitialTireTemp);
			body.Call("set_corner_tire", i, tire);
		}
	}

	// 
	// Focus
	// 
	private void SetFocus(int index)
	{
		if (index < 0 || index >= _fleet.Count) return;
		if (index == _focusIndex && _fleet.Count > 1) return;

		_focusIndex = index;
		if (_camera != null && FocusCar != null && FocusVisual != null)
		{
			_camera.SetRig(FocusVisual);
			_camera.SetTarget(FocusCar);
			_camera.SnapToTarget();
		}
		if (_hud != null && FocusCar != null && FocusConfig != null)
			_hud.SetTarget(FocusCar, FocusConfig.EffectiveTier, FocusConfig.EffectiveUpShiftRpm, FocusConfig.EffectiveDownShiftRpm);
		FocusVisual?.SnapInterpolation();
		_currentThrottle = 0f; _currentBrake = 0f; _currentSteer = 0f;
		RebuildShiftController();
		BindShiftControllerToFocus();
	}

	private void CycleFocus()
	{
		if (_fleet.Count <= 1) return;
		// Ghosts have no physics body in the scheduler — focusing one
		// gives you an invisible camera chase for a tick, then the
		// scheduler keeps it "frozen" wherever UpdateGhost left it.
		// Skip past them; if literally every car is a ghost, stay put
		// rather than doing something silly.
		int idx = _focusIndex;
		for (int i = 0; i < _fleet.Count; i++)
		{
			idx = (idx + 1) % _fleet.Count;
			if (!IsGhost(idx)) { SetFocus(idx); return; }
		}
		// Everything's a ghost. That shouldn't happen, but if it does,
		// don't spin the focus indefinitely.
	}

	private void BindShiftControllerToFocus()
	{
		if (_shift_controller == null || FocusCar == null) return;
		var dt = FocusCar.GetDrivetrain();
		if (dt != null) _shift_controller.Bind(dt);
		if (_shift_controller is AutomaticShiftController auto && FocusConfig != null)
		{
			auto.UpShiftRpm = FocusConfig.EffectiveUpShiftRpm;
			auto.DownShiftRpm = FocusConfig.EffectiveDownShiftRpm;
		}
	}

	private void RebuildShiftController()
	{
		int mode = FocusConfig?.EffectiveShiftMode ?? 0;
		_shift_controller = mode switch
		{
			0 => AutomaticShiftController.Create(),
			1 => PlayerShiftController.CreateSequential(),
			2 => PlayerShiftController.CreateManual(),
			_ => AutomaticShiftController.Create()
		};
		// MaxGear derived from the drivetrain's actual gear count. Hardcoding
		// 6 was fine until someone built a 5-speed car — then the auto-shifter
		// happily shifts into 6th (ratio 0 → zero torque → car bogs on the
		// highway) and the driver thinks the engine died. Fourth place we've
		// had this same "6" written down. Not a good look.
		int maxGear = 6;
		if (FocusCar != null)
		{
			var dtGear = FocusCar.GetDrivetrain();
			if (dtGear != null && dtGear.HasMethod("get_forward_gear_count"))
			{
				int c = (int)dtGear.Call("get_forward_gear_count");
				if (c > 0) maxGear = c;
			}
		}
		_shift_controller.MaxGear = maxGear;

		// Shift thresholds — must read `Effective*`, not the legacy flat
		// fields. Before this fix `RebuildShiftController` read `UpShiftRpm`
		// (legacy) while `BindShiftControllerToFocus` read `Effective*` —
		// the call order made it work by accident. If anyone ever reordered
		// those two, shift points would snap to legacy defaults (6500/3000)
		// and the van (5000 redline) would bounce off its limiter.
		if (_shift_controller is AutomaticShiftController auto && FocusConfig != null)
		{
			auto.UpShiftRpm = FocusConfig.EffectiveUpShiftRpm;
			auto.DownShiftRpm = FocusConfig.EffectiveDownShiftRpm;
		}
		if (_hud != null) _hud.SetShiftMode(_shift_controller.ModeName);
	}

	// 
	// Spawn position
	// 
	private Vector3 GetSlotLocalOffset(int slotIndex)
	{
		if (slotIndex < SpawnOffsets.Count) return SpawnOffsets[slotIndex];
		int ai = slotIndex - SpawnOffsets.Count;
		int row = ai / 5;
		int col = ai % 5;
		return new Vector3(-(row + 1) * 6.0f, 0f, (col - 2.0f) * 3.0f);
	}

	private Vector3 ComputeSpawnPosition(int slotIndex, float spawnYOffset)
	{
		Vector3 local = GetSlotLocalOffset(slotIndex);
		float cy = Mathf.Cos(_spawnYaw), sy = Mathf.Sin(_spawnYaw);
		Vector3 world = new Vector3(cy * local.X + sy * local.Z, 0f, -sy * local.X + cy * local.Z);
		Vector3 basePos = _spawnPos + world;

		float groundY = _spawnPos.Y;
		var w3d = GetWorld3D();
		if (w3d != null)
		{
			var q = PhysicsRayQueryParameters3D.Create(basePos + Vector3.Up * 5f, basePos + Vector3.Down * 25f);
			q.CollisionMask = 1 | 2;
			var hit = w3d.DirectSpaceState.IntersectRay(q);
			if (hit.Count > 0) groundY = ((Vector3)hit["position"]).Y;
		}
		return new Vector3(basePos.X, groundY + spawnYOffset + 0.05f, basePos.Z);
	}

	private float ComputeSpawnYForFocus()
	{
		if (FocusConfig == null || FocusConfig.EffectiveTier == 1 || FocusVisual == null) return 0.4f;
		return FocusVisual.WheelRadius - FocusVisual.RideHeight;
	}

	private void RespawnFocus()
	{
		if (FocusCar == null || !GodotObject.IsInstanceValid(FocusCar)) return;
		FocusCar.Call("reset");
		FocusCar.Call("set_yaw", _spawnYaw);
		FocusCar.SetPosition(ComputeSpawnPosition(_focusIndex, ComputeSpawnYForFocus()));
		if (FocusCar.HasMethod("set_velocity")) FocusCar.Call("set_velocity", Vector3.Zero);
		_currentThrottle = 0f; _currentBrake = 0f; _currentSteer = 0f;
		if (FocusVisual != null) { FocusVisual.SetTarget(FocusCar); FocusVisual.SnapInterpolation(); }
		if (_camera != null && FocusVisual != null)
		{
			_camera.SetRig(FocusVisual); _camera.SetTarget(FocusCar); _camera.SnapToTarget();
		}
	}

	// 
	// Input
	// 
	public override void _Input(InputEvent @event)
	{
		if (@event is InputEventKey { Pressed: true, Echo: false } key)
		{
			switch (key.Keycode)
			{
				case Key.Tab: CycleFocus(); break;
				case Key.Key1: SetFocus(0); break;
				case Key.Key2: SetFocus(1); break;
				case Key.Key3: SetFocus(2); break;
				case Key.R: RespawnFocus(); break;
				case Key.M:
					if (FocusConfig != null)
					{
						if (FocusConfig.Gearbox != null)
							FocusConfig.Gearbox.ShiftMode = (FocusConfig.Gearbox.ShiftMode + 1) % 3;
						else
							FocusConfig.ShiftMode = (FocusConfig.ShiftMode + 1) % 3;
						RebuildShiftController();
						BindShiftControllerToFocus();
					}
					break;
				case Key.Bracketleft: _shift_controller?.OnShiftDown(); break;
				case Key.Bracketright: _shift_controller?.OnShiftUp(); break;
				case Key.V: CycleAITemplate(); break;
				case Key.F5: SpawnAIBatch(1); break;
				case Key.F6: SpawnAIBatch(10); break;
				case Key.F7: DespawnAllAI(); break;
				case Key.F8: SpawnAIBatch(50); break;
				case Key.B:
					EnableGhostMode = !EnableGhostMode;
					GD.Print($"Ghost mode: {EnableGhostMode}");
					// Force-exit ghosts if disabling
					if (!EnableGhostMode)
					{
						for (int i = 0; i < _aiDrivers.Count; i++)
						{
							var ai = _aiDrivers[i];
							if (ai != null && ai.IsGhost) ExitGhost(i);
						}
					}
					break;
				case Key.T:
					if (FocusCar != null) { bool t = (bool)FocusCar.Call("get_tcs_enabled"); FocusCar.Call("set_tcs_enabled", !t); GD.Print($"TCS: {!t}"); }
					break;
				case Key.A:
					if (FocusCar != null) { bool a = (bool)FocusCar.Call("get_abs_enabled"); FocusCar.Call("set_abs_enabled", !a); GD.Print($"ABS: {!a}"); }
					break;
				case Key.Y:
					var dt = FocusCar?.GetDrivetrain();
					if (dt != null && dt.HasMethod("set_diff_lock"))
					{
						float lv = (float)dt.Call("get_diff_lock"); lv = lv > 0.5f ? 0f : 1f;
						dt.Call("set_diff_lock", lv); GD.Print($"Diff Lock: {lv}");
					}
					break;
				case Key.H:
					var lc = FocusCar?.GetDrivetrain();
					if (lc != null && lc.HasMethod("set_launch_control_enabled"))
					{
						bool on = (bool)lc.Call("get_launch_control_enabled");
						lc.Call("set_launch_control_enabled", !on); GD.Print($"Launch Control: {!on}");
					}
					break;
			}
		}
	}

	private void CycleAITemplate()
	{
		var pool = AITemplates.Count > 0 ? AITemplates : CarConfigs;
		if (pool.Count == 0) return;
		_currentAITemplateIdx = (_currentAITemplateIdx + 1) % pool.Count;
		var cfg = pool[_currentAITemplateIdx];
		GD.Print($"Next AI template: {cfg?.DisplayName ?? "?"} (Tier {cfg?.EffectiveTier ?? 0})");
	}

	// 
	// Physics
	// 
	public override void _PhysicsProcess(double delta)
	{
		if (FocusCar == null || !GodotObject.IsInstanceValid(FocusCar)) return;

		var focusPos = FocusCar.GetPosition();
		if (focusPos.IsFinite() && _scheduler != null)
			_scheduler.Call("set_reference_position", focusPos);

		// --- Player input ---
		float targetSteer = 0f;
		if (Input.IsActionPressed("steer_left")) targetSteer -= 1f;
		if (Input.IsActionPressed("steer_right")) targetSteer += 1f;
		_currentSteer = Mathf.MoveToward(_currentSteer, targetSteer, (float)delta * SteerRampRate);
		float steer = _currentSteer;

		bool hb = Input.IsKeyPressed(Key.Space) || (InputMap.HasAction("handbrake") && Input.IsActionPressed("handbrake"));
		float handbrake = hb ? 1f : 0f;

		float targetThrottle = Input.IsActionPressed("accelerate") ? 1f : 0f;
		float targetBrake = Input.IsActionPressed("brake") ? 1f : 0f;

		bool inReverse = false;
		var gear_dt = FocusCar.GetDrivetrain();
		if (gear_dt != null && gear_dt.HasMethod("get_gear"))
			inReverse = (int)gear_dt.Call("get_gear") == -1;

		float thRamp = inReverse ? BrakeRampRate : ThrottleRampRate;
		float brRamp = inReverse ? ThrottleRampRate : BrakeRampRate;
		_currentThrottle = Mathf.MoveToward(_currentThrottle, targetThrottle, (float)delta * thRamp);
		_currentBrake = Mathf.MoveToward(_currentBrake, targetBrake, (float)delta * brRamp);

		float effTh = _currentThrottle, effBr = _currentBrake;

		// Reverse handling. Bypass the shifter while in reverse because:
		//   1. Shifter sees raw W/S (not the swapped reverse semantics).
		//      Pressing W to brake reverse motion makes the shifter see
		//      "throttle=1 at low speed" → shift out of reverse → W
		//      becomes forward throttle → glitch.
		//   2. Regular brake through the shifter has the same issue.
		// Solution: in reverse, S=reverse-throttle, W=handbrake (brakes
		// reverse motion via the direct handbrake channel — no shifter
		// interaction). Auto-exit when W held + nearly stopped.
		bool gearRev = gear_dt != null && gear_dt.HasMethod("get_gear")
			&& (int)gear_dt.Call("get_gear") == -1;

		if (gearRev)
		{
			effTh = _currentBrake;                                   // S = reverse throttle
			effBr = 0f;                                              // no regular brake in reverse
			steer = -steer;
			handbrake = Mathf.Max(handbrake, _currentThrottle);      // W = handbrake

			// Auto-exit reverse: W held + almost stopped → shift to 1st
			float speed = FocusCar.GetVelocity().Length();
			if (_currentThrottle > 0.5f && speed < 0.3f)
			{
				gear_dt!.Call("set_gear", 1);
				GD.Print("[Reverse] Exit to 1st");
			}
		}
		else if (_shift_controller != null && gear_dt != null && (bool)gear_dt.Call("has_gearbox"))
		{
			float speed = FocusCar.GetVelocity().Length();
			effTh = _shift_controller.Update(delta, _currentThrottle, _currentBrake, speed);

			// Shifter may have just shifted INTO reverse (e.g., S pressed at
			// stop). Treat this tick as forward — next tick takes the reverse
			// branch above.
			if ((int)gear_dt.Call("get_gear") == -1)
			{
				effTh = _currentThrottle;
				effBr = _currentBrake;
			}
		}

		FocusCar.SetThrottle(effTh);
		FocusCar.SetBrake(effBr);
		FocusCar.SetSteer(steer);
		if (FocusCar.HasMethod("set_handbrake_input"))
			FocusCar.Call("set_handbrake_input", handbrake);

		// --- Non-focus: AI (with ghost transitions) or park ---
		float enterSq = GhostEnterDistance * GhostEnterDistance;
		float exitSq = GhostExitDistance * GhostExitDistance;

		for (int i = 0; i < _fleet.Count; i++)
		{
			if (i == _focusIndex) continue;
			var ai = _aiDrivers[i];
			if (ai == null)
			{
				// Parked (no path/AI)
				var car = _fleet[i];
				if (GodotObject.IsInstanceValid(car))
				{
					car.SetThrottle(0f); car.SetBrake(1f); car.SetSteer(0f);
					if (car.HasMethod("set_handbrake_input")) car.Call("set_handbrake_input", 0f);
				}
				continue;
			}

			// Ghost transitions
			if (EnableGhostMode)
			{
				// Body.GetPosition() reflects the ghost path position too —
				// UpdateGhost writes it each tick.
				float dsq = _fleet[i].GetPosition().DistanceSquaredTo(focusPos);
				if (!ai.IsGhost && dsq > enterSq) EnterGhost(i);
				else if (ai.IsGhost && dsq < exitSq) ExitGhost(i);
			}

			ai.Update(delta);
		}

		// Car-to-car collision — runs after all bodies have been updated
		// (AI set their inputs, body.step() has run for scheduled ones).
		// Cheap: broad-phase distance cull + 2D capsule narrow-phase.
		ResolveCarCollisions();

		// --- Stress stats ---
		if (PrintStressStats)
		{
			_stressTimer += (float)delta;
			if (_stressTimer >= StressStatsInterval)
			{
				_stressTimer = 0f;
				PrintStress();
			}
		}
	}

	// 
	// Ghost transition helpers
	// 
	private void EnterGhost(int idx)
	{
		var ai = _aiDrivers[idx];
		if (ai == null || ai.IsGhost) return;

		ai.EnterGhostMode();
		_scheduler?.Call("remove_entity", _fleet[idx]);

		var v = _visuals[idx];
		if (v != null)
		{
			v.Visible = false;
			v.SetProcess(false);
			v.SetPhysicsProcess(false);
		}
	}

	private void ExitGhost(int idx)
	{
		var ai = _aiDrivers[idx];
		if (ai == null || !ai.IsGhost) return;

		// Sample ground under the current path point so the body lands
		// on the surface even if the Path3D's Y drifts from terrain
		// (bridges, hills, tunnels).
		Vector3 pathPos = ai.Path.SamplePosition(ai.PathDistance);
		float groundY = pathPos.Y;

		var w3d = GetWorld3D();
		if (w3d != null)
		{
			var q = PhysicsRayQueryParameters3D.Create(
				pathPos + Vector3.Up * 10f,
				pathPos + Vector3.Down * 30f);
			q.CollisionMask = 1 | 2;
			var hit = w3d.DirectSpaceState.IntersectRay(q);
			if (hit.Count > 0) groundY = ((Vector3)hit["position"]).Y;
		}

		Vector3 exitPos = new Vector3(pathPos.X, groundY + 0.1f, pathPos.Z);
		float exitYaw = ai.Path.SampleYaw(ai.PathDistance);

		ai.ExitGhostMode(exitPos, exitYaw);
		_scheduler?.Call("add_entity", _fleet[idx]);

		var v = _visuals[idx];
		if (v != null)
		{
			v.Visible = true;
			v.SetProcess(true);
			v.SetPhysicsProcess(true);
			v.SnapInterpolation();
		}
	}

	// 
	// Car-to-car collision
	// 
	// Cars don't have physics bodies in the world — they're RefCounted
	// objects stepped manually via the scheduler. So `ChassisCollider`'s
	// world raycast never sees other cars. This method does a manual
	// pairwise capsule-capsule test in the XZ plane:
	//   - Broad phase: distance cull (12 m)
	//   - Narrow phase: closest points between the two cars' wheelbase
	//     segments, treat as capsules of radius TrackWidth/2
	//   - On overlap: mass-weighted push-apart + relative velocity
	//     impulse (restitution 0.2 — inelastic-ish bounce)
	// Ghost cars are skipped — they're kinematic path followers and
	// only exist far from the player. Player-vs-AI and AI-vs-AI both work.
	private void ResolveCarCollisions()
	{
		int n = _fleet.Count;
		if (n < 2) return;

		for (int i = 0; i < n; i++)
		{
			if (IsGhost(i)) continue;
			var bodyA = _fleet[i];
			if (!GodotObject.IsInstanceValid(bodyA)) continue;
			var cfgA = _fleetConfigs[i];
			if (cfgA == null) continue;

			Vector3 posA = bodyA.GetPosition();

			for (int j = i + 1; j < n; j++)
			{
				if (IsGhost(j)) continue;
				var bodyB = _fleet[j];
				if (!GodotObject.IsInstanceValid(bodyB)) continue;
				var cfgB = _fleetConfigs[j];
				if (cfgB == null) continue;

				Vector3 posB = bodyB.GetPosition();

				// Broad phase — 12 m cull (largest car pair ≤ ~7m apart on collision)
				if (posA.DistanceSquaredTo(posB) > 144f) continue;

				float yawA = (float)bodyA.Call("get_yaw");
				float yawB = (float)bodyB.Call("get_yaw");

				ResolveCarPair(i, j, bodyA, bodyB, posA, posB, yawA, yawB, cfgA, cfgB);
			}
		}
	}

	private bool IsGhost(int idx)
	{
		var ai = _aiDrivers[idx];
		return ai != null && ai.IsGhost;
	}

	private void ResolveCarPair(
		int i, int j,
		VehicleBody a, VehicleBody b,
		Vector3 posA, Vector3 posB,
		float yawA, float yawB,
		CarConfig cfgA, CarConfig cfgB)
	{
		// 2D projection into XZ plane — cars sit on ground, Y is vertical
		Vector2 aPos2 = new Vector2(posA.X, posA.Z);
		Vector2 bPos2 = new Vector2(posB.X, posB.Z);

		// Forward in XZ from yaw: forward = (cos(yaw), 0, -sin(yaw))
		Vector2 aFwd2 = new Vector2(Mathf.Cos(yawA), -Mathf.Sin(yawA));
		Vector2 bFwd2 = new Vector2(Mathf.Cos(yawB), -Mathf.Sin(yawB));

		// Capsule = wheelbase segment + radius. Radius = half track width.
		// Gives a tight fit for the wheelbase range, small over-approximation
		// for front/rear overhang (so cars don't clip through each other).
		// Wheelbase / track width are CarVisual exports, not CarConfig.
		// SetTarget already pushed them onto the body (set_wheel_base /
		// set_track_width), so the body is the source of truth — runtime
		// overrides stick and we don't need to also carry them in the config.
		float wbA = (float)a.Call("get_wheel_base");
		float wbB = (float)b.Call("get_wheel_base");
		float twA = (float)a.Call("get_track_width");
		float twB = (float)b.Call("get_track_width");
		if (wbA < 0.5f) wbA = 2.6f;
		if (wbB < 0.5f) wbB = 2.6f;
		if (twA < 0.5f) twA = 1.6f;
		if (twB < 0.5f) twB = 1.6f;

		float halfLenA = wbA * 0.5f + 0.3f;  // +overhang
		float halfLenB = wbB * 0.5f + 0.3f;
		float radA = twA * 0.5f + 0.1f;     // +mirror width
		float radB = twB * 0.5f + 0.1f;

		Vector2 a0 = aPos2 - aFwd2 * halfLenA;
		Vector2 a1 = aPos2 + aFwd2 * halfLenA;
		Vector2 b0 = bPos2 - bFwd2 * halfLenB;
		Vector2 b1 = bPos2 + bFwd2 * halfLenB;

		(Vector2 ca, Vector2 cb) = ClosestSegPoints(a0, a1, b0, b1);
		Vector2 diff = cb - ca;
		float distSq = diff.LengthSquared();
		float minDist = radA + radB;
		if (distSq > minDist * minDist) return;  // no collision

		float dist = Mathf.Sqrt(distSq);
		Vector2 dir2 = (dist > 0.001f) ? (diff / dist) : new Vector2(1f, 0f);
		float overlap = minDist - dist;

		// Mass-weighted push. Heavier car moves less.
		float massA = cfgA.EffectiveMass;
		float massB = cfgB.EffectiveMass;
		float totalMass = massA + massB;

		Vector3 dir3 = new Vector3(dir2.X, 0f, dir2.Y);

		// Only position-correct on meaningful overlap. Full-overlap push
		// every physics tick (60 Hz) with small overlaps causes visible
		// oscillation — the AI drives in, push pushes out, AI drives in,
		// repeat. Velocity impulse below handles the rest.
		//
		// Threshold = 3 cm. Below that: skip position push entirely, let
		// the impulse handle separation over the next few ticks.
		// Above 3 cm: push 60% of the overlap — enough to resolve quickly
		// without overshooting.
		const float MIN_PUSH_OVERLAP = 0.03f;
		if (overlap > MIN_PUSH_OVERLAP)
		{
			float effective = (overlap - MIN_PUSH_OVERLAP) * 0.6f;
			float pushA = effective * (massB / totalMass);
			float pushB = effective * (massA / totalMass);
			a.SetPosition(posA - dir3 * pushA);
			b.SetPosition(posB + dir3 * pushB);
		}

		// Velocity impulse — only if approaching (v_rel · dir < 0)
		Vector3 velA = a.GetVelocity();
		Vector3 velB = b.GetVelocity();
		Vector3 vRel = velB - velA;
		float vAlong = vRel.Dot(dir3);

		if (vAlong < 0f)
		{
			const float restitution = 0.2f;
			float jImpulse = -(1f + restitution) * vAlong / (1f / massA + 1f / massB);
			Vector3 imp = dir3 * jImpulse;
			a.SetVelocity(velA - imp / massA);
			b.SetVelocity(velB + imp / massB);
		}

		// U DO NOT SnapInterpolation() here. This runs every physics tick while
		// cars are rubbing/touching, and snapping resets the visual
		// interpolation state every tick — making yaw and position jerk
		// robotically during contact. The pushed body positions are picked
		// up by CarVisual._PhysicsProcess on the next tick and interpolated
		// smoothly like any other motion.
	}

	// 2D closest points between two line segments — standard Ericson
	// "Real-Time Collision Detection" §5.1.9. Handles parallel, coincident,
	// and zero-length degenerate cases.
	private static (Vector2, Vector2) ClosestSegPoints(Vector2 p1, Vector2 q1, Vector2 p2, Vector2 q2)
	{
		Vector2 d1 = q1 - p1;
		Vector2 d2 = q2 - p2;
		Vector2 r = p1 - p2;
		float a = d1.Dot(d1);
		float e = d2.Dot(d2);
		float f = d2.Dot(r);
		float s, t;

		if (a <= 1e-6f && e <= 1e-6f) return (p1, p2);
		if (a <= 1e-6f)
		{
			s = 0f;
			t = Mathf.Clamp(f / e, 0f, 1f);
		}
		else
		{
			float c = d1.Dot(r);
			if (e <= 1e-6f)
			{
				t = 0f;
				s = Mathf.Clamp(-c / a, 0f, 1f);
			}
			else
			{
				float b = d1.Dot(d2);
				float denom = a * e - b * b;
				if (denom > 1e-6f)
					s = Mathf.Clamp((b * f - c * e) / denom, 0f, 1f);
				else
					s = 0f;
				t = (b * s + f) / e;
				if (t < 0f)
				{
					t = 0f;
					s = Mathf.Clamp(-c / a, 0f, 1f);
				}
				else if (t > 1f)
				{
					t = 1f;
					s = Mathf.Clamp((b - c) / a, 0f, 1f);
				}
			}
		}
		return (p1 + d1 * s, p2 + d2 * t);
	}
	private void PrintStress()
	{
		int fps = (int)Engine.GetFramesPerSecond();

		int[] tiers = new int[6];
		int ghostCount = 0;
		foreach (var cfg in _fleetConfigs)
		{
			if (cfg == null) continue;
			int t = cfg.EffectiveTier;
			if (t >= 1 && t <= 5) tiers[t]++;
		}
		foreach (var ai in _aiDrivers)
			if (ai != null && ai.IsGhost) ghostCount++;

		float minHz = 999f, maxHz = 0f;
		bool hasMeasure = _fleet.Count > 0 && _fleet[0].HasMethod("get_measured_hz");
		if (hasMeasure)
		{
			foreach (var car in _fleet)
			{
				if (GodotObject.IsInstanceValid(car))
				{
					float hz = (float)car.Call("get_measured_hz");
					if (hz > 0.1f && hz < minHz) minHz = hz;
					if (hz > maxHz) maxHz = hz;
				}
			}
		}

		var pool = AITemplates.Count > 0 ? AITemplates : CarConfigs;
		string nextAI = "?";
		if (pool.Count > 0)
		{
			var c = pool[_currentAITemplateIdx % pool.Count];
			nextAI = $"{c?.DisplayName ?? "?"}(T{c?.EffectiveTier ?? 0})";
		}

		string tierStr = $"T1:{tiers[1]} T2a:{tiers[2]} T2b:{tiers[3]} T2c:{tiers[4]} T3:{tiers[5]}";
		string hzStr = hasMeasure ? $"Hz=[{minHz:0}-{maxHz:0}]" : "Hz=(no measure)";
		string ghostStr = EnableGhostMode ? $"Ghost={ghostCount}/{_fleet.Count}" : "Ghost=OFF";
		GD.Print($"[Stress] FPS={fps} Cars={_fleet.Count} {ghostStr} {tierStr} {hzStr} | NextAI={nextAI}");
	}
}