using Godot;
using GDExtensionBindgen;

public partial class SimulationManager : Node3D
{
	[ExportGroup("F1 Setup")]
	[Export] public float F1Mass = 500.0f;
	[Export] public float F1Friction = 1.8f;
	[Export] public float F1AeroBalance = 0.45f;
	[Export] public float F1DownforceCoefficient = 2.5f;
	[Export] public float F1DragCoefficient = 0.35f;
	[Export] public float F1FrontalArea = 1.3f;
	[Export] public float F1InitialTireTemp = 90.0f;

	[ExportGroup("F1 T3 Geometry")]
	[Export] public float F1CamberFront = -0.0262f;
	[Export] public float F1CamberRear  = -0.0175f;
	[Export] public float F1ToeFront    = 0.0087f;
	[Export] public float F1ToeRear     = 0.0f;
	[Export] public float F1AckermannFactor = 0.7f;
	[Export] public float F1ArbFront = 3000.0f;
	[Export] public float F1ArbRear  = 2000.0f;

	[Export] public int F1DriveLayout = 0;

	[ExportGroup("Drivetrain")]
	[Export] public bool UseAdvancedDrivetrain = false;
	[Export] public bool UsePhenomenologicalEngine = false;
	[Export] public int  ShiftMode = 0; // 0=AUTO, 1=SEQUENTIAL, 2=MANUAL
	[Export] public float UpShiftRPM = 6500f;
	[Export] public float DownShiftRPM = 3000f;
	[Export] public bool LogGearShifts = true;

	[ExportGroup("Input Response")]
	[Export] public float ThrottleRampRate = 3.0f;
	[Export] public float BrakeRampRate = 10.0f;

	private VehicleBody? _car;
	private Node? _scheduler;
	private CarVisual? _rig;
	private HUD? _hud;

	private float _currentThrottle = 0.0f;
	private float _currentBrake = 0.0f;
	private int   _currentTier = 4;
	private bool  _drivetrainHasGears = false;
	private ShiftController? _shift_controller;

	private Vector3 _spawnPos = new Vector3(1.0f, 0.0f, 2.0f);
	private float _spawnYaw = 0.0f;

	public override void _Ready()
	{
		_scheduler = GetNodeOrNull<Node>("SimulationScheduler")
			?? FindChild("SimulationScheduler", true, false);

		_rig = GetNodeOrNull<CarVisual>("CarVisual")
			?? GetNodeOrNull<CarVisual>("CarVisuals")
			?? FindChild("CarVisuals", true, false) as CarVisual
			?? FindChild("CarVisual", true, false) as CarVisual;

		_hud = GetNodeOrNull<HUD>("CanvasLayer")
			?? GetNodeOrNull<HUD>("CanvasLayer/HUD")
			?? FindChild("HUD", true, false) as HUD;

		var marker = GetTree().Root.FindChild("SpawnMarker", true, false) as Node3D;
		if (marker != null)
		{
			_spawnPos = marker.GlobalPosition;
			// Use marker's local +X (red axis) as track forward direction.
			Vector3 fwd = marker.GlobalBasis.X;
			fwd.Y = 0.0f;
			if (fwd.LengthSquared() > 0.001f)
			{
				fwd = fwd.Normalized();
				_spawnYaw = Mathf.Atan2(-fwd.Z, fwd.X);
			}
			GD.Print($"Spawn marker found at {_spawnPos}, yaw={Mathf.RadToDeg(_spawnYaw):F1}°");
		}
		else
		{
			GD.PushWarning("No SpawnMarker found - using fallback spawn");
		}

		if (_scheduler == null)
			GD.PushError("SimulationScheduler node missing! Add it under SimulationManager.");

		// --- Fix rhythmic jitter ---
		// Scheduler max_frequency default was 100 Hz while physics ticks at
		// 60 Hz. Accumulator produced step pattern 1,2,2 per tick: car moved
		// 10ms,20ms,20ms per tick -> ~20 Hz speed pulsation visible even
		// with a stationary trackside camera.
		// Lock scheduler rate to physics tick rate and disable adaptive
		// quality degradation (quality multiplies frequency; any drop from
		// tickHz creates a slower beat).
		ProcessPhysicsPriority = -10; // set reference_position BEFORE scheduler step
		float tickHz = Mathf.Max(1, Engine.PhysicsTicksPerSecond);

		if (_scheduler != null)
		{
			_scheduler.Call("set_max_frequency", tickHz);
			_scheduler.Call("set_min_frequency", 5.0f);
			_scheduler.Call("set_max_steps_per_tick", 4);
			_scheduler.Call("set_target_frame_time_ms", 1000.0f);
			_scheduler.Call("set_quality", 1.0f);
		}

		// --- Visual performance for huge track / weak GPU ---
		Engine.MaxFps = 60;

		var vp = GetViewport();
		vp.Scaling3DScale = 0.60f;          // try 0.60 if still GPU-bound
		// MSAA off, my pc is struggling


		SwapTier(4);
	}

	public override void _Input(InputEvent @event)
	{
		if (@event is InputEventKey { Pressed: true, Echo: false } key)
		{
			switch (key.Keycode)
			{
				case Key.Key1: SwapTier(1); break;
				case Key.Key2: SwapTier(2); break;
				case Key.Key3: SwapTier(3); break;
				case Key.Key4: SwapTier(4); break;
				case Key.Key5: SwapTier(5); break;
				case Key.R: Respawn(); break;
				case Key.M: CycleShiftMode(); break;
				case Key.Bracketleft:  _shift_controller?.OnShiftDown(); break;
				case Key.Bracketright: _shift_controller?.OnShiftUp();   break;
				case Key.T:
					if (_car != null && GodotObject.IsInstanceValid(_car))
					{
						bool tcs = (bool)_car.Call("get_tcs_enabled");
						_car.Call("set_tcs_enabled", !tcs);
						GD.Print($"TCS: {!tcs}");
					}
					break;
				case Key.A:
					if (_car != null && GodotObject.IsInstanceValid(_car))
					{
						bool abs = (bool)_car.Call("get_abs_enabled");
						_car.Call("set_abs_enabled", !abs);
						GD.Print($"ABS: {!abs}");
					}
					break;
				case Key.Y:
					var dt = _car?.GetDrivetrain();
					if (dt != null && dt.HasMethod("set_diff_lock"))
					{
						float lock_val = (float)dt.Call("get_diff_lock");
						lock_val = (lock_val > 0.5f) ? 0.0f : 1.0f;
						dt.Call("set_diff_lock", lock_val);
						GD.Print($"Diff Lock: {lock_val}");
					}
					break;
			}
		}
	}

	private void CycleShiftMode()
	{
		ShiftMode = (ShiftMode + 1) % 3;
		RebuildShiftController();
		GD.Print($"[SHIFT MODE] {_shift_controller?.ModeName ?? "none"}");
	}

	private void RebuildShiftController()
	{
		_shift_controller = ShiftMode switch
		{
			0 => AutomaticShiftController.Create(),
			1 => PlayerShiftController.CreateSequential(),
			2 => PlayerShiftController.CreateManual(),
			_ => AutomaticShiftController.Create()
		};
		_shift_controller.MaxGear = 6;

		if (_shift_controller is AutomaticShiftController auto)
		{
			auto.UpShiftRpm   = UpShiftRPM;
			auto.DownShiftRpm = DownShiftRPM;
		}

		if (_car != null && GodotObject.IsInstanceValid(_car))
		{
			var dt = _car.GetDrivetrain();
			if (dt != null) _shift_controller.Bind(dt);
		}

		if (_hud != null) _hud.SetShiftMode(_shift_controller.ModeName);
	}

	private float GetSpawnGroundY()
	{
		var world = GetWorld3D();
		if (world == null) return _spawnPos.Y;

		var space = world.DirectSpaceState;
		var query = PhysicsRayQueryParameters3D.Create(
			_spawnPos + Vector3.Up * 200.0f,
			_spawnPos + Vector3.Down * 500.0f
		);
		var hit = space.IntersectRay(query);
		if (hit.Count > 0)
		{
			float groundY = ((Vector3)hit["position"]).Y;
			return groundY;
		}
		return _spawnPos.Y;
	}

	private Vector3 ComputeSpawnPosition()
	{
		float groundY = GetSpawnGroundY();
		// +0.05f tiny clearance so chassis collider/rays don't start embedded in track mesh.
		return new Vector3(_spawnPos.X, groundY + ComputeSpawnY() + 0.05f, _spawnPos.Z);
	}

	private void Respawn()
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		_car.Call("reset");
		_car.Call("set_yaw", _spawnYaw);
		_car.SetPosition(ComputeSpawnPosition());
		_car.Call("set_velocity", Vector3.Zero);

		_currentThrottle = 0f;
		_currentBrake = 0f;

		if (_rig != null)
		{
			_rig.SetTarget(_car);
			_rig.SnapInterpolation();
		}

		var cam = GetNodeOrNull<CameraFollow>("Camera3D")
			?? FindChild("Camera3D", true, false) as CameraFollow;
		if (cam != null)
		{
			cam.SetRig(_rig);
			cam.SnapToTarget();
		}
	}

	private float ComputeSpawnY()
	{
		if (_currentTier == 1 || _rig == null) return 0.4f;
		return _rig.WheelRadius - _rig.RideHeight;
	}

	private void SwapTier(int tier)
	{
		_currentTier = tier;

		VehicleBody newCar = tier switch
		{
			1 => new VehicleBodyT1(),
			2 => new VehicleBodyT2a(),
			3 => new VehicleBodyT2b(),
			4 => new VehicleBodyT2c(),
			5 => new VehicleBodyT3(),
			_ => new VehicleBodyT2c()
		};

		ApplyF1Setup(newCar);

		int cornerCount = (tier >= 3) ? 4 : 2;
		for (int i = 0; i < cornerCount; i++)
		{
			var tire = new TireModelV4();
			tire.Call("set_temperature", F1InitialTireTemp);
			newCar.Call("set_corner_tire", i, tire);
		}

		// Position/yaw first — before rig snap, otherwise interpolation
		// snaps to old (0,0,0) before moving to spawn.
		newCar.SetPosition(ComputeSpawnPosition());
		newCar.Call("set_yaw", _spawnYaw);
		newCar.SetImportance(1.0f);

		if (_rig != null)
		{
			_rig.SetTarget(newCar);
			_rig.SnapInterpolation();
		}

		var world = GetWorld3D();
		if (world != null) newCar.SetSpaceRid(world.Space);

		if (_scheduler != null)
		{
			if (_car != null && GodotObject.IsInstanceValid(_car))
				_scheduler.Call("remove_entity", _car);
			_scheduler.Call("add_entity", newCar);
		}

		_car = newCar;

		var cam = GetNodeOrNull<CameraFollow>("Camera3D")
			?? FindChild("Camera3D", true, false) as CameraFollow;
		if (cam != null)
		{
			cam.SetRig(_rig);
			cam.SetTarget(_car);
		}

		if (_hud != null) _hud.SetTarget(_car, tier, UpShiftRPM, DownShiftRPM);

		if (_drivetrainHasGears && _shift_controller != null)
		{
			var dt = _car.GetDrivetrain();
			if (dt != null) _shift_controller.Bind(dt);
		}
	}

	private void ApplyF1Setup(VehicleBody car)
	{
		if (UseAdvancedDrivetrain)
		{
			var mid = new DrivetrainMid();
			car.Call("set_drivetrain", mid);

			var installed = car.GetDrivetrain();
			string installedClass = installed != null ? installed.GetClass().ToString() : "null";

			if (installed == null || installedClass != "DrivetrainMid")
			{
				GD.PushError($"DrivetrainMid install FAILED. Installed: {installedClass}.");
			}
			else
			{
				mid.Call("set_gear", 1);
				mid.Call("set_clutch", 1.0f);

				if (UsePhenomenologicalEngine)
				{
					var ph = new EnginePhenomenological();
					mid.Call("set_engine", ph);
					var installedEngine = mid.Call("get_engine").AsGodotObject();
					if (installedEngine == null || installedEngine.GetClass().ToString() != "EnginePhenomenological")
						GD.PushError("EnginePhenomenological install FAILED.");
					else
						GD.Print("Installed EnginePhenomenological");
				}
			}
		}

		car.SetMass(F1Mass);
		car.SetBaseFriction(F1Friction);
		car.SetAeroBalance(F1AeroBalance);
		car.SetDriveLayout(F1DriveLayout);

		if (car.HasMethod("set_downforce_coefficient"))
		{
			car.Call("set_downforce_coefficient", F1DownforceCoefficient);
			car.Call("set_drag_coefficient",     F1DragCoefficient);
			car.Call("set_frontal_area",         F1FrontalArea);
		}

		if (_currentTier == 5)
		{
			car.Call("set_camber_front",     F1CamberFront);
			car.Call("set_camber_rear",      F1CamberRear);
			car.Call("set_toe_front",        F1ToeFront);
			car.Call("set_toe_rear",         F1ToeRear);
			car.Call("set_ackermann_factor", F1AckermannFactor);
			car.Call("set_arb_front",        F1ArbFront);
			car.Call("set_arb_rear",         F1ArbRear);
		}

		var actual = car.GetDrivetrain();
		_drivetrainHasGears = actual != null && (bool)actual.Call("has_gearbox");

		RebuildShiftController();
	}

	public override void _PhysicsProcess(double delta)
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		var carPos = _car.GetPosition();
		if (carPos.IsFinite() && _scheduler != null)
			_scheduler.Call("set_reference_position", carPos);

		float steer = 0.0f;
		if (Input.IsActionPressed("steer_left"))  steer -= 1.0f;
		if (Input.IsActionPressed("steer_right")) steer += 1.0f;

		float targetThrottle = Input.IsActionPressed("accelerate") ? 1.0f : 0.0f;
		float targetBrake    = Input.IsActionPressed("brake")      ? 1.0f : 0.0f;

		// In reverse: W = brake (should ramp fast), S = engine throttle (should
		// ramp slower, like forward accel). Swap ramp rates per gear so each
		// physical channel gets the appropriate rate.
		bool inReverse = false;
		if (_drivetrainHasGears)
		{
			var gear_dt = _car.GetDrivetrain();
			if (gear_dt != null) inReverse = (int)gear_dt.Call("get_gear") == -1;
		}
		float throttleRampRate = inReverse ? BrakeRampRate : ThrottleRampRate;
		float brakeRampRate    = inReverse ? ThrottleRampRate : BrakeRampRate;

		_currentThrottle = Mathf.MoveToward(_currentThrottle, targetThrottle, (float)delta * throttleRampRate);
		_currentBrake    = Mathf.MoveToward(_currentBrake,    targetBrake,    (float)delta * brakeRampRate);

		float effectiveThrottle = _currentThrottle;
		float effectiveBrake = _currentBrake;

		if (_drivetrainHasGears && _shift_controller != null)
		{
			float speed = _car.GetVelocity().Length();
			effectiveThrottle = _shift_controller.Update(delta, _currentThrottle, _currentBrake, speed);

			var dt = _car.GetDrivetrain();
			if (dt != null && (int)dt.Call("get_gear") == -1)
			{
				effectiveThrottle = _currentBrake;
				effectiveBrake = _currentThrottle;
				steer = -steer;
			}
		}

		_car.SetThrottle(effectiveThrottle);
		_car.SetBrake(effectiveBrake);
		_car.SetSteer(steer);
	}
}