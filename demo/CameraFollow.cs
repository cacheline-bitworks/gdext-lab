using Godot;
using GDExtensionBindgen;

public enum CameraMode
{
	Chase,
	Trackside,
	Orbit,
	Cockpit,
}

public partial class CameraFollow : Camera3D, ICarCamera
{
	[ExportGroup("Camera")]
	[Export] public CameraMode Mode = CameraMode.Chase;
	[Export] public Key CycleModeKey = Key.C;
	[Export] public float LookHeight = 1.0f;

	[ExportGroup("Broadcast Handoff")]
	[Export] public CameraDirector? Director;

	[ExportGroup("Performance")]
	[Export] public float CameraFar = 600.0f;

	[ExportGroup("Chase")]
	[Export] public float Distance = 8.0f;
	[Export] public float Height = 3.0f;
	[Export] public float ChasePosSpeed = 5.0f;
	[Export] public float ChaseLookSpeed = 10.0f;
	[Export] public float LookAheadTime = 0.15f;
	[Export] public float MaxLookAhead = 3.0f;
	[Export] public float BankAmountDeg = 6.0f;
	[Export] public float BankSpeed = 4.0f;
	[Export] public float BankMaxYawRate = 1.5f;

	[ExportGroup("Speed FOV (Chase + Cockpit)")]
	[Export] public float BaseFov = 70.0f;
	[Export] public float MaxFov = 90.0f;
	[Export] public float FovSpeedRefMs = 80.0f;
	[Export] public float FovSmooth = 3.0f;

	[ExportGroup("Camera Shake")]
	[Export] public bool EnableShake = true;
	[Export] public float MaxShake = 0.04f;
	[Export] public float ShakeSpeedRefMs = 60.0f;

	[ExportGroup("Trackside (fallback only)")]
	[Export] public Vector3 TracksidePosition = Vector3.Zero;
	[Export] public float TracksideNearDistance = 5f;
	[Export] public float TracksideFarDistance  = 120f;
	[Export] public float TracksideNearFov = 90f;
	[Export] public float TracksideFarFov  = 20f;

	[ExportGroup("Orbit")]
	[Export] public float OrbitRadius  = 10f;
	[Export] public float OrbitHeight  = 4f;
	[Export] public float OrbitSpeedDeg = 20f;
	[Export] public float OrbitSmooth = 4.0f;

	[ExportGroup("Cockpit")]
	[Export] public float CockpitForward  = 0.5f;
	[Export] public float CockpitHeight   = 0.9f;
	[Export] public float CockpitSideways = 0f;

	private VehicleBody? _car;
	private CarVisual? _rig;
	private Vector3 _spawnPosition;
	private bool _spawnCaptured;
	private float _orbitAngle;

	public void SetRig(CarVisual? rig)
	{
		_rig = rig;
	}

	public override void _Ready()
	{
		if (CameraFar > 0.0f) Far = CameraFar;

		// Auto-wire Director so trackside handoff works without manual assignment.
		if (Director == null)
		{
			Director = GetNodeOrNull<CameraDirector>("../CameraDirector")
				?? GetParent()?.GetNodeOrNull<CameraDirector>("CameraDirector")
				?? FindChild("CameraDirector", true, false) as CameraDirector;
		}
	}

	// Read interpolated render pose from CarVisual so camera tracks the
	// continuous visual pose instead of stepping at physics rate.
	private Vector3 GetCarPos()
	{
		if (_rig != null && GodotObject.IsInstanceValid(_rig) && _rig.HasRenderPose)
			return _rig.RenderPosition;
		return _car != null ? _car.GetPosition() : GlobalPosition;
	}

	private Basis GetRenderCarBasis()
	{
		if (_rig != null && GodotObject.IsInstanceValid(_rig) && _rig.HasRenderPose)
			return _rig.RenderBasis;
		return CarBasis();
	}

	// Smoothed internal state
	private Vector3 _chasePos;
	private Vector3 _chaseLook;
	private float _currentFov;
	private float _bankRoll;
	private bool _initialized;

	public void SetTarget(VehicleBody car)
	{
		if (!_spawnCaptured)
		{
			_spawnPosition = GlobalPosition;
			_spawnCaptured = true;
		}

		_car = car;
		_initialized = false;

		if (_car != null && GodotObject.IsInstanceValid(_car))
		{
			_chasePos = ComputeChasePosition();
			_chaseLook = ComputeChaseLook();
			GlobalPosition = _chasePos;
			LookAt(_chaseLook, Vector3.Up);
			_currentFov = BaseFov;
			Fov = BaseFov;
			_bankRoll = 0f;
			_initialized = true;
		}
	}

	// Snap camera to current target pose. Call from SimulationManager.Respawn()
	// to avoid a fly-across-the-map transition.
	public void SnapToTarget()
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;
		_chasePos = ComputeChasePosition();
		_chaseLook = ComputeChaseLook();
		GlobalPosition = _chasePos;
		LookAt(_chaseLook, Vector3.Up);
		_bankRoll = 0f;
		_currentFov = BaseFov;
		Fov = BaseFov;
	}

	public override void _UnhandledInput(InputEvent e)
	{
		if (e is InputEventKey k && k.Pressed && !k.Echo && k.Keycode == CycleModeKey)
		{
			int count = System.Enum.GetValues<CameraMode>().Length;
			Mode = (CameraMode)(((int)Mode + 1) % count);
			GD.Print($"[CameraFollow] mode -> {Mode}");
		}
	}

	public override void _Process(double delta)
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		float dt = (float)delta;

		if (Director != null && GodotObject.IsInstanceValid(Director))
			Director.SetTarget(_car, _rig);

		bool handingOff = Mode == CameraMode.Trackside
						  && Director != null
						  && GodotObject.IsInstanceValid(Director)
						  && Director.HasCameras();

		if (Director != null && GodotObject.IsInstanceValid(Director))
			Director.Enabled = handingOff;

		if (handingOff) return;

		if (!Current) MakeCurrent();

		if (!_initialized)
		{
			_chasePos = GlobalPosition;
			_chaseLook = _car.GetPosition() + Vector3.Up * LookHeight;
			_currentFov = Fov;
			_bankRoll = 0f;
			_initialized = true;
		}

		switch (Mode)
		{
			case CameraMode.Chase:     UpdateChase(dt);     break;
			case CameraMode.Trackside: UpdateTrackside(dt); break;
			case CameraMode.Orbit:     UpdateOrbit(dt);     break;
			case CameraMode.Cockpit:   UpdateCockpit(dt);   break;
		}
	}

	// --- helpers ---

	// Frame-rate independent exponential approach.
	// alpha = 1 - exp(-speed * dt). Time to converge is the same at any fps;
	// a naive `speed * dt` lerp would feel different at 60 vs 144 fps.
	private static float SmoothAlpha(float speed, float dt)
	{
		return 1.0f - Mathf.Exp(-speed * dt);
	}

	private Vector3 CarForward()
	{
		if (_car == null) return Vector3.Right;

		Basis b = GetRenderCarBasis();
		Vector3 f = b.X; // car +X = forward
		f.Y = 0f;
		if (f.LengthSquared() > 1e-4f) return f.Normalized();
		return Vector3.Right;
	}

	private Basis CarBasis()
	{
		if (_car == null) return Basis.Identity;

		if (_car.HasMethod("get_orientation"))
			return new Basis((Quaternion)_car.Call("get_orientation"));

		float yaw = (float)_car.Call("get_yaw");
		return new Basis(Vector3.Up, yaw);
	}

	private float CarYawRate()
	{
		if (_car == null) return 0f;

		if (_car.HasMethod("get_angular_velocity"))
		{
			Vector3 angVel = (Vector3)_car.Call("get_angular_velocity");
			return angVel.Y;
		}
		if (_car.HasMethod("get_yaw_rate"))
			return (float)_car.Call("get_yaw_rate");

		return 0f;
	}

	// --- compute target poses ---

	private Vector3 ComputeChasePosition()
	{
		if (_car == null) return GlobalPosition;
		Vector3 fwd = CarForward();
		Vector3 carPos = GetCarPos();
		return carPos - fwd * Distance + Vector3.Up * Height;
	}

	private Vector3 ComputeChaseLook()
	{
		if (_car == null) return GlobalPosition;

		Vector3 carPos = GetCarPos();
		Vector3 vel = _car.GetVelocity();

		// Look ahead proportional to velocity, capped so high speed doesn't
		// swing the target off-screen.
		Vector3 ahead = vel * LookAheadTime;
		if (ahead.Length() > MaxLookAhead)
			ahead = ahead.Normalized() * MaxLookAhead;

		return carPos + ahead + Vector3.Up * LookHeight;
	}

	// --- modes ---

	private void UpdateChase(float dt)
	{
		if (_car == null) return;

		// 1. Target pose
		Vector3 targetPos = ComputeChasePosition();
		Vector3 targetLook = ComputeChaseLook();

		// 2. Smooth (frame-rate independent, separate speeds for pos vs. look)
		_chasePos  = _chasePos.Lerp(targetPos, SmoothAlpha(ChasePosSpeed, dt));
		_chaseLook = _chaseLook.Lerp(targetLook, SmoothAlpha(ChaseLookSpeed, dt));

		// 3. Banking — camera rolls slightly into turns based on yaw rate
		float yawRate = CarYawRate();
		float bankNorm = Mathf.Clamp(yawRate / BankMaxYawRate, -1f, 1f);
		float targetBankRad = bankNorm * Mathf.DegToRad(BankAmountDeg);
		_bankRoll = Mathf.Lerp(_bankRoll, targetBankRad, SmoothAlpha(BankSpeed, dt));

		// 4. Build transform (look target, then apply roll around camera forward)
		Vector3 lookDir = _chaseLook - _chasePos;
		if (lookDir.LengthSquared() > 1e-4f)
		{
			Basis lookBasis = Basis.LookingAt(lookDir.Normalized(), Vector3.Up);
			Basis banked = lookBasis.Rotated(lookBasis.Z, _bankRoll);

			Vector3 finalPos = _chasePos;

			// Optional micro-shake at speed
			if (EnableShake)
			{
				float speedMsShake = _car.GetVelocity().Length();
				if (speedMsShake > 5f)
				{
					float shakeT = Mathf.Clamp(speedMsShake / ShakeSpeedRefMs, 0f, 1f);
					float amp = shakeT * MaxShake;
					double now = Time.GetTicksMsec() * 0.001;
					float nx = (float)System.Math.Sin(now * 37.0) * amp;
					float ny = (float)System.Math.Sin(now * 41.0) * amp;
					finalPos += banked.X * nx + banked.Y * ny;
				}
			}

			GlobalTransform = new Transform3D(banked, finalPos);
		}

		// 5. Speed FOV (smoothed — no snap on brake)
		float speedMs = _car.GetVelocity().Length();
		float t = Mathf.Clamp(speedMs / FovSpeedRefMs, 0f, 1f);
		float targetFov = Mathf.Lerp(BaseFov, MaxFov, t);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;
	}

	private void UpdateTrackside(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Vector3 anchor = (TracksidePosition != Vector3.Zero) ? TracksidePosition : _spawnPosition;
		GlobalPosition = anchor;
		LookAt(carPos + Vector3.Up * LookHeight, Vector3.Up);

		float dist = anchor.DistanceTo(carPos);
		float t = Mathf.Clamp(
			(dist - TracksideNearDistance) / Mathf.Max(0.001f, TracksideFarDistance - TracksideNearDistance),
			0f, 1f);
		float targetFov = Mathf.Lerp(TracksideNearFov, TracksideFarFov, t);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;
	}

	private void UpdateOrbit(float dt)
	{
		if (_car == null) return;

		_orbitAngle += Mathf.DegToRad(OrbitSpeedDeg) * dt;
		if (_orbitAngle > Mathf.Tau) _orbitAngle -= Mathf.Tau;

		Vector3 carPos = GetCarPos();
		Vector3 target = carPos
			+ new Vector3(Mathf.Cos(_orbitAngle), 0, Mathf.Sin(_orbitAngle)) * OrbitRadius
			+ Vector3.Up * OrbitHeight;

		GlobalPosition = GlobalPosition.Lerp(target, SmoothAlpha(OrbitSmooth, dt));
		LookAt(carPos + Vector3.Up * LookHeight, Vector3.Up);
		Fov = BaseFov;
	}

	private void UpdateCockpit(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Basis b = GetRenderCarBasis();

		Vector3 localOffset = new Vector3(CockpitForward, CockpitHeight, CockpitSideways);
		Vector3 localLook   = new Vector3(CockpitForward + 10f, CockpitHeight, CockpitSideways);

		GlobalPosition = carPos + b * localOffset;
		LookAt(carPos + b * localLook, b.Y);

		float speedMs = _car.GetVelocity().Length();
		float t = Mathf.Clamp(speedMs / FovSpeedRefMs, 0f, 1f);
		float targetFov = Mathf.Lerp(BaseFov, MaxFov, t);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;
	}
}