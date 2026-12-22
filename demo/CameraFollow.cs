using Godot;
using GDExtensionBindgen;

public enum CameraMode
{
	Chase,
	Drift,
	Interior,
	Cockpit,
	Trackside,
	Orbit,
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

	// ---------------- CHASE ----------------
	[ExportGroup("Chase")]
	[Export] public float Distance = 5.0f;
	[Export] public float Height = 2.0f;
	[Export] public float HeadingFollowSpeed = 7.0f;
	[Export] public float HeightSmooth = 8.0f;
	[Export] public float HeadingBlend = 0.75f;
	[Export] public float HeadingFrom = 4.0f;
	[Export] public float HeadingTo = 14.0f;
	[Export] public float LookAheadTime = 0.20f;
	[Export] public float MaxLookAhead = 6.0f;
	[Export] public float LookAheadWeight = 0.35f;
	[Export] public float BankAmountDeg = 3.0f;
	[Export] public float BankSpeed = 6.0f;
	[Export] public float BankMaxYawRate = 1.5f;

	// ---------------- DRIFT ----------------
	[ExportGroup("Drift Camera")]
	[Export] public float DriftDistance = 6.5f;
	[Export] public float DriftHeight = 2.4f;
	[Export] public float DriftHeadingFollowSpeed = 4.0f;
	[Export] public float DriftHeightSmooth = 7.0f;
	[Export] public float DriftHeadingBlend = 1.0f;
	[Export] public float DriftHeadingFrom = 3.0f;
	[Export] public float DriftHeadingTo = 12.0f;
	[Export] public float DriftLookAheadTime = 0.30f;
	[Export] public float DriftMaxLookAhead = 10.0f;
	[Export] public float DriftLookAheadWeight = 0.55f;
	[Export] public float DriftBankAmountDeg = 0.0f;
	[Export] public float DriftBankSpeed = 6.0f;
	[Export] public float DriftBankMaxYawRate = 1.5f;
	[Export] public float DriftBaseFov = 72.0f;
	[Export] public float DriftMaxFov = 88.0f;
	[Export] public float DriftFovSpeedRefMs = 80.0f;

	// ---------------- FOV (Chase + Interior shared) ----------------
	[ExportGroup("Speed FOV (Chase + Interior)")]
	[Export] public float BaseFov = 66.0f;
	[Export] public float MaxFov = 82.0f;
	[Export] public float FovSpeedRefMs = 90.0f;
	[Export] public float FovSmooth = 6.0f;
	[Export] public float FovDistanceCompensation = 0.0f;

	// ---------------- SHAKE ----------------
	[ExportGroup("Camera Shake")]
	[Export] public bool EnableShake = true;
	[Export] public float WindShakeAmount = 0.012f;     // m, position
	[Export] public float SurfaceShakeAmount = 0.030f;  // m, position
	[Export] public float CorneringShakeAmount = 0.008f;// m, position
	[Export] public float ShakeRollDeg = 0.35f;         // max camera roll from shake
	[Export] public float SurfaceBumpRef = 3.0f;        // BumpEnergy reference (m/s)
	[Export] public float ShakeFreqScale = 1.0f;        // global frequency multiplier
	[Export] public float ImpactShakeAmount = 0.06f;    // extra kick when bump spikes

	// ---------------- COCKPIT (exterior, hood cam) ----------------
	[ExportGroup("Cockpit (Hood/Exterior)")]
	[Export] public float CockpitForward  = 0.5f;
	[Export] public float CockpitHeight   = 0.9f;
	[Export] public float CockpitSideways = 0f;

	// ---------------- INTERIOR (driver's seat) ----------------
	[ExportGroup("Interior (Driver's Seat)")]
	[Export] public float InteriorForward = 0.10f;
	[Export] public float InteriorHeight = 0.42f;
	[Export] public float InteriorSideways = -0.35f; // LHD; flip for RHD
	[Export] public float InteriorLookDownDeg = 3.0f;
	[Export] public float InteriorRollStability = 0.30f;   // 0=car roll 1=level horizon
	[Export] public float InteriorSteerLookDeg = 2.0f;     // head turns into corner
	// Smoothing rate for the head turn (per second). Time constant ≈
	// 1 / InteriorSteerLookSpeed. 4 → ~0.25 s to reach 63% of target.
	// Higher = snappier, lower = floatier. 4–6 feels natural.
	[Export] public float InteriorSteerLookSpeed = 4.0f;
	[Export] public float InteriorBaseFov = 70.0f;
	[Export] public float InteriorMaxFov = 84.0f;
	[Export] public float InteriorHeadBobAmp = 0.004f;     // m, at max speed
	[Export] public float InteriorHeadBobFreq = 5.5f;      // Hz
	[Export] public float InteriorBumpBobAmp = 0.012f;     // m, at max bump
	[Export] public float InteriorShakeMultiplier = 0.7f;

	// ---------------- TRACKSIDE fallback ----------------
	[ExportGroup("Trackside (fallback only)")]
	[Export] public Vector3 TracksidePosition = Vector3.Zero;
	[Export] public float TracksideNearDistance = 5f;
	[Export] public float TracksideFarDistance  = 120f;
	[Export] public float TracksideNearFov = 90f;
	[Export] public float TracksideFarFov  = 20f;

	// ---------------- ORBIT ----------------
	[ExportGroup("Orbit")]
	[Export] public float OrbitRadius  = 10f;
	[Export] public float OrbitHeight  = 4f;
	[Export] public float OrbitSpeedDeg = 20f;
	[Export] public float OrbitSmooth = 4.0f;

	private VehicleBody? _car;
	private CarVisual? _rig;
	private Vector3 _spawnPosition;
	private bool _spawnCaptured;
	private float _orbitAngle;

	// Chase / Drift shared state
	private Vector3 _headingDir = Vector3.Right;
	private float _camY;
	private float _currentFov;
	private float _bankRoll;
	private bool _initialized;

	// Interior state
	private float _interiorBobPhase;
	private float _interiorSteerSmoothed;

	// Shake state
	private double _shakeTime;
	private float _impactEnergy;

	public void SetRig(CarVisual? rig)
	{
		_rig = rig;
	}

	public override void _Ready()
	{
		ProcessPriority = 10;
		if (CameraFar > 0.0f) Far = CameraFar;

		if (Director == null)
		{
			Director = GetNodeOrNull<CameraDirector>("../CameraDirector")
				?? GetParent()?.GetNodeOrNull<CameraDirector>("CameraDirector")
				?? FindChild("CameraDirector", true, false) as CameraDirector;
		}
	}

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

	private float GetBumpEnergy()
	{
		if (_rig == null || !GodotObject.IsInstanceValid(_rig)) return 0f;
		return _rig.BumpEnergy;
	}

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
			SnapToTarget();
			_initialized = true;
		}
	}

	public void SnapToTarget()
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;
		switch (Mode)
		{
			case CameraMode.Chase:
				ApplyChaseImmediate();
				break;
			case CameraMode.Drift:
				ApplyDriftImmediate();
				break;
			case CameraMode.Interior:
				_interiorSteerSmoothed = _car.GetSteer();
				break;
			case CameraMode.Cockpit:
			case CameraMode.Trackside:
				// Rigid — placed fresh next _Process.
				break;
			case CameraMode.Orbit:
				_orbitAngle = 0f;
				break;
		}
		_shakeTime = 0.0;
		_impactEnergy = 0f;
	}

	public override void _UnhandledInput(InputEvent e)
	{
		if (e is InputEventKey k && k.Pressed && !k.Echo && k.Keycode == CycleModeKey)
		{
			int count = System.Enum.GetValues<CameraMode>().Length;
			Mode = (CameraMode)(((int)Mode + 1) % count);
			GD.Print($"[CameraFollow] mode -> {Mode}");

			if (_car != null && GodotObject.IsInstanceValid(_car))
			{
				if (Mode == CameraMode.Chase || Mode == CameraMode.Drift)
					SnapHeadingToCar();
				else if (Mode == CameraMode.Interior)
					_interiorSteerSmoothed = _car.GetSteer();
			}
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
			SnapHeadingToCar();
			_initialized = true;
		}

		switch (Mode)
		{
			case CameraMode.Chase:     UpdateChase(dt);     break;
			case CameraMode.Drift:     UpdateDrift(dt);     break;
			case CameraMode.Interior:  UpdateInterior(dt);  break;
			case CameraMode.Cockpit:   UpdateCockpit(dt);   break;
			case CameraMode.Trackside: UpdateTrackside(dt); break;
			case CameraMode.Orbit:     UpdateOrbit(dt);     break;
		}
	}

	// --- helpers ---

	private static float SmoothAlpha(float speed, float dt)
	{
		return 1.0f - Mathf.Exp(-speed * dt);
	}

	private Vector3 CarForward()
	{
		if (_car == null) return Vector3.Right;

		Basis b = GetRenderCarBasis();
		Vector3 f = b.X;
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

	private float GetLateralG()
	{
		if (_car == null) return 0f;
		float yawRate = CarYawRate();
		float speed = _car.GetVelocity().Length();
		return Mathf.Abs(yawRate * speed) / 9.81f;
	}

	private float GetCarRollRad()
	{
		if (_car == null) return 0f;
		if (_car.HasMethod("get_roll"))
			return (float)_car.Call("get_roll");
		return 0f;
	}

	// --- chase/drift heading helpers ---

	private Vector3 GetTravelDir(Vector3 velocity, float speed)
	{
		if (speed < 0.5f) return CarForward();
		Vector3 v = velocity;
		v.Y = 0f;
		if (v.LengthSquared() < 1e-4f) return CarForward();
		return v.Normalized();
	}

	private Vector3 GetHeadingTarget(Vector3 velocity, float speed,
		float blend, float fromSpeed, float toSpeed)
	{
		Vector3 nose = CarForward();
		Vector3 travel = GetTravelDir(velocity, speed);
		float t = Mathf.Clamp(
			(speed - fromSpeed) / Mathf.Max(0.001f, toSpeed - fromSpeed),
			0f, 1f);
		Vector3 mixed = nose.Lerp(travel, t * blend);
		if (mixed.LengthSquared() < 1e-4f) return nose;
		return mixed.Normalized();
	}

	private void SnapHeadingToCar()
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;
		Vector3 velocity = _car.GetVelocity();
		float speed = velocity.Length();

		if (Mode == CameraMode.Drift)
		{
			_headingDir = GetHeadingTarget(velocity, speed,
				DriftHeadingBlend, DriftHeadingFrom, DriftHeadingTo);
			_camY = GetCarPos().Y + DriftHeight;
			_currentFov = DriftBaseFov;
			Fov = _currentFov;
		}
		else
		{
			_headingDir = GetHeadingTarget(velocity, speed,
				HeadingBlend, HeadingFrom, HeadingTo);
			_camY = GetCarPos().Y + Height;
			_currentFov = BaseFov;
			Fov = _currentFov;
		}
		_bankRoll = 0f;
	}

	private void ApplyChaseImmediate()
	{
		ApplyHeadingCameraImmediate(false);
	}

	private void ApplyDriftImmediate()
	{
		ApplyHeadingCameraImmediate(true);
	}

	private void ApplyHeadingCameraImmediate(bool isDrift)
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;
		Vector3 velocity = _car.GetVelocity();
		float speed = velocity.Length();
		SnapHeadingToCar();

		float dist = isDrift ? DriftDistance : Distance;
		float laTime = isDrift ? DriftLookAheadTime : LookAheadTime;
		float laMax = isDrift ? DriftMaxLookAhead : MaxLookAhead;
		float laWeight = isDrift ? DriftLookAheadWeight : LookAheadWeight;

		Vector3 carPos = GetCarPos();
		Vector3 camPos = carPos - _headingDir * dist;
		camPos.Y = _camY;

		float aheadDist = Mathf.Clamp(speed * laTime, 0f, laMax);
		Vector3 lookTarget = carPos
			+ _headingDir * (aheadDist * laWeight)
			+ Vector3.Up * LookHeight;

		Vector3 lookDir = lookTarget - camPos;
		if (lookDir.LengthSquared() > 1e-4f)
		{
			Basis lookBasis = Basis.LookingAt(lookDir.Normalized(), Vector3.Up);
			GlobalTransform = new Transform3D(lookBasis, camPos);
		}
	}

	// --- shared shake ---

	private void ApplyCameraShake(ref Vector3 pos, ref Basis basis, float dt, float multiplier)
	{
		if (!EnableShake) return;

		_shakeTime += dt;

		// Decay impact energy — sharp bump kicks fade in ~0.25s.
		_impactEnergy = Mathf.Max(0f, _impactEnergy - dt * 4.0f);

		// Surface roughness from CarVisual.
		float bumpT = 0f;
		if (_rig != null && GodotObject.IsInstanceValid(_rig))
		{
			bumpT = Mathf.Clamp(_rig.BumpEnergy / Mathf.Max(0.001f, SurfaceBumpRef), 0f, 1f);
			// Spike detector: a hard curb hit or kerb leap injects an
			// impact kick that decays over the next frames.
			const float spikeThreshold = 0.65f;
			if (bumpT > spikeThreshold)
				_impactEnergy = Mathf.Max(_impactEnergy, (bumpT - spikeThreshold) * 2.0f);
		}

		float speed = _car.GetVelocity().Length();
		float speedT = Mathf.Clamp(speed / Mathf.Max(1f, FovSpeedRefMs), 0f, 1f);
		float windT = speedT * speedT;

		float lateralT = Mathf.Clamp(GetLateralG() / 1.5f, 0f, 1f);

		float ampX = (WindShakeAmount * windT
					+ SurfaceShakeAmount * bumpT
					+ CorneringShakeAmount * lateralT) * multiplier;
		float ampY = ampX * 0.85f;

		float impactAmp = _impactEnergy * ImpactShakeAmount * multiplier;

		double t = _shakeTime * ShakeFreqScale;

		// Non-repeating multi-sine noise (3 incommensurate frequencies).
		float nx = (float)(System.Math.Sin(t * 31.0) * 0.5
						 + System.Math.Sin(t * 47.3 + 1.7) * 0.3
						 + System.Math.Sin(t * 71.9 + 3.1) * 0.2);
		float ny = (float)(System.Math.Sin(t * 43.1 + 0.5) * 0.5
						 + System.Math.Sin(t * 59.7 + 2.9) * 0.3
						 + System.Math.Sin(t * 83.3 + 4.4) * 0.2);

		// Impact uses higher frequencies (sharpness).
		float ix = (float)(System.Math.Sin(t * 127.0) * 0.7
						 + System.Math.Sin(t * 163.0 + 1.3) * 0.3);
		float iy = (float)(System.Math.Sin(t * 149.0 + 0.7) * 0.7
						 + System.Math.Sin(t * 191.0 + 2.1) * 0.3);

		pos += basis.X * (nx * ampX + ix * impactAmp);
		pos += basis.Y * (ny * ampY + iy * impactAmp);

		// Subtle roll shake — wind, surface, impact each contribute.
		float rollDeg = (nx * (windT + bumpT) * 0.5f + ix * _impactEnergy * 1.2f)
						* ShakeRollDeg * multiplier;
		basis = basis.Rotated(basis.Z, Mathf.DegToRad(rollDeg));
	}

	// --- Chase ---

	private void UpdateChase(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Vector3 velocity = _car.GetVelocity();
		float speed = velocity.Length();

		// 1. FOV
		float speedT = Mathf.Clamp(speed / Mathf.Max(1f, FovSpeedRefMs), 0f, 1f);
		float targetFov = Mathf.Lerp(BaseFov, MaxFov, speedT);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;

		// 2. Heading
		Vector3 targetHeading = GetHeadingTarget(velocity, speed,
			HeadingBlend, HeadingFrom, HeadingTo);
		_headingDir = _headingDir.Slerp(targetHeading, SmoothAlpha(HeadingFollowSpeed, dt)).Normalized();

		// 3. Position along heading
		float effectiveDistance = Distance;
		if (FovDistanceCompensation > 0.0001f)
		{
			float fovRad = Mathf.DegToRad(_currentFov);
			float baseFovRad = Mathf.DegToRad(BaseFov);
			float tanRatio = Mathf.Tan(baseFovRad * 0.5f) / Mathf.Tan(fovRad * 0.5f);
			effectiveDistance = Distance * Mathf.Lerp(1f, tanRatio, FovDistanceCompensation);
		}
		Vector3 camPos = carPos - _headingDir * effectiveDistance;
		float targetY = carPos.Y + Height;
		_camY = Mathf.Lerp(_camY, targetY, SmoothAlpha(HeightSmooth, dt));
		camPos.Y = _camY;

		// 4. Look target
		float aheadDist = Mathf.Clamp(speed * LookAheadTime, 0f, MaxLookAhead);
		Vector3 lookTarget = carPos
			+ _headingDir * (aheadDist * LookAheadWeight)
			+ Vector3.Up * LookHeight;

		// 5. Banking
		float yawRate = CarYawRate();
		float bankNorm = Mathf.Clamp(yawRate / Mathf.Max(0.01f, BankMaxYawRate), -1f, 1f);
		float targetBankRad = bankNorm * Mathf.DegToRad(BankAmountDeg);
		_bankRoll = Mathf.Lerp(_bankRoll, targetBankRad, SmoothAlpha(BankSpeed, dt));

		// 6. Compose basis
		Vector3 lookDir = lookTarget - camPos;
		if (lookDir.LengthSquared() > 1e-4f)
		{
			Basis lookBasis = Basis.LookingAt(lookDir.Normalized(), Vector3.Up);
			Basis banked = lookBasis.Rotated(lookBasis.Z, _bankRoll);

			ApplyCameraShake(ref camPos, ref banked, dt, 1.0f);

			GlobalTransform = new Transform3D(banked, camPos);
		}
	}

	// --- Drift ---

	private void UpdateDrift(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Vector3 velocity = _car.GetVelocity();
		float speed = velocity.Length();

		// 1. FOV — wider than Chase so the slide angle reads clearly.
		float speedT = Mathf.Clamp(speed / Mathf.Max(1f, DriftFovSpeedRefMs), 0f, 1f);
		float targetFov = Mathf.Lerp(DriftBaseFov, DriftMaxFov, speedT);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;

		// 2. Heading — pure travel direction at speed so the car's yaw
		// relative to its path (the drift angle) is fully visible. Camera
		// follows travel slower than Chase so the car's rotation is
		// readable in the frame.
		Vector3 targetHeading = GetHeadingTarget(velocity, speed,
			DriftHeadingBlend, DriftHeadingFrom, DriftHeadingTo);
		_headingDir = _headingDir.Slerp(targetHeading, SmoothAlpha(DriftHeadingFollowSpeed, dt)).Normalized();

		// 3. Position — further back and higher than Chase.
		Vector3 camPos = carPos - _headingDir * DriftDistance;
		float targetY = carPos.Y + DriftHeight;
		_camY = Mathf.Lerp(_camY, targetY, SmoothAlpha(DriftHeightSmooth, dt));
		camPos.Y = _camY;

		// 4. Look target — aim much further down the road. This is the
		// "where you're going, not where you're pointed" feel.
		float aheadDist = Mathf.Clamp(speed * DriftLookAheadTime, 0f, DriftMaxLookAhead);
		Vector3 lookTarget = carPos
			+ _headingDir * (aheadDist * DriftLookAheadWeight)
			+ Vector3.Up * LookHeight;

		// 5. Banking — off by default so the horizon stays level while the
		// car rotates. Read slide angle from horizon, not from roll.
		float yawRate = CarYawRate();
		float bankNorm = Mathf.Clamp(yawRate / Mathf.Max(0.01f, DriftBankMaxYawRate), -1f, 1f);
		float targetBankRad = bankNorm * Mathf.DegToRad(DriftBankAmountDeg);
		_bankRoll = Mathf.Lerp(_bankRoll, targetBankRad, SmoothAlpha(DriftBankSpeed, dt));

		// 6. Compose + shake (reduced).
		Vector3 lookDir = lookTarget - camPos;
		if (lookDir.LengthSquared() > 1e-4f)
		{
			Basis lookBasis = Basis.LookingAt(lookDir.Normalized(), Vector3.Up);
			Basis banked = lookBasis.Rotated(lookBasis.Z, _bankRoll);

			ApplyCameraShake(ref camPos, ref banked, dt, 0.35f);

			GlobalTransform = new Transform3D(banked, camPos);
		}
	}

	// --- Interior ---

	private void UpdateInterior(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Basis b = GetRenderCarBasis();
		float speed = _car.GetVelocity().Length();
		float speedT = Mathf.Clamp(speed / Mathf.Max(1f, FovSpeedRefMs), 0f, 1f);

		// --- Head bob ---
		// 1. Speed-based breathing: subtle oscillation. Amplitude scales
		// with speed so it's zero at rest.
		_interiorBobPhase += dt * InteriorHeadBobFreq * Mathf.Tau;
		float headBob = (float)System.Math.Sin(_interiorBobPhase) * InteriorHeadBobAmp * speedT;

		// 2. Bump-based bob: reacts to suspension work (curbs, kerbs, bumps).
		float bumpT = 0f;
		if (_rig != null && GodotObject.IsInstanceValid(_rig))
			bumpT = Mathf.Clamp(_rig.BumpEnergy / Mathf.Max(0.001f, SurfaceBumpRef), 0f, 1f);
		float bumpBob = (float)System.Math.Sin(_interiorBobPhase * 3.7f + 1.2f)
						* InteriorBumpBobAmp * bumpT;

		// --- Position: rigid offset + vertical bob ---
		Vector3 localOffset = new Vector3(InteriorForward, InteriorHeight, InteriorSideways);
		Vector3 worldPos = carPos + b * localOffset;
		worldPos += Vector3.Up * (headBob + bumpBob);

		// --- Basis ---
		// Camera convention: forward (-Z) = car +X, up = car +Y, right = car +Z.
		Basis camBase = new Basis(b.Z, b.Y, -b.X);

		// Pitch down a few degrees so the dash is visible.
		Basis pitchDown = new Basis(Vector3.Right, Mathf.DegToRad(-InteriorLookDownDeg));
		camBase = camBase * pitchDown;

		// Steer-based yaw: driver's head turns slightly into the corner.
		// Smooth the input — keyboard steer is binary (0 / ±1), so without
		// smoothing the head snaps from 0° to full look in one frame.
		// Exponential smoothing with time constant 1/InteriorSteerLookSpeed
		// gives a natural "head follows intent" feel.
		float rawSteer = _car.GetSteer();
		_interiorSteerSmoothed = Mathf.Lerp(_interiorSteerSmoothed, rawSteer,
			SmoothAlpha(InteriorSteerLookSpeed, dt));
		float yawLookDeg = _interiorSteerSmoothed * InteriorSteerLookDeg;
		Basis yawLook = new Basis(Vector3.Up, Mathf.DegToRad(-yawLookDeg));
		camBase = camBase * yawLook;

		// Counter-roll: partially cancel the car's roll so the horizon
		// stays more level (like real drivers' eyes stabilizing).
		// carRoll > 0 = car rolled right; rotate camera left (positive
		// around its back axis) by carRoll * stability.
		float carRoll = GetCarRollRad();
		if (Mathf.Abs(carRoll) > 0.001f)
		{
			float counterRoll = carRoll * InteriorRollStability;
			Basis counterBasis = new Basis(Vector3.Back, counterRoll);
			camBase = camBase * counterBasis;
		}

		// --- FOV ---
		float targetFov = Mathf.Lerp(InteriorBaseFov, InteriorMaxFov, speedT);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;

		// --- Shake (reduced — bumps come through, wind doesn't overwhelm) ---
		ApplyCameraShake(ref worldPos, ref camBase, dt, InteriorShakeMultiplier);

		GlobalPosition = worldPos;
		GlobalBasis = camBase;
	}

	// --- Cockpit (exterior, hood cam) ---

	private void UpdateCockpit(float dt)
	{
		if (_car == null) return;

		Vector3 carPos = GetCarPos();
		Basis b = GetRenderCarBasis();

		Vector3 localOffset = new Vector3(CockpitForward, CockpitHeight, CockpitSideways);
		GlobalPosition = carPos + b * localOffset;

		GlobalBasis = new Basis(b.Z, b.Y, -b.X);

		float speedMs = _car.GetVelocity().Length();
		float t = Mathf.Clamp(speedMs / FovSpeedRefMs, 0f, 1f);
		float targetFov = Mathf.Lerp(BaseFov, MaxFov, t);
		_currentFov = Mathf.Lerp(_currentFov, targetFov, SmoothAlpha(FovSmooth, dt));
		Fov = _currentFov;
	}

	// --- Trackside (fallback) ---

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

	// --- Orbit ---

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
}
