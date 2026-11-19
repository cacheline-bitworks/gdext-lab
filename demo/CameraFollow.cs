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
	[Export] public float LerpSpeed = 4.0f;

	[ExportGroup("Broadcast Handoff")]
	// When Mode == Trackside and Director has cameras loaded, we yield —
	// the director cuts between dedicated trackside cameras. If Director
	// is null or empty, Trackside falls back to the standalone pan-zoom.
	[Export] public CameraDirector? Director;

	[ExportGroup("Chase")]
	[Export] public float Distance = 8.0f;
	[Export] public float Height = 3.0f;

	[ExportGroup("Speed FOV (Chase + Cockpit)")]
	[Export] public float BaseFov = 70.0f;
	[Export] public float MaxFov = 90.0f;
	[Export] public float FovSpeedRefMs = 80.0f;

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

	[ExportGroup("Cockpit")]
	[Export] public float CockpitForward  = 0.5f;
	[Export] public float CockpitHeight   = 0.9f;
	[Export] public float CockpitSideways = 0f;

	private VehicleBody? _car;
	private Vector3 _spawnPosition;
	private bool _spawnCaptured;
	private float _orbitAngle;

	public void SetTarget(VehicleBody car)
	{
		if (!_spawnCaptured) { _spawnPosition = GlobalPosition; _spawnCaptured = true; }
		_car = car;
		if (_car != null) {
			GlobalPosition = ComputeChasePosition();
			LookAt(_car.GetPosition() + Vector3.Up * LookHeight, Vector3.Up);
			Fov = BaseFov;
		}
	}

	public override void _UnhandledInput(InputEvent e)
	{
		if (e is InputEventKey k && k.Pressed && !k.Echo && k.Keycode == CycleModeKey) {
			int count = System.Enum.GetValues<CameraMode>().Length;
			Mode = (CameraMode)(((int)Mode + 1) % count);
			GD.Print($"[CameraFollow] mode -> {Mode}");
		}
	}

	public override void _Process(double delta)
	{
		if (_car == null) return;
		float dt = (float)delta;

		// --- Handoff to Director ---
		// In Trackside mode, if the director is wired up and has cameras
		// loaded, it takes over rendering. We go inert — no position updates,
		// no MakeCurrent — and Director.Enabled gets flipped on so its
		// _Process starts cutting.
		bool handingOff = Mode == CameraMode.Trackside
						  && Director != null
						  && GodotObject.IsInstanceValid(Director)
						  && Director.HasCameras();

		if (Director != null && GodotObject.IsInstanceValid(Director))
			Director.Enabled = handingOff;

		if (handingOff) return;

		// Reclaim Current if the director released us (or nobody owns it).
		if (!Current) MakeCurrent();

		switch (Mode) {
			case CameraMode.Chase:     UpdateChase(dt);     break;
			case CameraMode.Trackside: UpdateTrackside(dt); break; // fallback when Director null/empty
			case CameraMode.Orbit:     UpdateOrbit(dt);     break;
			case CameraMode.Cockpit:   UpdateCockpit(dt);   break;
		}
	}

	private Vector3 ComputeChasePosition()
	{
		float yaw = (float)_car!.Call("get_yaw");
		Vector3 carPos = _car.GetPosition();
		Vector3 forward = new Vector3(Mathf.Cos(yaw), 0, -Mathf.Sin(yaw));
		return carPos - (forward * Distance) + (Vector3.Up * Height);
	}

	private void UpdateChase(float dt)
	{
		GlobalPosition = GlobalPosition.Lerp(ComputeChasePosition(), LerpSpeed * dt);
		LookAt(_car!.GetPosition() + Vector3.Up * LookHeight, Vector3.Up);

		float speedMs = _car.GetVelocity().Length();
		float t = Mathf.Clamp(speedMs / FovSpeedRefMs, 0f, 1f);
		Fov = Mathf.Lerp(BaseFov, MaxFov, t);
	}

	private void UpdateTrackside(float dt)
	{
		Vector3 carPos = _car!.GetPosition();
		Vector3 anchor = (TracksidePosition != Vector3.Zero) ? TracksidePosition : _spawnPosition;
		GlobalPosition = anchor;
		LookAt(carPos + Vector3.Up * LookHeight, Vector3.Up);

		float dist = anchor.DistanceTo(carPos);
		float t = Mathf.Clamp(
			(dist - TracksideNearDistance) / Mathf.Max(0.001f, TracksideFarDistance - TracksideNearDistance),
			0f, 1f);
		Fov = Mathf.Lerp(TracksideNearFov, TracksideFarFov, t);
	}

	private void UpdateOrbit(float dt)
	{
		_orbitAngle += Mathf.DegToRad(OrbitSpeedDeg) * dt;
		if (_orbitAngle > Mathf.Tau) _orbitAngle -= Mathf.Tau;

		Vector3 carPos = _car!.GetPosition();
		Vector3 target = carPos
			+ new Vector3(Mathf.Cos(_orbitAngle), 0, Mathf.Sin(_orbitAngle)) * OrbitRadius
			+ Vector3.Up * OrbitHeight;

		GlobalPosition = GlobalPosition.Lerp(target, LerpSpeed * dt);
		LookAt(carPos + Vector3.Up * LookHeight, Vector3.Up);
		Fov = BaseFov;
	}

	private Basis GetCarBasis()
	{
		if (_car!.HasMethod("get_orientation"))
			return new Basis((Quaternion)_car.Call("get_orientation"));
		float yaw = (float)_car.Call("get_yaw");
		return new Basis(Vector3.Up, yaw);
	}

	private void UpdateCockpit(float dt)
	{
		Vector3 carPos = _car!.GetPosition();
		Basis b = GetCarBasis();

		Vector3 localOffset = new Vector3(CockpitForward, CockpitHeight, CockpitSideways);
		Vector3 localLook   = new Vector3(CockpitForward + 10f, CockpitHeight, CockpitSideways);

		GlobalPosition = carPos + b * localOffset;
		LookAt(carPos + b * localLook, b.Y);

		float speedMs = _car.GetVelocity().Length();
		float t = Mathf.Clamp(speedMs / FovSpeedRefMs, 0f, 1f);
		Fov = Mathf.Lerp(BaseFov, MaxFov, t);
	}
}
