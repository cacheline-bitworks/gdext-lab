using Godot;
using GDExtensionBindgen;

public partial class TracksideCamera : Camera3D
{
	[ExportGroup("Performance")]
	[Export] public float CameraFar = 600.0f;

	[ExportGroup("Trackside Behavior")]
	[Export] public float TriggerRadius = 85.0f;

	public override void _Ready()
	{
		if (CameraFar > 0.0f) Far = CameraFar;
	}
	[Export] public float PriorityBonus = 0.0f; // lower = preferred
	[Export] public float LookHeight = 0.8f;
	[Export] public float LookAheadTime = 0.06f;
	[Export] public float MaxLookAhead = 1.5f;

	[ExportGroup("Dynamic FOV")]
	[Export] public float NearDistance = 8.0f;
	[Export] public float FarDistance = 120.0f;
	[Export] public float NearFov = 85.0f;
	[Export] public float FarFov = 25.0f;
	[Export] public float FovSmooth = 4.0f;

	private float _currentFov = 60.0f;
	private bool _fovInitialized = false;

	public float EvaluateScore(Vector3 carPos)
	{
		float dist = GlobalPosition.DistanceTo(carPos);
		if (dist > TriggerRadius) return float.PositiveInfinity;
		return dist + PriorityBonus;
	}

	public void OnActivated(Vector3 carPos)
	{
		_fovInitialized = false;
		UpdateCamera(carPos, Vector3.Zero, 0.016f, true);
		MakeCurrent();
	}

	public void OnDeactivated()
	{
	}

	public void UpdateCamera(Vector3 carPos, Vector3 carVel, float dt, bool instantFov = false)
	{
		Vector3 lookTarget = carPos + Vector3.Up * LookHeight;

		Vector3 ahead = carVel * LookAheadTime;
		if (ahead.Length() > MaxLookAhead)
			ahead = ahead.Normalized() * MaxLookAhead;
		lookTarget += ahead;

		LookAt(lookTarget, Vector3.Up);

		float dist = GlobalPosition.DistanceTo(carPos);
		float t = Mathf.Clamp((dist - NearDistance) / Mathf.Max(0.001f, FarDistance - NearDistance), 0f, 1f);
		float targetFov = Mathf.Lerp(NearFov, FarFov, t);

		if (!_fovInitialized || instantFov)
		{
			_currentFov = targetFov;
			_fovInitialized = true;
		}
		else
		{
			float alpha = 1f - Mathf.Exp(-FovSmooth * dt);
			_currentFov = Mathf.Lerp(_currentFov, targetFov, alpha);
		}
		Fov = _currentFov;
	}
}