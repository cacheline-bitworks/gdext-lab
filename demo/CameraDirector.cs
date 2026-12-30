using System.Collections.Generic;
using Godot;
using GDExtensionBindgen;

public partial class CameraDirector : Node
{
	[ExportGroup("Director")]
	[Export] public Node? CamerasRoot;
	[Export] public float MinHoldTime = 0.8f;
	[Export] public float HysteresisBonus = 12.0f;
	[Export] public bool Enabled = false;

	private readonly List<TracksideCamera> _cameras = new();
	private TracksideCamera? _current;
	private VehicleBody? _car;
	private CarVisual? _rig;
	private float _holdTimer = 0.0f;

	public override void _Ready()
	{
		ProcessPriority = 20; // after CameraFollow (10)
		CollectCameras();
	}

	public void CollectCameras()
	{
		_cameras.Clear();
		Node root = (CamerasRoot != null && GodotObject.IsInstanceValid(CamerasRoot))
			? CamerasRoot
			: GetTree().Root;
		ScanRecursive(root);
	}

	private void ScanRecursive(Node node)
	{
		if (node is TracksideCamera tc && !_cameras.Contains(tc))
			_cameras.Add(tc);
		foreach (Node child in node.GetChildren())
			ScanRecursive(child);
	}

	public bool HasCameras()
	{
		// Re-collect if the cache is empty OR any entry was freed (level
		// unload, scene swap). Without the validity check, a freed-camera
		// cache keeps the count > 0 — CameraFollow cedes Trackside control
		// to Director, Director skips all freed entries, blank camera.
		if (_cameras.Count == 0)
		{
			CollectCameras();
		}
		else
		{
			bool anyInvalid = false;
			foreach (var c in _cameras)
			{
				if (c == null || !GodotObject.IsInstanceValid(c)) { anyInvalid = true; break; }
			}
			if (anyInvalid) CollectCameras();
		}

		foreach (var c in _cameras)
			if (c != null && GodotObject.IsInstanceValid(c)) return true;
		return false;
	}

	public void SetTarget(VehicleBody? car, CarVisual? rig)
	{
		_car = car;
		_rig = rig;
	}

	private Vector3 GetCarPos()
	{
		if (_rig != null && GodotObject.IsInstanceValid(_rig) && _rig.HasRenderPose)
			return _rig.RenderPosition;
		return _car != null ? _car.GetPosition() : Vector3.Zero;
	}

	public override void _Process(double delta)
	{
		if (!Enabled) return;
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;
		if (_cameras.Count == 0) CollectCameras();
		if (_cameras.Count == 0) return;

		float dt = (float)delta;
		Vector3 carPos = GetCarPos();
		Vector3 carVel = _car.GetVelocity();

		_holdTimer -= dt;

		TracksideCamera? best = null;
		float bestScore = float.PositiveInfinity;

		foreach (var cam in _cameras)
		{
			if (cam == null || !GodotObject.IsInstanceValid(cam)) continue;
			float score = cam.EvaluateScore(carPos);
			if (float.IsInfinity(score)) continue;

			if (cam == _current)
				score -= HysteresisBonus;

			if (score < bestScore)
			{
				bestScore = score;
				best = cam;
			}
		}

		// Fallback if car left all TriggerRadii: pick nearest camera so
		// Trackside mode never goes blank.
		if (best == null)
		{
			float nearestDist = float.PositiveInfinity;
			foreach (var cam in _cameras)
			{
				if (cam == null || !GodotObject.IsInstanceValid(cam)) continue;
				float d = cam.GlobalPosition.DistanceTo(carPos);
				if (d < nearestDist)
				{
					nearestDist = d;
					best = cam;
				}
			}
		}

		if (best != null && best != _current && (_holdTimer <= 0f || _current == null))
		{
			// ?.OnDeactivated() would throw ObjectDisposedException on a
			// freed-but-referenced Godot Node — `?.` only guards null, not
			// validity. Use the same IsInstanceValid pattern as everywhere
			// else in this file.
			if (_current != null && GodotObject.IsInstanceValid(_current))
				_current.OnDeactivated();
			_current = best;
			_current.OnActivated(carPos);
			_holdTimer = MinHoldTime;
		}

		if (_current != null && GodotObject.IsInstanceValid(_current))
		{
			if (!_current.Current)
				_current.MakeCurrent();
			_current.UpdateCamera(carPos, carVel, dt);
		}
	}
}