using Godot;
using GDExtensionBindgen;
using System.Collections.Generic;

public enum CameraDirectorStrategy
{
    Nearest,   // closest camera to the car
    Approach,  // prefer cameras the car is heading toward — the classic "coming at you" shot
    SideView,  // prefer cameras perpendicular to velocity — clean side pans
}

public partial class CameraDirector : Node
{
    [Export] public bool Enabled = true;

    [ExportGroup("Camera Sources")]
    // Explicit paths take priority. Leave empty to auto-discover by group or children.
    [Export] public Godot.Collections.Array<NodePath> CameraPaths = new();

    [ExportGroup("Selection")]
    [Export] public CameraDirectorStrategy Strategy = CameraDirectorStrategy.Approach;
    [Export] public float MinDwellSeconds = 1.5f;   // don't switch faster than this
    [Export] public float HysteresisMargin = 0.15f; // how much "better" a new cam must be
    [Export] public float MaxSwitchDistance = 150f; // ignore cams the car has left behind

    [ExportGroup("Debug")]
    [Export] public bool DebugPrintSwitches = false;
    [Export] public Key CycleStrategyKey = Key.V;   // press V to cycle Nearest/Approach/SideView live
    [Export] public Key ToggleDirectorKey = Key.B;  // press B to enable/disable the director

    private readonly List<Camera3D> _cameras = new();
    private Camera3D? _current;
    private float _timeSinceSwitch;
    private VehicleBody? _car;
    public bool HasCameras() => _cameras.Count > 0;

    public void SetTarget(VehicleBody car)
    {
        _car = car;
        foreach (var cam in _cameras)
            if (cam is ICarCamera ic) ic.SetTarget(car);
        if (_current != null && GodotObject.IsInstanceValid(_current)) _current.MakeCurrent();
    }

    public override void _Ready()
    {
        DiscoverCameras();
        if (_cameras.Count == 0)
            GD.PushWarning("CameraDirector: no cameras found (attach TracksideCamera/CameraFollow and add to group 'trackside_camera', or set CameraPaths)");
        else
            GD.Print($"[CameraDirector] managing {_cameras.Count} cameras, strategy={Strategy}");
    }

    private void DiscoverCameras()
    {
        // 1. Explicit paths first
        foreach (var path in CameraPaths)
        {
            if (string.IsNullOrEmpty(path)) continue;
            var node = GetNodeOrNull(path);
            if (node is Camera3D cam && cam is ICarCamera)
                _cameras.Add(cam);
            else
                GD.PushWarning($"CameraDirector: path '{path}' is not a Camera3D implementing ICarCamera");
        }

        // 2. Group scan
        if (_cameras.Count == 0)
            foreach (var node in GetTree().GetNodesInGroup("trackside_camera"))
                if (node is Camera3D cam && cam is ICarCamera && !_cameras.Contains(cam))
                    _cameras.Add(cam);

        // 3. Direct children fallback
        if (_cameras.Count == 0)
            foreach (var child in GetChildren())
                if (child is Camera3D cam && child is ICarCamera)
                    _cameras.Add(cam);
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey k || !k.Pressed || k.Echo) return;

        if (k.Keycode == CycleStrategyKey)
        {
            int count = System.Enum.GetValues<CameraDirectorStrategy>().Length;
            Strategy = (CameraDirectorStrategy)(((int)Strategy + 1) % count);
            GD.Print($"[CameraDirector] strategy -> {Strategy}");
        }
        else if (k.Keycode == ToggleDirectorKey)
        {
            Enabled = !Enabled;
            GD.Print($"[CameraDirector] Enabled -> {Enabled}");
        }
    }

    public override void _Process(double delta)
    {
        if (!Enabled || _car == null || _cameras.Count == 0) return;
        _timeSinceSwitch += (float)delta;

        var best = PickBest();
        if (best == null) return;

        if (best != _current)
        {
            float bestScore = ScoreCamera(best);
            float currentScore = (_current != null && GodotObject.IsInstanceValid(_current))
                ? ScoreCamera(_current)
                : float.NegativeInfinity;

            if (_timeSinceSwitch >= MinDwellSeconds && bestScore > currentScore + HysteresisMargin)
            {
                if (DebugPrintSwitches)
                    GD.Print($"[CameraDirector] cut {_current?.Name ?? "none"} -> {best.Name} " +
                             $"(score {currentScore:F2} -> {bestScore:F2})");
                _current = best;
                _current.MakeCurrent();
                _timeSinceSwitch = 0f;
            }
        }
        else if (_current != null && !_current.Current)
        {
            // Someone else stole Current (e.g. another camera); reclaim it.
            _current.MakeCurrent();
        }
    }

    private Camera3D? PickBest()
    {
        Camera3D? best = null;
        float bestScore = float.NegativeInfinity;
        foreach (var cam in _cameras)
        {
            if (!GodotObject.IsInstanceValid(cam)) continue;
            float s = ScoreCamera(cam);
            if (s > bestScore) { bestScore = s; best = cam; }
        }
        return best;
    }

    // Higher = better. Range roughly [-2, 1]. Cameras beyond MaxSwitchDistance = -inf.
    private float ScoreCamera(Camera3D cam)
    {
        Vector3 carPos = _car!.GetPosition();
        Vector3 camPos = cam.GlobalPosition;
        float dist = camPos.DistanceTo(carPos);
        if (dist > MaxSwitchDistance) return float.NegativeInfinity;
        if (dist < 0.001f) return 0f;

        Vector3 toCam = (camPos - carPos).Normalized();
        Vector3 vel = _car.GetVelocity();
        float speed = vel.Length();
        bool moving = speed > 0.5f;

        float baseScore = 0f;
        switch (Strategy)
        {
            case CameraDirectorStrategy.Nearest:
                baseScore = 0f; // pure distance, handled by penalty below
                break;

            case CameraDirectorStrategy.Approach:
                // +1 = car driving straight at the camera (great front-3/4 shot)
                // -1 = car driving straight away
                baseScore = moving ? (vel / speed).Dot(toCam) : 0f;
                break;

            case CameraDirectorStrategy.SideView:
                // 1 = perpendicular to velocity (clean side pan), 0 = inline
                if (moving) baseScore = 1f - Mathf.Abs((vel / speed).Dot(toCam));
                break;
        }

        // Distance penalty in [-1, 0] so closer cameras win ties.
        float distPenalty = -Mathf.Clamp(dist / MaxSwitchDistance, 0f, 1f);

        // At low speed, fall back to nearest — otherwise the car idles and
        // Approach/SideView degenerate to 0 and the director oscillates.
        if (!moving) return distPenalty;

        return baseScore + distPenalty;
    }
}