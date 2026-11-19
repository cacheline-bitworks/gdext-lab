using Godot;
using GDExtensionBindgen;

public partial class TracksideCamera : Camera3D, ICarCamera
{
    [Export] public float LookHeight = 1.0f;
    [Export] public float NearDist = 5f;     // car this close -> NearFov
    [Export] public float FarDist = 120f;    // car this far  -> FarFov
    [Export] public float NearFov = 90f;     // wide when close
    [Export] public float FarFov = 25f;      // telephoto when far

    private VehicleBody? _car;

    public void SetTarget(VehicleBody car) => _car = car;

    public override void _Process(double delta)
    {
        if (_car == null) return;

        Vector3 target = _car.GetPosition() + Vector3.Up * LookHeight;
        LookAt(target, Vector3.Up);

        float dist = GlobalPosition.DistanceTo(_car.GetPosition());
        float t = Mathf.Clamp((dist - NearDist) / Mathf.Max(0.001f, FarDist - NearDist), 0f, 1f);
        Fov = Mathf.Lerp(NearFov, FarFov, t);
    }
}