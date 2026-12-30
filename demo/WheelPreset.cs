using Godot;

[GlobalClass]
public partial class WheelPreset : Resource
{
	[Export] public float WheelRadius = 0.34f;
	[Export] public float WheelScale = 1f;

	[ExportGroup("Wheel Mesh Euler Fix (degrees)")]
	[Export] public Vector3 FL_WheelMeshEulerDeg = new Vector3(90, 180, 0);
	[Export] public Vector3 FR_WheelMeshEulerDeg = new Vector3(90, 0, 0);
	[Export] public Vector3 RL_WheelMeshEulerDeg = new Vector3(90, 180, 0);
	[Export] public Vector3 RR_WheelMeshEulerDeg = new Vector3(90, 0, 0);
}