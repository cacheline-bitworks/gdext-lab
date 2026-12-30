using Godot;

[GlobalClass]
public partial class ChassisPreset : Resource
{
	[Export] public string DisplayName = "Chassis";
	// 1=T1 (bicycle), 2=T2a (2-axle raycast), 3=T2b (4-wheel), 4=T2c (6-DOF), 5=T3
	// Out-of-range falls through to T2c body in CreateBodyFromTier — validate to catch.
	[Export] public int Tier = 4;
	[Export] public float Mass = 500f;

	[ExportGroup("Mount Layout (physics frame: X fwd, Y up, Z right; CG origin)")]
	[Export] public float WheelBase = 2.62f;
	[Export] public float TrackWidth = 1.56f;
	// Pivot height relative to CG (negative = below CG). MountY = RideHeight + SuspensionTravel.
	[Export] public float RideHeight = -0.35f;
	[Export] public float SuspensionTravel = 0.3f;
	[Export] public float CgOffsetX = 0f;

	[ExportGroup("Chassis Collision Box")]
	[Export] public Vector3 BoxHalfExtents = new Vector3(1.4f, 0.35f, 0.8f);
	// BoxOffset.Y = -0.04 gives box bottom = -0.04 - 0.35 = -0.39, which equals
	// RideHeight + SuspensionTravel - WheelRadius (max-compression wheel bottom).
	// The validator enforces |diff| <= 0.04. Previous default 0.1 gave bottom = -0.25,
	// 14 cm above the wheel bottom — belly landings sank 14 cm before the box caught.
	[Export] public Vector3 BoxOffset = new Vector3(0f, -0.04f, 0f);

	[ExportGroup("Body Feel")]
	[Export] public float BodyCgHeight = 0f;
	[Export] public float PitchFeel = 1f;
	[Export] public float RollFeel = 1f;
}