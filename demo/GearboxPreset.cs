using Godot;

[GlobalClass]
public partial class GearboxPreset : Resource
{
	[Export] public bool UseAdvancedDrivetrain = true;

	[Export] public float Gear1Ratio = 3.5f;
	[Export] public float Gear2Ratio = 2.1f;
	[Export] public float Gear3Ratio = 1.4f;
	[Export] public float Gear4Ratio = 1.0f;
	[Export] public float Gear5Ratio = 0.75f;
	[Export] public float Gear6Ratio = 0.6f;
	[Export] public float ReverseRatio = 3.5f;
	[Export] public float FinalDrive = 3.7f;
	[Export] public float DrivetrainEfficiency = 0.9f;
	[Export] public float DiffLock = 0f;
	[Export] public float EngineInertia = 0.25f;
	[Export] public float EngineRpmFilterTau = 0.15f;

	[ExportGroup("Shifting")]
	[Export] public int ShiftMode = 0; // 0=AUTO, 1=SEQ, 2=MAN
	[Export] public float UpShiftRpm = 6500f;
	[Export] public float DownShiftRpm = 3000f;
}