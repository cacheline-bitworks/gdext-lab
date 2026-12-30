using Godot;

[GlobalClass]
public partial class EnginePreset : Resource
{
	[Export] public bool UsePhenomenologicalEngine = true;

	[Export] public float EngineMaxTorque = 300f;
	[Export] public float EngineIdleRpm = 800f;
	[Export] public float EngineRedlineRpm = 8000f;
	[Export] public float EngineFrictionBase = 15f;
	[Export] public float EngineFrictionCoeff = 0.006f;
	[Export] public float EngineRedlineRecover = 7700f;

	[ExportGroup("Torque Curve")]
	[Export] public float TorquePeakRpm = 3680f;
	[Export] public float TorqueIdleMult = 0.7f;
	[Export] public float TorqueRedlineMult = 0.6f;

	[ExportGroup("Overrun Hysteresis")]
	[Export] public float OverrunEnterRpm = 1500f;
	[Export] public float OverrunExitRpm = 1200f;
}