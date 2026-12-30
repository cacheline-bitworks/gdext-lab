using Godot;

[GlobalClass]
public partial class TurboPreset : Resource
{
	[Export] public float TurboMaxRpm = 150000f;
	[Export] public float TurboMaxBoost = 2.5f;
	[Export] public float TurboTau = 1.0f;
	[Export] public float TurboBoostGain = 2.0f;
}