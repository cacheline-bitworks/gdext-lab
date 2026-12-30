using Godot;

[GlobalClass]
public partial class SuspensionPreset : Resource
{
	// Values are N/m at the 800 kg reference — runtime scales by (Mass / 800).
	[Export] public float SpringRateFront = 35000f;
	[Export] public float SpringRateRear = 35000f;
	[Export] public float DamperBumpFront = 4500f;
	[Export] public float DamperReboundFront = 6000f;
	[Export] public float DamperBumpRear = 4500f;
	[Export] public float DamperReboundRear = 6000f;
}