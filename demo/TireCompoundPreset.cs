using Godot;

[GlobalClass]
public partial class TireCompoundPreset : Resource
{
	[Export] public float Friction = 1.8f;
	[Export] public float InitialTireTemp = 90f;
}