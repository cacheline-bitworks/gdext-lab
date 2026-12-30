#if TOOLS
using Godot;

// Editor-runnable migration script. The actual migration logic lives in
// CarConfigMigrator (shared with SimulationManager._Ready which runs it
// at runtime). Without the [Tool] attribute below, this EditorScript is
// not instantiated as a tool in the editor — File > Run / Ctrl+Shift+X
// does nothing. Godot's docs note "Extending scripts need to have tool
// mode enabled" (GDScript @tool, C# [Tool]).
[Tool]
public partial class MigrateCarConfigs : EditorScript
{
	public override void _Run()
	{
		CarConfigMigrator.Run();
	}
}
#endif