public sealed class PlayerShiftController : ShiftController
{
    private readonly string _mode_name;
    private PlayerShiftController(string mode_name) { _mode_name = mode_name; }
    public override string ModeName => _mode_name;

    public static PlayerShiftController CreateSequential()
    {
        return new PlayerShiftController("SEQUENTIAL")
        {
            ShiftDuration = 0.05f,
            Cooldown = 0.1f,
            ShiftThrottleMultiplier = 1.0f,
            ClutchMinimum = 0.4f
        };
    }

    public static PlayerShiftController CreateManual()
    {
        return new PlayerShiftController("MANUAL")
        {
            ShiftDuration = 0.3f,
            Cooldown = 0.3f,
            ShiftThrottleMultiplier = 0.0f,
            ClutchMinimum = 0.0f
        };
    }

    public override float Update(double delta, float player_throttle, float player_brake, float current_speed)
        => AdvanceShift(delta, player_throttle);

    public override void OnShiftUp()   => BeginShift(GetGear() + 1);
    public override void OnShiftDown() => BeginShift(GetGear() - 1);
}
