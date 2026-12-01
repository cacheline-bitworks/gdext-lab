public sealed class PlayerShiftController : ShiftController
{
    private readonly string _mode_name;
    private PlayerShiftController(string mode_name) { _mode_name = mode_name; }
    public override string ModeName => _mode_name;

    public static PlayerShiftController CreateSequential()
    {
        var c = new PlayerShiftController("SEQUENTIAL")
        {
            ShiftDuration = 0.05f,             // 50 ms — dog engagement, very fast
            Cooldown = 0.1f,
            ShiftThrottleMultiplier = 1.0f,    // no throttle cut — driver stays on it
            ClutchMinimum = 0.4f               // partial drop — barely interrupts torque
        };
        return c;
    }

    public static PlayerShiftController CreateManual()
    {
        var c = new PlayerShiftController("MANUAL")
        {
            ShiftDuration = 0.3f,              // 300 ms — driver lifts foot, shifts, reapplies
            Cooldown = 0.3f,
            ShiftThrottleMultiplier = 0.0f,    // full lift — this is what kills boost
            ClutchMinimum = 0.0f               // fully open clutch
        };
        return c;
    }

    public override float Update(double delta, float player_throttle)
        => AdvanceShift(delta, player_throttle);

    public override void OnShiftUp()   => BeginShift(GetGear() + 1);
    public override void OnShiftDown() => BeginShift(GetGear() - 1);
}