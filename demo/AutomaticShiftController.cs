public sealed class AutomaticShiftController : ShiftController
{
    public float UpShiftRpm = 6500f;
    public float DownShiftRpm = 3000f;
    public float DownShiftBlipAmount = 0.15f;

    public static AutomaticShiftController Create() => new AutomaticShiftController
    {
        ShiftDuration = 0.08f,             // 80 ms — smooth
        Cooldown = 0.4f,                   // 400 ms — anti-hunting
        ShiftThrottleMultiplier = 1.0f,    // no throttle cut
        ClutchMinimum = 0.1f               // nearly full drop but smooth
    };

    public override string ModeName => "AUTOMATIC";

    public override float Update(double delta, float player_throttle)
    {
        float rpm  = GetEngineRpm();
        int   gear = GetGear();

        float throttle = AdvanceShift(delta, player_throttle);

        // Decide new shift (only when not already shifting and cooldown expired)
        if (!_shifting && _cooldown_timer <= 0f && gear >= 1)
        {
            if (rpm > UpShiftRpm && gear < MaxGear)
                BeginShift(gear + 1);
            else if (rpm < DownShiftRpm && gear > 1)
                BeginShift(gear - 1);
        }

        // Downshift blip — keeps turbo spooled and smooths transition
        if (_shifting && _target_gear < _source_gear)
            throttle = System.Math.Min(1.0f, throttle + DownShiftBlipAmount);

        return throttle;
    }
}