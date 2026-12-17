public sealed class AutomaticShiftController : ShiftController
{
    public float UpShiftRpm = 6500f;
    public float DownShiftRpm = 3000f;
    public float DownShiftBlipAmount = 0.15f;

    public static AutomaticShiftController Create() => new AutomaticShiftController
    {
        ShiftDuration = 0.08f,
        Cooldown = 0.4f,
        ShiftThrottleMultiplier = 1.0f,
        ClutchMinimum = 0.1f
    };

    public override string ModeName => "AUTOMATIC";

    public override float Update(double delta, float player_throttle, float player_brake, float current_speed)
    {
        float rpm  = GetEngineRpm();
        int   gear = GetGear();

        float throttle = AdvanceShift(delta, player_throttle);

        if (!_shifting && _cooldown_timer <= 0f)
        {
            // Tighten threshold: 0.5 m/s was too loose — on a slope the car
            // could roll backward at 0.4 m/s while the player held brake in
            // 1st gear, and the auto-shifter would incorrectly shift to reverse.
            // 0.1 m/s = truly stopped. (Also drops the dead `> -0.5f` check —
            // current_speed is GetVelocity().Length(), always non-negative.)
            const float shiftStopThreshold = 0.1f;

            // 1. SHIFT TO REVERSE
            if (current_speed < shiftStopThreshold && player_brake > 0.5f && gear >= 0)
            {
                BeginShift(-1);
            }
            // 2. SHIFT TO DRIVE
            else if (gear == -1 && current_speed < shiftStopThreshold && player_throttle > 0.1f)
            {
                BeginShift(1);
            } 
            // 3. FORWARD AUTO-SHIFT
            else if (gear >= 1)
            {
                if (rpm > UpShiftRpm && gear < MaxGear)
                    BeginShift(gear + 1);
                else if (rpm < DownShiftRpm && gear > 1)
                    BeginShift(gear - 1);
            }
        }

        if (_shifting && _target_gear < _source_gear)
            throttle = System.Math.Min(1.0f, throttle + DownShiftBlipAmount);

        return throttle;
    }
}