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
            // 1. SHIFT TO REVERSE
            // If we are stopped and holding the Brake (S), shift into Reverse.
            if (current_speed < 0.5f && current_speed > -0.5f && player_brake > 0.5f && gear >= 0)
            {
                BeginShift(-1);
            }
            // 2. SHIFT TO DRIVE
            // If we are stopped in Reverse and hold Throttle (W), shift into 1st.
            else if (gear == -1 && current_speed < 0.5f && current_speed > -0.5f && player_throttle > 0.1f)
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