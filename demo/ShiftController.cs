using Godot;
using GDExtensionBindgen;

public abstract class ShiftController
{
    protected DrivetrainBase? _drivetrain;

    // Configuration
    public float ShiftDuration          = 0.3f;
    public float Cooldown               = 0.3f;
    public float ShiftThrottleMultiplier = 1.0f;
    public float ClutchMinimum          = 0.0f;
    public int   MaxGear                = 6;

    // State
    protected bool  _shifting = false;
    protected float _shift_timer = 0f;
    protected float _shift_total = 0f;
    protected int   _source_gear = 0;
    protected int   _target_gear = 0;
    protected float _cooldown_timer = 0f;

    public bool IsShifting => _shifting;
    public abstract string ModeName { get; }

    public void Bind(DrivetrainBase drivetrain)
    {
        _drivetrain = drivetrain;
        _shifting = false;
        _shift_timer = 0f;
        _cooldown_timer = 0f;
    }

    public abstract float Update(double delta, float player_throttle);
    public virtual void OnShiftUp() { }
    public virtual void OnShiftDown() { }

    // Shared shift lifecycle — subclasses call BeginShift, then AdvanceShift each frame.

    protected void BeginShift(int target_gear)
    {
        if (_drivetrain == null) return;
        if (_shifting) return;
        if (_cooldown_timer > 0f) return;

        int current = GetGear();
        target_gear = System.Math.Clamp(target_gear, 1, MaxGear);
        if (target_gear == current) return;

        _source_gear = current;
        _target_gear = target_gear;
        _shifting = true;
        _shift_total = ShiftDuration;
        _shift_timer = ShiftDuration;

        // Gear changes immediately — clutch drop is what produces the torque gap.
        _drivetrain.Call("set_gear", target_gear);
    }

    protected float AdvanceShift(double delta, float player_throttle)
    {
        if (_cooldown_timer > 0f)
            _cooldown_timer -= (float)delta;

        if (!_shifting)
            return player_throttle;

        _shift_timer -= (float)delta;

        if (_shift_timer <= 0f)
        {
            _shifting = false;
            _shift_timer = 0f;
            _cooldown_timer = Cooldown;
            _drivetrain?.Call("set_clutch", 1.0f);
            return player_throttle;
        }

        // V-shaped clutch curve: 1 → ClutchMinimum → 1
        float t = 1.0f - (_shift_timer / _shift_total);   // 0 → 1
        float clutch;
        if (t < 0.5f)
            clutch = 1.0f - (1.0f - ClutchMinimum) * (t * 2.0f);
        else
            clutch = ClutchMinimum + (1.0f - ClutchMinimum) * ((t - 0.5f) * 2.0f);

        _drivetrain?.Call("set_clutch", clutch);
        return player_throttle * ShiftThrottleMultiplier;
    }

    protected int   GetGear()      => _drivetrain == null ? 0 : (int)_drivetrain.Call("get_gear");
    protected float GetEngineRpm() => _drivetrain == null ? 0f : (float)_drivetrain.Call("get_engine_rpm");
}