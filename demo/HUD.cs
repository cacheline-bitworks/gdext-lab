using Godot;
using GDExtensionBindgen;

public partial class HUD : CanvasLayer
{
    private VehicleBody? _car;
    private Label _label;
    private int _tier = 0;

    public override void _Ready()
    {
        _label = new Label();
        _label.Position = new Vector2(20, 20);
        _label.AddThemeFontSizeOverride("font_size", 20);
        _label.AddThemeColorOverride("font_color", Colors.White);
        _label.AddThemeColorOverride("font_outline_color", Colors.Black);
        _label.AddThemeConstantOverride("outline_size", 4);
        AddChild(_label);
    }

    public void SetTarget(VehicleBody car, int tier)
    {
        _car = car;
        _tier = tier;
    }

    public override void _Process(double delta)
    {
        if (_car == null) return;

        float speedMs = _car.GetVelocity().Length();
        float speedKmh = speedMs * 3.6f;
        float throttle = _car.GetThrottle();
        float brake = _car.GetBrake();

        string slipInfo = "";
        if (_car.HasMethod("get_wheel_slip_ratio"))
        {
            float slipRL = (float)_car.Call("get_wheel_slip_ratio", 2);
            float slipRR = (float)_car.Call("get_wheel_slip_ratio", 3);
            slipInfo = $"\nRear slip  L={slipRL:F2}  R={slipRR:F2}";
        }

        // V4-only thermal readout. Safe no-op on other tiers / tire types.
        string tireInfo = "";
        if (_car.HasMethod("get_corner_tire"))
        {
            Variant tireVar = _car.Call("get_corner_tire", 0);
            GodotObject? tireObj = tireVar.AsGodotObject();
            if (tireObj != null && tireObj.HasMethod("get_temperature"))
            {
                float temp = (float)tireObj.Call("get_temperature");
                float grip = (float)tireObj.Call("get_grip_multiplier");
                float ambient = (float)tireObj.Call("get_ambient_temperature");
                tireInfo = $"\nTire  {temp:F0}°C  (ambient {ambient:F0}°C)  grip ×{grip:F2}";
            }
        }

        _label.Text =
            $"TIER {_tier}\n" +
            $"Speed {speedKmh:F0} km/h   ({speedMs:F1} m/s)\n" +
            $"Throttle {throttle:F2}    Brake {brake:F2}" +
            slipInfo + tireInfo;
    }
}