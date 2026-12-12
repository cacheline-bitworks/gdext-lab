using Godot;
using GDExtensionBindgen;

public partial class HUD : CanvasLayer
{
    private VehicleBody? _car;
    private RichTextLabel _label;
    private int _tier = 0;
    private string _shiftMode = "";
    public void SetShiftMode(string mode) { _shiftMode = mode; }
    private float _upShiftRpm   = 6500f;
    private float _downShiftRpm = 3000f;
    private float _redlineRpm   = 8000f;
    private float _idleRpm      = 800f;

    // Hardcoded to match EnginePhenomenological::m_max_boost_bar default.
    private const float MAX_BOOST_BAR = 1.5f;

    // Cached drivetrain detection — re-checked only when instance changes.
    private GodotObject? _cachedDrivetrain = null;
    private bool _cachedHasGears = false;
    private string _driveLayoutStr = "?";

    public override void _Ready()
    {
        _label = new RichTextLabel();
        _label.Position = new Vector2(20, 20);
        _label.CustomMinimumSize = new Vector2(680, 400);
        _label.BbcodeEnabled = true;
        _label.FitContent = true;
        _label.ScrollActive = false;
        _label.AddThemeFontSizeOverride("normal_font_size", 18);
        _label.AddThemeFontSizeOverride("bold_font_size", 20);
        _label.AddThemeColorOverride("font_outline_color", Colors.Black);
        _label.AddThemeConstantOverride("outline_size", 4);
        AddChild(_label);
    }

    public void SetTarget(VehicleBody car, int tier,
                          float upShiftRpm = 6500f,
                          float downShiftRpm = 3000f)
    {
        _car = car;
        _tier = tier;
        _upShiftRpm   = upShiftRpm;
        _downShiftRpm = downShiftRpm;
        _cachedDrivetrain = null;
        _cachedHasGears = false;
    }

    public override void _Process(double delta)
    {
        if (_car == null) return;

        float speedMs  = _car.GetVelocity().Length();
        float speedKmh = speedMs * 3.6f;
        float speedMph = speedKmh * 0.621371f;
        float throttle = _car.GetThrottle();
        float brake    = _car.GetBrake();
        float steer    = _car.GetSteer();

        // --- Drive layout ---
        _driveLayoutStr = _car.GetDriveLayout() switch
        {
            0 => "AWD",
            1 => "RWD",
            2 => "FWD",
            _ => "?"
        };

        // --- Slip (per-wheel on 4-wheel tiers, per-axle on bicycles) ---
        string slipInfo = "";
        if (_car.HasMethod("get_wheel_slip_ratio"))
        {
            if (_tier >= 3)
            {
                float fl = (float)_car.Call("get_wheel_slip_ratio", 0);
                float fr = (float)_car.Call("get_wheel_slip_ratio", 1);
                float rl = (float)_car.Call("get_wheel_slip_ratio", 2);
                float rr = (float)_car.Call("get_wheel_slip_ratio", 3);
                slipInfo = $"\n[color=gray]Slip[/color]  " +
                           $"FL {fl:+0.00;-0.00}  FR {fr:+0.00;-0.00}  " +
                           $"RL {rl:+0.00;-0.00}  RR {rr:+0.00;-0.00}";
            }
            else
            {
                float f = (float)_car.Call("get_wheel_slip_ratio", 0);
                float r = (float)_car.Call("get_wheel_slip_ratio", 1);
                slipInfo = $"\n[color=gray]Slip[/color]  " +
                           $"Front {f:+0.00;-0.00}  Rear {r:+0.00;-0.00}";
            }
        }

        // --- Tire temp (V4 only) ---
        string tireInfo = "";
        if (_car.HasMethod("get_corner_tire"))
        {
            Variant tireVar = _car.Call("get_corner_tire", 0);
            GodotObject? tireObj = tireVar.AsGodotObject();
            if (tireObj != null && tireObj.HasMethod("get_temperature"))
            {
                float temp    = (float)tireObj.Call("get_temperature");
                float grip    = (float)tireObj.Call("get_grip_multiplier");
                float ambient = (float)tireObj.Call("get_ambient_temperature");
                string tempColor = temp < 70f  ? "cyan"
                                 : temp < 110f ? "lime"
                                 : temp < 140f ? "orange"
                                 : "red";
                tireInfo = $"\n[color=gray]Tire[/color]  [color={tempColor}]{temp:F0}°C[/color]  " +
                           $"[color=gray](ambient {ambient:F0}°C)[/color]  " +
                           $"grip [color=yellow]×{grip:F2}[/color]";
            }
        }

        // --- Drivetrain ---
        string drivetrainInfo = BuildDrivetrainInfo();

        // --- Title bar ---
        string modeStr = _cachedHasGears
            ? "[color=orange][b]ADV[/b][/color]"
            : "[color=gray]SIMPLE[/color]";
        string title = $"[b][color=cyan]TIER {_tier}[/color][/b]  " +
                       $"[color=lightgreen]{_driveLayoutStr}[/color]  {modeStr}";

        // --- Speed + inputs ---
        string speedLine = $"[b]Speed[/b]  {speedKmh:F0} km/h   " +
                           $"[color=gray]({speedMs:F1} m/s · {speedMph:F0} mph)[/color]";
        string inputLine = $"[b]Thr[/b] {throttle:F2}   " +
                           $"[b]Brk[/b] {brake:F2}   " +
                           $"[b]Steer[/b] {steer:+0.00;-0.00}";

        // --- Physics Telemetry ---
        string freqStr = "?";
        string dtStr = "?";
        if (_car.HasMethod("get_current_frequency"))
            freqStr = $"{(float)_car.Call("get_current_frequency"):F1} Hz";
        if (_car.HasMethod("get_physics_dt"))
            dtStr = $"{(float)_car.Call("get_physics_dt"):F3}s";

        string telemetryLine = $"\n[color=gray]Physics:[/color] {freqStr}  [color=gray]| dt:[/color] {dtStr}";

        // --- Keyboard hints ---
        string keyHint = _cachedHasGears
            ? "\n[color=gray]Controls:[/color]  " +
              "[b][[/b] downshift  [b]][/b] upshift  [b]M[/b] shift mode  " +
              "[b]T[/b] TCS  [b]A[/b] ABS  [b]Y[/b] Diff  [b]R[/b] respawn  [b]1-5[/b] tier"
            : "\n[color=gray]Controls:[/color]  " +
              "[b]T[/b] TCS  [b]A[/b] ABS  [b]R[/b] respawn  [b]1-5[/b] swap tier";

        _label.Text =
            $"{title}\n{speedLine}\n{inputLine}{slipInfo}{tireInfo}\n" +
            $"{drivetrainInfo}{telemetryLine}{keyHint}";
    }

    // --- Drivetrain panel ---
    private string BuildDrivetrainInfo()
    {
        if (!_car.HasMethod("get_drivetrain")) return "";
        Variant dtVar = _car.Call("get_drivetrain");
        GodotObject? dtObj = dtVar.AsGodotObject();
        if (dtObj == null) return "";

        // Re-detect type only when the instance changes.
        if (dtObj != _cachedDrivetrain)
        {
            _cachedDrivetrain = dtObj;
            if (dtObj.HasMethod("has_gearbox"))
                _cachedHasGears = (bool)dtObj.Call("has_gearbox");
            else
                _cachedHasGears = dtObj.HasMethod("get_forward_ratio");
        }

        float rpm  = (float)dtObj.Call("get_engine_rpm");
        float load = (float)dtObj.Call("get_engine_load");
        int   gear = (int)dtObj.Call("get_gear");

        float boost = dtObj.HasMethod("get_turbo_pressure")
            ? (float)dtObj.Call("get_turbo_pressure")
            : 0f;

        int stateInt = dtObj.HasMethod("get_engine_state")
            ? (int)dtObj.Call("get_engine_state")
            : 1;

        // --- ELECTRONICS (ABS / TCS / DIFF) ---
        bool abs = _car.HasMethod("get_abs_enabled") ? (bool)_car.Call("get_abs_enabled") : false;
        bool tcs = _car.HasMethod("get_tcs_enabled") ? (bool)_car.Call("get_tcs_enabled") : false;
        float diff_lock = dtObj.HasMethod("get_diff_lock") ? (float)dtObj.Call("get_diff_lock") : 0.0f;

        string absStr = abs ? "[color=lime]ABS ON[/color]" : "[color=red]ABS OFF[/color]";
        string tcsStr = tcs ? "[color=lime]TCS ON[/color]" : "[color=red]TCS OFF[/color]";
        string diffStr = diff_lock > 0.5f ? "[color=orange]DIFF LOCK[/color]" : "[color=cyan]DIFF OPEN[/color]";

        string electronics = $"\nAssists: {absStr} | {tcsStr} | {diffStr}";

        if (!_cachedHasGears)
        {
            return $"\n[color=gray]───── DRIVETRAIN (no gearbox) ─────[/color]\n" +
                   $"[color=gray]Fake RPM ≈ {rpm:F0}[/color]" + electronics;
        }

        // Gear label + color
        string gearLabel;
        string gearColor;
        if (gear < 0)       { gearLabel = "R";            gearColor = "orange"; }
        else if (gear == 0) { gearLabel = "N";            gearColor = "gray";   }
        else                { gearLabel = gear.ToString(); gearColor = "white";  }

        string bar      = BuildRpmBar(rpm);
        string hint     = BuildShiftHint(rpm, gear, _shiftMode);
        string loadBar  = BuildLoadBar(load);
        string boostBar = BuildBoostBar(boost);
        string stateLabel = StateLabel(stateInt);
        string stateColor = StateColor(stateInt);

        return $"\n[color=gray]───── GEARBOX ─────[/color]\n" +
               $"[font_size=28][b][color={gearColor}]GEAR {gearLabel}[/color][/b][/font_size]  " +
               $"{bar}  [b]{rpm:F0}[/b] RPM  " +
               $"[color=gray]·[/color] [color={stateColor}][b]{stateLabel}[/b][/color]\n" +
               $"Load  {loadBar} {load:P0}{hint}\n" +
               $"Boost {boostBar} {boost:F2} / {MAX_BOOST_BAR:F2} bar" +
               electronics;
    }

    // 20-char RPM bar, colored by zone.
    private string BuildRpmBar(float rpm)
    {
        const int width = 20;
        float t = Mathf.Clamp((rpm - _idleRpm) / (_redlineRpm - _idleRpm), 0f, 1f);
        int filled = Mathf.RoundToInt(t * width);
        if (filled < 0) filled = 0;
        if (filled > width) filled = width;

        string fillColor;
        if (rpm >= _redlineRpm)                            fillColor = "red";
        else if (rpm >= _upShiftRpm)                       fillColor = "yellow";
        else if (rpm <= _downShiftRpm && rpm > _idleRpm)   fillColor = "deepskyblue";
        else                                               fillColor = "lime";

        string filledStr = new string('█', filled);
        string emptyStr  = new string('─', width - filled);
        return $"[color={fillColor}]{filledStr}[/color][color=darkgray]{emptyStr}[/color]";
    }

    // 10-char load bar.
    private string BuildLoadBar(float load)
    {
        const int width = 10;
        load = Mathf.Clamp(load, 0f, 1f);
        int filled = Mathf.RoundToInt(load * width);
        string fillColor = load > 0.9f ? "red"
                         : load > 0.6f ? "orange"
                         : "lime";
        return $"[color={fillColor}]{new string('▮', filled)}[/color]" +
               $"[color=darkgray]{new string('▯', width - filled)}[/color]";
    }

    private string BuildShiftHint(float rpm, int gear, string mode)
    {
        if (gear < 1) return "";
        string prefix = mode switch
        {
            "AUTOMATIC"  => "[gray]AUTO[/gray] ",
            "SEQUENTIAL" => "[cyan]SEQ[/cyan] ",
            "MANUAL"     => "[orange]MAN[/orange] ",
            _ => ""
        };
        if (rpm >= _redlineRpm)
            return $"  {prefix}[color=red][b]!!! REDLINE !!![/b][/color]";
        if (rpm >= _upShiftRpm && gear < 6)
            return $"  {prefix}[color=yellow][b]▲ SHIFT UP (])[/b][/color]";
        if (rpm <= _downShiftRpm && gear > 1)
            return $"  {prefix}[color=deepskyblue][b]▼ SHIFT DOWN ([)[/b][/color]";
        return "";
    }

    // 10-char boost bar.
    private string BuildBoostBar(float boost)
    {
        const int width = 10;
        float t = Mathf.Clamp(boost / MAX_BOOST_BAR, 0f, 1f);
        int filled = Mathf.RoundToInt(t * width);

        string color;
        if (boost < 0.05f)  color = "darkgray";   // NA / not spooled
        else if (t < 0.5f)  color = "cyan";       // spooling
        else if (t < 0.9f)  color = "lime";       // building
        else                color = "orange";     // near max

        return $"[color={color}]{new string('▮', filled)}[/color]" +
               $"[color=darkgray]{new string('▯', width - filled)}[/color]";
    }

    // Int values match EngineState: 0=Idle, 1=Running, 2=OverrunCut, 3=RevLimitCut, 4=Bogging
    private string StateLabel(int state) => state switch
    {
        0 => "Idle",
        1 => "Running",
        2 => "Overrun",
        3 => "RevLimit",
        4 => "Bogging",
        _ => "?"
    };

    private string StateColor(int state) => state switch
    {
        0 => "darkgray",
        1 => "lime",
        2 => "cyan",
        3 => "red",
        4 => "orange",
        _ => "white"
    };
}