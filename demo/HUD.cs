using System;
using Godot;
using GDExtensionBindgen;

public partial class HUD : CanvasLayer
{
	private VehicleBody? _car;
	private int _tier = 0;
	private string _shiftMode = "";

	// Header
	private Label _speedValue = null!;
	private Label _gearValue = null!;
	private Label _headerSub = null!;

	// RPM row
	private Label _rpmLabel = null!;
	private ColorRect[] _rpmSegs = Array.Empty<ColorRect>();

	// Pedal/steer bars
	private ColorRect[] _thrSegs = Array.Empty<ColorRect>();
	private ColorRect[] _brkSegs = Array.Empty<ColorRect>();
	private ColorRect[] _steerSegs = Array.Empty<ColorRect>();

	// Tire blocks
	private VBoxContainer[] _tireBlocks = new VBoxContainer[4];
	private Label[] _tireNameLabels = new Label[4];
	private Label[] _tireTempLabels = new Label[4];
	private ColorRect[][] _tireSlipSegs = new ColorRect[4][];

	// Status
	private Label _absPill = null!;
	private Label _tcsPill = null!;
	private Label _diffPill = null!;
	private Label _lcPill = null!;
	private Label _hbPill = null!;
	private HBoxContainer _boostGroup = null!;
	private Label _boostLabel = null!;
	private ColorRect[] _boostSegs = Array.Empty<ColorRect>();
	private Label _tierLabel = null!;

	// TEMP: FPS debug overlay
	private Label _fpsLabel = null!;
	private float _fpsAccum = 0f;
	private float _fpsSmoothedMs = 16.6f;

	// RPM range — read from the engine each frame when available,
	// fall back to these defaults for simple engines that don't expose
	// get_redline_rpm / get_idle_rpm.
	private float _upShiftRpm   = 6500f;
	private float _downShiftRpm = 3000f;
	private float _redlineRpm   = 8000f;
	private float _idleRpm      = 800f;
	// Max boost — read from engine. 0 means the boost cluster hides.
	private float _maxBoostBar  = 0f;

	// Cached drivetrain ref. Refreshed on identity change (SetTarget or
	// drivetrain swap). DrivetrainBase exposes engine accessors as
	// read-only properties, so we cache to avoid per-frame Call() overhead.
	private GodotObject? _cachedDrivetrain = null;
	private bool _cachedHasGears = false;
	// Engine is nested inside the drivetrain. Two-level cache — an engine
	// swap (mid.set_engine(newEngine) on the same DrivetrainMid) would
	// leave the RPM redline / boost max stale with only `_cachedDrivetrain`
	// tracked. Doesn't happen today, but the preset architecture makes it a
	// when, not an if.
	private GodotObject? _cachedEngine = null;

	// Palette
	private static readonly Color ColBg      = new Color(0.055f, 0.065f, 0.085f, 0.88f);
	private static readonly Color ColBorder  = new Color(1f, 1f, 1f, 0.10f);
	private static readonly Color ColText    = new Color(0.92f, 0.94f, 0.97f);
	private static readonly Color ColMuted   = new Color(0.60f, 0.65f, 0.72f);
	private static readonly Color ColDim     = new Color(1f, 1f, 1f, 0.08f);
	private static readonly Color ColCyan    = new Color(0.20f, 0.85f, 1.0f);
	private static readonly Color ColGreen   = new Color(0.25f, 0.92f, 0.45f);
	private static readonly Color ColYellow  = new Color(1.0f, 0.84f, 0.20f);
	private static readonly Color ColOrange  = new Color(1.0f, 0.55f, 0.15f);
	private static readonly Color ColRed     = new Color(1.0f, 0.26f, 0.26f);
	private static readonly Color ColOffRed  = new Color(0.55f, 0.25f, 0.25f, 0.9f);

	public void SetShiftMode(string mode) { _shiftMode = mode ?? ""; }

	public override void _Ready()
	{
		BuildUI();
	}

	public void SetTarget(VehicleBody car, int tier,
						  float upShiftRpm = 6500f,
						  float downShiftRpm = 3000f)
	{
		_car = car;
		_tier = tier;
		_upShiftRpm = upShiftRpm;
		_downShiftRpm = downShiftRpm;
		_cachedDrivetrain = null;
		_cachedEngine = null;
		_cachedHasGears = false;
		_maxBoostBar = 0f;
		UpdateTireLayout();
	}

	private void BuildUI()
	{
		var panel = new PanelContainer();
		panel.Position = new Vector2(24, 24);
		panel.CustomMinimumSize = new Vector2(390, 0);
		panel.MouseFilter = Control.MouseFilterEnum.Ignore;

		var sb = new StyleBoxFlat
		{
			BgColor = ColBg,
			BorderColor = ColBorder,
			BorderWidthLeft = 1,
			BorderWidthTop = 1,
			BorderWidthRight = 1,
			BorderWidthBottom = 1,
			CornerRadiusTopLeft = 8,
			CornerRadiusTopRight = 8,
			CornerRadiusBottomLeft = 8,
			CornerRadiusBottomRight = 8,
			ContentMarginLeft = 14,
			ContentMarginTop = 12,
			ContentMarginRight = 14,
			ContentMarginBottom = 12
		};
		panel.AddThemeStyleboxOverride("panel", sb);
		AddChild(panel);

		var root = new VBoxContainer();
		root.AddThemeConstantOverride("separation", 8);
		root.MouseFilter = Control.MouseFilterEnum.Ignore;
		panel.AddChild(root);

		// --- Header ---
		var header = new HBoxContainer();
		header.AddThemeConstantOverride("separation", 8);
		header.MouseFilter = Control.MouseFilterEnum.Ignore;
		root.AddChild(header);

		var speedBox = new HBoxContainer();
		speedBox.AddThemeConstantOverride("separation", 4);
		speedBox.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
		speedBox.MouseFilter = Control.MouseFilterEnum.Ignore;
		header.AddChild(speedBox);

		_speedValue = MakeLabel("0", 40, ColText);
		_speedValue.VerticalAlignment = VerticalAlignment.Bottom;
		speedBox.AddChild(_speedValue);

		var unit = MakeLabel("km/h", 12, ColMuted);
		unit.VerticalAlignment = VerticalAlignment.Bottom;
		speedBox.AddChild(unit);

		var rightBox = new VBoxContainer();
		rightBox.AddThemeConstantOverride("separation", 0);
		rightBox.SizeFlagsHorizontal = Control.SizeFlags.ShrinkEnd;
		rightBox.MouseFilter = Control.MouseFilterEnum.Ignore;
		header.AddChild(rightBox);

		_gearValue = MakeLabel("D", 30, ColText);
		_gearValue.HorizontalAlignment = HorizontalAlignment.Right;
		rightBox.AddChild(_gearValue);

		_headerSub = MakeLabel("AWD · SIMPLE", 10, ColMuted);
		_headerSub.HorizontalAlignment = HorizontalAlignment.Right;
		rightBox.AddChild(_headerSub);

		// --- RPM row ---
		var rpmRow = new HBoxContainer();
		rpmRow.AddThemeConstantOverride("separation", 8);
		rpmRow.MouseFilter = Control.MouseFilterEnum.Ignore;
		root.AddChild(rpmRow);

		var rpmBar = MakeSegBar(28, 7, 12, out _rpmSegs);
		rpmBar.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
		rpmRow.AddChild(rpmBar);

		_rpmLabel = MakeLabel("0 RPM", 11, ColMuted);
		_rpmLabel.CustomMinimumSize = new Vector2(68, 0);
		_rpmLabel.HorizontalAlignment = HorizontalAlignment.Right;
		rpmRow.AddChild(_rpmLabel);

		// --- Pedals + steering row ---
		var pedals = new HBoxContainer();
		pedals.AddThemeConstantOverride("separation", 12);
		pedals.MouseFilter = Control.MouseFilterEnum.Ignore;
		root.AddChild(pedals);

		AddMiniBarBlock(pedals, "THR", 12, 6, 6, out _thrSegs);
		AddMiniBarBlock(pedals, "BRK", 12, 6, 6, out _brkSegs);
		AddMiniBarBlock(pedals, "STR",  9, 6, 6, out _steerSegs);

		// --- Tire row ---
		var tireRow = new HBoxContainer();
		tireRow.AddThemeConstantOverride("separation", 6);
		tireRow.MouseFilter = Control.MouseFilterEnum.Ignore;
		root.AddChild(tireRow);

		for (int i = 0; i < 4; i++)
		{
			var block = new VBoxContainer();
			block.AddThemeConstantOverride("separation", 2);
			block.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
			block.MouseFilter = Control.MouseFilterEnum.Ignore;
			tireRow.AddChild(block);
			_tireBlocks[i] = block;

			var top = new HBoxContainer();
			top.AddThemeConstantOverride("separation", 4);
			top.MouseFilter = Control.MouseFilterEnum.Ignore;
			block.AddChild(top);

			var nameLbl = MakeLabel("FL", 10, ColMuted);
			top.AddChild(nameLbl);
			_tireNameLabels[i] = nameLbl;

			var sp = new Control();
			sp.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
			sp.MouseFilter = Control.MouseFilterEnum.Ignore;
			top.AddChild(sp);

			var tempLbl = MakeLabel("—", 12, ColMuted);
			tempLbl.HorizontalAlignment = HorizontalAlignment.Right;
			top.AddChild(tempLbl);
			_tireTempLabels[i] = tempLbl;

			var slipBar = MakeSegBar(5, 5, 4, out var slipSegs);
			block.AddChild(slipBar);
			_tireSlipSegs[i] = slipSegs;
		}

		// --- Status row ---
		var status = new HBoxContainer();
		status.AddThemeConstantOverride("separation", 8);
		status.MouseFilter = Control.MouseFilterEnum.Ignore;
		root.AddChild(status);

		_absPill = MakeLabel("ABS", 10, ColGreen);
		_tcsPill = MakeLabel("TCS", 10, ColGreen);
		_diffPill = MakeLabel("DIFF", 10, ColCyan);
		_lcPill = MakeLabel("LC", 10, ColMuted);
		_lcPill.Visible = false; // shown only when drivetrain exposes launch control
		_hbPill = MakeLabel("HB", 10, ColMuted);
		status.AddChild(_absPill);
		status.AddChild(_tcsPill);
		status.AddChild(_diffPill);
		status.AddChild(_lcPill);
		status.AddChild(_hbPill);

		var spacer = new Control();
		spacer.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
		spacer.MouseFilter = Control.MouseFilterEnum.Ignore;
		status.AddChild(spacer);

		_boostGroup = new HBoxContainer();
		_boostGroup.AddThemeConstantOverride("separation", 4);
		_boostGroup.SizeFlagsHorizontal = Control.SizeFlags.ShrinkEnd;
		_boostGroup.MouseFilter = Control.MouseFilterEnum.Ignore;
		status.AddChild(_boostGroup);

		var boostBar = MakeSegBar(8, 5, 6, out _boostSegs);
		_boostGroup.AddChild(boostBar);

		_boostLabel = MakeLabel("0.0", 10, ColMuted);
		_boostGroup.AddChild(_boostLabel);

		_tierLabel = MakeLabel("T4", 10, ColMuted);
		status.AddChild(_tierLabel);

		// TEMP: FPS debug overlay
		_fpsLabel = MakeLabel("FPS: --", 10, ColMuted);
		_fpsLabel.HorizontalAlignment = HorizontalAlignment.Right;
		root.AddChild(_fpsLabel);
	}

	private static Label MakeLabel(string text, int fontSize, Color color)
	{
		var l = new Label
		{
			Text = text,
			MouseFilter = Control.MouseFilterEnum.Ignore
		};
		l.AddThemeFontSizeOverride("font_size", fontSize);
		l.AddThemeColorOverride("font_color", color);
		return l;
	}

	private static HBoxContainer MakeSegBar(int count, int segW, int segH, out ColorRect[] segs)
	{
		var box = new HBoxContainer
		{
			MouseFilter = Control.MouseFilterEnum.Ignore
		};
		box.AddThemeConstantOverride("separation", 2);
		segs = new ColorRect[count];
		for (int i = 0; i < count; i++)
		{
			var r = new ColorRect
			{
				CustomMinimumSize = new Vector2(segW, segH),
				Color = ColDim,
				MouseFilter = Control.MouseFilterEnum.Ignore
			};
			box.AddChild(r);
			segs[i] = r;
		}
		return box;
	}

	private static void AddMiniBarBlock(Container parent, string title, int count, int segW, int segH, out ColorRect[] segs)
	{
		var v = new VBoxContainer();
		v.AddThemeConstantOverride("separation", 3);
		v.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
		v.MouseFilter = Control.MouseFilterEnum.Ignore;
		parent.AddChild(v);

		var lbl = MakeLabel(title, 9, ColMuted);
		v.AddChild(lbl);

		var bar = MakeSegBar(count, segW, segH, out segs);
		v.AddChild(bar);
	}

	private void UpdateTireLayout()
	{
		if (_tireBlocks[0] == null) return;

		int cornerCount = 4;
		if (_car != null && GodotObject.IsInstanceValid(_car) && _car.HasMethod("get_corner_count"))
			cornerCount = (int)_car.Call("get_corner_count");

		if (cornerCount >= 4)
		{
			_tireNameLabels[0].Text = "FL";
			_tireNameLabels[1].Text = "FR";
			_tireNameLabels[2].Text = "RL";
			_tireNameLabels[3].Text = "RR";
			for (int i = 0; i < 4; i++)
				_tireBlocks[i].Visible = true;
		}
		else
		{
			_tireNameLabels[0].Text = "FRONT";
			_tireNameLabels[1].Text = "REAR";
			_tireBlocks[0].Visible = true;
			_tireBlocks[1].Visible = true;
			_tireBlocks[2].Visible = false;
			_tireBlocks[3].Visible = false;
		}
	}

	public override void _Process(double delta)
	{
		UpdateFpsDebug(delta); // TEMP

		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		float speedMs = _car.GetVelocity().Length();
		float speedKmh = speedMs * 3.6f;
		float throttle = _car.GetThrottle();
		float brake = _car.GetBrake();
		float steer = _car.GetSteer();

		_speedValue.Text = $"{speedKmh:0}";

		// Drive layout
		string layoutStr = _car.GetDriveLayout() switch
		{
			0 => "AWD",
			1 => "RWD",
			2 => "FWD",
			_ => "?"
		};

		// Drivetrain + nested engine
		GodotObject? dtObj = null;
		if (_car.HasMethod("get_drivetrain"))
			dtObj = _car.Call("get_drivetrain").AsGodotObject();

		GodotObject? engObj = null;
		if (dtObj != null && dtObj.HasMethod("get_engine"))
			engObj = dtObj.Call("get_engine").AsGodotObject();

		if (dtObj != _cachedDrivetrain || engObj != _cachedEngine)
		{
			_cachedDrivetrain = dtObj;
			_cachedEngine = engObj;
			_cachedHasGears = dtObj != null
				&& dtObj.HasMethod("has_gearbox")
				&& (bool)dtObj.Call("has_gearbox");

			// Engine params — defaults so a Simple-engine path still has
			// sane RPM bars.
			_maxBoostBar = 0f;
			_redlineRpm = 8000f;
			_idleRpm = 800f;
			if (engObj != null)
			{
				if (engObj.HasMethod("get_max_boost_bar"))
					_maxBoostBar = (float)engObj.Call("get_max_boost_bar");
				if (engObj.HasMethod("get_redline_rpm"))
					_redlineRpm = (float)engObj.Call("get_redline_rpm");
				if (engObj.HasMethod("get_idle_rpm"))
					_idleRpm = (float)engObj.Call("get_idle_rpm");
			}
		}

		float rpm = 0f;
		int gear = 1;
		float boost = 0f;
		float diffLock = 0f;

		if (dtObj != null)
		{
			if (dtObj.HasMethod("get_engine_rpm")) rpm = (float)dtObj.Call("get_engine_rpm");
			if (dtObj.HasMethod("get_gear")) gear = (int)dtObj.Call("get_gear");
			if (_cachedHasGears && dtObj.HasMethod("get_turbo_pressure"))
				boost = (float)dtObj.Call("get_turbo_pressure");
			if (dtObj.HasMethod("get_diff_lock"))
				diffLock = (float)dtObj.Call("get_diff_lock");
		}

		// Gear + header sub
		if (_cachedHasGears)
		{
			if (gear < 0) _gearValue.Text = "R";
			else if (gear == 0) _gearValue.Text = "N";
			else _gearValue.Text = gear.ToString();

			Color gearCol = ColText;
			if (rpm >= _redlineRpm) gearCol = ColRed;
			else if (gear < 0) gearCol = ColOrange;
			else if (gear == 0) gearCol = ColMuted;
			_gearValue.AddThemeColorOverride("font_color", gearCol);

			string modeShort = _shiftMode.ToUpperInvariant() switch
			{
				"AUTOMATIC" => "AUTO",
				"SEQUENTIAL" => "SEQ",
				"MANUAL" => "MAN",
				_ => string.IsNullOrEmpty(_shiftMode) ? "ADV" : _shiftMode.ToUpperInvariant()
			};
			_headerSub.Text = $"{layoutStr} · {modeShort}";
		}
		else
		{
			_gearValue.Text = "D";
			_gearValue.AddThemeColorOverride("font_color", ColText);
			_headerSub.Text = $"{layoutStr} · SIMPLE";
		}

		// RPM bar — now uses actual redline/idle and the shift-up point
		// (previously these were hardcoded 8000/800 and the shift points
		// were passed in but never used).
		_rpmLabel.Text = $"{rpm:0} RPM";
		UpdateRpmBar(rpm);

		// Throttle / Brake / Steer
		UpdateFillBar(_thrSegs, throttle, ColGreen);
		UpdateFillBar(_brkSegs, brake, ColRed);
		UpdateSteerBar(steer);

		// Tires
		UpdateTires();

		// Assists
		bool abs = _car.HasMethod("get_abs_enabled") && (bool)_car.Call("get_abs_enabled");
		bool tcs = _car.HasMethod("get_tcs_enabled") && (bool)_car.Call("get_tcs_enabled");
		_absPill.AddThemeColorOverride("font_color", abs ? ColGreen : ColOffRed);
		_tcsPill.AddThemeColorOverride("font_color", tcs ? ColGreen : ColOffRed);

		if (dtObj != null && dtObj.HasMethod("get_diff_lock"))
			_diffPill.AddThemeColorOverride("font_color", diffLock > 0.5f ? ColOrange : ColCyan);
		else
			_diffPill.AddThemeColorOverride("font_color", ColMuted);

		// Launch control pill. Hidden when the drivetrain doesn't expose
		// launch control (e.g. DrivetrainSimple). Colors:
		//   gray  = disabled
		//   cyan  = enabled, armed and waiting
		//   green = actively holding RPM (launch in progress)
		if (dtObj != null && dtObj.HasMethod("get_launch_control_enabled"))
		{
			bool lcEnabled = (bool)dtObj.Call("get_launch_control_enabled");
			bool lcActive = dtObj.HasMethod("is_launch_control_active")
				&& (bool)dtObj.Call("is_launch_control_active");
			Color lcCol = !lcEnabled ? ColMuted
						: lcActive  ? ColGreen
						:             ColCyan;
			_lcPill.AddThemeColorOverride("font_color", lcCol);
			_lcPill.Visible = true;
		}
		else
		{
			_lcPill.Visible = false;
		}

		// Handbrake indicator — red when applied, muted when released.
		bool hbOn = _car.HasMethod("get_handbrake_input")
			&& (float)_car.Call("get_handbrake_input") > 0.1f;
		_hbPill.AddThemeColorOverride("font_color", hbOn ? ColRed : ColMuted);

		// Boost cluster — only shown when the engine actually produces boost.
		// Previously gated on _cachedHasGears alone, which showed an empty
		// cluster for EngineSimple (turbo_pressure always 0).
		_boostGroup.Visible = _cachedHasGears && _maxBoostBar > 0.001f;
		if (_boostGroup.Visible)
		{
			float t = Mathf.Clamp(boost / Mathf.Max(0.001f, _maxBoostBar), 0f, 1f);
			int filled = Mathf.RoundToInt(t * _boostSegs.Length);
			for (int i = 0; i < _boostSegs.Length; i++)
			{
				if (i < filled)
				{
					Color c = t < 0.5f ? ColCyan : t < 0.9f ? ColGreen : ColOrange;
					_boostSegs[i].Color = c;
				}
				else
				{
					_boostSegs[i].Color = ColDim;
				}
			}
			_boostLabel.Text = $"{boost:F1}";
		}

		_tierLabel.Text = $"T{_tier}";
	}

	// TEMP: FPS debug overlay — remove when done
	private void UpdateFpsDebug(double delta)
	{
		if (_fpsLabel == null) return;
		float dt = (float)delta;
		if (dt <= 0f) return;

		float frameMs = dt * 1000f;
		_fpsSmoothedMs = Mathf.Lerp(_fpsSmoothedMs, frameMs, 0.1f);

		_fpsAccum += dt;
		if (_fpsAccum < 0.2f) return; // ~5 updates/sec
		_fpsAccum = 0f;

		double engineFps = Engine.GetFramesPerSecond();
		float smoothFps = 1000f / Mathf.Max(_fpsSmoothedMs, 0.001f);

		Color col = engineFps >= 45 ? new Color(0.25f, 0.92f, 0.45f)
				  : engineFps >= 25 ? new Color(1.0f, 0.84f, 0.20f)
				  : engineFps >= 15 ? new Color(1.0f, 0.55f, 0.15f)
				  : new Color(1.0f, 0.26f, 0.26f);

		_fpsLabel.AddThemeColorOverride("font_color", col);
		_fpsLabel.Text = $"FPS: {engineFps:0} · {_fpsSmoothedMs:0.0} ms ({smoothFps:0})";
	}

	private void UpdateRpmBar(float rpm)
	{
		int count = _rpmSegs.Length;
		float range = Mathf.Max(1f, _redlineRpm - _idleRpm);
		float t = Mathf.Clamp((rpm - _idleRpm) / range, 0f, 1f);
		int filled = Mathf.RoundToInt(t * count);

		// Band positions: green up to upShiftRpm, yellow up to redline*0.85,
		// orange to redline, red at/above redline. When upShiftRpm is
		// unavailable (0 or >redline), fall back to fraction-based bands.
		float upFrac = (_upShiftRpm > _idleRpm && _upShiftRpm < _redlineRpm)
			? (_upShiftRpm - _idleRpm) / range
			: 0.60f;

		for (int i = 0; i < count; i++)
		{
			Color c = ColDim;
			if (i < filled)
			{
				float frac = (float)i / count;
				if (rpm >= _redlineRpm) c = ColRed;
				else if (frac < upFrac) c = ColGreen;
				else if (frac < 0.82f) c = ColYellow;
				else c = ColOrange;
			}
			_rpmSegs[i].Color = c;
		}
	}

	private static void UpdateFillBar(ColorRect[] segs, float value, Color fillColor)
	{
		value = Mathf.Clamp(value, 0f, 1f);
		int filled = Mathf.RoundToInt(value * segs.Length);
		for (int i = 0; i < segs.Length; i++)
			segs[i].Color = (i < filled && value > 0.01f) ? fillColor : ColDim;
	}

	private void UpdateSteerBar(float steer)
	{
		steer = Mathf.Clamp(steer, -1f, 1f);
		int count = _steerSegs.Length;
		int center = count / 2;
		int maxCells = Mathf.Min(center, count - 1 - center);

		for (int i = 0; i < count; i++)
			_steerSegs[i].Color = ColDim;

		// Center marker
		_steerSegs[center].Color = new Color(1f, 1f, 1f, 0.35f);

		int cells = Mathf.RoundToInt(Mathf.Abs(steer) * maxCells);
		if (steer > 0.02f)
		{
			for (int k = 1; k <= cells; k++)
			{
				int idx = center + k;
				if (idx < count) _steerSegs[idx].Color = ColCyan;
			}
		}
		else if (steer < -0.02f)
		{
			for (int k = 1; k <= cells; k++)
			{
				int idx = center - k;
				if (idx >= 0) _steerSegs[idx].Color = ColCyan;
			}
		}
	}

	private void UpdateTires()
	{
		int cornerCount = _car!.HasMethod("get_corner_count")
			? (int)_car.Call("get_corner_count")
			: 4;

		for (int i = 0; i < 4; i++)
		{
			if (_tireBlocks[i] == null || !_tireBlocks[i].Visible) continue;

			// Temp (V4)
			Label tempLbl = _tireTempLabels[i];
			if (_car.HasMethod("get_corner_tire"))
			{
				GodotObject? tireObj = _car.Call("get_corner_tire", i).AsGodotObject();
				if (tireObj != null && tireObj.HasMethod("get_temperature"))
				{
					float temp = (float)tireObj.Call("get_temperature");
					tempLbl.Text = $"{temp:0}°";
					tempLbl.AddThemeColorOverride("font_color", TempColor(temp));
				}
				else
				{
					tempLbl.Text = "—";
					tempLbl.AddThemeColorOverride("font_color", ColMuted);
				}
			}

			// Slip mini-bar
			float absSlip = 0f;
			if (_car.HasMethod("get_wheel_slip_ratio"))
				absSlip = Mathf.Abs((float)_car.Call("get_wheel_slip_ratio", i));

			ColorRect[] segs = _tireSlipSegs[i];
			int filled = 0;
			if (absSlip > 0.03f)
				filled = Mathf.RoundToInt(Mathf.Clamp(absSlip / 0.4f, 0f, 1f) * segs.Length);

			Color slipCol = absSlip < 0.15f ? ColYellow
						   : absSlip < 0.30f ? ColOrange
						   : ColRed;

			for (int j = 0; j < segs.Length; j++)
				segs[j].Color = (j < filled) ? slipCol : ColDim;
		}
	}

	private static Color TempColor(float temp)
	{
		if (temp < 70f) return ColCyan;
		if (temp < 110f) return ColGreen;
		if (temp < 140f) return ColOrange;
		return ColRed;
	}
}