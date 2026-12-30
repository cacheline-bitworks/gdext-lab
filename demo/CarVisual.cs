using Godot;
using GDExtensionBindgen;

[Tool]
public partial class CarVisual : Node3D
{
	// 
	// About moving this node in the scene editor:
	//
	// You can — but its GlobalPosition/GlobalBasis get overwritten every
	// frame at runtime from the physics body (see _Process, the
	// `GlobalPosition = _renderSmoothedPos` line). The visual snaps to
	// wherever the body is, which is wherever SimulationManager spawned it
	// (SpawnMarker + SpawnOffsets). Moving this node in the editor does
	// NOT move the car in-game.
	//
	// If you're trying to change where the car spawns: edit SpawnMarker
	// (position + yaw — +X is "forward") or SpawnOffsets on SimulationManager.
	// If you're trying to change where the wheels sit relative to the car:
	// edit WheelBase / TrackWidth / RideHeight on the ChassisPreset — NOT
	// the pivot transforms in the scene (they get overwritten by
	// ApplyPresets at runtime).
	//
	// The only reason to touch a pivot transform in the editor is when
	// PreviewChassis/PreviewWheels are null — then the scene exports are
	// the source of truth and this all still works. Once you link presets,
	// presets win. Every frame. Yes, even the one you're editing right now.
	// 

	private VehicleBody? _car;

	[ExportGroup("Chassis Dimensions")]
	[Export] public float WheelBase = 2.62f;
	[Export] public float TrackWidth = 1.56f;
	[Export] public float RideHeight = -0.35f;
	[Export] public float WheelRadius = 0.34f;
	[Export] public float SuspensionTravel = 0.3f;
	[Export] public float CgOffsetX = 0.0f;

	[ExportGroup("Physics Collision Box")]
	[Export] public Vector3 BoxHalfExtents = new Vector3(1.4f, 0.35f, 0.8f);
	[Export] public Vector3 BoxOffset = new Vector3(0.0f, 0.1f, 0.0f);
	[Export] public bool DrawCollisionBox = true;

	[ExportGroup("Debug Visualization")]
	[Export] public bool ShowHArchitecture = true;
	[Export] public bool ShowSuspensionDebug = true;
	[Export] public bool ShowLightDebug = true;
	[Export] public bool ShowWheelRadiusDebug = true;

	[ExportGroup("Lights")]
	[Export] public bool EnableLights = true;
	[Export] public Key ToggleLightsKey = Key.L;
	[Export] public bool HeadlightsStartOn = true;

	// Local offsets from CG (X forward, Y up, Z right). Z is mirrored for
	// the left side. Tune these to match the Corvette mesh's lamp positions.
	[Export] public Vector3 HeadlightLocalOffset = new Vector3(1.45f, 0.02f, 0.62f);
	[Export] public Vector3 TailLightLocalOffset = new Vector3(-1.42f, 0.05f, 0.62f);
	[Export] public Vector3 ReverseLightLocalOffset = new Vector3(-1.40f, -0.10f, 0.28f);
	[Export] public bool UseThirdBrakeLight = true;
	[Export] public Vector3 ThirdBrakeLocalOffset = new Vector3(-0.60f, 0.42f, 0.0f);
	[Export] public Vector3 ThirdBrakeSize = new Vector3(0.04f, 0.04f, 0.36f);

	[Export] public Vector3 HeadlightBulbSize = new Vector3(0.04f, 0.08f, 0.26f);
	[Export] public Vector3 TailLightSize = new Vector3(0.04f, 0.08f, 0.28f);
	[Export] public Vector3 ReverseLightSize = new Vector3(0.04f, 0.05f, 0.12f);

	[Export] public Color HeadlightColor = new Color(1.0f, 0.96f, 0.86f);
	[Export] public Color TailColor = new Color(1.0f, 0.08f, 0.05f);
	[Export] public Color ReverseColor = new Color(1.0f, 1.0f, 0.95f);

	[Export] public float HeadlightSpotRange = 55.0f;
	[Export] public float HeadlightSpotAngleDeg = 28.0f;
	[Export] public float HeadlightSpotEnergy = 8.0f;
	[Export] public float HeadlightBulbEnergyOn = 3.0f;
	[Export] public float HeadlightBulbEnergyOff = 0.05f;
	[Export] public float TailRunningEnergy = 1.2f;
	[Export] public float TailBrakeEnergy = 4.5f;
	[Export] public float ThirdBrakeEnergy = 5.0f;
	[Export] public float ReverseLightEnergy = 2.5f;
	[Export] public float TailGlowEnergyBrake = 2.0f;
	[Export] public float TailGlowRange = 5.0f;
	[Export] public bool CreateHeadlightSpots = true;
	[Export] public bool CreateTailGlow = true;

	[ExportGroup("Preset Sync (Editor)")]
	// Drag the same presets the CarConfig uses here. When set, `_Process`
	// runs `ApplyPresets()` every editor frame — so what you see in the
	// viewport (box, wheel positions, wheel radius, equilibrium
	// compression) matches runtime exactly. Without these the editor
	// falls back to the scene exports and those can drift from the preset
	// the CarConfig actually uses.
	//
	// Why not just "use the preset automatically"? Because CarConfig →
	// VisualScene is a one-way reference (PackedScene), and PackedScene →
	// CarConfig back would be circular. Three small preset refs is the
	// boring answer that works.
	//
	// Heads up: editing WheelBase / BoxOffset / WheelRadius in the
	// Inspector while these are linked is pointless — ApplyPresets
	// overwrites them next frame. Edit the preset instead. (The fields
	// stay in the Inspector because legacy scenes without preset links
	// still need them.)
	[Export] public ChassisPreset? PreviewChassis;
	[Export] public WheelPreset? PreviewWheels;
	// Optional. Enables equilibrium-compression preview (wheels sit where
	// they'll rest at runtime, not floating at zero compression).
	[Export] public SuspensionPreset? PreviewSuspension;

	[ExportGroup("Editor Preview")]
	[Export] public bool ShowPreview = true;
	[Export] public float PreviewCamberFront = -0.0262f;
	[Export] public float PreviewCamberRear = -0.0175f;
	[Export] public float PreviewToeFront = 0.0087f;
	[Export] public float PreviewToeRear = 0.0f;
	[Export] public float PreviewSteer = 0.0f;

	[ExportGroup("Wheel Nodes (optional - auto-find by name)")]
	[Export] public Node3D? FL_Pivot;
	[Export] public Node3D? FL_Steer;
	[Export] public Node3D? FL_Camber;
	[Export] public Node3D? FL_Spin;

	[Export] public Node3D? FR_Pivot;
	[Export] public Node3D? FR_Steer;
	[Export] public Node3D? FR_Camber;
	[Export] public Node3D? FR_Spin;

	[Export] public Node3D? RL_Pivot;
	[Export] public Node3D? RL_Steer;
	[Export] public Node3D? RL_Camber;
	[Export] public Node3D? RL_Spin;

	[Export] public Node3D? RR_Pivot;
	[Export] public Node3D? RR_Steer;
	[Export] public Node3D? RR_Camber;
	[Export] public Node3D? RR_Spin;

	[ExportGroup("Transform Auto-Fix")]
	[Export] public bool AutoFixTransforms = true;

	// Wheel mesh local rotation in Physics frame (X forward, Y up, Z right).
	// Left wheels need axle pointing -Z, right wheels +Z. If rims face
	// inward, flip Y by 180 (e.g. FL (90,0,0) / FR (90,180,0)).
	[Export] public Vector3 FL_WheelMeshEulerDeg = new Vector3(90, 180, 0);
	[Export] public Vector3 FR_WheelMeshEulerDeg = new Vector3(90, 0, 0);
	[Export] public Vector3 RL_WheelMeshEulerDeg = new Vector3(90, 180, 0);
	[Export] public Vector3 RR_WheelMeshEulerDeg = new Vector3(90, 0, 0);

	private Node3D?[] _wheelPivots = new Node3D?[4];
	private Node3D?[] _wheelSteers = new Node3D?[4];
	private Node3D?[] _wheelCambers = new Node3D?[4];
	private Node3D?[] _wheelSpins = new Node3D?[4];
	private MeshInstance3D?[] _wheelMeshes = new MeshInstance3D?[4];

	private Vector3 _baseFL, _baseFR, _baseRL, _baseRR;
	private float[] _wheelSpinAngle = new float[4];

	// Wheel visual scale — comes from WheelPreset.WheelScale. Held here
	// because SetTarget calls ApplyCleanTransforms AFTER ApplyPresets,
	// which used to wipe the scale back to Vector3.One on the same frame.
	// Classic order-of-operations bug. (Ask me how I know.)
	private float _wheelScale = 1f;

	private ImmediateMesh? _debugMesh;
	private MeshInstance3D? _debugMeshInstance;
	private bool _hasDebugVerts;

	// Lights (runtime-created under a "Lights" child of CarVisual)
	private Node3D? _lightsRoot;
	private SpotLight3D? _headlightSpotL, _headlightSpotR;
	private StandardMaterial3D? _headlightBulbMat;
	private MeshInstance3D? _headlightMeshL, _headlightMeshR;
	private StandardMaterial3D? _tailMat;
	private MeshInstance3D? _tailMeshL, _tailMeshR;
	private StandardMaterial3D? _thirdBrakeMat;
	private MeshInstance3D? _thirdBrakeMesh;
	private StandardMaterial3D? _reverseMat;
	private MeshInstance3D? _reverseMeshL, _reverseMeshR;
	private OmniLight3D? _tailGlow;
	private bool _headlightsOn;
	private bool _lightsBuilt;

	// --- Custom physics-tick interpolation ---
	// VehicleBody is a RefCounted stepped in _physics_process. Reading raw
	// pose every render frame causes speed-scaled jitter. Snapshot here in
	// _PhysicsProcess, interpolate in _Process with physics fraction.
	public Vector3 RenderPosition { get; private set; }
	public Basis RenderBasis { get; private set; } = Basis.Identity;
	public bool HasRenderPose => _hasInterp;

	private Vector3 _prevPos, _currPos;
	private Basis _prevBasis = Basis.Identity, _currBasis = Basis.Identity;
	private float[] _prevComp = new float[4];
	private float[] _currComp = new float[4];
	private float[] _prevSteer = new float[4];
	private float[] _currSteer = new float[4];
	private float[] _prevCamber = new float[4];
	private float[] _currCamber = new float[4];
	private float[] _prevOmega = new float[4];
	private float[] _currOmega = new float[4];
	// Whether we've captured at least one valid snapshot. Guards _Process
	// and _PhysicsProcess before the first snap (e.g., before SetTarget
	// has run or before the first physics tick). Set true by SnapInterpolation.
	private bool _hasInterp;
	// Low-frequency AI smoothing state. Captured when the body actually
	// stepped (position changed this physics tick) — not every tick.
	private Vector3 _currVel = Vector3.Zero;
	private Vector3 _renderSmoothedPos = Vector3.Zero;
	private Quaternion _renderSmoothedRot = Quaternion.Identity;
	private float _stepTimer = 0f;         // seconds since last actual step
	private float _stepInterval = 0.016f;  // measured step period (16ms = 60 Hz default)

	// Smoothed "how hard the suspension is working" signal, in m/s of
	// compression change per physics tick, summed across all 4 corners.
	// Near 0 on a smooth straight; rises on curbs, bumps, kerbs, rough
	// patches, landings. Camera uses this for surface-roughness shake.
	private float _bumpEnergy;
	public float BumpEnergy => _bumpEnergy;

	public override void _Ready()
	{
		ProcessPriority = -10;       // render: run BEFORE cameras/director
		ProcessPhysicsPriority = 10; // physics: run AFTER SimulationScheduler
		ResolveNodes();
		CalculateHardpoints();
		ApplyCleanTransforms();
		EnsureDebugMesh();
		EnsureLights();
	}

	public override void _UnhandledInput(InputEvent @event)
	{
		if (Engine.IsEditorHint()) return;
		if (@event is InputEventKey k && k.Pressed && !k.Echo && k.Keycode == ToggleLightsKey)
		{
			_headlightsOn = !_headlightsOn;
			GD.Print($"Headlights: {(_headlightsOn ? "ON" : "OFF")}");
		}
	}

	private void ResolveNodes()
	{
		_wheelPivots[0] = FL_Pivot ?? FindChild("FL_Pivot", true, false) as Node3D;
		_wheelPivots[1] = FR_Pivot ?? FindChild("FR_Pivot", true, false) as Node3D;
		_wheelPivots[2] = RL_Pivot ?? FindChild("RL_Pivot", true, false) as Node3D;
		_wheelPivots[3] = RR_Pivot ?? FindChild("RR_Pivot", true, false) as Node3D;

		_wheelSteers[0] = FL_Steer ?? FindChild("FL_Steer", true, false) as Node3D;
		_wheelSteers[1] = FR_Steer ?? FindChild("FR_Steer", true, false) as Node3D;
		_wheelSteers[2] = RL_Steer ?? FindChild("RL_Steer", true, false) as Node3D;
		_wheelSteers[3] = RR_Steer ?? FindChild("RR_Steer", true, false) as Node3D;

		_wheelCambers[0] = FL_Camber ?? FindChild("FL_Camber", true, false) as Node3D;
		_wheelCambers[1] = FR_Camber ?? FindChild("FR_Camber", true, false) as Node3D;
		_wheelCambers[2] = RL_Camber ?? FindChild("RL_Camber", true, false) as Node3D;
		_wheelCambers[3] = RR_Camber ?? FindChild("RR_Camber", true, false) as Node3D;

		_wheelSpins[0] = FL_Spin ?? FindChild("FL_Spin", true, false) as Node3D;
		_wheelSpins[1] = FR_Spin ?? FindChild("FR_Spin", true, false) as Node3D;
		_wheelSpins[2] = RL_Spin ?? FindChild("RL_Spin", true, false) as Node3D;
		_wheelSpins[3] = RR_Spin ?? FindChild("RR_Spin", true, false) as Node3D;

		for (int i = 0; i < 4; i++)
		{
			_wheelMeshes[i] = null;
			if (_wheelSpins[i] != null)
			{
				foreach (var child in _wheelSpins[i]!.GetChildren())
				{
					if (child is MeshInstance3D mesh)
					{
						_wheelMeshes[i] = mesh;
						break;
					}
				}
			}
		}
	}

	private void ApplyCleanTransforms()
	{
		if (!AutoFixTransforms) return;

		// 1. Kill the common glTF Pivot rotation (90, ±90, 0). Pivot should
		// only carry position + suspension compression.
		for (int i = 0; i < 4; i++)
		{
			if (_wheelPivots[i] != null)
				_wheelPivots[i]!.RotationDegrees = Vector3.Zero;

			if (_wheelSteers[i] != null)
			{
				_wheelSteers[i]!.Position = Vector3.Zero;
				_wheelSteers[i]!.RotationDegrees = Vector3.Zero;
			}
			if (_wheelCambers[i] != null)
			{
				_wheelCambers[i]!.Position = Vector3.Zero;
				_wheelCambers[i]!.RotationDegrees = Vector3.Zero;
			}
			if (_wheelSpins[i] != null)
			{
				_wheelSpins[i]!.Position = Vector3.Zero;
				_wheelSpins[i]!.RotationDegrees = Vector3.Zero;
			}
			if (_wheelMeshes[i] != null)
			{
				_wheelMeshes[i]!.Position = Vector3.Zero;
			}
		}

		// 2. Wheel mesh upright orientation in Physics frame:
		// axle along Z (lateral), left/right rim outward.
		if (_wheelMeshes[0] != null) _wheelMeshes[0]!.RotationDegrees = FL_WheelMeshEulerDeg;
		if (_wheelMeshes[1] != null) _wheelMeshes[1]!.RotationDegrees = FR_WheelMeshEulerDeg;
		if (_wheelMeshes[2] != null) _wheelMeshes[2]!.RotationDegrees = RL_WheelMeshEulerDeg;
		if (_wheelMeshes[3] != null) _wheelMeshes[3]!.RotationDegrees = RR_WheelMeshEulerDeg;

		// 3. Wheel scale — from WheelPreset.WheelScale (default 1).
		// Previously the scale was assigned inside ApplyPresets, then
		// SetTarget's ApplyCleanTransforms wiped it back to Vector3.One on
		// the same frame. Wrong order of operations — moving the scale
		// application here (and tracking the source value in _wheelScale)
		// means it survives whatever path runs last.
		for (int i = 0; i < 4; i++)
			if (_wheelMeshes[i] != null)
				_wheelMeshes[i]!.Scale = Vector3.One * _wheelScale;
	}

	private void CalculateHardpoints()
	{
		_baseFL = new Vector3((WheelBase / 2.0f) - CgOffsetX, RideHeight, -TrackWidth / 2.0f);
		_baseFR = new Vector3((WheelBase / 2.0f) - CgOffsetX, RideHeight,  TrackWidth / 2.0f);
		_baseRL = new Vector3(-(WheelBase / 2.0f) - CgOffsetX, RideHeight, -TrackWidth / 2.0f);
		_baseRR = new Vector3(-(WheelBase / 2.0f) - CgOffsetX, RideHeight,  TrackWidth / 2.0f);
	}

	private void EnsureDebugMesh()
	{
		if (_debugMeshInstance != null && GodotObject.IsInstanceValid(_debugMeshInstance)) return;

		_debugMesh = new ImmediateMesh();
		_debugMeshInstance = new MeshInstance3D { Name = "DebugMesh" };
		_debugMeshInstance.Mesh = _debugMesh;
		_debugMeshInstance.TopLevel = true;
		_debugMeshInstance.ExtraCullMargin = 100.0f;

		AddChild(_debugMeshInstance);

		var mat = new StandardMaterial3D();
		mat.ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded;
		mat.VertexColorUseAsAlbedo = true;
		mat.NoDepthTest = true;
		_debugMeshInstance.MaterialOverride = mat;
	}

	public void SetTarget(VehicleBody car)
	{
		_car = car;
		ResolveNodes();
		CalculateHardpoints();
		ApplyCleanTransforms();

		if (_car != null)
		{
			_car.Call("set_wheel_radius", WheelRadius);
			_car.Call("set_suspension_travel", SuspensionTravel);
			_car.Call("set_wheel_base", WheelBase);
			_car.Call("set_track_width", TrackWidth);
			_car.Call("set_cg_to_front", (WheelBase / 2.0f) - CgOffsetX);

			Vector3 mFL = new Vector3(_baseFL.X, _baseFL.Y + SuspensionTravel, _baseFL.Z);
			Vector3 mFR = new Vector3(_baseFR.X, _baseFR.Y + SuspensionTravel, _baseFR.Z);
			Vector3 mRL = new Vector3(_baseRL.X, _baseRL.Y + SuspensionTravel, _baseRL.Z);
			Vector3 mRR = new Vector3(_baseRR.X, _baseRR.Y + SuspensionTravel, _baseRR.Z);

			_car.Call("set_suspension_mount", 0, mFL);
			_car.Call("set_suspension_mount", 1, mFR);
			_car.Call("set_suspension_mount", 2, mRL);
			_car.Call("set_suspension_mount", 3, mRR);

			if (_car.HasMethod("set_chassis_box_extents"))
			{
				_car.Call("set_chassis_box_extents", BoxHalfExtents);
				_car.Call("set_chassis_box_offset", BoxOffset);
			}
		}

		SnapInterpolation();
	}

	// Copy preset geometry into the scene exports. Called twice:
	//   - By SimulationManager.SpawnCar, before SetTarget — presets are
	//     the runtime source of truth and SetTarget reads exports.
	//   - By _Process in the editor when PreviewChassis/PreviewWheels are
	//     linked — so the viewport reflects the preset, not stale exports.
	//
	// This is the fix for "the editor shows one thing, runtime another".
	// Before this, moving the CarVisual node in the editor kept the box in
	// the old local spot while the runtime kept pushing the box at spawn.
	// Confusing to look at, and a real source of "wait, why did the box
	// move in-game?" bugs.
	public void ApplyPresets(ChassisPreset chassis, WheelPreset wheels)
	{
		WheelBase = chassis.WheelBase;
		TrackWidth = chassis.TrackWidth;
		RideHeight = chassis.RideHeight;
		SuspensionTravel = chassis.SuspensionTravel;
		CgOffsetX = chassis.CgOffsetX;
		BoxHalfExtents = chassis.BoxHalfExtents;
		BoxOffset = chassis.BoxOffset;

		WheelRadius = wheels.WheelRadius;
		FL_WheelMeshEulerDeg = wheels.FL_WheelMeshEulerDeg;
		FR_WheelMeshEulerDeg = wheels.FR_WheelMeshEulerDeg;
		RL_WheelMeshEulerDeg = wheels.RL_WheelMeshEulerDeg;
		RR_WheelMeshEulerDeg = wheels.RR_WheelMeshEulerDeg;
		_wheelScale = wheels.WheelScale;

		CalculateHardpoints();
		ApplyCleanTransforms();
	}

	// Snap immediately after teleport/respawn/tier swap.
	public void SnapInterpolation()
	{
		_hasInterp = false;
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		Vector3 p = _car.GetPosition();
		if (!p.IsFinite()) return;
		Basis b = ReadCarBasis();

		_prevPos = _currPos = p;
		_prevBasis = _currBasis = b;

		CaptureCornerState(_currComp, _currSteer, _currCamber, _currOmega);
		for (int i = 0; i < 4; i++)
		{
			_prevComp[i] = _currComp[i];
			_prevSteer[i] = _currSteer[i];
			_prevCamber[i] = _currCamber[i];
			_prevOmega[i] = _currOmega[i];
			_wheelSpinAngle[i] = 0f;
		}

		RenderPosition = p;
		RenderBasis = b;
		_hasInterp = true;
		_bumpEnergy = 0f;

		// Reset smoothing state — a snap means instant visual relocation,
		// no extrapolation or lerp should smear from the old position.
		_renderSmoothedPos = p;
		_renderSmoothedRot = b.GetRotationQuaternion();
		Vector3 v = _car.GetVelocity();
		_currVel = v.IsFinite() ? v : Vector3.Zero;
		_stepTimer = 0f;
		_stepInterval = 0.016f;
	}

	private Basis ReadCarBasis()
	{
		if (_car == null) return Basis.Identity;
		if (_car.HasMethod("get_orientation"))
			return new Basis((Quaternion)_car.Call("get_orientation"));

		if (_car.HasMethod("get_yaw"))
		{
			// Scalar-yaw tiers (T1, T2a, T2b). T1 has yaw only (bicycle,
			// no pitch/roll). T2a has yaw + pitch. T2b has yaw + pitch +
			// roll. Read whichever the tier exposes, default the rest to 0.
			//
			// Composition order matches the physics-side car_basis:
			//   Basis(Y, yaw) * Basis(Z, pitch) * Basis(X, roll)
			// In Godot's C# bindings the axis vectors are:
			//   Vector3.Up    = (0, 1, 0)  → physics Y (up)
			//   Vector3.Back  = (0, 0, 1)  → physics Z (right, pitch axis)
			//   Vector3.Right = (1, 0, 0)  → physics X (forward, roll axis)
			//
			// Signs match: positive pitch = nose-up (rotates +X toward +Y),
			// positive roll = right side down (+Y toward +Z), positive yaw =
			// nose toward -Z. Same as physics Basis(axis, angle).
			float yaw   = (float)_car.Call("get_yaw");
			float pitch = _car.HasMethod("get_pitch") ? (float)_car.Call("get_pitch") : 0f;
			float roll  = _car.HasMethod("get_roll")  ? (float)_car.Call("get_roll")  : 0f;

			return new Basis(Vector3.Up, yaw)
			     * new Basis(Vector3.Back, pitch)
			     * new Basis(Vector3.Right, roll);
		}

		return Basis.Identity;
	}

	private void CaptureCornerState(float[] comp, float[] steer, float[] camber, float[] omega)
	{
		if (_car == null || !GodotObject.IsInstanceValid(_car))
		{
			for (int i = 0; i < 4; i++) { comp[i] = steer[i] = camber[i] = omega[i] = 0f; }
			return;
		}

		int cornerCount = _car.HasMethod("get_corner_count") ? (int)_car.Call("get_corner_count") : 4;

		// Compression
		if (_car.HasMethod("get_corner_compression"))
		{
			if (cornerCount >= 4)
			{
				for (int i = 0; i < 4; i++)
					comp[i] = (float)_car.Call("get_corner_compression", i);
			}
			else
			{
				float front = (float)_car.Call("get_corner_compression", 0);
				// T2a returns rear for index >= 2; T1 returns 0 for anything.
				float rear = (float)_car.Call("get_corner_compression", 2);
				comp[0] = front; comp[1] = front;
				comp[2] = rear;  comp[3] = rear;
			}
		}
		else
		{
			for (int i = 0; i < 4; i++) comp[i] = 0f;
		}

		// Reverse visual steering sign
		float visSign = -1.0f;
		if (_car.HasMethod("get_drivetrain"))
		{
			var dtObj = _car.Call("get_drivetrain").AsGodotObject();
			if (dtObj != null && dtObj.HasMethod("get_gear") && (int)dtObj.Call("get_gear") == -1)
				visSign = 1.0f;
		}

		// Steering
		if (_car.HasMethod("get_steer_angle_for_corner"))
		{
			if (cornerCount >= 4)
			{
				for (int i = 0; i < 4; i++)
					steer[i] = visSign * (float)_car.Call("get_steer_angle_for_corner", i);
			}
			else
			{
				float sF = visSign * (float)_car.Call("get_steer_angle_for_corner", 0);
				float sR = visSign * (float)_car.Call("get_steer_angle_for_corner", 1);
				steer[0] = sF; steer[1] = sF;
				steer[2] = sR; steer[3] = sR;
			}
		}
		else
		{
			// Bicycle tiers (T1/T2a) don't bind get_steer_angle_for_corner.
			// Fallback to normalized steer * default max angle.
			float baseSteer = _car.GetSteer() * 0.25f * visSign;
			steer[0] = baseSteer; steer[1] = baseSteer;
			steer[2] = 0f;        steer[3] = 0f;
		}

		// Camber
		if (_car.HasMethod("get_camber_angle_for_corner"))
		{
			for (int i = 0; i < 4; i++)
				camber[i] = (float)_car.Call("get_camber_angle_for_corner", i);
		}
		else
		{
			for (int i = 0; i < 4; i++) camber[i] = 0f;
		}

		// Wheel omega
		if (_car.HasMethod("get_wheel_omega"))
		{
			if (cornerCount >= 4)
			{
				for (int i = 0; i < 4; i++)
					omega[i] = (float)_car.Call("get_wheel_omega", i);
			}
			else
			{
				float wF = (float)_car.Call("get_wheel_omega", 0);
				float wR = (float)_car.Call("get_wheel_omega", 1);
				omega[0] = wF; omega[1] = wF;
				omega[2] = wR; omega[3] = wR;
			}
		}
		else
		{
			for (int i = 0; i < 4; i++) omega[i] = 0f;
		}
	}

	public override void _PhysicsProcess(double delta)
	{
		if (Engine.IsEditorHint()) return;
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		Vector3 newPos = _car.GetPosition();
		if (!newPos.IsFinite()) return;
		Basis newBasis = ReadCarBasis();

		if (!_hasInterp || _currPos.DistanceSquaredTo(newPos) > 25.0f)
		{
			SnapInterpolation();
			return;
		}

		// Detect an actual scheduler step by checking BOTH position and
		// rotation. The old position-only check (> 0.0001 m² = 1 cm²) failed
		// whenever the car moved slower than ~0.6 m/s or was yawing in place:
		// _currBasis froze, _stepTimer grew unbounded, and yaw jumped/stepped
		// robotically when the threshold was finally crossed.
		bool posMoved = newPos.DistanceSquaredTo(_currPos) > 1e-8f;
		bool rotMoved = !newBasis.IsEqualApprox(_currBasis);
		bool stepFired = posMoved || rotMoved;

		Vector3 v = _car.GetVelocity();
		if (!v.IsFinite()) v = Vector3.Zero;
		bool stationary = v.LengthSquared() < 1e-4f && !stepFired;

		if (stepFired)
		{
			_stepInterval = _stepTimer + (float)delta;
			if (_stepInterval < 0.005f) _stepInterval = 0.016f;
			if (_stepInterval > 0.25f) _stepInterval = 0.25f;
			_stepTimer = 0f;

			_prevPos = _currPos;
			_prevBasis = _currBasis;
			for (int i = 0; i < 4; i++)
			{
				_prevComp[i] = _currComp[i];
				_prevSteer[i] = _currSteer[i];
				_prevCamber[i] = _currCamber[i];
				_prevOmega[i] = _currOmega[i];
			}

			_currPos = newPos;
			_currBasis = newBasis;
			_currVel = v;

			CaptureCornerState(_currComp, _currSteer, _currCamber, _currOmega);
		}
		else
		{
			_stepTimer += (float)delta;
			// Don't let the timer grow while parked — otherwise the first step
			// after a stop gets a huge _stepInterval and the interpolation
			// fraction becomes tiny for a long time.
			if (stationary) _stepTimer = 0f;
		}

		// Bump energy: sum |compression delta| per tick → m/s of suspension
		// work, smoothed with an exponential filter. This is what the camera
		// reads for surface roughness.
		float sumDelta = 0f;
		for (int i = 0; i < 4; i++)
			sumDelta += Mathf.Abs(_currComp[i] - _prevComp[i]);
		float dtSec = (float)delta;
		float rawBump = sumDelta / Mathf.Max(0.001f, dtSec);
		_bumpEnergy = Mathf.Lerp(_bumpEnergy, rawBump, 1f - Mathf.Exp(-10f * dtSec));
	}

	public override void _Process(double delta)
	{
		if (_wheelPivots[0] == null)
			ResolveNodes();

		if (Engine.IsEditorHint())
		{
			// Editor preview: if the user linked presets, use THEM — that's
			// the runtime's source of truth. ApplyPresets does the whole
			// dance (exports ← preset, hardpoints, clean transforms) and
			// running it every frame is fine (~20 assignments).
			//
			// Editing a pivot in the editor? It snaps back next frame. That's
			// the point — presets win. Unlink the presets if you want to
			// experiment with raw scene exports.
			if (PreviewChassis != null && PreviewWheels != null)
			{
				ApplyPresets(PreviewChassis, PreviewWheels);
			}
			else
			{
				// Legacy mode — no preview presets linked. Use whatever's on
				// the exports. Won't reflect preset edits, but nothing breaks.
				ApplyCleanTransforms();
				CalculateHardpoints();
			}
			ApplyEditorPreview();
			DrawDebugGeometry();
			return;
		}

		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		if (!_hasInterp)
			SnapInterpolation();

		// Unified interpolation fraction between the last two scheduler steps.
		// Uses _stepTimer (completed physics ticks since the last step) plus
		// Godot's sub-tick fraction. This replaces the old exponential
		// smoothing, which caused rotational lag and mismatched the wheels
		// (which used GetPhysicsInterpolationFraction directly).
		float physDelta = 1.0f / Mathf.Max(1, Engine.PhysicsTicksPerSecond);
		float subTick = Mathf.Clamp((float)Engine.GetPhysicsInterpolationFraction(), 0f, 1f);
		float timeSinceStep = _stepTimer + subTick * physDelta;
		float t = Mathf.Clamp(timeSinceStep / Mathf.Max(_stepInterval, 0.001f), 0f, 1f);

		// Exact interpolation between _prev and _curr (both position and
		// rotation). For 60 Hz cars t == GetPhysicsInterpolationFraction(),
		// matching Godot's standard physics interpolation. For low-freq AI
		// cars t spans 0..1 over the actual scheduler interval, so body and
		// wheels stay on the same timeline.
		Vector3 renderPos = _prevPos.Lerp(_currPos, t);
		if (!renderPos.IsFinite()) renderPos = _currPos;

		Quaternion qPrev = _prevBasis.GetRotationQuaternion();
		Quaternion qCurr = _currBasis.GetRotationQuaternion();
		_renderSmoothedRot = qPrev.Slerp(qCurr, t).Normalized();
		Basis renderBasis = new Basis(_renderSmoothedRot);

		_renderSmoothedPos = renderPos;
		RenderPosition = renderPos;
		RenderBasis = renderBasis;
		GlobalPosition = renderPos;
		GlobalBasis = renderBasis;

		// 1. Interpolated suspension compression → Pivot Y
		float cFL = Mathf.Lerp(_prevComp[0], _currComp[0], t);
		float cFR = Mathf.Lerp(_prevComp[1], _currComp[1], t);
		float cRL = Mathf.Lerp(_prevComp[2], _currComp[2], t);
		float cRR = Mathf.Lerp(_prevComp[3], _currComp[3], t);

		if (_wheelPivots[0] != null) _wheelPivots[0]!.Position = new Vector3(_baseFL.X, _baseFL.Y + cFL, _baseFL.Z);
		if (_wheelPivots[1] != null) _wheelPivots[1]!.Position = new Vector3(_baseFR.X, _baseFR.Y + cFR, _baseFR.Z);
		if (_wheelPivots[2] != null) _wheelPivots[2]!.Position = new Vector3(_baseRL.X, _baseRL.Y + cRL, _baseRL.Z);
		if (_wheelPivots[3] != null) _wheelPivots[3]!.Position = new Vector3(_baseRR.X, _baseRR.Y + cRR, _baseRR.Z);

		// 2. Interpolated steering (visSign already applied during capture)
		float sFL = Mathf.Lerp(_prevSteer[0], _currSteer[0], t);
		float sFR = Mathf.Lerp(_prevSteer[1], _currSteer[1], t);
		float sRL = Mathf.Lerp(_prevSteer[2], _currSteer[2], t);
		float sRR = Mathf.Lerp(_prevSteer[3], _currSteer[3], t);

		if (_wheelSteers[0] != null) _wheelSteers[0]!.Rotation = new Vector3(0, sFL, 0);
		if (_wheelSteers[1] != null) _wheelSteers[1]!.Rotation = new Vector3(0, sFR, 0);
		if (_wheelSteers[2] != null) _wheelSteers[2]!.Rotation = new Vector3(0, sRL, 0);
		if (_wheelSteers[3] != null) _wheelSteers[3]!.Rotation = new Vector3(0, sRR, 0);

		// 3. Interpolated camber
		for (int i = 0; i < 4; i++)
		{
			float camber = Mathf.Lerp(_prevCamber[i], _currCamber[i], t);
			if (_wheelCambers[i] != null) _wheelCambers[i]!.Rotation = new Vector3(camber, 0, 0);
		}

		// 4. Wheel spin around local Z — interpolate omega across the tick
		float dt = (float)delta;
		for (int i = 0; i < 4; i++)
		{
			float omega = Mathf.Lerp(_prevOmega[i], _currOmega[i], t);
			_wheelSpinAngle[i] -= omega * dt;
			if (_wheelSpins[i] != null)
				_wheelSpins[i]!.Rotation = new Vector3(0, 0, _wheelSpinAngle[i]);
		}

		UpdateLights();
		DrawDebugGeometry();
	}

	// --- Lights ---

	private static StandardMaterial3D MakeEmissiveMat(Color color, float energy)
	{
		var mat = new StandardMaterial3D();
		mat.AlbedoColor = new Color(color.R * 0.25f, color.G * 0.25f, color.B * 0.25f);
		mat.EmissionEnabled = true;
		mat.Emission = color;
		mat.EmissionEnergyMultiplier = energy;
		mat.Roughness = 0.35f;
		mat.Metallic = 0.0f;
		return mat;
	}

	private MeshInstance3D CreateLampMesh(Node3D parent, string name, Vector3 size, Vector3 localPos, Material mat)
	{
		var mi = new MeshInstance3D { Name = name };
		var box = new BoxMesh();
		box.Size = size;
		mi.Mesh = box;
		mi.Position = localPos;
		mi.MaterialOverride = mat;
		mi.CastShadow = GeometryInstance3D.ShadowCastingSetting.Off;
		parent.AddChild(mi);
		return mi;
	}

	private void EnsureLights()
	{
		if (!EnableLights) return;
		if (Engine.IsEditorHint()) return;
		if (_lightsBuilt) return;

		_lightsRoot = new Node3D { Name = "Lights" };
		AddChild(_lightsRoot);

		_headlightsOn = HeadlightsStartOn;

		float zAbs = Mathf.Abs(HeadlightLocalOffset.Z);

		// Headlight emissive bulbs
		_headlightBulbMat = MakeEmissiveMat(HeadlightColor,
			_headlightsOn ? HeadlightBulbEnergyOn : HeadlightBulbEnergyOff);
		_headlightMeshR = CreateLampMesh(_lightsRoot, "HeadlightBulb_R",
			HeadlightBulbSize,
			new Vector3(HeadlightLocalOffset.X, HeadlightLocalOffset.Y, zAbs),
			_headlightBulbMat);
		_headlightMeshL = CreateLampMesh(_lightsRoot, "HeadlightBulb_L",
			HeadlightBulbSize,
			new Vector3(HeadlightLocalOffset.X, HeadlightLocalOffset.Y, -zAbs),
			_headlightBulbMat);

		// Headlight spotlights (point along car +X)
		if (CreateHeadlightSpots)
		{
			float spotX = HeadlightLocalOffset.X + 0.08f;
			_headlightSpotR = new SpotLight3D
			{
				Name = "HeadlightSpot_R",
				Position = new Vector3(spotX, HeadlightLocalOffset.Y, zAbs),
				RotationDegrees = new Vector3(0, -90, 0),
				SpotRange = HeadlightSpotRange,
				SpotAngle = HeadlightSpotAngleDeg,
				LightEnergy = HeadlightSpotEnergy,
				LightColor = HeadlightColor,
				ShadowEnabled = false
			};
			_lightsRoot.AddChild(_headlightSpotR);

			_headlightSpotL = new SpotLight3D
			{
				Name = "HeadlightSpot_L",
				Position = new Vector3(spotX, HeadlightLocalOffset.Y, -zAbs),
				RotationDegrees = new Vector3(0, -90, 0),
				SpotRange = HeadlightSpotRange,
				SpotAngle = HeadlightSpotAngleDeg,
				LightEnergy = HeadlightSpotEnergy,
				LightColor = HeadlightColor,
				ShadowEnabled = false
			};
			_lightsRoot.AddChild(_headlightSpotL);
		}

		// Tail lights (shared emissive material: both sides brighten together)
		float tailZ = Mathf.Abs(TailLightLocalOffset.Z);
		_tailMat = MakeEmissiveMat(TailColor,
			_headlightsOn ? TailRunningEnergy : 0.05f);
		_tailMeshR = CreateLampMesh(_lightsRoot, "TailLight_R",
			TailLightSize,
			new Vector3(TailLightLocalOffset.X, TailLightLocalOffset.Y, tailZ),
			_tailMat);
		_tailMeshL = CreateLampMesh(_lightsRoot, "TailLight_L",
			TailLightSize,
			new Vector3(TailLightLocalOffset.X, TailLightLocalOffset.Y, -tailZ),
			_tailMat);

		// Third brake light (separate material: only bright on brake)
		if (UseThirdBrakeLight)
		{
			_thirdBrakeMat = MakeEmissiveMat(TailColor, 0.05f);
			_thirdBrakeMesh = CreateLampMesh(_lightsRoot, "ThirdBrakeLight",
				ThirdBrakeSize, ThirdBrakeLocalOffset, _thirdBrakeMat);
		}

		// Reverse lights
		float revZ = Mathf.Abs(ReverseLightLocalOffset.Z);
		_reverseMat = MakeEmissiveMat(ReverseColor, 0.02f);
		_reverseMeshR = CreateLampMesh(_lightsRoot, "ReverseLight_R",
			ReverseLightSize,
			new Vector3(ReverseLightLocalOffset.X, ReverseLightLocalOffset.Y, revZ),
			_reverseMat);
		_reverseMeshL = CreateLampMesh(_lightsRoot, "ReverseLight_L",
			ReverseLightSize,
			new Vector3(ReverseLightLocalOffset.X, ReverseLightLocalOffset.Y, -revZ),
			_reverseMat);

		// Tail glow omni light
		if (CreateTailGlow)
		{
			_tailGlow = new OmniLight3D
			{
				Name = "TailGlow",
				Position = new Vector3(TailLightLocalOffset.X - 0.10f, TailLightLocalOffset.Y, 0f),
				OmniRange = TailGlowRange,
				LightColor = TailColor,
				LightEnergy = 0.0f,
				ShadowEnabled = false,
				Visible = false
			};
			_lightsRoot.AddChild(_tailGlow);
		}

		_lightsBuilt = true;
		UpdateLights();
	}

	private void UpdateLights()
	{
		if (!_lightsBuilt || !EnableLights) return;
		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		float brake = _car.GetBrake();
		bool braking = brake > 0.05f;

		// Reverse detection: geared drivetrains expose gear == -1. Simple
		// drivetrains have no reverse gear; fall back to velocity vs nose.
		bool reversing = false;
		if (_car.HasMethod("get_drivetrain"))
		{
			var dtObj = _car.Call("get_drivetrain").AsGodotObject();
			if (dtObj != null)
			{
				bool hasGearbox = dtObj.HasMethod("has_gearbox") && (bool)dtObj.Call("has_gearbox");
				if (hasGearbox && dtObj.HasMethod("get_gear"))
				{
					reversing = (int)dtObj.Call("get_gear") == -1;
				}
				else
				{
					Vector3 vel = _car.GetVelocity();
					Vector3 fwd = _car.HasMethod("get_orientation")
						? new Basis((Quaternion)_car.Call("get_orientation")).X
						: new Basis(Vector3.Up, (float)_car.Call("get_yaw")).X;
					fwd.Y = 0f;
					if (fwd.LengthSquared() > 1e-4f)
					{
						fwd = fwd.Normalized();
						reversing = vel.Length() > 0.8f && vel.Dot(fwd) < -0.5f;
					}
				}
			}
		}

		// Headlights
		if (_headlightSpotL != null) _headlightSpotL.Visible = _headlightsOn;
		if (_headlightSpotR != null) _headlightSpotR.Visible = _headlightsOn;
		if (_headlightBulbMat != null)
			_headlightBulbMat.EmissionEnergyMultiplier = _headlightsOn
				? HeadlightBulbEnergyOn : HeadlightBulbEnergyOff;

		// Tail/brake lights
		if (_tailMat != null)
		{
			float e;
			if (braking) e = TailBrakeEnergy;
			else if (_headlightsOn) e = TailRunningEnergy;
			else e = 0.05f;
			_tailMat.EmissionEnergyMultiplier = e;
		}

		// Third brake light (only on brake)
		if (_thirdBrakeMat != null)
			_thirdBrakeMat.EmissionEnergyMultiplier = braking ? ThirdBrakeEnergy : 0.05f;

		// Reverse lights
		if (_reverseMat != null)
			_reverseMat.EmissionEnergyMultiplier = reversing ? ReverseLightEnergy : 0.02f;

		// Tail glow
		if (_tailGlow != null)
		{
			bool on = braking || _headlightsOn;
			_tailGlow.Visible = on;
			if (on)
				_tailGlow.LightEnergy = braking ? TailGlowEnergyBrake : 0.4f;
		}
	}

	private void ApplyEditorPreview()
	{
		if (!ShowPreview) return;
		if (_wheelSteers[0] == null || _wheelCambers[0] == null) return;

		// --- Pivot position at equilibrium compression ---
		// Editor preview used to leave pivots wherever the scene had them
		// (because `_Process` only writes them at runtime). Result: an editor
		// that showed wheels floating above the ground, and a runtime that
		// suddenly dropped them 6 cm. "Extreme precision"? Not so much.
		//
		// We compute the rest compression from static load / spring rate.
		// If no suspension preset is linked, show zero compression (spawn
		// state, before gravity settles).
		float compFront = 0f, compRear = 0f;
		if (PreviewChassis != null && PreviewSuspension != null)
		{
			compFront = ComputeEquilibriumCompression(true, PreviewChassis, PreviewSuspension);
			compRear = ComputeEquilibriumCompression(false, PreviewChassis, PreviewSuspension);
		}

		if (_wheelPivots[0] != null) _wheelPivots[0]!.Position = new Vector3(_baseFL.X, _baseFL.Y + compFront, _baseFL.Z);
		if (_wheelPivots[1] != null) _wheelPivots[1]!.Position = new Vector3(_baseFR.X, _baseFR.Y + compFront, _baseFR.Z);
		if (_wheelPivots[2] != null) _wheelPivots[2]!.Position = new Vector3(_baseRL.X, _baseRL.Y + compRear, _baseRL.Z);
		if (_wheelPivots[3] != null) _wheelPivots[3]!.Position = new Vector3(_baseRR.X, _baseRR.Y + compRear, _baseRR.Z);

		// Steering / camber preview — unchanged from before.
		if (_wheelSteers[0] != null) _wheelSteers[0]!.Rotation = new Vector3(0, -PreviewSteer - PreviewToeFront, 0);
		if (_wheelSteers[1] != null) _wheelSteers[1]!.Rotation = new Vector3(0, -PreviewSteer + PreviewToeFront, 0);
		if (_wheelSteers[2] != null) _wheelSteers[2]!.Rotation = new Vector3(0, -PreviewToeRear, 0);
		if (_wheelSteers[3] != null) _wheelSteers[3]!.Rotation = new Vector3(0, +PreviewToeRear, 0);

		if (_wheelCambers[0] != null) _wheelCambers[0]!.Rotation = new Vector3(-PreviewCamberFront, 0, 0);
		if (_wheelCambers[1] != null) _wheelCambers[1]!.Rotation = new Vector3(+PreviewCamberFront, 0, 0);
		if (_wheelCambers[2] != null) _wheelCambers[2]!.Rotation = new Vector3(-PreviewCamberRear, 0, 0);
		if (_wheelCambers[3] != null) _wheelCambers[3]!.Rotation = new Vector3(+PreviewCamberRear, 0, 0);
	}

	// Static-load / spring-rate = equilibrium compression. Matches the
	// formula in the C++ step():
	//   T2a (bicycle): load = weight * (cg_other / wb)           [one spring per axle]
	//   T2b/c (4-wheel): load = weight * (cg_other / wb) * 0.5   [one spring per wheel]
	//   k_scaled = spring_rate * (mass / 800)
	//   comp = load / k_scaled
	// Returns 0 for T1 (no suspension) — the editor shows wheels at the base
	// position which is what T1 does at runtime too (hover raycast clamps
	// ride height, no spring compression).
	private float ComputeEquilibriumCompression(bool front, ChassisPreset chassis, SuspensionPreset susp)
	{
		if (chassis.Mass < 1f || chassis.WheelBase < 0.1f) return 0f;
		if (chassis.Tier == 1) return 0f;

		float totalWeight = chassis.Mass * 9.81f;
		float wb = chassis.WheelBase;
		float cgFront = Mathf.Clamp(wb * 0.5f - chassis.CgOffsetX, 0.5f, wb - 0.5f);
		float cgRear = wb - cgFront;

		float staticAxle = front
			? totalWeight * (cgRear / wb)
			: totalWeight * (cgFront / wb);
		if (chassis.Tier >= 3) staticAxle *= 0.5f;   // 4-corner: split across 2 wheels

		float k = (front ? susp.SpringRateFront : susp.SpringRateRear) * (chassis.Mass / 800f);
		if (k < 1f) return 0f;

		return Mathf.Clamp(staticAxle / k, 0f, chassis.SuspensionTravel);
	}

	private void DrawDebugGeometry()
	{
		if (_debugMesh == null) return;

		bool runCollision = DrawCollisionBox;
		bool runHArch = ShowHArchitecture;
		bool runLights = ShowLightDebug;
		bool runWheelRadius = ShowWheelRadiusDebug;
		bool runSusp = ShowSuspensionDebug && !Engine.IsEditorHint()
			&& _car != null && GodotObject.IsInstanceValid(_car)
			&& _car.HasMethod("get_dbg_ray_start");

		if (!runCollision && !runHArch && !runLights && !runWheelRadius && !runSusp)
		{
			if (_debugMeshInstance != null && _debugMeshInstance.Visible)
				_debugMeshInstance.Visible = false;
			return;
		}

		if (_debugMeshInstance != null && !_debugMeshInstance.Visible)
			_debugMeshInstance.Visible = true;

		_debugMesh.ClearSurfaces();
		_debugMesh.SurfaceBegin(Mesh.PrimitiveType.Lines);
		_hasDebugVerts = false;

		Vector3 offset = Engine.IsEditorHint() ? Vector3.Zero : GlobalPosition;
		Basis rot = Engine.IsEditorHint() ? Basis.Identity : GlobalBasis;

		if (runCollision)
			DrawCollisionBoxLines(offset, rot);

		if (runHArch)
			DrawHArchitecture(offset, rot);

		if (runLights)
			DrawLightDebug(offset, rot);

		if (runWheelRadius)
			DrawWheelRadiusDebug(offset, rot);

		if (runSusp)
			DrawSuspensionDebug();

		if (_hasDebugVerts)
			_debugMesh.SurfaceEnd();
		else
			_debugMesh.ClearSurfaces();
	}

	// --- Light debug ---
	// Box at each lamp position + arrow showing facing direction.
	// Headlights arrow along +X (forward); tail/reverse arrow along -X
	// (backward). Colors match the lamp type: warm yellow headlight,
	// red tail/brake, pale blue-white reverse. Draws in both editor
	// (local space) and runtime (world space).
	private void DrawLightDebug(Vector3 offset, Basis rot)
	{
		Color headCol = new Color(1.0f, 0.9f, 0.45f, 0.95f);
		Color tailCol = new Color(1.0f, 0.25f, 0.15f, 0.95f);
		Color revCol  = new Color(0.85f, 0.9f, 1.0f, 0.95f);
		Color brakeCol = new Color(1.0f, 0.15f, 0.1f, 0.95f);

		float headZ = Mathf.Abs(HeadlightLocalOffset.Z);
		Vector3 headR = new Vector3(HeadlightLocalOffset.X, HeadlightLocalOffset.Y,  headZ);
		Vector3 headL = new Vector3(HeadlightLocalOffset.X, HeadlightLocalOffset.Y, -headZ);
		DrawLightDebugLamp(offset, rot, headR, HeadlightBulbSize, headCol, Vector3.Right, true);
		DrawLightDebugLamp(offset, rot, headL, HeadlightBulbSize, headCol, Vector3.Right, true);

		float tailZ = Mathf.Abs(TailLightLocalOffset.Z);
		Vector3 tailR = new Vector3(TailLightLocalOffset.X, TailLightLocalOffset.Y,  tailZ);
		Vector3 tailL = new Vector3(TailLightLocalOffset.X, TailLightLocalOffset.Y, -tailZ);
		DrawLightDebugLamp(offset, rot, tailR, TailLightSize, tailCol, Vector3.Left, false);
		DrawLightDebugLamp(offset, rot, tailL, TailLightSize, tailCol, Vector3.Left, false);

		if (UseThirdBrakeLight)
		{
			DrawLightDebugLamp(offset, rot, ThirdBrakeLocalOffset, ThirdBrakeSize, brakeCol, Vector3.Left, false);
		}

		float revZ = Mathf.Abs(ReverseLightLocalOffset.Z);
		Vector3 revR = new Vector3(ReverseLightLocalOffset.X, ReverseLightLocalOffset.Y,  revZ);
		Vector3 revL = new Vector3(ReverseLightLocalOffset.X, ReverseLightLocalOffset.Y, -revZ);
		DrawLightDebugLamp(offset, rot, revR, ReverseLightSize, revCol, Vector3.Left, false);
		DrawLightDebugLamp(offset, rot, revL, ReverseLightSize, revCol, Vector3.Left, false);
	}

	private void DrawLightDebugLamp(Vector3 offset, Basis rot, Vector3 centerLocal, Vector3 size, Color color, Vector3 forwardLocal, bool arrowHead)
	{
		DrawBoxAt(offset, rot, centerLocal, size, color);

		Vector3 centerWorld = offset + rot * centerLocal;
		Vector3 dirWorld = (rot * forwardLocal).Normalized();
		float arrowLen = 1.2f;
		Vector3 tip = centerWorld + dirWorld * arrowLen;
		DrawLine(centerWorld, tip, color);

		if (arrowHead)
		{
			Vector3 side = dirWorld.Cross(Vector3.Up);
			if (side.LengthSquared() < 1e-4f) side = dirWorld.Cross(Vector3.Right);
			side = side.Normalized();
			float back = 0.18f;
			float halfW = 0.12f;
			DrawLine(tip, tip - dirWorld * back + side * halfW, color);
			DrawLine(tip, tip - dirWorld * back - side * halfW, color);
		}
	}

	// --- Wheel radius debug ---
	// Circle of radius WheelRadius drawn at each hardpoint in the local
	// X-Y plane (axle along Z, matching the wheel mesh orientation).
	// Tune WheelRadius in the Inspector while watching the circle line up
	// with the actual tire mesh.
	private void DrawWheelRadiusDebug(Vector3 offset, Basis rot)
	{
		Color c = new Color(0.2f, 1.0f, 0.85f, 0.95f);
		Vector3[] centers = { _baseFL, _baseFR, _baseRL, _baseRR };

		Vector3 axisX = rot * Vector3.Right;
		Vector3 axisY = rot * Vector3.Up;
		Vector3 axisZ = rot * Vector3.Back; // local +Z = right; Back = (0,0,1)

		for (int i = 0; i < 4; i++)
		{
			Vector3 cWorld = offset + rot * centers[i];
			DrawCircleWorld(cWorld, axisX, axisY, WheelRadius, c, 16);
			DrawCrossLocal(cWorld, axisX, axisY, axisZ, 0.06f, c);
		}
	}

	private void DrawBoxAt(Vector3 offset, Basis rot, Vector3 centerLocal, Vector3 size, Color color)
	{
		Vector3 half = size * 0.5f;
		Vector3[] corners = new Vector3[8];
		corners[0] = offset + rot * (centerLocal + new Vector3(-half.X, -half.Y, -half.Z));
		corners[1] = offset + rot * (centerLocal + new Vector3( half.X, -half.Y, -half.Z));
		corners[2] = offset + rot * (centerLocal + new Vector3(-half.X,  half.Y, -half.Z));
		corners[3] = offset + rot * (centerLocal + new Vector3( half.X,  half.Y, -half.Z));
		corners[4] = offset + rot * (centerLocal + new Vector3(-half.X, -half.Y,  half.Z));
		corners[5] = offset + rot * (centerLocal + new Vector3( half.X, -half.Y,  half.Z));
		corners[6] = offset + rot * (centerLocal + new Vector3(-half.X,  half.Y,  half.Z));
		corners[7] = offset + rot * (centerLocal + new Vector3( half.X,  half.Y,  half.Z));

		int[,] edges = new int[,] {
			{0,1}, {0,2}, {0,4}, {1,3}, {1,5}, {2,3},
			{2,6}, {3,7}, {4,5}, {4,6}, {5,7}, {6,7}
		};

		for (int i = 0; i < 12; i++)
			DrawLine(corners[edges[i, 0]], corners[edges[i, 1]], color);
	}

	private void DrawCircleWorld(Vector3 center, Vector3 axisX, Vector3 axisY, float radius, Color color, int segments)
	{
		Vector3 prev = center + axisX * radius;
		for (int i = 1; i <= segments; i++)
		{
			float a = (float)i / segments * Mathf.Tau;
			Vector3 p = center + axisX * (Mathf.Cos(a) * radius) + axisY * (Mathf.Sin(a) * radius);
			DrawLine(prev, p, color);
			prev = p;
		}
	}

	private void DrawCrossLocal(Vector3 posWorld, Vector3 axisX, Vector3 axisY, Vector3 axisZ, float size, Color color)
	{
		DrawLine(posWorld - axisX * size, posWorld + axisX * size, color);
		DrawLine(posWorld - axisY * size, posWorld + axisY * size, color);
		DrawLine(posWorld - axisZ * size, posWorld + axisZ * size, color);
	}

	private void DrawHArchitecture(Vector3 offset, Basis rot)
	{
		Vector3 wFL = offset + rot * _baseFL;
		Vector3 wFR = offset + rot * _baseFR;
		Vector3 wRL = offset + rot * _baseRL;
		Vector3 wRR = offset + rot * _baseRR;

		Color hColor = new Color(0.2f, 0.8f, 1.0f, 0.8f);
		Color spineColor = new Color(1f, 1f, 0f, 0.8f);

		DrawLine(wFL, wFR, hColor);
		DrawLine(wRL, wRR, hColor);
		DrawLine(wFL, wRL, hColor);
		DrawLine(wFR, wRR, hColor);

		Vector3 frontMid = (wFL + wFR) * 0.5f;
		Vector3 rearMid = (wRL + wRR) * 0.5f;
		DrawLine(frontMid, rearMid, spineColor);

		DrawCross(wFL, Colors.Red);
		DrawCross(wFR, Colors.Green);
		DrawCross(wRL, Colors.Blue);
		DrawCross(wRR, Colors.Yellow);
	}

	private void DrawCollisionBoxLines(Vector3 offset, Basis rot)
	{
		Color c = new Color(1f, 0.2f, 0.2f, 0.8f);
		Vector3[] corners = new Vector3[8];
		corners[0] = offset + rot * (new Vector3(-BoxHalfExtents.X, -BoxHalfExtents.Y, -BoxHalfExtents.Z) + BoxOffset);
		corners[1] = offset + rot * (new Vector3( BoxHalfExtents.X, -BoxHalfExtents.Y, -BoxHalfExtents.Z) + BoxOffset);
		corners[2] = offset + rot * (new Vector3(-BoxHalfExtents.X,  BoxHalfExtents.Y, -BoxHalfExtents.Z) + BoxOffset);
		corners[3] = offset + rot * (new Vector3( BoxHalfExtents.X,  BoxHalfExtents.Y, -BoxHalfExtents.Z) + BoxOffset);
		corners[4] = offset + rot * (new Vector3(-BoxHalfExtents.X, -BoxHalfExtents.Y,  BoxHalfExtents.Z) + BoxOffset);
		corners[5] = offset + rot * (new Vector3( BoxHalfExtents.X, -BoxHalfExtents.Y,  BoxHalfExtents.Z) + BoxOffset);
		corners[6] = offset + rot * (new Vector3(-BoxHalfExtents.X,  BoxHalfExtents.Y,  BoxHalfExtents.Z) + BoxOffset);
		corners[7] = offset + rot * (new Vector3( BoxHalfExtents.X,  BoxHalfExtents.Y,  BoxHalfExtents.Z) + BoxOffset);

		int[,] edges = new int[,] {
			{0,1}, {0,2}, {0,4}, {1,3}, {1,5}, {2,3},
			{2,6}, {3,7}, {4,5}, {4,6}, {5,7}, {6,7}
		};

		for (int i = 0; i < 12; i++)
			DrawLine(corners[edges[i, 0]], corners[edges[i, 1]], c);
	}

	private void DrawSuspensionDebug()
	{
		if (_car == null || !_car.HasMethod("get_dbg_ray_start")) return;

		int rayCount = 12;
		if (_car.HasMethod("get_dbg_ray_count"))
			rayCount = (int)_car.Call("get_dbg_ray_count");

		for (int i = 0; i < rayCount; i++)
		{
			Vector3 start = (Vector3)_car.Call("get_dbg_ray_start", i);
			Vector3 end = (Vector3)_car.Call("get_dbg_ray_end", i);
			bool hitFound = (bool)_car.Call("get_dbg_ray_found", i);

			Color castColor;
			if (rayCount == 12)
			{
				int rayType = i % 3;
				if (rayType == 0) castColor = hitFound ? Colors.Red : new Color(1, 0, 0, 0.3f);
				else if (rayType == 1) castColor = hitFound ? Colors.Lime : new Color(0, 1, 0, 0.3f);
				else castColor = hitFound ? Colors.Blue : new Color(0, 0, 1, 0.3f);
			}
			else if (rayCount == 4)
				castColor = hitFound ? Colors.Orange : new Color(1, 0.5f, 0, 0.3f);
			else if (rayCount == 2)
				castColor = hitFound ? Colors.Magenta : new Color(1, 0, 1, 0.3f);
			else
				castColor = hitFound ? Colors.Cyan : new Color(0, 1, 1, 0.3f);

			DrawLine(start, end, castColor);

			if (hitFound)
			{
				DrawCross(end, Colors.Magenta);
				if (_car.HasMethod("get_dbg_ray_hit"))
				{
					Vector3 hitPos = (Vector3)_car.Call("get_dbg_ray_hit", i);
					Vector3 hitNorm = (Vector3)_car.Call("get_dbg_ray_normal", i);
					DrawLine(hitPos, hitPos + hitNorm * 0.5f, Colors.Yellow);
				}
			}
		}
	}

	private void DrawLine(Vector3 start, Vector3 end, Color color)
	{
		if (_debugMesh == null) return;
		_hasDebugVerts = true;
		_debugMesh.SurfaceSetColor(color);
		_debugMesh.SurfaceAddVertex(start);
		_debugMesh.SurfaceAddVertex(end);
	}

	private void DrawCross(Vector3 pos, Color color)
	{
		if (_debugMesh == null) return;
		float size = 0.1f;
		DrawLine(pos + new Vector3(-size, 0, 0), pos + new Vector3(size, 0, 0), color);
		DrawLine(pos + new Vector3(0, -size, 0), pos + new Vector3(0, size, 0), color);
		DrawLine(pos + new Vector3(0, 0, -size), pos + new Vector3(0, 0, size), color);
	}
}