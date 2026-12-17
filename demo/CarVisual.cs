using Godot;
using GDExtensionBindgen;

[Tool]
public partial class CarVisual : Node3D
{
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

	private ImmediateMesh? _debugMesh;
	private MeshInstance3D? _debugMeshInstance;
	private bool _hasDebugVerts;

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
	private float[] _currOmega = new float[4];
	private bool _hasInterp;
	private ulong _lastPhysicsTickUsec;

	public override void _Ready()
	{
		ProcessPhysicsPriority = 10; // run after SimulationScheduler in physics tick
		ResolveNodes();
		CalculateHardpoints();
		ApplyCleanTransforms();
		EnsureDebugMesh();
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

		// 1. Kill the common glTF Pivot rotation (90, ±90, 0). Pivot should only
		// carry position + suspension compression.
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
				_wheelMeshes[i]!.Scale = Vector3.One;
			}
		}

		// 2. Wheel mesh upright orientation in Physics frame:
		// axle along Z (lateral), left/right rim outward.
		if (_wheelMeshes[0] != null) _wheelMeshes[0]!.RotationDegrees = FL_WheelMeshEulerDeg;
		if (_wheelMeshes[1] != null) _wheelMeshes[1]!.RotationDegrees = FR_WheelMeshEulerDeg;
		if (_wheelMeshes[2] != null) _wheelMeshes[2]!.RotationDegrees = RL_WheelMeshEulerDeg;
		if (_wheelMeshes[3] != null) _wheelMeshes[3]!.RotationDegrees = RR_WheelMeshEulerDeg;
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
			_wheelSpinAngle[i] = 0f;
		}

		RenderPosition = p;
		RenderBasis = b;
		_hasInterp = true;
	}

	private Basis ReadCarBasis()
	{
		if (_car == null) return Basis.Identity;
		if (_car.HasMethod("get_orientation"))
			return new Basis((Quaternion)_car.Call("get_orientation"));
		if (_car.HasMethod("get_yaw"))
			return new Basis(Vector3.Up, (float)_car.Call("get_yaw"));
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

		_lastPhysicsTickUsec = Time.GetTicksUsec();

		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		Vector3 newPos = _car.GetPosition();
		if (!newPos.IsFinite()) return;

		// First tick or teleport jump: snap instead of interpolating across map.
		if (!_hasInterp || _currPos.DistanceSquaredTo(newPos) > 25.0f)
		{
			SnapInterpolation();
			return;
		}

		_prevPos = _currPos;
		_prevBasis = _currBasis;
		for (int i = 0; i < 4; i++)
		{
			_prevComp[i] = _currComp[i];
			_prevSteer[i] = _currSteer[i];
			_prevCamber[i] = _currCamber[i];
		}

		_currPos = newPos;
		_currBasis = ReadCarBasis();
		CaptureCornerState(_currComp, _currSteer, _currCamber, _currOmega);
	}

	public override void _Process(double delta)
	{
		if (_wheelPivots[0] == null)
			ResolveNodes();

		if (Engine.IsEditorHint())
		{
			ApplyCleanTransforms();
			CalculateHardpoints();
			ApplyEditorPreview();
			DrawDebugGeometry();
			return;
		}

		if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

		if (!_hasInterp)
			SnapInterpolation();

		ulong nowUsec = Time.GetTicksUsec();
		if (_lastPhysicsTickUsec == 0) _lastPhysicsTickUsec = nowUsec;
		double elapsedSec = (double)(nowUsec - _lastPhysicsTickUsec) / 1_000_000.0;
		double tickSec = 1.0 / Mathf.Max(1, Engine.PhysicsTicksPerSecond);
		float f = Mathf.Clamp((float)(elapsedSec / tickSec), 0f, 1f);

		Vector3 renderPos = _prevPos.Lerp(_currPos, f);
		if (!renderPos.IsFinite()) return;

		Quaternion qPrev = _prevBasis.GetRotationQuaternion();
		Quaternion qCurr = _currBasis.GetRotationQuaternion();
		Basis renderBasis = new Basis(qPrev.Slerp(qCurr, f));

		RenderPosition = renderPos;
		RenderBasis = renderBasis;
		GlobalPosition = renderPos;
		GlobalBasis = renderBasis;

		// 1. Interpolated suspension compression -> Pivot Y
		float cFL = Mathf.Lerp(_prevComp[0], _currComp[0], f);
		float cFR = Mathf.Lerp(_prevComp[1], _currComp[1], f);
		float cRL = Mathf.Lerp(_prevComp[2], _currComp[2], f);
		float cRR = Mathf.Lerp(_prevComp[3], _currComp[3], f);

		if (_wheelPivots[0] != null) _wheelPivots[0]!.Position = new Vector3(_baseFL.X, _baseFL.Y + cFL, _baseFL.Z);
		if (_wheelPivots[1] != null) _wheelPivots[1]!.Position = new Vector3(_baseFR.X, _baseFR.Y + cFR, _baseFR.Z);
		if (_wheelPivots[2] != null) _wheelPivots[2]!.Position = new Vector3(_baseRL.X, _baseRL.Y + cRL, _baseRL.Z);
		if (_wheelPivots[3] != null) _wheelPivots[3]!.Position = new Vector3(_baseRR.X, _baseRR.Y + cRR, _baseRR.Z);

		// 2. Interpolated steering (visSign already applied during capture)
		float sFL = Mathf.Lerp(_prevSteer[0], _currSteer[0], f);
		float sFR = Mathf.Lerp(_prevSteer[1], _currSteer[1], f);
		float sRL = Mathf.Lerp(_prevSteer[2], _currSteer[2], f);
		float sRR = Mathf.Lerp(_prevSteer[3], _currSteer[3], f);

		if (_wheelSteers[0] != null) _wheelSteers[0]!.Rotation = new Vector3(0, sFL, 0);
		if (_wheelSteers[1] != null) _wheelSteers[1]!.Rotation = new Vector3(0, sFR, 0);
		if (_wheelSteers[2] != null) _wheelSteers[2]!.Rotation = new Vector3(0, sRL, 0);
		if (_wheelSteers[3] != null) _wheelSteers[3]!.Rotation = new Vector3(0, sRR, 0);

		// 3. Interpolated camber
		for (int i = 0; i < 4; i++)
		{
			float camber = Mathf.Lerp(_prevCamber[i], _currCamber[i], f);
			if (_wheelCambers[i] != null) _wheelCambers[i]!.Rotation = new Vector3(camber, 0, 0);
		}

		// 4. Wheel spin around local Z
		float dt = (float)delta;
		for (int i = 0; i < 4; i++)
		{
			_wheelSpinAngle[i] -= _currOmega[i] * dt;
			if (_wheelSpins[i] != null)
				_wheelSpins[i]!.Rotation = new Vector3(0, 0, _wheelSpinAngle[i]);
		}

		DrawDebugGeometry();
	}
	private void ApplyEditorPreview()
	{
		if (!ShowPreview) return;
		if (_wheelSteers[0] == null || _wheelCambers[0] == null) return;

		if (_wheelSteers[0] != null) _wheelSteers[0]!.Rotation = new Vector3(0, -PreviewSteer - PreviewToeFront, 0);
		if (_wheelSteers[1] != null) _wheelSteers[1]!.Rotation = new Vector3(0, -PreviewSteer + PreviewToeFront, 0);
		if (_wheelSteers[2] != null) _wheelSteers[2]!.Rotation = new Vector3(0, -PreviewToeRear, 0);
		if (_wheelSteers[3] != null) _wheelSteers[3]!.Rotation = new Vector3(0, +PreviewToeRear, 0);

		if (_wheelCambers[0] != null) _wheelCambers[0]!.Rotation = new Vector3(-PreviewCamberFront, 0, 0);
		if (_wheelCambers[1] != null) _wheelCambers[1]!.Rotation = new Vector3(+PreviewCamberFront, 0, 0);
		if (_wheelCambers[2] != null) _wheelCambers[2]!.Rotation = new Vector3(-PreviewCamberRear, 0, 0);
		if (_wheelCambers[3] != null) _wheelCambers[3]!.Rotation = new Vector3(+PreviewCamberRear, 0, 0);
	}

	private void DrawDebugGeometry()
	{
		if (_debugMesh == null) return;

		bool runCollision = DrawCollisionBox;
		bool runHArch = ShowHArchitecture;
		bool runSusp = ShowSuspensionDebug && !Engine.IsEditorHint()
			&& _car != null && GodotObject.IsInstanceValid(_car)
			&& _car.HasMethod("get_dbg_ray_start");

		if (!runCollision && !runHArch && !runSusp)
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

		if (runSusp)
			DrawSuspensionDebug();

		if (_hasDebugVerts)
			_debugMesh.SurfaceEnd();
		else
			_debugMesh.ClearSurfaces();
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