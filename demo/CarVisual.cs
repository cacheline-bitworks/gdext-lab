using Godot;
using GDExtensionBindgen;

[Tool]
public partial class CarVisual : Node3D
{
    private VehicleBody? _car;

    [ExportGroup("Chassis Dimensions")]
    [Export] public float WheelBase = 3.0f;
    [Export] public float TrackWidth = 1.8f;
    [Export] public float RideHeight = -0.4f;
    [Export] public float WheelRadius = 0.4f;
    [Export] public float SuspensionTravel = 0.3f;
    [Export] public float CgOffsetX = 0.0f;

    // Editor-only preview. Does NOT affect physics. Drag these in the Inspector
    // while the editor is open and the wheels in the viewport update live.
    // Matches F1CamberFront/F1ToeFront sign convention: negative camber = inward.
    [ExportGroup("Editor Preview (visual only)")]
    [Export] public bool  ShowPreview          = true;
    [Export] public float PreviewCamberFront   = -0.0262f;  // -1.5°
    [Export] public float PreviewCamberRear    = -0.0175f;  // -1.0°
    [Export] public float PreviewToeFront      =  0.0087f;  // +0.5° toe-in
    [Export] public float PreviewToeRear       =  0.0f;
    [Export] public float PreviewSteer         =  0.0f;     // yaw both fronts (for eye check)

    private Vector3 _baseFL, _baseFR, _baseRL, _baseRR;
    private Node3D[] _wheelPivots = new Node3D[4];
    private Node3D[] _wheelCambers = new Node3D[4];
    private Node3D[] _wheelSpins = new Node3D[4];
    private MeshInstance3D[] _wheelMeshes = new MeshInstance3D[4];

    private ImmediateMesh? _debugMesh;
    private MeshInstance3D? _debugMeshInstance;

    public override void _Ready()
    {
        EnsureVisuals();
        if (Engine.IsEditorHint()) CalculateHardpoints();
    }

    // Idempotent. Safe to call every frame. Handles:
    //  - Fresh instance (creates nodes)
    //  - Hot-reload: new C# object, old Godot nodes still in tree -> adopt by name
    //  - Partial state (e.g. wheels exist, debug mesh lost) -> fill in the gap
    private void EnsureVisuals()
    {
        if (_wheelPivots[0] != null && _wheelCambers[0] != null && _debugMeshInstance != null)
            return;
        CreateWheelVisuals();
        CreateDebugMesh();
    }

    private void CalculateHardpoints()
    {
        _baseFL = new Vector3((WheelBase/2) - CgOffsetX, RideHeight, -TrackWidth/2);
        _baseFR = new Vector3((WheelBase/2) - CgOffsetX, RideHeight,  TrackWidth/2);
        _baseRL = new Vector3(-(WheelBase/2) - CgOffsetX, RideHeight, -TrackWidth/2);
        _baseRR = new Vector3(-(WheelBase/2) - CgOffsetX, RideHeight,  TrackWidth/2);

        for (int i = 0; i < 4; i++)
        {
            if (_wheelPivots[i] != null)
                _wheelPivots[i].Position = i switch { 0 => _baseFL, 1 => _baseFR, 2 => _baseRL, _ => _baseRR };
        }
    }

    private void CreateWheelVisuals()
    {
        if (_wheelPivots[0] != null) return;
        for (int i = 0; i < 4; i++)
        {
            // Get-or-create by name so hot-reload adopts old nodes instead of
            // stacking duplicates.
            _wheelPivots[i] = GetOrCreateNode3D(this, $"Pivot{i}");
            _wheelCambers[i] = GetOrCreateNode3D(_wheelPivots[i], $"Camber{i}");
            _wheelSpins[i]   = GetOrCreateNode3D(_wheelCambers[i], $"Spin{i}");

            var meshNode = _wheelSpins[i].GetNodeOrNull<MeshInstance3D>($"Mesh{i}");
            if (meshNode == null) {
                meshNode = new MeshInstance3D { Name = $"Mesh{i}" };
                var cyl = new CylinderMesh();
                cyl.TopRadius = WheelRadius;
                cyl.BottomRadius = WheelRadius;
                cyl.Height = 0.25f;
                meshNode.Mesh = cyl;
                meshNode.Rotation = new Vector3(Mathf.Pi / 2, 0, 0);
                _wheelSpins[i].AddChild(meshNode);
            }
            _wheelMeshes[i] = meshNode;
        }
    }

    private static Node3D GetOrCreateNode3D(Node parent, string name)
    {
        var existing = parent.GetNodeOrNull<Node3D>(name);
        if (existing != null) return existing;
        var node = new Node3D { Name = name };
        parent.AddChild(node);
        return node;
    }

    private void CreateDebugMesh()
    {
        if (_debugMeshInstance != null && GodotObject.IsInstanceValid(_debugMeshInstance)) return;

        // Adopt existing debug mesh from a prior C# instance (hot-reload).
        var existing = GetNodeOrNull<MeshInstance3D>("DebugMesh");
        if (existing != null && existing.Mesh is ImmediateMesh existingMesh) {
            _debugMeshInstance = existing;
            _debugMesh = existingMesh;
            return;
        }

        _debugMesh = new ImmediateMesh();
        _debugMeshInstance = new MeshInstance3D { Name = "DebugMesh" };
        _debugMeshInstance.Mesh = _debugMesh;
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
        CalculateHardpoints();

        if (_car != null) {
            _car.Call("set_wheel_radius", WheelRadius);
            _car.Call("set_suspension_travel", SuspensionTravel);
            _car.Call("set_wheel_base", WheelBase);
            _car.Call("set_track_width", TrackWidth);
            _car.Call("set_cg_to_front", (WheelBase/2) - CgOffsetX);

            _car.Call("set_suspension_mount", 0, _baseFL);
            _car.Call("set_suspension_mount", 1, _baseFR);
            _car.Call("set_suspension_mount", 2, _baseRL);
            _car.Call("set_suspension_mount", 3, _baseRR);
        }
    }

    public override void _Process(double delta)
    {
        // Hot-reload safety net: guarantees arrays are populated even if _Ready
        // hasn't fired on this C# instance yet.
        EnsureVisuals();
        if (_wheelPivots[0] == null || _wheelCambers[0] == null) return;

        if (Engine.IsEditorHint()) {
            CalculateHardpoints();
            ApplyEditorPreview();
            DrawDebugRectangle();
            return;
        }

        if (_car == null) return;

        GlobalPosition = _car.GetPosition();

        // Orientation preserved verbatim: T2c/T3 use full quaternion, T1/T2a/T2b use yaw.
        if (_car.HasMethod("get_orientation")) {
            GlobalBasis = new Basis((Quaternion)_car.Call("get_orientation"));
        } else if (_car.HasMethod("get_yaw")) {
            GlobalBasis = new Basis(Vector3.Up, (float)_car.Call("get_yaw"));
        }

        if (_car.HasMethod("get_corner_compression")) {
            float cFL = (float)_car.Call("get_corner_compression", 0);
            float cFR = (float)_car.Call("get_corner_compression", 1);
            float cRL = (float)_car.Call("get_corner_compression", 2);
            float cRR = (float)_car.Call("get_corner_compression", 3);

            _wheelPivots[0].Position = new Vector3(_baseFL.X, _baseFL.Y + cFL, _baseFL.Z);
            _wheelPivots[1].Position = new Vector3(_baseFR.X, _baseFR.Y + cFR, _baseFR.Z);
            _wheelPivots[2].Position = new Vector3(_baseRL.X, _baseRL.Y + cRL, _baseRL.Z);
            _wheelPivots[3].Position = new Vector3(_baseRR.X, _baseRR.Y + cRR, _baseRR.Z);
        }

        // Steering + rear toe — all four corners. Rear corners return 0 on
        // tiers without rear steering (T1/T2a/T2b/T2c) and rear toe angle on T3.
        if (_car.HasMethod("get_steer_angle_for_corner")) {
            float sFL = (float)_car.Call("get_steer_angle_for_corner", 0);
            float sFR = (float)_car.Call("get_steer_angle_for_corner", 1);
            float sRL = (float)_car.Call("get_steer_angle_for_corner", 2);
            float sRR = (float)_car.Call("get_steer_angle_for_corner", 3);

            _wheelPivots[0].Rotation = new Vector3(0, -sFL, 0);
            _wheelPivots[1].Rotation = new Vector3(0, -sFR, 0);
            _wheelPivots[2].Rotation = new Vector3(0, -sRL, 0);
            _wheelPivots[3].Rotation = new Vector3(0, -sRR, 0);
        }

        // Camber tilt — only T3 overrides corner_camber_angle() to return nonzero.
        // On other tiers, get_camber_angle_for_corner doesn't exist, so wheels
        // stay upright (correct). Requires the C++ getter added in Step 1.
        if (_car.HasMethod("get_camber_angle_for_corner")) {
            for (int i = 0; i < 4; i++) {
                float camber = (float)_car.Call("get_camber_angle_for_corner", i);
                _wheelCambers[i].Rotation = new Vector3(camber, 0, 0);
            }
        }

        if (_car.HasMethod("get_wheel_omega")) {
            float dt = (float)delta;
            for (int i = 0; i < 4; i++) {
                float omega = (float)_car.Call("get_wheel_omega", i);
                if (Mathf.Abs(omega) > 0.1f)
                    
                    _wheelSpins[i].RotateZ(-omega * dt);
            }
        }

        DrawDebugRectangle();
    }

    // Editor-only: drives the wheel transforms from the Preview* exports so the
    // viewport updates as you drag the sliders. Sign conventions match the
    // runtime blocks above so what you preview is what you get at runtime.
    private void ApplyEditorPreview()
    {
        if (!ShowPreview) return;
        if (_wheelPivots[0] == null || _wheelCambers[0] == null) return;

        // Yaw. PreviewSteer yaws both fronts the same direction (like real steering).
        // PreviewToeFront is split symmetrically: -toe on left, +toe on right, so
        // positive toe = toe-in. Rear toe uses the same split (rear wheels don't steer).
        _wheelPivots[0].Rotation = new Vector3(0, -PreviewSteer - PreviewToeFront, 0); // FL
        _wheelPivots[1].Rotation = new Vector3(0, -PreviewSteer + PreviewToeFront, 0); // FR
        _wheelPivots[2].Rotation = new Vector3(0, -PreviewToeRear, 0);                  // RL
        _wheelPivots[3].Rotation = new Vector3(0, +PreviewToeRear, 0);                  // RR

        // Camber. Negative PreviewCamberFront = inward. Left needs +X rotation for
        // inward, right needs -X rotation. Same convention as the physics getter.
        _wheelCambers[0].Rotation = new Vector3(-PreviewCamberFront, 0, 0); // FL
        _wheelCambers[1].Rotation = new Vector3(+PreviewCamberFront, 0, 0); // FR
        _wheelCambers[2].Rotation = new Vector3(-PreviewCamberRear, 0, 0);  // RL
        _wheelCambers[3].Rotation = new Vector3(+PreviewCamberRear, 0, 0);  // RR
    }

    private void DrawDebugRectangle()
    {
        _debugMesh?.ClearSurfaces();
        _debugMesh?.SurfaceBegin(Mesh.PrimitiveType.Lines);
        Color color = new Color(1f, 1f, 1f, 0.8f);

        DrawLine(_baseFL, _baseFR, color);
        DrawLine(_baseFR, _baseRR, color);
        DrawLine(_baseRR, _baseRL, color);
        DrawLine(_baseRL, _baseFL, color);

        DrawLine(_baseFL, _baseRR, new Color(1f, 0f, 0f, 0.3f));
        DrawLine(_baseFR, _baseRL, new Color(1f, 0f, 0f, 0.3f));

        DrawCross(_baseFL, Colors.Red);
        DrawCross(_baseFR, Colors.Green);
        DrawCross(_baseRL, Colors.Blue);
        DrawCross(_baseRR, Colors.Yellow);
        _debugMesh?.SurfaceEnd();
    }

    private void DrawLine(Vector3 start, Vector3 end, Color color) {
        if (_debugMesh == null) return;
        _debugMesh.SurfaceSetColor(color);
        _debugMesh.SurfaceAddVertex(start);
        _debugMesh.SurfaceAddVertex(end);
    }

    private void DrawCross(Vector3 pos, Color color) {
        if (_debugMesh == null) return;
        _debugMesh.SurfaceSetColor(color);
        float size = 0.1f;
        DrawLine(pos + new Vector3(-size, 0, 0), pos + new Vector3(size, 0, 0), color);
        DrawLine(pos + new Vector3(0, -size, 0), pos + new Vector3(0, size, 0), color);
        DrawLine(pos + new Vector3(0, 0, -size), pos + new Vector3(0, 0, size), color);
    }
}