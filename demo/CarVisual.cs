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
    [Export] public Vector3 WheelVisualOffset = Vector3.Zero;

    [ExportGroup("Physics Collision Box")]
    [Export] public Vector3 BoxHalfExtents = new Vector3(1.4f, 0.35f, 0.8f);
    [Export] public Vector3 BoxOffset = new Vector3(0.0f, 0.1f, 0.0f);
    [Export] public bool DrawCollisionBox = true;

    [ExportGroup("Debug Visualization")]
    [Export] public bool ShowHArchitecture = true;
    [Export] public bool ShowSuspensionDebug = true;

    [ExportGroup("Editor Preview (visual only)")]
    [Export] public bool  ShowPreview          = true;
    [Export] public float PreviewCamberFront   = -0.0262f;
    [Export] public float PreviewCamberRear    = -0.0175f;
    [Export] public float PreviewToeFront      =  0.0087f;
    [Export] public float PreviewToeRear       =  0.0f;
    [Export] public float PreviewSteer         =  0.0f;

    private Node3D[] _wheelPivots = new Node3D[4];
    private Node3D[] _wheelSteers = new Node3D[4];
    private Node3D[] _wheelCambers = new Node3D[4];
    private Node3D[] _wheelSpins = new Node3D[4];
    private MeshInstance3D? _bodyMesh;

    private Vector3 _baseFL, _baseFR, _baseRL, _baseRR;
    private ImmediateMesh? _debugMesh;
    private MeshInstance3D? _debugMeshInstance;

    public override void _Ready()
    {
        EnsureVisuals();
        CalculateHardpoints();
    }

    private void EnsureVisuals()
    {
        bool wheelsReady = _wheelPivots[0] != null && _wheelSteers[0] != null && _wheelCambers[0] != null && _wheelSpins[0] != null;
        if (wheelsReady && _bodyMesh != null && _debugMeshInstance != null) return;

        CreateBodyVisual();
        CreateWheelVisuals();
        CalculateHardpoints();
        CreateDebugMesh();
    }

    private void CreateBodyVisual()
    {
        if (_bodyMesh != null && GodotObject.IsInstanceValid(_bodyMesh)) return;

        _bodyMesh = GetNodeOrNull<MeshInstance3D>("BodyMesh");
        if (_bodyMesh == null)
        {
            _bodyMesh = new MeshInstance3D { Name = "BodyMesh" };
            AddChild(_bodyMesh);
        }

        var box = new BoxMesh();
        box.Size = BoxHalfExtents * 2.0f;
        _bodyMesh.Mesh = box;
        _bodyMesh.Position = BoxOffset;

        var mat = new StandardMaterial3D();
        mat.AlbedoColor = new Color(0.2f, 0.6f, 1.0f, 0.8f);
        mat.Transparency = BaseMaterial3D.TransparencyEnum.Alpha;
        _bodyMesh.MaterialOverride = mat;
    }

    private void CreateWheelVisuals()
    {
        for (int i = 0; i < 4; i++)
        {
            if (_wheelPivots[i] == null || !GodotObject.IsInstanceValid(_wheelPivots[i]))
                _wheelPivots[i] = GetOrCreateNode3D(this, $"Pivot{i}");
            if (_wheelSteers[i] == null || !GodotObject.IsInstanceValid(_wheelSteers[i]))
                _wheelSteers[i] = GetOrCreateNode3D(_wheelPivots[i], $"Steer{i}");
            if (_wheelCambers[i] == null || !GodotObject.IsInstanceValid(_wheelCambers[i]))
                _wheelCambers[i] = GetOrCreateNode3D(_wheelSteers[i], $"Camber{i}");
            if (_wheelSpins[i] == null || !GodotObject.IsInstanceValid(_wheelSpins[i]))
                _wheelSpins[i] = GetOrCreateNode3D(_wheelCambers[i], $"Spin{i}");

            var meshNode = _wheelSpins[i].GetNodeOrNull<MeshInstance3D>($"Mesh{i}");
            if (meshNode == null)
            {
                meshNode = new MeshInstance3D { Name = $"Mesh{i}" };
                var cyl = new CylinderMesh();
                cyl.TopRadius = WheelRadius;
                cyl.BottomRadius = WheelRadius;
                cyl.Height = 0.25f;
                meshNode.Mesh = cyl;
                meshNode.Rotation = new Vector3(Mathf.Pi / 2, 0, 0);
                meshNode.Position = WheelVisualOffset;
                _wheelSpins[i].AddChild(meshNode);
            }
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

        _debugMesh = new ImmediateMesh();
        _debugMeshInstance = new MeshInstance3D { Name = "DebugMesh" };
        _debugMeshInstance.Mesh = _debugMesh;
        _debugMeshInstance.TopLevel = true; 
        
        // CRITICAL FIX: Force Godot to always render this mesh
        _debugMeshInstance.ExtraCullMargin = 100.0f; 
        
        AddChild(_debugMeshInstance);
        var mat = new StandardMaterial3D();
        mat.ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded;
        mat.VertexColorUseAsAlbedo = true;
        mat.NoDepthTest = true;
        _debugMeshInstance.MaterialOverride = mat;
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

            // H-Architecture mounts passed to C++
            _car.Call("set_suspension_mount", 0, _baseFL);
            _car.Call("set_suspension_mount", 1, _baseFR);
            _car.Call("set_suspension_mount", 2, _baseRL);
            _car.Call("set_suspension_mount", 3, _baseRR);
            
            if (_car.HasMethod("set_chassis_box_extents")) {
                _car.Call("set_chassis_box_extents", BoxHalfExtents);
                _car.Call("set_chassis_box_offset", BoxOffset);
            }
        }
    }

    public override void _Process(double delta)
    {
        EnsureVisuals();

        if (Engine.IsEditorHint()) {
            CalculateHardpoints();
            ApplyEditorPreview();
            DrawDebugGeometry();
            return;
        }

        if (_car == null || !GodotObject.IsInstanceValid(_car)) return;

        var pos = _car.GetPosition();
        if (pos.IsFinite()) GlobalPosition = pos;
        else return;

        if (_car.HasMethod("get_orientation")) {
            GlobalBasis = new Basis((Quaternion)_car.Call("get_orientation"));
        } else if (_car.HasMethod("get_yaw")) {
            GlobalBasis = new Basis(Vector3.Up, (float)_car.Call("get_yaw"));
        }

        if (_car.HasMethod("get_corner_compression")) {
            int cornerCount = _car.HasMethod("get_corner_count") ? (int)_car.Call("get_corner_count") : 4;
            float cFL = (float)_car.Call("get_corner_compression", 0);
            float cFR = (cornerCount >= 4) ? (float)_car.Call("get_corner_compression", 1) : cFL;
            float cRL = (cornerCount >= 4) ? (float)_car.Call("get_corner_compression", 2) : 0.0f;
            float cRR = (cornerCount >= 4) ? (float)_car.Call("get_corner_compression", 3) : 0.0f;

            if (_wheelPivots[0] != null) _wheelPivots[0].Position = new Vector3(_baseFL.X, _baseFL.Y + cFL, _baseFL.Z);
            if (_wheelPivots[1] != null) _wheelPivots[1].Position = new Vector3(_baseFR.X, _baseFR.Y + cFR, _baseFR.Z);
            if (_wheelPivots[2] != null) _wheelPivots[2].Position = new Vector3(_baseRL.X, _baseRL.Y + cRL, _baseRL.Z);
            if (_wheelPivots[3] != null) _wheelPivots[3].Position = new Vector3(_baseRR.X, _baseRR.Y + cRR, _baseRR.Z);
        }

        if (_car.HasMethod("get_steer_angle_for_corner")) {
            float sFL = (float)_car.Call("get_steer_angle_for_corner", 0);
            float sFR = (float)_car.Call("get_steer_angle_for_corner", 1);
            float sRL = (float)_car.Call("get_steer_angle_for_corner", 2);
            float sRR = (float)_car.Call("get_steer_angle_for_corner", 3);

            if (_wheelSteers[0] != null) _wheelSteers[0].Rotation = new Vector3(0, -sFL, 0);
            if (_wheelSteers[1] != null) _wheelSteers[1].Rotation = new Vector3(0, -sFR, 0);
            if (_wheelSteers[2] != null) _wheelSteers[2].Rotation = new Vector3(0, -sRL, 0);
            if (_wheelSteers[3] != null) _wheelSteers[3].Rotation = new Vector3(0, -sRR, 0);
        }

        if (_car.HasMethod("get_camber_angle_for_corner")) {
            for (int i = 0; i < 4; i++) {
                float camber = (float)_car.Call("get_camber_angle_for_corner", i);
                if (_wheelCambers[i] != null) _wheelCambers[i].Rotation = new Vector3(camber, 0, 0);
            }
        }

        if (_car.HasMethod("get_wheel_omega")) {
            float dt = (float)delta;
            for (int i = 0; i < 4; i++) {
                float omega = (float)_car.Call("get_wheel_omega", i);
                if (Mathf.Abs(omega) > 0.1f && _wheelSpins[i] != null)
                    _wheelSpins[i].RotateZ(-omega * dt);
            }
        }

        DrawDebugGeometry();
    }

    private void ApplyEditorPreview()
    {
        if (!ShowPreview) return;
        if (_wheelSteers[0] == null || _wheelCambers[0] == null) return;

        _wheelSteers[0].Rotation = new Vector3(0, -PreviewSteer - PreviewToeFront, 0);
        _wheelSteers[1].Rotation = new Vector3(0, -PreviewSteer + PreviewToeFront, 0);
        _wheelSteers[2].Rotation = new Vector3(0, -PreviewToeRear, 0);
        _wheelSteers[3].Rotation = new Vector3(0, +PreviewToeRear, 0);

        _wheelCambers[0].Rotation = new Vector3(-PreviewCamberFront, 0, 0);
        _wheelCambers[1].Rotation = new Vector3(+PreviewCamberFront, 0, 0);
        _wheelCambers[2].Rotation = new Vector3(-PreviewCamberRear, 0, 0);
        _wheelCambers[3].Rotation = new Vector3(+PreviewCamberRear, 0, 0);
    }

    private void DrawDebugGeometry()
    {
        if (_debugMesh == null) return;

        _debugMesh.ClearSurfaces();
        _debugMesh.SurfaceBegin(Mesh.PrimitiveType.Lines);

        Vector3 offset = (Engine.IsEditorHint()) ? Vector3.Zero : GlobalPosition;
        Basis rot = (Engine.IsEditorHint()) ? Basis.Identity : GlobalBasis;

        if (DrawCollisionBox) {
            DrawCollisionBoxLines(offset, rot);
        }

        if (ShowHArchitecture) {
            DrawHArchitecture(offset, rot);
        }

        if (ShowSuspensionDebug && !Engine.IsEditorHint()) {
            DrawSuspensionDebug();
        }

        _debugMesh.SurfaceEnd();
    }

    private void DrawHArchitecture(Vector3 offset, Basis rot)
    {
        Vector3 wFL = offset + rot * _baseFL;
        Vector3 wFR = offset + rot * _baseFR;
        Vector3 wRL = offset + rot * _baseRL;
        Vector3 wRR = offset + rot * _baseRR;

        Color hColor = new Color(0.2f, 0.8f, 1.0f, 0.8f); // Cyan
        Color spineColor = new Color(1f, 1f, 0f, 0.8f); // Yellow

        // 1. The H Crossbars (Front and Rear axles)
        DrawLine(wFL, wFR, hColor);
        DrawLine(wRL, wRR, hColor);

        // 2. The H Side Rails (Left and Right sides)
        DrawLine(wFL, wRL, hColor);
        DrawLine(wFR, wRR, hColor);

        // 3. The Center Spine (Connecting the midpoints)
        Vector3 frontMid = (wFL + wFR) * 0.5f;
        Vector3 rearMid = (wRL + wRR) * 0.5f;
        DrawLine(frontMid, rearMid, spineColor);

        // 4. The 4 Mount Points (Crosses)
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
            {0,1}, {0,2}, {0,4}, {1,3}, {1,5}, {2,3}, {2,6}, {3,7}, {4,5}, {4,6}, {5,7}, {6,7}
        };

        for (int i = 0; i < 12; i++) DrawLine(corners[edges[i, 0]], corners[edges[i, 1]], c);
    }

    private void DrawSuspensionDebug()
    {
        if (_car == null || !_car.HasMethod("get_dbg_ray_start")) return;

        int rayCount = 12;
        if (_car.HasMethod("get_dbg_ray_count")) {
            rayCount = (int)_car.Call("get_dbg_ray_count");
        }

        for (int i = 0; i < rayCount; i++)
        {
            Vector3 start = (Vector3)_car.Call("get_dbg_ray_start", i);
            Vector3 end = (Vector3)_car.Call("get_dbg_ray_end", i);
            bool hitFound = (bool)_car.Call("get_dbg_ray_found", i);

            Color castColor;
            
              if (rayCount == 12) {
                // T2c / T3
                int rayType = i % 3;
                if (rayType == 0)      castColor = hitFound ? Colors.Red : new Color(1, 0, 0, 0.3f);
                else if (rayType == 1) castColor = hitFound ? Colors.Lime : new Color(0, 1, 0, 0.3f);
                else                   castColor = hitFound ? Colors.Blue : new Color(0, 0, 1, 0.3f);
            } else if (rayCount == 4) {
                // T2b
                castColor = hitFound ? Colors.Orange : new Color(1, 0.5f, 0, 0.3f);
            } else if (rayCount == 2) {
                // T2a (2 rays)
                castColor = hitFound ? Colors.Magenta : new Color(1, 0, 1, 0.3f);
            } else {
                // T1 (1 ray)
                castColor = hitFound ? Colors.Cyan : new Color(0, 1, 1, 0.3f);
            } 

            DrawLine(start, end, castColor);

            if (hitFound)
            {
                DrawCross(end, Colors.Magenta);
                if (_car.HasMethod("get_dbg_ray_hit")) {
                    Vector3 hitPos = (Vector3)_car.Call("get_dbg_ray_hit", i);
                    Vector3 hitNorm = (Vector3)_car.Call("get_dbg_ray_normal", i);
                    DrawLine(hitPos, hitPos + hitNorm * 0.5f, Colors.Yellow);
                }
            }
        }
    }

    private void DrawLine(Vector3 start, Vector3 end, Color color) {
        if (_debugMesh == null) return;
        _debugMesh.SurfaceSetColor(color);
        _debugMesh.SurfaceAddVertex(start);
        _debugMesh.SurfaceAddVertex(end);
    }

    private void DrawCross(Vector3 pos, Color color) {
        if (_debugMesh == null) return;
        float size = 0.1f;
        DrawLine(pos + new Vector3(-size, 0, 0), pos + new Vector3(size, 0, 0), color);
        DrawLine(pos + new Vector3(0, -size, 0), pos + new Vector3(0, size, 0), color);
        DrawLine(pos + new Vector3(0, 0, -size), pos + new Vector3(0, 0, size), color);
    }
}