using Godot;
using GDExtensionBindgen;

public partial class SimulationManager : Node3D
{
    [ExportGroup("F1 Setup")]
    [Export] public float F1Mass = 500.0f;
    [Export] public float F1Friction = 1.8f;
    [Export] public float F1AeroBalance = 0.45f;
    [Export] public float F1DownforceCoefficient = 2.5f;
    [Export] public float F1DragCoefficient = 0.35f;
    [Export] public float F1FrontalArea = 1.3f;
    [Export] public float F1InitialTireTemp = 90.0f;
           //t3
    [Export] public float F1CamberFront = -0.0262f;   // -1.5° physical (negative = inward)
    [Export] public float F1CamberRear  = -0.0175f;   // -1.0° physical
    [Export] public float F1ToeFront    = 0.0087f;    // +0.5° toe-in
    [Export] public float F1ToeRear     = 0.0f;
    [Export] public float F1AckermannFactor = 0.7f;
    [Export] public float F1ArbFront = 3000.0f;
    [Export] public float F1ArbRear  = 2000.0f;
    // Drive layout: 0 = AWD, 1 = RWD, 2 = FWD.
    //
    // AWD is required for a clean launch from true rest with the
    // post-integration low-speed snap in T2b/T2c. RWD oscillates at
    // launch because unpowered front wheels have no rolling damping
    // in integrate_wheel_spin — tire reaction spins the wheel up,
    // car moves, wheel is now behind ground speed, tire brakes the
    // car, repeat. AWD stabilizes by feeding drive torque to the
    // front wheels, which dominates the reaction oscillation.
    [Export] public int F1DriveLayout = 0;

    [ExportGroup("Input Response")]
    [Export] public float ThrottleRampRate = 3.0f;
    [Export] public float BrakeRampRate = 10.0f;

    private VehicleBody? _car;
    private Node? _scheduler;
    private CarVisual? _rig;
    private HUD? _hud;

    private float _currentThrottle = 0.0f;
    private float _currentBrake = 0.0f;
    private int _currentTier = 4;

    private static readonly Vector2 SpawnXZ = new Vector2(1.0f, 2.0f);

    public override void _Ready()
    {
        _scheduler = GetNodeOrNull<Node>("SimulationScheduler");
        _rig = GetNodeOrNull<CarVisual>("CarVisual");
        _hud = GetNodeOrNull<HUD>("CanvasLayer");
        SwapTier(4);
    }

    public override void _Input(InputEvent @event)
    {
        if (@event is InputEventKey { Pressed: true, Echo: false } key)
        {
            switch (key.Keycode)
            {
                case Key.Key1: SwapTier(1); break;
                case Key.Key2: SwapTier(2); break;
                case Key.Key3: SwapTier(3); break;
                case Key.Key4: SwapTier(4); break;
                case Key.Key5: SwapTier(5); break;
                case Key.R:   Respawn();   break;
            }
        }
    }

    private void Respawn()
    {
        if (_car == null) return;
        _car.SetPosition(new Vector3(SpawnXZ.X, ComputeSpawnY(), SpawnXZ.Y));
        _car.Call("set_velocity", Vector3.Zero);
    }

    private float ComputeSpawnY()
    {
        // Raycast tiers (T2c/T3) settle at:
        //   y = wheel_radius + max_suspension_travel - suspension_mount[0].y
        // where suspension_mount[0].y is CarVisual.RideHeight (set via
        // set_suspension_mount in CarVisual.SetTarget).
        //
        // Scalar-yaw tiers (T1/T2a/T2b) have no vertical physics — any Y
        // stays put — so use 0.4 so the wheels sit visually on the ground.
        //
        // Reading from the rig makes this adapt automatically if you
        // change RideHeight / WheelRadius / SuspensionTravel in the
        // inspector. No more magic-number drift between C++ and C#.
        if (_currentTier < 4 || _rig == null) return 0.4f;
        return _rig.WheelRadius + _rig.SuspensionTravel - _rig.RideHeight;
    }

    private void SwapTier(int tier)
    {
        _currentTier = tier;
        if (_car != null && _scheduler != null) _scheduler.Call("remove_entity", _car);

        _car = tier switch
        {
            1 => new VehicleBodyT1(),
            2 => new VehicleBodyT2a(),
            3 => new VehicleBodyT2b(),
            4 => new VehicleBodyT2c(),
            5 => new VehicleBodyT3(),
            _ => new VehicleBodyT2c()
        };

        ApplyF1Setup(_car);

        // Bicycle tiers (T1/T2a) expose 2 virtual axles; per-wheel tiers
        // (T2b/T2c/T3) expose 4. Calling set_corner_tire(2/3) on a bicycle
        // tier logs ERR_PRINT spam and silently leaves front/rear tires
        // unchanged — so gate on the actual corner count.
        int cornerCount = (tier >= 3) ? 4 : 2;
        for (int i = 0; i < cornerCount; i++)
        {
            var tire = new TireModelV4();
            // V4 defaults to 30°C, which gives a 0.8 grip multiplier.
            // Start at optimal temp so the F1 test has full grip on spawn.
            tire.Call("set_temperature", F1InitialTireTemp);
            _car.Call("set_corner_tire", i, tire);
        }

        // Rig FIRST: SetTarget pushes CarVisual's hardpoints into the C++
        // suspension_mounts, which ComputeSpawnY reads indirectly via
        // _rig.RideHeight. Then place the car at its current equilibrium.
        if (_rig != null) _rig.SetTarget(_car);
        _car.SetPosition(new Vector3(SpawnXZ.X, ComputeSpawnY(), SpawnXZ.Y));
        _car.SetImportance(1.0f);

        var world = GetWorld3D();
        if (world != null) _car.SetSpaceRid(world.Space);

        if (_scheduler != null)
        {
            _scheduler.Call("set_reference_position", _car.GetPosition());
            _scheduler.Call("add_entity", _car);
        }

        var cam = GetNodeOrNull<CameraFollow>("Camera3D");
        if (cam != null) cam.SetTarget(_car);

        if (_hud != null) _hud.SetTarget(_car, tier);

        GD.Print($"--- SWAPPED TO TIER {tier} (drive_layout={F1DriveLayout}, mass={F1Mass}kg, mu={F1Friction}) ---");
    }

    private void ApplyF1Setup(VehicleBody car)
{
    car.SetMass(F1Mass);
    car.SetBaseFriction(F1Friction);
    car.SetAeroBalance(F1AeroBalance);

    // Hardcoded AWD. RWD is not supported without per-wheel rolling
    // damping in integrate_wheel_spin — the snap will hold the car at
    // rest and RWD cannot build up speed from true zero. If you want
    // to experiment with RWD later, add rolling resistance to the
    // wheel integrator first.
    car.SetDriveLayout(0);

    if (car.HasMethod("set_downforce_coefficient"))
    {
        car.Call("set_downforce_coefficient", F1DownforceCoefficient);
        car.Call("set_drag_coefficient", F1DragCoefficient);
        car.Call("set_frontal_area", F1FrontalArea);
    }
        // T3-only geometry. Guard by tier so we don't spam ERR_PRINT on T1/T2a/T2b/T2c.
    if (_currentTier == 5) {
        car.Call("set_camber_front", F1CamberFront);
        car.Call("set_camber_rear",  F1CamberRear);
        car.Call("set_toe_front",    F1ToeFront);
        car.Call("set_toe_rear",     F1ToeRear);
        car.Call("set_ackermann_factor", F1AckermannFactor);
        car.Call("set_arb_front",    F1ArbFront);
        car.Call("set_arb_rear",     F1ArbRear);
    }
}
    public override void _PhysicsProcess(double delta)
    {   
        if (_car == null) return;

        if (_scheduler != null) _scheduler.Call("set_reference_position", _car.GetPosition());

        float steer = 0.0f;
        if (Input.IsActionPressed("steer_left")) steer -= 1.0f;
        if (Input.IsActionPressed("steer_right")) steer += 1.0f;

        float targetThrottle = Input.IsActionPressed("accelerate") ? 1.0f : 0.0f;
        GD.Print($"THR={_currentThrottle:F3}  C++THR={(float)_car.Call("get_throttle"):F3}  SPD={_car.GetVelocity().Length():F3}");
        float targetBrake = Input.IsActionPressed("brake") ? 1.0f : 0.0f;

        _currentThrottle = Mathf.MoveToward(_currentThrottle, targetThrottle, (float)delta * ThrottleRampRate);
        _currentBrake = Mathf.MoveToward(_currentBrake, targetBrake, (float)delta * BrakeRampRate);

        _car.SetThrottle(_currentThrottle);
        _car.SetBrake(_currentBrake);
        _car.SetSteer(steer);
    }
}