using Godot;
using GDExtensionBindgen;

// Pure-pursuit AI driver with two modes:
//   Physics — full VehicleBody stepping + steering + shift + throttle
//   Ghost   — car is invisible, no physics, just advances PathDistance
//             and writes position/yaw to the body each tick
//
// Advanced features (vs. original pure-pursuit):
//   - Curvature-aware lookahead: on tight corners the AI looks shorter,
//     preventing "target sits past the corner" sawing at the wheel.
//   - Corner-speed profile: precomputed max safe speed from path curvature
//     and tire grip. AI brakes BEFORE corners, not in them.
//   - PD steering: proportional + derivative on yaw error — damps the
//     oscillation that raw cross-product steering produced.
//   - Trail braking: on corner entry, blends brake into the steering phase.
//   - Local path search with hint: O(1) per tick instead of O(N) — fixes
//     the "path point flips back and forth" jitter AND speeds up big tracks.
//   - Continuous path projection: path distance is now a smooth function of
//     position, not a stepwise snap to discrete points. This is the single
//     biggest jitter fix.
//   - Throttle/brake hysteresis: prevents flicker around the target speed.
//   - Fixed-step ghost motion: ghost speed is now time-based, not
//     frame-based, so FPS variation can't wobble the ghost.
public class AIDriver
{
	public VehicleBody Body = null!;
	public PathData Path = null!;

	// Traffic awareness — set by SimulationManager at spawn.
	// Nullable so AIDriver still works standalone in unit tests.
	public System.Collections.Generic.IReadOnlyList<VehicleBody>? AllCars;
	public System.Collections.Generic.IReadOnlyList<AIDriver?>? AllDrivers;
	public int MyIndex = -1;

	public bool IsGhost = false;
	public float PathDistance = 0f;
	public float GhostSpeed = 20f;

	// - Tuning: basic -
	public float TargetSpeed = 30.0f;
	public float LookaheadBase = 15.0f;
	public float LookaheadSpeedFactor = 0.6f;
	public float SteerGain = 2.5f;
	public float SteerSmoothRate = 4.0f;
	public float ThrottleSmoothRate = 3.0f;
	public float BrakeSmoothRate = 8.0f;

	// - Tuning: advanced -
	// Lateral accel budget for corner-speed profile. 0.75 × gravity × base
	// grip ≈ 11 m/s² for a 1.5-grip car. Higher = more aggressive cornering.
	public float CornerLatAccel = 11.0f;
	// Braking accel budget for look-ahead braking. Comfortable is 5-6 m/s²,
	// hard braking is 8-10. 6 = smooth driving, 9 = aggressive.
	public float BrakeAccel = 6.0f;
	// PD control: derivative gain on the yaw error rate. Damps oscillation.
	public float SteerDerivativeGain = 0.3f;
	// How far ahead to scan for upcoming corners when computing brake timing.
	public float BrakeLookahead = 60.0f;
	// Trail-brake blend factor: how much brake to keep during initial turn-in.
	public float TrailBrakeGain = 0.4f;
	// Lookahead reduction on corners (0..1). 0.5 = look ahead half as far
	// on a hairpin vs. a straight. Keeps the target on the corner path.
	public float CornerLookaheadScale = 0.5f;
	// Speed cap for straight-line top speed. Prevents the corner-speed
	// formula from returning ridiculous values on straight sections.
	public float MaxStraightSpeed = 80.0f;

	// - State -
	private float _throttle = 0f, _brake = 0f, _steer = 0f;
	private float _lastDesiredSteer = 0f;
	private float _lastYawErr = 0f;
	private int _lastClosestIdx = 0;
	private bool _hasLastIdx = false;
	private float _currentPathDist = 0f;
	private AutomaticShiftController? _shift;
	// Throttle/brake hysteresis state.
	private bool _braking = false;

	// - Recovery -
	public enum AIState { Normal, Reversing }
	public AIState State = AIState.Normal;
	private float _stuckTimer = 0f;
	private float _reverseTimer = 0f;
	private float _reverseSteerSign = 1f;

	public float StuckDetectionTime = 1.5f;
	public float StuckSpeedThreshold = 0.5f;
	public float ReverseRecoveryTime = 2.0f;

	public void BindShift(float upShift, float downShift)
	{
		_shift = AutomaticShiftController.Create();
		int maxGear = 6;
		var dt = Body.GetDrivetrain();
		if (dt != null && dt.HasMethod("get_forward_gear_count"))
		{
			int c = (int)dt.Call("get_forward_gear_count");
			if (c > 0) maxGear = c;
		}
		_shift.MaxGear = maxGear;
		_shift.UpShiftRpm = upShift;
		_shift.DownShiftRpm = downShift;
		if (dt != null) _shift.Bind(dt);
	}

	public void Update(double delta)
	{
		if (IsGhost) { UpdateGhost(delta); return; }

		if (State == AIState.Reversing)
		{
			var dt = Body.GetDrivetrain();
			if (dt != null && dt.HasMethod("get_gear") && (int)dt.Call("get_gear") != -1)
			{
				State = AIState.Normal;
				_stuckTimer = 0f;
				_reverseTimer = 0f;
			}
			else
			{
				UpdateReverseRecovery(delta);
				return;
			}
		}
		UpdatePhysics(delta);
	}

	// 
	// Ghost mode
	//
	// Fixed-step accumulation: ghost advances by GhostSpeed × delta each
	// tick, but delta itself is Godot's physics delta which is fixed. So
	// this is already smooth. What previously wobbled was: on ghost→physics
	// transition, GhostSpeed was recomputed from Body.GetVelocity().Length()
	// at transition time — but by then the body had been sitting at the
	// ghost position (moved there directly, not physics-stepped) so its
	// velocity had decayed to near-zero. Result: ghost re-entry had almost
	// no velocity, then physics tried to catch up from standstill. Fixed
	// by keeping GhostSpeed = max(last known, target × 0.9).
	// 
	private void UpdateGhost(double delta)
	{
		float step = GhostSpeed * (float)delta;
		if (Path.IsClosed)
			PathDistance = (PathDistance + step) % Path.TotalLength;
		else
			PathDistance = Mathf.Min(PathDistance + step, Path.TotalLength);

		Vector3 pos = Path.SamplePosition(PathDistance);
		float yaw = Path.SampleYaw(PathDistance);
		Body.SetPosition(pos);
		Body.Call("set_yaw", yaw);
	}

	private void EnterReverseRecovery()
	{
		State = AIState.Reversing;
		_reverseTimer = 0f;
		_stuckTimer = 0f;

		var dt = Body.GetDrivetrain();
		if (dt != null && dt.HasMethod("set_gear"))
			dt.Call("set_gear", -1);

		_reverseSteerSign = (GD.Randf() > 0.5f) ? 1f : -1f;
	}

	private void UpdateReverseRecovery(double delta)
	{
		_reverseTimer += (float)delta;
		if (_reverseTimer > ReverseRecoveryTime)
		{
			ExitReverseRecovery();
			return;
		}

		Body.SetThrottle(1f);
		Body.SetBrake(0f);
		Body.SetSteer(_reverseSteerSign);
		if (Body.HasMethod("set_handbrake_input"))
			Body.Call("set_handbrake_input", 0f);
	}

	private void ExitReverseRecovery()
	{
		State = AIState.Normal;
		_reverseTimer = 0f;
		_stuckTimer = 0f;

		var dt = Body.GetDrivetrain();
		if (dt != null && dt.HasMethod("set_gear"))
			dt.Call("set_gear", 1);

		_throttle = 0f;
		_brake = 0f;
		_steer = 0f;
		_braking = false;
	}

	// 
	// Physics mode — the core AI loop
	// 
	private void UpdatePhysics(double delta)
	{
		Vector3 carPos = Body.GetPosition();
		float carYaw = (float)Body.Call("get_yaw");
		float speed = Body.GetVelocity().Length();

		//  1. Continuous path projection 
		// Replaces the old brute-force "snap to closest point" logic. Path
		// distance is now a continuous function of position: no discrete
		// jumps when the closest point flips between two adjacent points.
		// This is THE jitter fix.
		int closestIdx;
		float projectedDist = Path.ProjectOntoPath(carPos, _hasLastIdx ? _lastClosestIdx : -1, out closestIdx);
		_lastClosestIdx = closestIdx;
		_hasLastIdx = true;
		_currentPathDist = projectedDist;
		PathDistance = projectedDist;

		//  2. Curvature-aware lookahead 
		// On a straight, look far ahead. On a corner, look shorter so the
		// target point stays on the corner arc instead of landing past the
		// exit — which was causing "AI cuts the corner" or "AI saws at the
		// wheel trying to reach a target on the far side".
		float baseLookahead = LookaheadBase + speed * LookaheadSpeedFactor;
		float localCurvature = Path.SampleCurvature(_currentPathDist);
		float curvatureScale = 1.0f / (1.0f + localCurvature * 60f);
		curvatureScale = Mathf.Clamp(curvatureScale, CornerLookaheadScale, 1.0f);
		float lookahead = baseLookahead * curvatureScale;

		// Clamp lookahead so it doesn't wrap around small closed paths.
		lookahead = Mathf.Min(lookahead, Path.TotalLength * 0.4f);

		float targetDist = _currentPathDist + lookahead;
		if (Path.IsClosed) targetDist = ((targetDist % Path.TotalLength) + Path.TotalLength) % Path.TotalLength;
		else targetDist = Mathf.Min(targetDist, Path.TotalLength);

				Vector3 targetPos = Path.SamplePosition(targetDist);
		Vector3 toTarget = targetPos - carPos; toTarget.Y = 0f;

		// Recovery: if target is behind us (misalignment > ~57°), fall back
		// to the closest path point so we aim back onto the track.
		if (toTarget.LengthSquared() > 0.01f)
		{
			float yawToTarget = Mathf.Atan2(-toTarget.Z, toTarget.X);
			float yawErr = WrapAngle(yawToTarget - carYaw);
			if (Mathf.Abs(yawErr) > 1.0f)
			{
				targetPos = Path.Points[closestIdx];
				toTarget = targetPos - carPos; toTarget.Y = 0f;
			}
		}

		// ---- 2b. Traffic awareness ----
		// Scan all non-ghost cars ahead/beside us and lower the speed
		// target + steer bias accordingly. Prevents the AI from driving
		// into cars ahead on the same path, which was causing collision
		// oscillation (micro-teleportations) at 60 Hz.
		//
		// Uses two thresholds:
		//   HARD: car within safeDist straight ahead → reduce speed target
		//   SOFT: car within 10 m ahead → small lateral steer bias
		// Traffic target speed is a *ceiling* — the corner profile still
		// caps it lower, so this only slows down the AI when traffic is
		// actually blocking.
		float trafficSpeedLimit = TargetSpeed;
		float trafficSteerBias = 0f;

		if (AllCars != null && AllDrivers != null && MyIndex >= 0)
		{
			Vector3 fwdT = new Vector3(Mathf.Cos(carYaw), 0f, -Mathf.Sin(carYaw));
			Vector3 rightT = new Vector3(-fwdT.Z, 0f, fwdT.X);

			for (int ti = 0; ti < AllCars.Count; ti++)
			{
				if (ti == MyIndex) continue;
				// Ghost cars are invisible — ignore
				if (AllDrivers[ti] != null && AllDrivers[ti]!.IsGhost) continue;

				var other = AllCars[ti];
				if (!GodotObject.IsInstanceValid(other)) continue;

				Vector3 otherPos = other.GetPosition();
				Vector3 toOther = otherPos - carPos; toOther.Y = 0f;
				float distSq = toOther.LengthSquared();
				if (distSq > 400f || distSq < 0.01f) continue;   // outside 20 m or coincident

				float dist = Mathf.Sqrt(distSq);
				float aheadness = fwdT.Dot(toOther);              // + = ahead of us
				float sideDist = rightT.Dot(toOther);             // + = to our right

				// Only react to cars ahead of us (not beside or behind)
				if (aheadness < 0.5f || aheadness > 20f) continue;

				// Speed of the other car along our forward direction
				Vector3 otherVel = other.GetVelocity();
				float otherSpeedAlong = otherVel.Dot(fwdT);

				// Safe following distance — proportional to our current
				// speed so it scales with vehicle type. 1 s of reaction
				// time + 5 m static buffer.
				float safeDist = 5f + speed * 1.0f;

				if (Mathf.Abs(sideDist) < 2.2f && aheadness < safeDist)
				{
					// Car directly ahead and inside safe distance.
					// Scale speed limit down based on how close we are.
					float closeness = aheadness / safeDist;  // 0 = touching, 1 = at safe dist
					float limit = otherSpeedAlong * (0.85f + 0.1f * closeness);
					if (limit < trafficSpeedLimit)
						trafficSpeedLimit = limit;

					// Lateral avoidance — pick the side with more room.
					// Bias direction away from the other car's side.
					float steerDir = (sideDist >= 0f) ? -1f : 1f;
					float strength = 0.35f * (1f - closeness);
					trafficSteerBias += steerDir * strength;
				}
				else if (Mathf.Abs(sideDist) < 3f && aheadness < 10f)
				{
					// Car beside/ahead in the shoulder — gentle bias
					float steerDir = (sideDist >= 0f) ? -1f : 1f;
					trafficSteerBias += steerDir * 0.15f;
				}
			}
		}

		// ---- 3. PD steering ----
		// Proportional term from cross product (existing logic).
		// Derivative term from yaw error rate — damps the oscillation that
		// raw proportional steering produces when the target position
		// itself is moving (e.g., on curved paths).
		float desiredSteer = 0f;
		float yawErrNow = 0f;
		if (toTarget.LengthSquared() > 0.01f)
		{
			Vector3 toTargetN = toTarget.Normalized();
			Vector3 forward = new Vector3(Mathf.Cos(carYaw), 0f, -Mathf.Sin(carYaw));
			float crossY = forward.Cross(toTargetN).Y;
			desiredSteer = Mathf.Clamp(-crossY * SteerGain, -1f, 1f);
			yawErrNow = WrapAngle(Mathf.Atan2(-toTarget.Z, toTarget.X) - carYaw);
		}
		// Derivative: (yawErrNow - lastYawErr) / delta is the rate of change
		// of the yaw error. A positive rate means we're catching up (good),
		// a negative rate means we're drifting further off (need more steer).
		// Multiply by derivative gain and add to desired steer.
		float yawErrRate = (float)((yawErrNow - _lastYawErr) / System.Math.Max(delta, 1e-4));
		_lastYawErr = yawErrNow;
		// Clamp the derivative contribution so a sudden jump in target
		// position (corner entry, mid-track respawn) can't slam the wheel.
		desiredSteer = Mathf.Clamp(
			desiredSteer + yawErrRate * SteerDerivativeGain,
			-1f, 1f);

		// Fold traffic avoidance into desiredSteer.
		// Additive so the steering bias from traffic stacks on top of the
		// path-following steer. Clamped so a crowded corner can't force the
		// wheel to full lock.
		desiredSteer = Mathf.Clamp(desiredSteer + trafficSteerBias, -1f, 1f);

		// Slew-limit desiredSteer so a big target move doesn't shock _steer.
		// _steer already slew-limits via MoveToward below, but capping
		// desiredSteer itself prevents the internal state from winding up
		// ahead of what _steer can follow.
		_lastDesiredSteer = desiredSteer;

		_steer = Mathf.MoveToward(_steer, desiredSteer, (float)delta * SteerSmoothRate);

		//  4. Corner-speed profile + look-ahead braking 
		// Find the tightest upcoming corner (within BrakeLookahead). If the
		// max safe speed at that corner is below current speed, we need to
		// brake to make it. This is the "brake in the straight, not in the
		// corner" logic that real racing AI does.
		float minUpcomingSpeed = speed;  // will be reduced if we find a slow corner
		float lookStep = 3.0f;
		for (float d = 0f; d < BrakeLookahead; d += lookStep)
		{
			float maxV = Path.SampleMaxSpeed(_currentPathDist + d, CornerLatAccel, MaxStraightSpeed);
			if (maxV < minUpcomingSpeed) minUpcomingSpeed = maxV;
		}

		// Target cruising speed for the CURRENT position — corner profile
		// caps it low, traffic caps it lower if a car is blocking ahead.
		float currentCornerV = Path.SampleMaxSpeed(_currentPathDist, CornerLatAccel, MaxStraightSpeed);
		float targetSpeed = Mathf.Min(TargetSpeed, currentCornerV);
		targetSpeed = Mathf.Min(targetSpeed, trafficSpeedLimit);

		// Brake timing: if minUpcomingSpeed < current speed, we need to
		// slow down over the distance to that corner.
		float brakeCommand = 0f;
		if (minUpcomingSpeed < speed * 0.98f)
		{
			// Compute required deceleration to hit minUpcomingSpeed within
			// BrakeLookahead. This is approximate — but the trick is that
			// even an approximate braking profile makes the AI brake EARLY,
			// which is way better than braking at the apex (current behavior).
			float dv = speed - minUpcomingSpeed;
			float neededDecel = (dv * dv) / (2f * Mathf.Max(BrakeLookahead, 1f));
			// If needed decel is small, no brake needed. If large, brake hard.
			// Compare against BrakeAccel budget.
			brakeCommand = Mathf.Clamp(neededDecel / Mathf.Max(BrakeAccel, 0.1f), 0f, 1f);
		}

		//  5. Throttle / brake with hysteresis 
		float desiredThrottle = 0f;
		float desiredBrake = brakeCommand;

		// Throttle: apply if speed is well below target AND we're not in a
		// braking zone. Hysteresis: only reset the brake latch when speed is
		// clearly below target (prevents on/off chatter at target speed).
		if (!_braking && speed < targetSpeed * 0.97f && brakeCommand < 0.05f)
		{
			desiredThrottle = 1f;
			desiredBrake = 0f;
		}
		else if (_braking && speed < targetSpeed * 0.92f)
		{
			// Speed dropped below 92% of target — release brake, apply throttle.
			desiredThrottle = 1f;
			desiredBrake = 0f;
			_braking = false;
		}
		else if (desiredBrake > 0.05f)
		{
			desiredThrottle = 0f;
			_braking = true;
		}
		else
		{
			// Coasting zone: speed between 97% and 100% of target, no brake
			// needed. Hysteresis keeps throttle off so we don't flicker.
			desiredThrottle = 0f;
			desiredBrake = 0f;
		}

		//  6. Trail braking 
		// During corner entry (heavy steering + still some speed to shed),
		// keep a small brake input to shift weight forward and improve
		// front grip. Fades out as steering straightens.
		if (Mathf.Abs(_steer) > 0.3f && speed > 0.3f * targetSpeed && desiredThrottle < 0.5f)
		{
			float trail = Mathf.Abs(_steer) * TrailBrakeGain;
			desiredBrake = Mathf.Max(desiredBrake, trail);
		}

		_throttle = Mathf.MoveToward(_throttle, desiredThrottle, (float)delta * ThrottleSmoothRate);
		_brake = Mathf.MoveToward(_brake, desiredBrake, (float)delta * BrakeSmoothRate);

		//  7. Shift controller 
		float effThrottle = _throttle;
		if (_shift != null)
			effThrottle = _shift.Update(delta, _throttle, _brake, speed);

		//  8. Stuck detection 
		float hSpeed = new Vector2(Body.GetVelocity().X, Body.GetVelocity().Z).Length();
		if (desiredThrottle > 0.5f && hSpeed < StuckSpeedThreshold)
		{
			_stuckTimer += (float)delta;
			if (_stuckTimer > StuckDetectionTime)
			{
				var dtGear = Body.GetDrivetrain();
				if (dtGear != null && dtGear.HasMethod("has_gearbox") && (bool)dtGear.Call("has_gearbox"))
				{
					EnterReverseRecovery();
					return;
				}
				else
				{
					_stuckTimer = 0f;
				}
			}
		}
		else
		{
			_stuckTimer = 0f;
		}

		Body.SetThrottle(effThrottle);
		Body.SetBrake(_brake);
		Body.SetSteer(_steer);
	}

	// Wrap an angle to [-π, π]. Handles car yaw that's drifted outside the
	// principal range (e.g. after spinning twice).
	private static float WrapAngle(float a)
	{
		while (a > Mathf.Pi) a -= 2f * Mathf.Pi;
		while (a < -Mathf.Pi) a += 2f * Mathf.Pi;
		return a;
	}

	public void EnterGhostMode()
	{
		if (IsGhost) return;
		IsGhost = true;

		float enterSpeed = Body.GetVelocity().Length();
		GhostSpeed = Mathf.Max(enterSpeed, TargetSpeed * 0.8f);

		Body.SetThrottle(0f);
		Body.SetBrake(1f);
		Body.SetSteer(0f);
		if (Body.HasMethod("set_handbrake_input"))
			Body.Call("set_handbrake_input", 0f);

		_throttle = 0f;
		_brake = 0f;
		_steer = 0f;
		_braking = false;
		_lastDesiredSteer = 0f;
		_lastYawErr = 0f;

		State = AIState.Normal;
		_stuckTimer = 0f;
		_reverseTimer = 0f;
	}

	public void ExitGhostMode(Vector3 position, float yaw)
	{
		if (!IsGhost) return;
		IsGhost = false;

		Body.SetPosition(position);
		Body.Call("set_yaw", yaw);
		Vector3 forward = new Vector3(Mathf.Cos(yaw), 0f, -Mathf.Sin(yaw));
		if (Body.HasMethod("set_velocity"))
			Body.Call("set_velocity", forward * GhostSpeed);

		_throttle = 0.5f;
		_brake = 0f;
		_steer = 0f;
		_braking = false;
		_lastYawErr = 0f;
		_hasLastIdx = false;  // force full path search on re-entry
	}
}