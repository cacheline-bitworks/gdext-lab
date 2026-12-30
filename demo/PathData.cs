using Godot;

// Shared, baked path data for all AI cars. Computed once from the Path3D
// and referenced by every AIDriver — no per-car copy.
//
// Adds curvature precomputation so the AI can drive "racing-line aware"
// (slowing for corners, braking zones) instead of just blindly following
// a lookahead point. Also adds FindClosestIndex with a hint (local search
// — O(1) per tick instead of O(N)) and ProjectOntoPath (continuous path
// distance instead of snapping to discrete points).
public class PathData
{
	public Vector3[] Points = System.Array.Empty<Vector3>();
	public float[] Distances = System.Array.Empty<float>();
	// Curvature at each point, radians per meter. 0 = straight,
	// 0.05 ≈ 20m radius corner, 0.15 ≈ 6.6m radius hairpin.
	public float[] Curvatures = System.Array.Empty<float>();
	public float TotalLength = 0f;
	// Heuristic: if the last point is within 5 m of the first, treat the
	// path as closed (loop). Closed → wrap distance; open → clamp and stop.
	public bool IsClosed = true;

	public static PathData? Bake(Path3D? path)
	{
		if (path?.Curve == null) return null;
		var raw = path.Curve.GetBakedPoints();
		if (raw.Length < 2) return null;

		Transform3D xform = path.GlobalTransform;
		int n = raw.Length;
		var data = new PathData
		{
			Points = new Vector3[n],
			Distances = new float[n],
			Curvatures = new float[n],
		};
		float acc = 0f;
		data.Points[0] = xform * raw[0];
		data.Distances[0] = 0f;
		for (int i = 1; i < n; i++)
		{
			data.Points[i] = xform * raw[i];
			acc += data.Points[i].DistanceTo(data.Points[i - 1]);
			data.Distances[i] = acc;
		}
		data.TotalLength = acc;
		data.IsClosed = data.Points[0].DistanceTo(data.Points[n - 1]) < 5.0f;

		// Curvature per point = heading change / arc length. Use a 2-point
		// window on each side so a single degenerate segment doesn't blow up
		// the curvature (very short segments produce noisy high curvature).
		for (int i = 0; i < n; i++)
		{
			int prev = data.IsClosed ? (i - 1 + n) % n : System.Math.Max(0, i - 1);
			int next = data.IsClosed ? (i + 1) % n : System.Math.Min(n - 1, i + 1);

			Vector3 d1 = data.Points[i] - data.Points[prev];
			Vector3 d2 = data.Points[next] - data.Points[i];
			float l1 = d1.Length();
			float l2 = d2.Length();
			if (l1 < 0.05f || l2 < 0.05f) { data.Curvatures[i] = 0f; continue; }
			float angle = Mathf.Acos(Mathf.Clamp(d1.Normalized().Dot(d2.Normalized()), -1f, 1f));
			float arcLen = (l1 + l2) * 0.5f;
			data.Curvatures[i] = angle / arcLen;
		}
		return data;
	}

	// Wrap (closed) or clamp (open) a path distance.
	private float ClampDist(float dist)
	{
		if (TotalLength <= 0f) return 0f;
		if (IsClosed) return ((dist % TotalLength) + TotalLength) % TotalLength;
		return Mathf.Clamp(dist, 0f, TotalLength);
	}

	public Vector3 SamplePosition(float dist)
	{
		if (TotalLength <= 0f) return Vector3.Zero;
		dist = ClampDist(dist);
		int lo = 0, hi = Distances.Length - 1;
		while (lo < hi - 1)
		{
			int mid = (lo + hi) / 2;
			if (Distances[mid] < dist) lo = mid; else hi = mid;
		}
		float segStart = Distances[lo];
		float segEnd = Distances[hi];
		float t = (segEnd > segStart) ? (dist - segStart) / (segEnd - segStart) : 0f;
		return Points[lo].Lerp(Points[hi], t);
	}

	public float SampleYaw(float dist)
	{
		// Sample yaw across a wider window (2m) so single-segment noise
		// averages out. 1.5m was fine on dense paths but jittery on sparse
		// ones (curves with ~2-3m segments).
		Vector3 p0 = SamplePosition(dist - 1.0f);
		Vector3 p1 = SamplePosition(dist + 1.0f);
		Vector3 d = p1 - p0; d.Y = 0f;
		if (d.LengthSquared() < 0.001f) return 0f;
		d = d.Normalized();
		return Mathf.Atan2(-d.Z, d.X);
	}

	// Curvature at a path distance. Linear interpolation between the two
	// surrounding baked points — gives a smooth value even when the sample
	// distance doesn't land exactly on a point.
	public float SampleCurvature(float dist)
	{
		if (Curvatures.Length < 2) return 0f;
		dist = ClampDist(dist);
		int lo = 0, hi = Distances.Length - 1;
		while (lo < hi - 1)
		{
			int mid = (lo + hi) / 2;
			if (Distances[mid] < dist) lo = mid; else hi = mid;
		}
		float segStart = Distances[lo];
		float segEnd = Distances[hi];
		float t = (segEnd > segStart) ? (dist - segStart) / (segEnd - segStart) : 0f;
		return Mathf.Lerp(Curvatures[lo], Curvatures[hi], t);
	}

	// Max safe speed at a path distance given a lateral grip budget.
	//   v_max = sqrt(a_lat_max / curvature)
	// Curvature <= ~1e-4 → effectively straight → returns a large value
	// (capped at maxSpeedCap so the AI doesn't try to do 500 km/h on a
	// straight and get weird braking calc).
	public float SampleMaxSpeed(float dist, float maxLatAccel, float maxSpeedCap = 80f)
	{
		float k = SampleCurvature(dist);
		if (k < 1e-4f) return maxSpeedCap;
		return Mathf.Min(maxSpeedCap, Mathf.Sqrt(maxLatAccel / k));
	}

	// Find closest path point to a world position. If `hint` >= 0, only
	// search a window around it — O(1) per tick instead of O(N). Falls
	// back to full search if the local window doesn't find a good match
	// (car teleported, exited ghost far from hint, etc.).
	public int FindClosestIndex(Vector3 worldPos, int hint, float fullSearchThresholdSq = 100f)
	{
		int n = Points.Length;
		if (n == 0) return 0;

		if (hint >= 0 && hint < n)
		{
			int start = System.Math.Max(0, hint - 10);
			int end = System.Math.Min(n - 1, hint + 40);
			int best = hint;
			float bestDSq = float.MaxValue;
			for (int i = start; i <= end; i++)
			{
				float dsq = Points[i].DistanceSquaredTo(worldPos);
				if (dsq < bestDSq) { bestDSq = dsq; best = i; }
			}
			// Local search found a match close enough — trust it.
			if (bestDSq < fullSearchThresholdSq) return best;
			// Otherwise fall through to full search (teleport / large gap).
		}

		int bestIdx = 0;
		float bestSq = float.MaxValue;
		for (int i = 0; i < n; i++)
		{
			float dsq = Points[i].DistanceSquaredTo(worldPos);
			if (dsq < bestSq) { bestSq = dsq; bestIdx = i; }
		}
		return bestIdx;
	}

	// Continuous path distance for a world position — projects onto the
	// segment adjacent to the closest point instead of snapping to the
	// point itself. This is what kills the jitter: path distance is now
	// a smooth function of world position, not a stepwise one.
	public float ProjectOntoPath(Vector3 worldPos, int hint, out int closestIdx)
	{
		closestIdx = FindClosestIndex(worldPos, hint);
		int n = Points.Length;
		if (n < 2) return Distances.Length > 0 ? Distances[0] : 0f;

		float bestDist = Distances[closestIdx];
		float bestDSq = Points[closestIdx].DistanceSquaredTo(worldPos);

		// Check segment BEFORE closestIdx (prev → closestIdx)
		if (closestIdx > 0 || IsClosed)
		{
			int prev = IsClosed ? (closestIdx - 1 + n) % n : closestIdx - 1;
			if (prev >= 0)
			{
				Vector3 a = Points[prev];
				Vector3 b = Points[closestIdx];
				Vector3 ab = b - a;
				float abLenSq = ab.LengthSquared();
				if (abLenSq > 1e-6f)
				{
					float t = Mathf.Clamp((worldPos - a).Dot(ab) / abLenSq, 0f, 1f);
					Vector3 proj = a + ab * t;
					float dSq = proj.DistanceSquaredTo(worldPos);
					if (dSq < bestDSq)
					{
						float segLen = Distances[closestIdx] - Distances[prev];
						if (segLen < 0f && IsClosed) segLen += TotalLength;  // wrapped
						bestDist = Distances[prev] + t * segLen;
						bestDSq = dSq;
					}
				}
			}
		}

		// Check segment AFTER closestIdx (closestIdx → next)
		if (closestIdx < n - 1 || IsClosed)
		{
			int next = IsClosed ? (closestIdx + 1) % n : closestIdx + 1;
			if (next != closestIdx)
			{
				Vector3 a = Points[closestIdx];
				Vector3 b = Points[next];
				Vector3 ab = b - a;
				float abLenSq = ab.LengthSquared();
				if (abLenSq > 1e-6f)
				{
					float t = Mathf.Clamp((worldPos - a).Dot(ab) / abLenSq, 0f, 1f);
					Vector3 proj = a + ab * t;
					float dSq = proj.DistanceSquaredTo(worldPos);
					if (dSq < bestDSq)
					{
						float segLen = Distances[next] - Distances[closestIdx];
						if (segLen < 0f && IsClosed) segLen += TotalLength;
						bestDist = Distances[closestIdx] + t * segLen;
						bestDSq = dSq;
					}
				}
			}
		}

		return ClampDist(bestDist);
	}
}