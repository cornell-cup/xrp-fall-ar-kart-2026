using System.Collections.Generic;
using Godot;
using Vector3 = Godot.Vector3;

public static class Utils
{
	/// <summary>How far along the path (curve units, 0 to GetBakedLength()) the closest point is</summary>
	public static float GetClosestOffset(Path3D path, Vector3 GlobalPosition)
	{
		return path.Curve.GetClosestOffset(path.GlobalTransform.AffineInverse() * GlobalPosition);
	}

	/// <summary>
	/// Like GetClosestOffset, but only within window (curve units) either side of near,
	/// so at a crossing it doesn't pick the other road. Searches the whole track if
	/// nothing in the window is within lostDistance (e.g. the car was reset)
	/// </summary>
	public static float GetClosestOffsetNear(Path3D path, Vector3 GlobalPosition, float near, float window, float lostDistance)
	{
		Curve3D curve = path.Curve;
		float length = curve.GetBakedLength();
		if (length <= 0) return 0;
		Vector3 local = path.GlobalTransform.AffineInverse() * GlobalPosition;
		float step = Mathf.Max(curve.BakeInterval, window / 64f);
		float best = near;
		float bestDistance = float.MaxValue;
		for (float d = -window; d <= window; d += step)
		{
			float offset = Mathf.PosMod(near + d, length);
			float distance = curve.SampleBaked(offset, true).DistanceSquaredTo(local);
			if (distance < bestDistance)
			{
				bestDistance = distance;
				best = offset;
			}
		}
		if (bestDistance > lostDistance * lostDistance)
			return GetClosestOffset(path, GlobalPosition);
		return best;
	}

	/// <summary>The world point at offset (curve units) along the path; wraps around the loop</summary>
	public static Vector3 SamplePathGlobal(Path3D path, float offset)
	{
		float length = path.Curve.GetBakedLength();
		return path.ToGlobal(path.Curve.SampleBaked(Mathf.PosMod(offset, length), true));
	}

	public static bool CircleCollision(Vector3 p1, double r1, Vector3 p2, double r2)
	{
		return p1.DistanceSquaredTo(p2) <= Mathf.Pow(r1 + r2, 2);
	}

	/// <summary>
	/// Whether two boxes overlap, each in its own space with a world transform
	/// (separating axis test)
	/// </summary>
	public static bool BoxesOverlap(Transform3D aT, Aabb a, Transform3D bT, Aabb b)
	{
		Vector3 aC = aT * a.GetCenter();
		Vector3 bC = bT * b.GetCenter();
		// each box's half-size edges in world space
		Vector3[] aE = { aT.Basis.Column0 * a.Size.X / 2, aT.Basis.Column1 * a.Size.Y / 2, aT.Basis.Column2 * a.Size.Z / 2 };
		Vector3[] bE = { bT.Basis.Column0 * b.Size.X / 2, bT.Basis.Column1 * b.Size.Y / 2, bT.Basis.Column2 * b.Size.Z / 2 };
		Vector3 d = bC - aC;

		var axes = new List<Vector3>(15);
		foreach (Vector3 e in aE) axes.Add(e);
		foreach (Vector3 e in bE) axes.Add(e);
		foreach (Vector3 ea in aE)
			foreach (Vector3 eb in bE)
				axes.Add(ea.Cross(eb));

		foreach (Vector3 axis in axes)
		{
			// parallel edges give no axis
			if (axis.LengthSquared() < 1e-10f)
				continue;
			float reach = 0;
			foreach (Vector3 e in aE) reach += Mathf.Abs(e.Dot(axis));
			foreach (Vector3 e in bE) reach += Mathf.Abs(e.Dot(axis));
			if (Mathf.Abs(d.Dot(axis)) > reach)
				return false;
		}
		return true;
	}
}
