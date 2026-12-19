using Godot;
using System;
using System.Collections.Generic;
using Vector3 = Godot.Vector3;

/// <summary>
/// Random track generation from a loop of points and a scale.
/// The first point must be the origin (not checked)
/// </summary>
public partial class Track : Node
{
	#region Fields
	[Export] private Path3D innerPath;
	[Export] private Path3D outerPath;
	[Export] private int scale = 1;
	[Export] private int numOfPts = 0;
	private Vector3 startPoint;
	private List<Vector3> checkPoints = new List<Vector3>();
	private List<Vector3> points = new List<Vector3>();
	#endregion

	#region Properties
	public Path3D Path3D
	{
		get { return innerPath; }
	}

	public Vector3 StartingPoint
	{
		get { return startPoint; }
	}

	public List<Vector3> Checkpoints
	{
		get { return checkPoints; }
	}
	#endregion

	public void Init()
	{
		if (points.Count <= 0)
		{
			GeneratePoints(points, numOfPts);
			startPoint = points[0];
			innerPath.Curve.Closed = true;
			outerPath.Curve.Closed = true;
		} 

		GenerateTrackMeshBezier(checkPoints, points, innerPath);
	}

	#region Math + Bezier curve calculations
	private Vector3 QuadraticBezier(Vector3 p0, Vector3 p1, Vector3 p2, float t)
	{
		Vector3 q0 = p0.Lerp(p1, t);
		Vector3 q1 = p1.Lerp(p2, t);
		Vector3 r = q0.Lerp(q1, t);
		return r;
	}
	#endregion

	#region Related track generation functions
	private void GeneratePoints(List<Vector3> pts, int n)
	{
		Random rng = new Random();

		double deltaTheta = Mathf.DegToRad(360 / n);

		for (int i = 0; i < numOfPts; i++)
		{
			double hypotenus = rng.Next(1, 12);
			double x = hypotenus * Mathf.Cos(deltaTheta * i + 1);
			double z = hypotenus * Mathf.Sin(deltaTheta * i + 1);
			pts.Add(new Vector3((float)x, 0, (float)z) * scale);
		}
	}

	public void GenerateTrackMeshBezier(List<Vector3> chckpts, List<Vector3> pts, Path3D pathA)
	{
		float t = 0; 
		float tI = 0.2f;
		int i = 0;
		Vector3 lastPoint = pts[0];

		while(i < pts.Count - 2)
		{
			pathA.Curve.AddPoint(QuadraticBezier(lastPoint, pts[i + 1], pts[i + 2], t));

			t += tI;

			if (t >= 1) 
			{
				// every other curve's end is a checkpoint
				if(i % 2 == 0) chckpts.Add(lastPoint); 
				t = 0;
				i += 2;
				lastPoint = pathA.Curve.GetPointPosition(pathA.Curve.PointCount - 1);
			}
		}
	}

	public void ResetTrack()
	{
		ResetTrack(points, checkPoints, innerPath);
	}

	private void ResetTrack(List<Vector3> pts, List<Vector3> chckpts, Path3D pathA, Path3D pathB = null)
	{
		pts.Clear();
		chckpts.Clear();
		pathA.Curve.ClearPoints();
		if(pathB != null) pathB.Curve.ClearPoints();
	}
	#endregion
}
