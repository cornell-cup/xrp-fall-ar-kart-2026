using Godot;
using System.Collections.Generic;

public delegate void OnCrossing(Car c);

/// <summary>Counts forward crossings after all checkpoints have been passed in order.</summary>
public partial class Finishline : Node
{
	public event OnCrossing OnCrossingEvent;
	[Export] private Area3D area3D;
	private List<Car> cars;
	private readonly Dictionary<Car, Vector3> previous = new();
	private Vector3 forward;

	public void Init(List<Car> cars, Vector3 start, Path3D track)
	{
		this.cars = cars;
		previous.Clear();
		area3D.GlobalPosition = start + Vector3.Up * 1.5f;
		// Match the painted line's direction in track_loader.gd.
		forward = track.ToGlobal(track.Curve.SampleBaked(0.05f)) - start;
		forward.Y = 0;
		forward = forward.Normalized();
	}

	public override void _Process(double delta)
	{
		if (cars == null) return;
		foreach (Car car in cars)
		{
			if (!car.HasRaceStarted || car.FinishedRace) continue;
			Vector3 current = car.GlobalPosition - area3D.GlobalPosition;
			bool hadPrevious = previous.TryGetValue(car, out Vector3 last);
			previous[car] = current;
			if (!hadPrevious || !car.CheckCheckpoints()) continue;

			// Intersect the movement segment with the line, even if a frame skipped over it.
			float before = last.Dot(forward);
			float after = current.Dot(forward);
			if (before >= 0 || after < 0) continue;
			Vector3 crossing = last.Lerp(current, -before / (after - before));
			if (Mathf.Abs(crossing.Dot(forward.Cross(Vector3.Up))) > Car.RoadHalfWidth + car.Radius) continue;

			OnCrossingEvent?.Invoke(car);
		}
	}
}
