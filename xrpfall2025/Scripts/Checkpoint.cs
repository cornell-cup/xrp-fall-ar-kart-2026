using Godot;
using System.Collections.Generic;

public partial class Checkpoint : Node
{
	public event CheckpointCollisionDelegate OnCheckpointCollision;
	private float radius;
	[Export] private Area3D area3d;
	private List<Car> cars;
	public int Order { get; private set; }
	public Vector3 GlobalPosition {get { return area3d.GlobalPosition; }}

	public override void _Process(double delta)
	{
		foreach (Car c in cars)
		{
			if (OnCollision(c)) 
			{
				OnCheckpointCollision?.Invoke(this,c);
			}
		}
	}

	/// <summary>Sets the checkpoint's position (middle of the road), cars and radius</summary>
	/// <param name="radius">At least half the road's width</param>
	public void Init(Vector3 spawnPos, List<Car> cars, int order, float radius = 1)
	{
		Order = order;
		area3d.GlobalPosition = spawnPos;
		this.radius = radius;
		this.cars = cars;
	}

	public bool OnCollision(Car c)
	{
		return Utils.CircleCollision(GlobalPosition, radius, c.GlobalPosition, c.Radius);
	}
}
