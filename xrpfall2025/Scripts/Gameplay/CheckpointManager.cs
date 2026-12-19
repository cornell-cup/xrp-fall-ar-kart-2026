using Godot;
using System.Collections.Generic;
using Godot.Collections;

public delegate void CheckpointCollisionDelegate(Checkpoint chpt, Car car);

public partial class CheckpointManager : Node
{
	private PackedScene checkpointPrefab = ResourceLoader.Load<PackedScene>("res://Scenes/Prefabs/checkpoint.tscn");
	private Array<Checkpoint> checkpointList = new Array<Checkpoint>();

	public int TotalCheckpoints
	{
		get{ return checkpointList.Count; }
	}

	/// <summary>
	/// Creates one checkpoint per point (placed later by Init). Order in SceneManager:
	/// this, then the car manager, then Init
	/// </summary>
	public void SpawnCheckpoints(Array<Vector3> checkpoints)
	{
		for (int i = 0; i < checkpoints.Count; i++)
		{
			checkpointList.Add((Checkpoint)checkpointPrefab.Instantiate());
			AddChild(checkpointList[^1]);
		}
	}

	public void Init(List<Car> cars, Array<Vector3> checkpoints)
	{
		Checkpoint temp;

		for (int i = 0; i < checkpoints.Count; i++)
		{
			temp = checkpointList[i];
			temp.Init(checkpoints[i], cars, i, 20);
			foreach (Car c in cars)
			{
				temp.OnCheckpointCollision += c.AddCheckpoint;
			}
		}
	}
}
