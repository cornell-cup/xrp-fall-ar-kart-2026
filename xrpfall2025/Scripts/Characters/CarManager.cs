using Godot;
using System.Collections.Generic;
using System.Linq;

public partial class CarManager : Node
{
	private PackedScene playerPrefab = ResourceLoader.Load<PackedScene>("res://Scenes/Prefabs/player.tscn");
	private PackedScene enemyPrefab = ResourceLoader.Load<PackedScene>("res://Scenes/Prefabs/enemy_ai.tscn");

	private List<Car> cars = new List<Car>();
	private int numberOfEnemies = 0;
	private const int TOTALCARS = 3;
	private int numberOfPlayers = 1;
	private const bool SPAWNENEMIES = true;
	// starting grid spacing, side to side and between rows (karts are 5.7 x 11.4 units
	// on a 22 unit road: slots stay in the lane, rows a kart length plus a gap apart)
	private const float GRIDSIDESPACING = 7;
	private const float GRIDROWSPACING = 14;
	private List<Car> finishOrder = new List<Car>();

	/// <summary>Emitted when a car uses its item; target is the car affected (the user for Fast)</summary>
	[Signal] public delegate void ItemUsedEventHandler(Car user, int item, Car target);

	public List<Car> Cars
	{
		get {return cars;}
	}

	public override void _Process(double delta)
	{
		List<Car> placements = GetPlacements();
		for (int i = 0; i < placements.Count; i++)
		{
			placements[i].PlacementChanged(i + 1);
		}
	}

	public void Init(Vector3 startingPosition, Path3D track, int totalCheckpoints)
	{
		numberOfEnemies = SPAWNENEMIES ? TOTALCARS - numberOfPlayers : 0;

		Vector3 forward = track.ToGlobal(track.Curve.GetPointPosition(1)) - track.ToGlobal(track.Curve.GetPointPosition(0));
		forward.Y = 0;
		forward = forward.Normalized();

		// players first: slot 0 is on the start line, where the XRP's (0, 0) maps
		for (int i = 0; i < numberOfPlayers; i++)
		{
			cars.Add((Car)playerPrefab.Instantiate());
			AddChild(cars[^1]);
			cars[^1].Init(GetGridPosition(i, startingPosition, forward), track, totalCheckpoints, forward);
		}

		for(int i = 0; i < numberOfEnemies; i++)
		{
			cars.Add((Car)enemyPrefab.Instantiate());
			AddChild(cars[^1]);
			((EnemyAi)cars[^1]).Init(GetGridPosition(numberOfPlayers + i, startingPosition, forward), track, totalCheckpoints, forward);
		}
	}

	/// <summary>A grid slot's position: slot 0 on the start line, then rows of two behind it</summary>
	/// <param name="slot">Which grid slot, starting at 0</param>
	/// <param name="startingPosition">Center of the start line</param>
	/// <param name="forward">Direction the track runs out of the start line</param>
	private static Vector3 GetGridPosition(int slot, Vector3 startingPosition, Vector3 forward)
	{
		if (slot == 0) return startingPosition;

		Vector3 right = forward.Cross(Vector3.Up);
		int row = (slot + 1) / 2;
		float side = slot % 2 == 1 ? -1 : 1;
		return startingPosition + right * side * GRIDSIDESPACING - forward * row * GRIDROWSPACING;
	}

	/// <summary>
	/// Uses the car's item: Fast boosts the user; Slow and Inverted hit the car one place
	/// ahead (second place if the user is first)
	/// </summary>
	public void UseItem(Car user)
	{
		if (user.StoredItem == States.Regular) return;

		States item = user.StoredItem;
		Car target = item == States.Fast ? user : GetItemTarget(user);
		// nobody to hit, keep the item for later
		if (target == null) return;

		user.TakeStoredItem();
		target.ApplyItemEffect(item);
		EmitSignal(SignalName.ItemUsed, user, (int)item, target);
	}

	private Car GetItemTarget(Car user)
	{
		int targetPlace = user.Place == 1 ? 2 : user.Place - 1;
		foreach (Car c in cars)
		{
			if (c != user && c.Place == targetPlace && !c.FinishedRace) return c;
		}
		return null;
	}

	/// <summary>Cars in race order: finished cars in finishing order, then by distance along the track</summary>
	private List<Car> GetPlacements()
	{
		foreach (Car c in cars)
		{
			if (c.FinishedRace && !finishOrder.Contains(c)) finishOrder.Add(c);
		}

		return cars
			.OrderBy(c => c.FinishedRace ? finishOrder.IndexOf(c) : finishOrder.Count)
			.ThenByDescending(c => c.Lap)
			.ThenByDescending(c => c.TrackProgress)
			.ToList();
	}
}
