using Godot;
using System.Collections.Generic;

public delegate void ItemCollisionDelegate(Car c);

public partial class ItemManager : Node
{
	private List<Car> cars;
	private PackedScene itemPrefab = ResourceLoader.Load<PackedScene>("res://Scenes/Prefabs/item.tscn");

	private Path3D trackPath = null;

	[Export] private int itemsPerRow = 3;
	// how far past the finish line the first row sits, in road widths
	private const float ROWPASTLINE = 0.5f;
	// how much of the road's width a row covers (1 = edge to edge)
	private const float ROWSPREAD = 0.7f;

	public override void _Ready()
	{
		GenerateItems(cars);
	}

	public void Init(List<Car> cars, Path3D tp)
	{
		this.cars = cars;
		trackPath = tp;
	}

	/// <summary>Spawns two rows of items: just past the finish line and halfway round</summary>
	public void GenerateItems(List<Car> cars)
	{
		Curve3D curve = trackPath.Curve;
		float length = curve.GetBakedLength();
		// world distances to the path's own (unscaled) units
		float pathScale = trackPath.GlobalTransform.Basis.Scale.X;
		float pastLine = ROWPASTLINE * 2 * Car.RoadHalfWidth / pathScale;

		SpawnRow(cars, curve, pastLine, length);
		SpawnRow(cars, curve, length / 2, length);
	}

	private void SpawnRow(List<Car> cars, Curve3D curve, float offset, float length)
	{
		Vector3 centre = trackPath.ToGlobal(curve.SampleBaked(offset));
		Vector3 ahead = trackPath.ToGlobal(curve.SampleBaked(Mathf.Min(offset + length * 0.002f, length)));
		Vector3 forward = new Vector3(ahead.X - centre.X, 0, ahead.Z - centre.Z).Normalized();
		Vector3 right = forward.Cross(Vector3.Up);
		float halfSpread = Car.RoadHalfWidth * ROWSPREAD;

		for (int j = 0; j < itemsPerRow; j++)
		{
			float across = itemsPerRow == 1 ? 0 : -halfSpread + 2 * halfSpread * j / (itemsPerRow - 1);
			Item temp = (Item)itemPrefab.Instantiate();
			AddChild(temp);
			temp.CustomInit(cars, centre + right * across + new Vector3(0, 1, 0));
		}
	}
}
