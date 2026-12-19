using Godot;

public partial class SceneManager : Node
{
	[Export] private CarManager carManager;
	[Export] private Node track_loader;
	[Export] private ItemManager itemManager;
	[Export] private Finishline finishline;
	[Export] private CheckpointManager checkpointManager;

	public override void _Ready()
	{

		track_loader.Call("Init");
		var checkpoints = track_loader.Get("checkpoints").As<Godot.Collections.Array<Vector3>>();
		var start = track_loader.Get("startingPoint").As<Vector3>();
		var path = track_loader.Get("innerPath").As<Path3D>();
		Car.RoadHalfWidth = track_loader.Get("roadHalfWidth").As<float>();

		checkpointManager.SpawnCheckpoints(checkpoints);
		carManager.Init(start, path, checkpointManager.TotalCheckpoints);
		checkpointManager.Init(carManager.Cars, checkpoints);
		finishline.Init(carManager.Cars, start, path);
		itemManager.Init(carManager.Cars, path);

		foreach (Car c in carManager.Cars)
		{
			finishline.OnCrossingEvent += c.IncrementLap;
			finishline.OnCrossingEvent += c.ClearCheckpoints;
		}

		// cars move once the HUD countdown ends (deferred until the HUD is ready)
		Control hud = GetNode<Control>("../CanvasLayer/HUD");
		foreach (Car c in carManager.Cars)
		{
			hud.Connect("countdown_finished", Callable.From(c.RaceStarted));
		}
		hud.CallDeferred("start_countdown");
	}
}
