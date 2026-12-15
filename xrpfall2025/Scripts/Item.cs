using Godot;
using System;
using System.Collections.Generic;
using System.Diagnostics;

/// <summary>An item box. Not a rigidbody: cars drive through it, and a touch check gives them an item</summary>
public partial class Item : Node
{
	public event ItemCollisionDelegate OnItemCollision;
	private List<Car> cars;

	[Export] private VisualInstance3D cylinder = null;
	[Export] private Area3D area3d = null;

	private Stopwatch timer = null;

	private Vector3 lastHitDirection = Vector3.Forward;

	private const float BOXSCALE = 1.0f;
	// how high the box floats above the item's position (it bobs around this)
	private const float HOVERHEIGHT = 1.5f;

	private static readonly BoxMesh BurstPieceMesh = new BoxMesh { Size = new Vector3(0.4f, 0.4f, 0.4f) };
	private static readonly StandardMaterial3D[] BurstMaterials = {
		new StandardMaterial3D { AlbedoColor = new Color(1, 0.2f, 0.2f) },    // red
		new StandardMaterial3D { AlbedoColor = new Color(0.2f, 0.5f, 1) },    // blue
		new StandardMaterial3D { AlbedoColor = new Color(1, 0.9f, 0.1f) },    // yellow
		new StandardMaterial3D { AlbedoColor = new Color(0.2f, 1, 0.4f) },    // green
		new StandardMaterial3D { AlbedoColor = new Color(1, 0.4f, 0.8f) },    // pink
		new StandardMaterial3D { AlbedoColor = new Color(0.6f, 0.3f, 1) },    // purple
	};

	public override void _Ready()
	{
		OnItemCollision += SelectItem;
		OnItemCollision += HideModel;
		timer = new Stopwatch();
		cylinder.Scale = Vector3.One * BOXSCALE;
	}

	public override void _Process(double delta)
	{
		float t = (float)(Time.GetTicksMsec() * 0.004);
		float swingY = (float)Mathf.Sin(t) * Mathf.DegToRad(45);
		float sway = (float)Mathf.Sin(t * 0.7) * Mathf.DegToRad(20);
		float bob = (float)Mathf.Sin(t * 1.5) * 0.3f;

		float faceY = 0;
		if (cars != null && cars.Count > 0)
		{
			Car closest = cars[0];
			float minDist = float.MaxValue;
			foreach (Car c in cars)
			{
				float d = area3d.GlobalPosition.DistanceTo(c.AABB.GetCenter());
				if (d < minDist) { minDist = d; closest = c; }
			}
			Vector3 dir = closest.AABB.GetCenter() - area3d.GlobalPosition;
			faceY = Mathf.Atan2(dir.X, dir.Z);
		}

		cylinder.Rotation = new Vector3(sway, faceY + swingY, cylinder.Rotation.Z);
		cylinder.Position = new Vector3(cylinder.Position.X, bob + HOVERHEIGHT, cylinder.Position.Z);

		if (timer.ElapsedMilliseconds > 10000)
		{
			ClearTimer();
			ShowModel();
		}
		else if (!timer.IsRunning)
		{
			foreach(Car c in cars)
			{
				if (c.Touches(cylinder))
				{
					var body = c.GetNodeOrNull<CharacterBody3D>("Node3D/Player") ?? c.GetNode<CharacterBody3D>("Node3D/CharacterBody3D");
					if (body != null)
						lastHitDirection = -body.GlobalTransform.Basis.Z.Normalized();
					else
						lastHitDirection = (c.AABB.GetCenter() - area3d.GlobalPosition).Normalized();

					OnItemCollision?.Invoke(c);

					StartTimer();
				}
			}
		}
	}

	private void SelectItem(Car c)
	{
		c.StoreItem(States.Slow);
	}

	public void CustomInit(List<Car> cars, Vector3 position)
	{
		this.cars = cars;
		area3d.Position = position;
	}

	private void StartTimer()
	{
		timer.Restart();
		OnItemCollision -= SelectItem;
		OnItemCollision -= HideModel;
	}

	private void ClearTimer()
	{
		timer.Reset();
		OnItemCollision += SelectItem;
		OnItemCollision += HideModel;
	}

	private void HideModel(Car c)
	{
		SpawnBurst();
		cylinder.Hide();
		// only the player's own pickups make a sound
		if (c is Player)
			GetNode("/root/SoundManager").Call("play_item_pickup");
	}

	/// <summary>Pieces pop forward along the car's direction, bounce on the floor and shrink away</summary>
	private void SpawnBurst()
	{
		var rng = new Random();
		Vector3 forward = lastHitDirection;
		forward.Y = 0;
		if (forward.LengthSquared() > 0.01f)
			forward = forward.Normalized();
		else
			forward = Vector3.Forward;

		Vector3 side = new Vector3(-forward.Z, 0, forward.X);

		for (int i = 0; i < 50; i++)
		{
			// Plain meshes with shared materials: CSG boxes made each pickup stutter
			var piece = new MeshInstance3D();
			piece.Mesh = BurstPieceMesh;
			piece.MaterialOverride = BurstMaterials[rng.Next(BurstMaterials.Length)];

			area3d.GetParent().AddChild(piece);
			piece.GlobalPosition = area3d.GlobalPosition + new Vector3(0, HOVERHEIGHT, 0);

			float fwd = (float)(rng.NextDouble() * 12 + 2);            // 2-14 forward
			float sideAmt = (float)(rng.NextDouble() * 2 - 1) * 4;    // ±4 sideways
			float peakY = (float)(rng.NextDouble() * 2.5 + 1);        // 1-3.5 up

			Vector3 scatter = forward * fwd + side * sideAmt;

			var peakPos = piece.GlobalPosition + new Vector3(scatter.X, peakY, scatter.Z);
			var floorPos = new Vector3(peakPos.X, 0.1f, peakPos.Z);
			var bouncePos = new Vector3(floorPos.X, peakY * 0.2f, floorPos.Z);
			var restPos = new Vector3(bouncePos.X, 0.1f, bouncePos.Z);

			var spinAxis = new Vector3(
				(float)(rng.NextDouble() * 2 - 1),
				(float)(rng.NextDouble() * 2 - 1),
				(float)(rng.NextDouble() * 2 - 1)
			).Normalized();
			float spinAmount = (float)(rng.NextDouble() * 10 + 5);

			var tween = piece.CreateTween();

			// 1: pop up and forward
			tween.SetParallel(true);
			tween.TweenProperty(piece, "global_position", peakPos, 0.3f)
				.SetEase(Tween.EaseType.Out).SetTrans(Tween.TransitionType.Back);
			tween.TweenProperty(piece, "rotation", spinAxis * spinAmount, 0.3f);
			tween.SetParallel(false);

			// 2: fall to the floor
			tween.TweenProperty(piece, "global_position", floorPos, 0.4f)
				.SetEase(Tween.EaseType.In).SetTrans(Tween.TransitionType.Quad);

			// 3: small bounce
			tween.TweenProperty(piece, "global_position", bouncePos, 0.2f)
				.SetEase(Tween.EaseType.Out);

			// 4: settle
			tween.TweenProperty(piece, "global_position", restPos, 0.2f)
				.SetEase(Tween.EaseType.In);

			// 5: shrink away
			tween.TweenProperty(piece, "scale", Vector3.Zero, 0.3f)
				.SetEase(Tween.EaseType.In);
			tween.TweenCallback(Callable.From(() => piece.QueueFree()));
		}
	}

	private void ShowModel()
	{
		cylinder.Show();
	}
}
