using Godot;
using Vector3 = Godot.Vector3;
using System.IO;
using System.Text.Json;

public partial class Player : Car
{
	// Where the kart spawned (the start line): XRP (0, 0) maps here
	private Vector3 xrpOffset = Vector3.Zero;
	// The kart's facing on the start line (the XRP's facing when fusion starts)
	private Vector3 xrpForward = Vector3.Forward;
	private float xrpStartYaw = 0;
	private Vector3 lastXrpTarget = Vector3.Zero;
	private double xrpSpeed = 0;
	// World units per metre in free play (the TrackLoader's scale in main.tscn)
	private const float FREEPLAYUNITSPERMETRE = 50f;
	// The model's front wheels, steered and rolled. Each is a pivot at the axle (the
	// model's wheel origin is at the bottom of the tyre)
	private Node3D frontWheelL = null;
	private Node3D frontWheelR = null;
	// Front wheel radius in world units, and how far round they've rolled (radians)
	private float frontWheelRadius = 1f;
	private float wheelRoll = 0f;
	private Vector3 lastWheelPos = Vector3.Zero;
	private static readonly Shader WheelMarksShader = GD.Load<Shader>("res://Assets/wheel_marks.gdshader");
	// Stripes round the wheel (wheel_marks.gdshader), and the most a wheel rolls per frame
	// as a fraction of the gap between them (more looks still or backwards)
	private const float WHEELMARKS = 8f;
	private const float WHEELMAXROLLPERFRAME = 0.3f;
	// How far the front wheels turn at full lock, in degrees
	private const float WHEELMAXDEG = 30f;
	// How quickly the wheels follow the steering (higher = snappier)
	private const float WHEELFOLLOW = 15f;
	// Current steering shown on the wheels, -1 (full left) .. 1 (full right)
	private float wheelSteer = 0f;

	public override void Init(Vector3 startingPosition, Path3D track, int totalCheckpoints, Vector3 facingDirection)
	{
		base.Init(startingPosition, track, totalCheckpoints, facingDirection);
		xrpOffset = startingPosition;
		xrpForward = facingDirection.Normalized();
		xrpStartYaw = charbody3d.Rotation.Y;
	}

	public override void _Ready()
	{
		base._Ready();

		ApplySavedCarColor();

		// The wheels sit beside the chassis in the kart model
		Node model = carMesh?.GetParent();
		frontWheelL = PivotWheel(model, "FrontWheel_L");
		frontWheelR = PivotWheel(model, "FrontWheel_R");
		lastWheelPos = charbody3d.GlobalPosition;

		// The kart camera sits beside the front wheels, so it can't see them: show
		// the front of the kart along the bottom of its view instead
		var receiver = GetNodeOrNull("/root/NetworkReceiver");
		var camera = model?.GetParent()?.GetNodeOrNull<Camera3D>("fpsCamera");
		if (receiver != null && camera != null)
			receiver.CallDeferred("show_kart_nose", camera);
	}

	public override void _Process(double delta)
	{
		// Items only affect the game, never the real XRP
		if (Input.IsActionJustPressed("use_item") && raceStarted && !finishedRace)
		{
			(GetParent() as CarManager)?.UseItem(this);
		}

		TurnFrontWheels(delta);
	}

	/// <summary>
	/// A fusion position in game coordinates, at the kart's height (also used by
	/// ar_camera.gd for the AR camera)
	/// </summary>
	/// <param name="xrpX">cm forward of the start line (the way the robot faced at the start)</param>
	/// <param name="xrpY">cm to its left</param>
	public Vector3 XrpPosition(float xrpX, float xrpY)
	{
		float forwardMetres = xrpX / 100f;
		float leftMetres = xrpY / 100f;

		float unitsPerMetre = track != null ? track.GlobalTransform.Basis.Scale.X : FREEPLAYUNITSPERMETRE;
		Vector3 xrpRight = xrpForward.Cross(Vector3.Up);
		Vector3 position = xrpOffset
			+ xrpForward * forwardMetres * unitsPerMetre
			- xrpRight * leftMetres * unitsPerMetre;
		position.Y = charbody3d.GlobalPosition.Y;
		return position;
	}

	/// <summary>The kart's Y rotation for a heading from fusion</summary>
	/// <param name="xrpAngle">Heading in Car Map.pdf's frame, counter-clockwise in degrees,
	/// 90 when facing forward from the start line</param>
	public float XrpYaw(float xrpAngle)
	{
		return xrpStartYaw + Mathf.DegToRad(xrpAngle - 90f);
	}

	public override void _PhysicsProcess(double delta)
	{
		var receiver = GetNode("/root/NetworkReceiver");

		if (IsXrpActive())
		{
			float xrpX = (float)receiver.Get("xrp_x");
			float xrpY = (float)receiver.Get("xrp_y");
			float xrpAngle = (float)receiver.Get("xrp_angle");

			Vector3 targetPos = XrpPosition(xrpX, xrpY);

			charbody3d.GlobalPosition = charbody3d.GlobalPosition.Lerp(targetPos, 0.3f);

			float targetRotY = XrpYaw(xrpAngle);
			charbody3d.Rotation = new Vector3(
				charbody3d.Rotation.X,
				Mathf.LerpAngle(charbody3d.Rotation.Y, targetRotY, 0.3f),
				charbody3d.Rotation.Z
			);

			// The pose places the kart, so zero speed for the base movement, then set the
			// measured speed for the HUD
			speed = 0;
			base._PhysicsProcess(delta);
			if (lastXrpTarget != Vector3.Zero)
			{
				double measured = (targetPos - lastXrpTarget).Length() / delta;
				xrpSpeed = Mathf.Lerp(xrpSpeed, measured, 0.1);
			}
			lastXrpTarget = targetPos;
			speed = xrpSpeed;
			return;
		}
		else
		{
			if (!raceStarted)
			{
				speed = 0;
				base._PhysicsProcess(delta);
				return;
			}

			// A steering wheel turns the kart in proportion (full lock = full turning rate)
			if ((bool)receiver.Call("wheel_connected"))
			{
				float steering = (float)receiver.Call("wheel_steering");
				if (current == States.Inverted) steering = -steering;
				if (steering != 0 && charbody3d.IsOnFloor())
				{
					charbody3d.RotateObjectLocal(new Vector3(0, 1, 0), -steering * (float)rotationIncrement);
				}
			}
			else if (((Input.IsActionPressed("right") && current != States.Inverted)
				|| (Input.IsActionPressed("left") && current == States.Inverted)) && charbody3d.IsOnFloor())
			{
				charbody3d.RotateObjectLocal(new Vector3(0, 1, 0), -(float)rotationIncrement);
			}
			else if (((Input.IsActionPressed("left") && current != States.Inverted)
				|| (Input.IsActionPressed("right") && current == States.Inverted)) && charbody3d.IsOnFloor())
			{
				charbody3d.RotateObjectLocal(new Vector3(0, 1, 0), (float)rotationIncrement);
			}

			if (Input.IsActionPressed("back") && charbody3d.IsOnFloor())
			{
				if (speed > -maxSpeed) speed -= acceleration * delta;
			}
			else if (Input.IsActionPressed("forward") && charbody3d.IsOnFloor())
			{
				if (speed < maxSpeed) speed += acceleration * delta;
			}
			else
			{
				speed *= 0.9 * delta;
			}
			base._PhysicsProcess(delta);
		}

	}

	/// <summary>
	/// Puts a wheel under a new pivot at its axle so it steers and rolls round its
	/// centre. Returns the pivot
	/// </summary>
	private Node3D PivotWheel(Node model, string name)
	{
		var mesh = model?.GetNodeOrNull<MeshInstance3D>(name);
		if (mesh == null)
			return null;
		Vector3 centre = mesh.GetAabb().GetCenter();
		float scale = (model as Node3D)?.GlobalBasis.Scale.Y ?? 1f;
		frontWheelRadius = mesh.GetAabb().Size.Y / 2f * scale;
		mesh.Name = name + "Mesh";
		var marks = new ShaderMaterial { Shader = WheelMarksShader };
		marks.SetShaderParameter("centre", centre);
		marks.SetShaderParameter("radius", mesh.GetAabb().Size.Y / 2f);
		mesh.MaterialOverlay = marks;
		var pivot = new Node3D { Name = name, Position = mesh.Position + centre };
		model.AddChild(pivot);
		model.RemoveChild(mesh);
		pivot.AddChild(mesh);
		mesh.Position = -centre;
		return pivot;
	}

	private void TurnFrontWheels(double delta)
	{
		if (frontWheelL == null || frontWheelR == null)
			return;
		float target = controlsLocked ? 0f : SteeringInput();
		wheelSteer = Mathf.Lerp(wheelSteer, target, Mathf.Min(1f, (float)delta * WHEELFOLLOW));

		Vector3 pos = charbody3d.GlobalPosition;
		float moved = (pos - lastWheelPos).Dot(-charbody3d.GlobalBasis.Z);
		lastWheelPos = pos;
		// a big jump is a respawn or restart, not driving
		if (Mathf.Abs(moved) < frontWheelRadius * 4f)
		{
			float maxRoll = Mathf.Tau / WHEELMARKS * WHEELMAXROLLPERFRAME;
			float roll = Mathf.Clamp(-moved / frontWheelRadius, -maxRoll, maxRoll);
			wheelRoll = Mathf.Wrap(wheelRoll + roll, -Mathf.Tau, Mathf.Tau);
		}

		// The model faces +X, right side +Z: steering right is -Y, rolling forward -Z (after steering)
		float angle = -wheelSteer * Mathf.DegToRad(WHEELMAXDEG);
		frontWheelL.Rotation = new Vector3(0, angle, wheelRoll);
		frontWheelR.Rotation = new Vector3(0, angle, wheelRoll);
	}

	/// <summary>Steering from the wheel, gamepad or keyboard, -1 (full left) .. 1 (full right)</summary>
	private float SteeringInput()
	{
		var receiver = GetNodeOrNull("/root/NetworkReceiver");
		float steering;
		if (receiver != null && (bool)receiver.Call("wheel_connected"))
		{
			steering = (float)receiver.Call("wheel_steering");
		}
		else
		{
			steering = Input.GetActionStrength("right") - Input.GetActionStrength("left");
			if (receiver != null && Input.GetConnectedJoypads().Count > 0)
			{
				float stick = (float)receiver.Call("_apply_deadzone", Input.GetJoyAxis(0, JoyAxis.RightX));
				if (stick != 0) steering = stick;
			}
		}
		// Inverted controls turn the game kart the other way (the real XRP isn't affected)
		if (current == States.Inverted && !IsXrpActive()) steering = -steering;
		return Mathf.Clamp(steering, -1f, 1f);
	}

	public bool IsXrpActive()
	{
		var receiver = GetNodeOrNull("/root/NetworkReceiver");
		return receiver != null && (bool)receiver.Get("xrp_connected");
	}

	private void ApplySavedCarColor()
	{
		string path = ProjectSettings.GlobalizePath("user://customization.json");
		if (!File.Exists(path))
		{
			GD.Print("No customization file found.");
			return;
		}

		var data = JsonSerializer.Deserialize<CustomizationData>(File.ReadAllText(path));
		if (data == null || string.IsNullOrEmpty(data.CarColor))
			return;
		// Godot parses "#RRGGBB". Older files only have the body colour
		Color body = new Color(data.CarColor);
		Color dark = string.IsNullOrEmpty(data.CarColorDark) ? body.Darkened(0.3f) : new Color(data.CarColorDark);
		Color accent = string.IsNullOrEmpty(data.CarAccent) ? new Color("#0070FF") : new Color(data.CarAccent);
		PaintKart(body, dark, accent);
	}

	/// <summary>
	/// Paints the kart by material name: body ("Hull red"), panels ("Hull red dark") and
	/// trim ("Blue"); the rest is left. The AR camera copies these to the AR kart
	/// </summary>
	private void PaintKart(Color body, Color dark, Color accent)
	{
		Node model = carMesh?.GetParent();
		if (model == null)
		{
			GD.PrintErr("Car mesh not found!");
			return;
		}
		var paints = new System.Collections.Generic.Dictionary<string, Color>
		{
			{ "Hull red", body }, { "Hull red dark", dark }, { "Blue", accent },
		};
		foreach (Node node in model.FindChildren("*", "MeshInstance3D", true, false))
		{
			var mesh = (MeshInstance3D)node;
			if (mesh.Mesh == null)
				continue;
			for (int i = 0; i < mesh.Mesh.GetSurfaceCount(); i++)
			{
				var mat = mesh.Mesh.SurfaceGetMaterial(i) as StandardMaterial3D;
				if (mat == null || !paints.TryGetValue(mat.ResourceName, out Color color))
					continue;
				var painted = (StandardMaterial3D)mat.Duplicate();
				painted.AlbedoColor = color;
				mesh.SetSurfaceOverrideMaterial(i, painted);
			}
		}
	}

	private class CustomizationData
	{
		[System.Text.Json.Serialization.JsonPropertyName("car_color")]
		public string CarColor { get; set; }
		[System.Text.Json.Serialization.JsonPropertyName("car_color_dark")]
		public string CarColorDark { get; set; }
		[System.Text.Json.Serialization.JsonPropertyName("car_accent")]
		public string CarAccent { get; set; }
	}
}
