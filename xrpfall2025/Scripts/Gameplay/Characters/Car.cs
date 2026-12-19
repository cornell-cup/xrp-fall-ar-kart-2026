using Godot;
using System.Collections.Generic;

#region Enums
public enum States
{
	Inverted,
	Slow,
	Fast,
	Regular
};
#endregion

public partial class Car : Node
{
	#region Fields
	protected States current;
	protected States storedItem = States.Regular;

	// Seconds left on the current item effect (counted in _PhysicsProcess, so it pauses with the game)
	protected double effectTimeRemaining = 0;

	// How long each item effect lasts, in seconds
	protected const double FASTDURATION = 5;
	protected const double SLOWDURATION = 10;
	protected const double INVERTEDDURATION = 10;

	#region racing related fields
	protected int place = 1;
	protected int lap = 1;
	protected bool finishedRace = false;
	// set by the hud's "countdown_finished" signal (connected in SceneManager)
	protected bool raceStarted = false; 
	// Set by SetControlsEnabled(false), e.g. while a popup needs the keyboard
	protected bool controlsLocked = false;
	protected Path3D track;

	private int passedCheckpoints;

	protected int totalCheckpoints = 0;
	#endregion

	#region movement related fields
	protected double maxSpeed = 30;

	[Export] protected double slowMultiplier = 0.5;
	[Export] protected double fastMultiplier = 2;

	protected double speed = 0;
	protected double acceleration = 10;
	protected double rotationIncrement = Mathf.DegToRad(2);

	[Export] protected int fallAcceleration = 10;
	#endregion

	#region track position related fields
	// Half the road width in world units (set by the track loader). Further than this from
	// the middle of the road is off the track
	public static float RoadHalfWidth = 10;
	protected const float SPAWNHEIGHT = 4;

	// Distance driven along the track (curve units), over all laps; backwards subtracts.
	protected float trackProgress = 0;
	private float lastTrackOffset = 0;
	// How far either side of lastTrackOffset (curve units) to search for the car: much
	// more than a frame's movement, much less than the gap between roads at a crossing
	protected const float TRACKSEARCHWINDOW = 0.4f;

	/// <summary>
	/// Where along the track the car is (curve units), updated every physics frame.
	/// Searched near last frame's offset, so a crossing doesn't jump it to the other road
	/// </summary>
	public float TrackOffset
	{
		get { return lastTrackOffset; }
	}

	private float FindTrackOffset()
	{
		// lost if further than a few road widths from every nearby point
		float lost = RoadHalfWidth * 4 / track.GlobalTransform.Basis.Scale.X;
		return Utils.GetClosestOffsetNear(track, charbody3d.GlobalPosition, lastTrackOffset, TRACKSEARCHWINDOW, lost);
	}

	// Driving back along the track for this long counts as going the wrong way
	protected const double WRONGWAYSECONDS = 2;
	// Slower than this (laps per second) counts as stopped, so jitter isn't driving backwards
	protected const float WRONGWAYMINRATE = 0.01f;
	// laps per second along the track, smoothed
	private float progressRate = 0;
	private double wrongWayTime = 0;
	#endregion

	#region car mesh and size related fields
	[Export] protected CsgBox3D csgBox3D = null;
	[Export] protected CharacterBody3D charbody3d = null;
	[Export] protected MeshInstance3D carMesh = null;

	protected float radius = 1;
	#endregion
	#endregion

	#region Properties
	public Vector3 CurrentPosition => charbody3d.Position;
	public Vector3 GlobalPosition => charbody3d.GlobalPosition;
	public int Place => place;
	public int Lap => lap;

	public States Current
	{
		get { return current; }
		set { current = value; }
	}

	public double Speed
	{
		get
		{
			return current switch
			{
				States.Slow => speed * slowMultiplier,
				States.Fast => speed * fastMultiplier,
				_ => speed,
			};
		}
	}

	public States StoredItem
	{
		get { return storedItem; }
		set { storedItem = value; }
	}

	/// <summary>Seconds left on the current item effect (0 in States.Regular)</summary>
	public double EffectTimeRemaining
	{
		get { return effectTimeRemaining; }
	}

	/// <summary>The car's bounding box in world space, for item collisions</summary>
	public Aabb AABB
	{
		get
		{
			return csgBox3D.GlobalTransform * csgBox3D.GetAabb();
		}
	}

	// the kart model's pieces (body, wheels, seat...), found on first use
	private List<MeshInstance3D> parts = null;
	// the kart's cameras. The kart camera's copy of the kart front is made (and remade
	// when AR starts) after the kart is ready, so its pieces are looked up each time
	private List<Camera3D> cameras = null;

	/// <summary>
	/// Whether any piece of the kart (including the kart front drawn in the kart view)
	/// touches the item box as drawn now. Each piece is tested as its own turned box
	/// </summary>
	public bool Touches(VisualInstance3D item)
	{
		Transform3D itemT = item.GlobalTransform;
		Aabb itemBox = item.GetAabb();
		Aabb itemWorld = itemT * itemBox;
		if (parts == null)
		{
			parts = new List<MeshInstance3D>();
			cameras = new List<Camera3D>();
			foreach (Node n in charbody3d.FindChildren("*", "Camera3D", true, false))
				cameras.Add((Camera3D)n);
			foreach (Node n in charbody3d.FindChildren("*", "MeshInstance3D", true, false))
			{
				bool onCamera = false;
				for (Node p = n.GetParent(); p != null && p != charbody3d; p = p.GetParent())
					if (p is Camera3D) { onCamera = true; break; }
				if (!onCamera)
					parts.Add((MeshInstance3D)n);
			}
		}
		foreach (MeshInstance3D part in parts)
			if (PartTouches(part, itemT, itemBox, itemWorld))
				return true;
		foreach (Camera3D cam in cameras)
		{
			if (!IsInstanceValid(cam))
				continue;
			foreach (Node n in cam.FindChildren("*", "MeshInstance3D", true, false))
				if (PartTouches((MeshInstance3D)n, itemT, itemBox, itemWorld))
					return true;
		}
		return false;
	}

	private static bool PartTouches(MeshInstance3D part, Transform3D itemT, Aabb itemBox, Aabb itemWorld)
	{
		if (!IsInstanceValid(part) || !part.IsVisibleInTree())
			return false;
		Transform3D t = part.GlobalTransform;
		Aabb box = part.GetAabb();
		if (!(t * box).Intersects(itemWorld))
			return false;
		return Utils.BoxesOverlap(t, box, itemT, itemBox);
	}

	/// <summary>Bounding circle radius, for checkpoint collisions</summary>
	public float Radius
	{
		get { return radius; }
	}

	/// <summary>Total distance driven along the track, counting every lap. Used for placements</summary>
	public float TrackProgress
	{
		get { return trackProgress; }
	}

	public bool IsWrongWay
	{
		get { return wrongWayTime >= WRONGWAYSECONDS; }
	}

	public bool IsOffTrack
	{
		get
		{
			if (track == null) return false;
			Vector3 closest = Utils.SamplePathGlobal(track, lastTrackOffset);
			Vector2 gap = new Vector2(closest.X - GlobalPosition.X, closest.Z - GlobalPosition.Z);
			return gap.Length() > RoadHalfWidth;
		}
	}

	public bool HasRaceStarted
	{
		get { return raceStarted; }
	}

	public bool FinishedRace
	{
		get { return finishedRace; }
	}
	#endregion

	#region Methods

	public override void _Ready()
	{
		current = States.Regular;
	}

	/// <summary>
	/// Applies gravity, item effects and movement. Children call
	/// base._PhysicsProcess(delta) AFTER handling input
	/// </summary>
	public override void _PhysicsProcess(double delta)
	{
		UpdateTrackProgress(delta);

		if (!charbody3d.IsOnFloor())
		{
			charbody3d.Position -= charbody3d.GetTransform().Basis.Y * (float)(delta * fallAcceleration);
			speed = 0;
		}

		if (current != States.Regular)
		{
			RevertState(delta);
		}

		charbody3d.Position += charbody3d.GetTransform().Basis.Z * (float)(delta * UpdateStateSpeed(current, speed)) * -1;

		charbody3d.MoveAndSlide();
	}

	/// <summary>Places the car at its spawn and sets its track</summary>
	/// <param name="startingPosition">Spawn position</param>
	/// <param name="track">The track's path (null in free play)</param>
	/// <param name="totalCheckpoints">Number of checkpoints on the track</param>
	/// <param name="facingDirection">Direction to face, along the track</param>
	public virtual void Init(Vector3 startingPosition, Path3D track, int totalCheckpoints, Vector3 facingDirection)
	{
		charbody3d.GlobalPosition = startingPosition + new Vector3(0, SPAWNHEIGHT, 0);
		charbody3d.LookAt(charbody3d.GlobalPosition + facingDirection, Vector3.Up);
		this.track = track;
		this.totalCheckpoints = totalCheckpoints;
		// free play has no track: no progress, placements or off-track checks
		if (track == null) return;

		// cars behind the start line count as just behind it, not almost a lap ahead
		float length = track.Curve.GetBakedLength();
		lastTrackOffset = Utils.GetClosestOffset(track, charbody3d.GlobalPosition);
		trackProgress = lastTrackOffset > length / 2 ? lastTrackOffset - length : lastTrackOffset;
	}

	private void UpdateTrackProgress(double delta)
	{
		if (track == null) return;

		float length = track.Curve.GetBakedLength();
		float offset = FindTrackOffset();
		float change = offset - lastTrackOffset;
		// crossing the start line wraps the offset around between the end and 0
		if (change > length / 2) change -= length;
		else if (change < -length / 2) change += length;

		trackProgress += change;
		lastTrackOffset = offset;

		// going backwards adds up; forwards clears it; stopped leaves it
		float rate = (float)(change / delta) / length;
		progressRate = Mathf.Lerp(progressRate, rate, 1 - Mathf.Exp(-(float)delta / 0.3f));
		if (progressRate < -WRONGWAYMINRATE) wrongWayTime += delta;
		else if (progressRate > WRONGWAYMINRATE) wrongWayTime = 0;
	}

	#region methods regarding the car's state
	/// <summary>The speed to move at after item effects and race state (speed itself is unchanged)</summary>
	protected virtual double UpdateStateSpeed(States state, double speed)
	{
		switch (state)
		{
			case States.Fast:
				speed *= fastMultiplier;
				break;
			case States.Slow:
				speed *= slowMultiplier;
				break;
			case States.Inverted:
				speed *= -1;
				break;
		}
		if (finishedRace || !raceStarted) speed *= 0;
		return speed;
	}

	protected void RevertState(double delta)
	{
		effectTimeRemaining -= delta;
		if (effectTimeRemaining <= 0)
		{
			current = States.Regular;
			ClearTimer();
		}
	}

	protected static double GetEffectDuration(States state)
	{
		return state switch
		{
			States.Fast => FASTDURATION,
			States.Slow => SLOWDURATION,
			States.Inverted => INVERTEDDURATION,
			_ => 0,
		};
	}

	public void ClearTimer()
	{
		effectTimeRemaining = 0;
	}
	#endregion

	#region methods regarding the car's checkpoint tracking
	/// <summary>Records a checkpoint this car passed this lap (ignored if c isn't this car)</summary>
	public void AddCheckpoint(Checkpoint chpt, Car c)
	{
		if (c != this || !raceStarted || finishedRace) return;
		if (chpt.Order == passedCheckpoints) passedCheckpoints++;
	}

	public bool CheckCheckpoints()
	{
		return totalCheckpoints > 0 && passedCheckpoints == totalCheckpoints;
	}

	public void ClearCheckpoints(Car c)
	{
		if(c != this) return;
		passedCheckpoints = 0;
	}

	#endregion

	public void IncrementLap(Car c)
	{
		if (c != this) return;
		if (lap + 1 > 3) finishedRace = true;
		else lap++;
	}

	public void PlacementChanged(int i)
	{
		place = i;
	}

	/// <summary>
	/// Applies an item effect, replacing any active one, and starts its timer.
	/// Fast/Slow work through UpdateStateSpeed, so maxSpeed isn't changed
	/// </summary>
	public void ApplyItemEffect(States item)
	{
		if (item == States.Regular)
		{
			return;
		}

		current = item;
		effectTimeRemaining = GetEffectDuration(item);
	}

	/// <summary>Empties the item slot</summary>
	/// <returns>The stored item, or States.Regular if none</returns>
	public States TakeStoredItem()
	{
		States item = storedItem;
		storedItem = States.Regular;
		return item;
	}

	public void StoreItem(States newItem)
	{
		storedItem = newItem;
	}

	#endregion

	public void RaceStarted()
	{
		raceStarted = true;
	}

	/// <summary>
	/// Turns driving off or back on, e.g. while a popup needs the keyboard. Off also
	/// stops the real XRP (see NetworkReceiver._in_gameplay)
	/// </summary>
	public void SetControlsEnabled(bool enabled)
	{
		raceStarted = enabled;
		controlsLocked = !enabled;
	}
}
