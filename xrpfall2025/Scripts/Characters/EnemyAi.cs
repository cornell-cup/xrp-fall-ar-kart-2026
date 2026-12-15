using Godot;
using Vector3 = Godot.Vector3;

public enum Difficulty
{
	Easy,
	Medium,
	Hard
};

public partial class EnemyAi : Car
{
	// how far ahead along the road (world units) the AI aims. Tuned on real_track.tscn
	// to stay inside the 0.44 m lane in turns (longer cuts corners)
	[Export] private float lookAhead = 12;
	// fraction of the angle to the look-ahead point turned each physics frame
	[Export] private float steeringGain = 0.2f;
	// how far right (negative = left) of the road's middle this car drives, in world units.
	// Each AI keeps its starting side, so AI karts don't drive through each other
	private float laneOffset = 0;
	// furthest a lane can be from the road's middle, as a fraction of a kart's width
	private const float MAXLANEOFFSET = 0.7f;
	// enemy speed as a fraction of its difficulty's speed (1 = full speed)
	private const double SPEEDSCALE = 0.8;

	[Export] private bool useItems = true;
	// seconds until it uses its stored item; negative when holding none
	private double itemHoldTime = -1;

	public void Init(Vector3 startingPosition, Path3D track, int totalCheckpoints, Vector3 facingDirection, Difficulty difficulty = Difficulty.Medium)
	{
		base.Init(startingPosition, track, totalCheckpoints, facingDirection);
		laneOffset = GetStartingLaneOffset();
		SetSpeed(difficulty);
	}

	public override void _PhysicsProcess(double delta)
	{
		// before the start, only gravity runs (UpdateStateSpeed zeroes speed)
		if (!raceStarted)
		{
			base._PhysicsProcess(delta);
			return;
		}

		HandleStoredItem(delta);
		NormalDriving(delta);
		base._PhysicsProcess(delta);
	}

	private void NormalDriving(double delta)
	{
		Vector3 targetVector = GetLookAheadPoint() - GlobalPosition;
		targetVector.Y = 0;
		// from the kart's forward (-Z) axis: 0 when facing the target, positive to the left
		Vector3 forward = -charbody3d.GlobalTransform.Basis.Z;
		forward.Y = 0;
		float angle = forward.SignedAngleTo(targetVector, Vector3.Up);
		rotationIncrement = angle * steeringGain;
		rotationIncrement = Mathf.Clamp(rotationIncrement, -1, 1);
		if (current == States.Inverted)
		{
			rotationIncrement += Mathf.Sin(Time.GetTicksMsec() * 0.008f) * 0.04f;
		}

		charbody3d.RotateObjectLocal(
			new Vector3(0, 1, 0), 
			(float)rotationIncrement
		);

		if (speed < maxSpeed ) 
		{
			speed += acceleration * delta;
		}
	}

	private Vector3 GetLookAheadPoint()
	{
		// curve units are scaled in the world. TrackOffset, so a crossing doesn't pick the other road
		float ahead = TrackOffset + lookAhead / track.GlobalTransform.Basis.Scale.X;
		return Utils.SamplePathGlobal(track, ahead) + GetTrackRight(ahead) * laneOffset;
	}

	private Vector3 GetTrackRight(float offset)
	{
		Vector3 here = Utils.SamplePathGlobal(track, offset);
		Vector3 further = Utils.SamplePathGlobal(track, offset + 1 / track.GlobalTransform.Basis.Scale.X);
		Vector3 forward = further - here;
		forward.Y = 0;
		return forward.Normalized().Cross(Vector3.Up);
	}

	/// <summary>How far right of the road's middle this car spawned, limited to MAXLANEOFFSET</summary>
	private float GetStartingLaneOffset()
	{
		float offset = Utils.GetClosestOffset(track, GlobalPosition);
		Vector3 fromMiddle = GlobalPosition - Utils.SamplePathGlobal(track, offset);
		// the collision box is ready right away, unlike AABB's CSG box
		float kartWidth = (charbody3d.GetNode<CollisionShape3D>("CollisionShape3D").Shape as BoxShape3D)?.Size.X ?? 0;
		float maxOffset = Mathf.Min(kartWidth * MAXLANEOFFSET, Mathf.Max(0, RoadHalfWidth - kartWidth / 2 - 1));
		return Mathf.Clamp(fromMiddle.Dot(GetTrackRight(offset)), -maxOffset, maxOffset);
	}

	private void SetSpeed(Difficulty difficulty)
	{
		switch (difficulty)
		{
			case Difficulty.Easy:
			maxSpeed = 10;
			break;

			case Difficulty.Medium:
			maxSpeed = 20;
			break;

			case Difficulty.Hard:
			maxSpeed = 30;
			break;
		}
		maxSpeed *= SPEEDSCALE;
	}

	private void HandleStoredItem(double delta)
	{
		if (!useItems || finishedRace || storedItem == States.Regular)
		{
			itemHoldTime = -1;
			return;
		}

		if (itemHoldTime < 0) itemHoldTime = GD.RandRange(2.0, 6.0);

		itemHoldTime -= delta;
		if (itemHoldTime <= 0)
		{
			itemHoldTime = -1;
			(GetParent() as CarManager)?.UseItem(this);
		}
	}

	/// <summary>Inverted makes AI cars swerve (see NormalDriving) rather than reverse</summary>
	protected override double UpdateStateSpeed(States state, double speed)
	{
		if (state == States.Inverted) state = States.Regular;
		return base.UpdateStateSpeed(state, speed);
	}
}
