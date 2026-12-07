extends Node

@export var checkpoints: Array[Vector3]
@export var innerPath: Path3D
@export var startingPoint: Vector3
# half the road's width in world units, read from the track's road polygon
@export var roadHalfWidth: float

@export var filePath: String

# adjustable in order to make sure tracking and placements are accurate.
# Tracks built in metres (like real_track.tscn) make this the world units per metre
@export var scale: float

func Init():
	var json := LevelData.level_path.get_basename() + ".json" # user://tracks/Heart.tscn -> .json
	var tag_map = null # no tags: a custom track without a tag map
	if LevelData.level_path == LevelData.DEFAULT_LEVEL_PATH:
		tag_map = "default" # the original track's tags
	elif FileAccess.file_exists(json):
		tag_map = ProjectSettings.globalize_path(json)
	NetworkReceiver.send_fusion_start(tag_map)

	var scene = load(LevelData.level_path).instantiate()
	add_child(scene)
	print(get_children())
	$Track.scale *= scale
	innerPath = $"Track/Final Path"
	startingPoint = innerPath.curve.get_point_position(0)
	roadHalfWidth = get_road_half_width()
	generate_checkpoints()
	fit_ground()
	paint_road()
	paint_edges()

# The road in the Track Builder's colour (tracks saved before it changed still
# have the old grey in their files)
const ROAD_COLOR := Color(0.165, 0.196, 0.259)

func paint_road():
	var road = $Track.get_node_or_null("CSGPolygon3D") as CSGPolygon3D
	if road == null or not (road.material is StandardMaterial3D):
		return
	var mat = road.material.duplicate() as StandardMaterial3D
	mat.albedo_color = ROAD_COLOR
	road.material = mat

# The white lines along the road's edges (the outline over the video in AR mode):
# how wide they are and how far they stand above the road, in metres. Set here so
# every saved track gets them. Plain white whatever the light, so they stay bright
const EDGE_WIDTH_M := 0.015
const EDGE_RAISE_M := 0.001

func paint_edges():
	var road = $Track.get_node_or_null("CSGPolygon3D") as CSGPolygon3D
	if road == null:
		return
	var half = 0.0
	var top = 0.0
	for p in road.polygon:
		half = maxf(half, absf(p.x))
		top = maxf(top, p.y)
	var white = StandardMaterial3D.new()
	white.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	white.albedo_color = Color.WHITE
	for edge in [["InnerEdge", -half, -half + EDGE_WIDTH_M], ["OuterEdge", half - EDGE_WIDTH_M, half]]:
		var line = $Track.get_node_or_null(edge[0]) as CSGPolygon3D
		if line == null:
			continue
		line.polygon = PackedVector2Array([
			Vector2(edge[1], top), Vector2(edge[1], top + EDGE_RAISE_M),
			Vector2(edge[2], top + EDGE_RAISE_M), Vector2(edge[2], top)])
		line.material = white

# The race scene's floor (its Ground node) sized to the track: the track's outline
# plus FLOOR_MARGIN_M on every side. What the karts stand on reaches
# FLOOR_COLLISION_EXTRA_M further, so a kart (or the real XRP's position) that
# strays off the edge doesn't fall
const FLOOR_MARGIN_M := 0.5
const FLOOR_COLLISION_EXTRA_M := 4.0

func fit_ground():
	var ground = get_parent().get_node_or_null("Ground")
	if ground == null:
		return
	var mesh_node = ground.get_node_or_null("MeshInstance3D") as MeshInstance3D
	var shape_node = ground.get_node_or_null("CollisionShape3D") as CollisionShape3D
	var lo = Vector2.INF
	var hi = - Vector2.INF
	for p in innerPath.curve.get_baked_points():
		var g = innerPath.to_global(p)
		lo = Vector2(minf(lo.x, g.x), minf(lo.y, g.z))
		hi = Vector2(maxf(hi.x, g.x), maxf(hi.y, g.z))
	if lo == Vector2.INF:
		return
	var grow = roadHalfWidth + FLOOR_MARGIN_M * scale
	lo -= Vector2.ONE * grow
	hi += Vector2.ONE * grow
	var centre = (lo + hi) / 2.0
	if mesh_node != null and mesh_node.mesh is PlaneMesh:
		var plane = mesh_node.mesh.duplicate() as PlaneMesh
		plane.size = hi - lo
		mesh_node.mesh = plane
		mesh_node.position = Vector3(centre.x, mesh_node.position.y, centre.y)
	if shape_node != null and shape_node.shape is BoxShape3D:
		var box = shape_node.shape.duplicate() as BoxShape3D
		var extra = FLOOR_COLLISION_EXTRA_M * scale * 2.0
		box.size = Vector3(hi.x - lo.x + extra, box.size.y, hi.y - lo.y + extra)
		shape_node.shape = box
		shape_node.position = Vector3(centre.x, shape_node.position.y, centre.y)

# all pieces are (currently) only 3 points long, so taking every other point
# gives us the joints between them
func generate_checkpoints():
	var c = innerPath.curve
	for i in c.point_count:
		if i % 2 == 0:
			checkpoints.append(c.get_point_position(i) * scale)
	print(checkpoints)

# the road is the CSGPolygon3D swept along the track's path; its cross-section is the road width
func get_road_half_width() -> float:
	var road = $Track.get_node_or_null("CSGPolygon3D") as CSGPolygon3D
	if road == null:
		return 10.0
	var half = 0.0
	for p in road.polygon:
		half = max(half, abs(p.x))
	return half * scale

func request_track() -> void:
	var fileDialog = $FileDialog
	fileDialog.popup_centered_clamped()
	
	var path = await fileDialog.file_selected
	print("finished await1")
	if !path.ends_with(".tscn"):
		pass # deal with later
	
	filePath = path
