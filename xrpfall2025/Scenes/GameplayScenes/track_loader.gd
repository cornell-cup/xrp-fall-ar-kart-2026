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
	if LevelData.level_path in [LevelData.DEFAULT_LEVEL_PATH, LevelData.MOONSIDE_LEVEL_PATH]:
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
	# Moonside keeps its own black road and yellow lines
	if LevelData.level_path != LevelData.MOONSIDE_LEVEL_PATH:
		paint_road()
		paint_edges()
	paint_start_line()
	setup_scenery()

# The scenery around the built-in tracks (Track Builder tracks have none)
const SCENERY_NODES := ["EnvironmentProps", "MoonsideSkyline", "Grass", "WorldEnvironment"]

func setup_scenery():
	if NetworkReceiver.ar_enabled:
		# the video shows the real surroundings instead
		for node_name in SCENERY_NODES:
			var node = $Track.get_node_or_null(node_name)
			if node != null:
				node.free()
		return
	# the track's own ground goes where the race's floor is drawn, and replaces it
	var grass = $Track.get_node_or_null("Grass") as MeshInstance3D
	var floor_mesh = get_node_or_null("../Ground/MeshInstance3D") as MeshInstance3D
	if grass != null and floor_mesh != null:
		grass.global_position.y = floor_mesh.global_position.y
		floor_mesh.visible = false
	# karts bump into the props
	var props = $Track.get_node_or_null("EnvironmentProps")
	if props != null:
		for mesh in props.find_children("*", "MeshInstance3D", true, false):
			if mesh.name != "NeonEdges":
				mesh.create_trimesh_collision()

# A track's neon buildings and props (Demo Track) only show while the player is near. Each
# one under the NeonBuildings node rises out of the ground over RISE_S when the player gets
# to its rise_at_m along the track, and goes at its hide_at_m (more than the lap's length =
# that far into the next lap, for the ones around the finish line)
const RISE_S := 0.5
# Once up, they stay up this far (metres) either side of that, so a kart stopped right
# at the end of it doesn't make them rise over and over
const RISE_MARGIN_M := 0.2

func _process(_delta):
	var buildings = get_node_or_null("Track/NeonBuildings")
	var player = get_node_or_null("../CarManager/Player")
	if buildings == null or player == null:
		return
	var lap = innerPath.curve.get_baked_length()
	for piece in buildings.get_children():
		if not (piece is Node3D):
			continue
		var margin = RISE_MARGIN_M if piece.visible else 0.0
		var from = piece.get_meta("rise_at_m", 0.0) - margin
		var to = piece.get_meta("hide_at_m", lap) + margin
		var show: bool = fposmod(player.TrackOffset - from, lap) <= to - from
		if show == piece.visible:
			continue
		piece.visible = show
		if show:
			piece.scale.y = 0.01
			piece.create_tween().tween_property(piece, "scale:y", 1.0, RISE_S) \
				.set_trans(Tween.TRANS_CUBIC).set_ease(Tween.EASE_OUT)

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

# The white lines along the road's edges (not drawn in AR mode, see AR_KEPT_NODES):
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

# The start / finish line: a checkered strip across the road between its edge lines,
# START_SQUARES squares wide and START_ROWS deep. Set here so every saved track gets it
const START_SQUARES := 12
const START_ROWS := 3
const START_DARK := Color(0.086, 0.11, 0.157)
const START_SHADER := "shader_type spatial;
render_mode unshaded;
uniform vec4 dark : source_color;
uniform float square;   // metres
uniform vec2 corner;    // the strip's corner, so squares start at its edges
varying vec2 pos;

void vertex() {
	pos = VERTEX.xz;
}

void fragment() {
	// blends the squares together far away instead of shimmering
	vec2 p = (pos - corner) / square;
	vec2 w = fwidth(p) + 0.0001;
	vec2 i = 2.0 * (abs(fract((p - 0.5 * w) * 0.5) - 0.5) - abs(fract((p + 0.5 * w) * 0.5) - 0.5)) / w;
	ALBEDO = mix(vec3(1.0), dark.rgb, 0.5 - 0.5 * i.x * i.y);
}
"

func paint_start_line():
	var line = $Track.get_node_or_null("StartLine") as CSGBox3D
	var road = $Track.get_node_or_null("CSGPolygon3D") as CSGPolygon3D
	if line == null or road == null:
		return
	var top = 0.0
	for p in road.polygon:
		top = maxf(top, p.y)
	var width = 2.0 * (roadHalfWidth / scale - EDGE_WIDTH_M)
	var square = width / START_SQUARES
	line.size = Vector3(width, EDGE_RAISE_M, square * START_ROWS)
	# across the way the track sets off
	var start = innerPath.curve.sample_baked(0.0)
	var ahead = innerPath.curve.sample_baked(0.05) - start
	line.position = Vector3(start.x, start.y + top + EDGE_RAISE_M / 2.0, start.z)
	line.rotation = Vector3(0, atan2(-ahead.x, -ahead.z), 0)
	var mat = ShaderMaterial.new()
	mat.shader = Shader.new()
	mat.shader.code = START_SHADER
	mat.set_shader_parameter("dark", START_DARK)
	mat.set_shader_parameter("square", square)
	mat.set_shader_parameter("corner", -Vector2(line.size.x, line.size.z) / 2.0)
	line.material = mat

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
	# neon buildings can stand further out, so the floor reaches under them too
	var buildings = $Track.get_node_or_null("NeonBuildings")
	var margin = buildings.get_meta("floor_margin_m", FLOOR_MARGIN_M) if buildings != null else FLOOR_MARGIN_M
	var grow = roadHalfWidth + margin * scale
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
