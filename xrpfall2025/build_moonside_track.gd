@tool
extends EditorScript

const BASE_SCENE_PATH := "res://real_track_design.tscn"
const OUTPUT_SCENE_PATH := "res://real_track_moonside.tscn"

const BLACK_COLOR := Color("#030306")
const BG_COLOR := Color("#020204")
const AMBIENT_COLOR := Color("#050508")

const COLOR_MAGENTA := Color("#FF0077")
const COLOR_PURPLE := Color("#9D00FF")
const COLOR_YELLOW := Color("#FFEE00")
const COLOR_GREEN := Color("#00FF66")
const COLOR_CYAN := Color("#00E5FF")

const EDGE_CREASE_DOT_THRESHOLD := 0.98
const POSITION_QUANTIZE_SCALE := 10000.0

# Skyline & cyan grid floor placement in track-meter coordinates (1.0 = 50.0 world units in main.tscn).
# Y = 0.0094 sits cleanly above main.tscn's Ground (0.45 / 50 = 0.009) and below the road top (0.01).
const SKYLINE_CENTER := Vector3(0.5, 0.0, 0.25)
const SKYLINE_FLOOR_Y := 0.0094
const SKYLINE_SEED := 19940827
const GRID_HALF_EXTENT := 7.5
const GRID_SPACING := 0.5
const GRID_LINE_HALF_WIDTH := 0.0055


func _run() -> void:
	var base_scene := load(BASE_SCENE_PATH) as PackedScene
	if base_scene == null:
		push_error("Could not load base scene: %s" % BASE_SCENE_PATH)
		return

	var root := base_scene.instantiate()
	if root == null:
		push_error("Could not instantiate base scene: %s" % BASE_SCENE_PATH)
		return

	var black_mat := _make_black_material()
	var track_yellow_mat := _make_neon_material(COLOR_YELLOW, 1.85, 0)

	_apply_track_materials(root, black_mat, track_yellow_mat)
	_configure_world_environment(root)
	_process_environment_props(root, black_mat)
	_build_moonside_skyline(root, black_mat)

	var packed_out := PackedScene.new()
	var pack_err := packed_out.pack(root)
	if pack_err != OK:
		push_error("Failed to pack Moonside scene: %s" % error_string(pack_err))
		root.free()
		return

	var save_err := ResourceSaver.save(packed_out, OUTPUT_SCENE_PATH)
	root.free()
	if save_err != OK:
		push_error("Failed to save Moonside scene to %s: %s" % [OUTPUT_SCENE_PATH, error_string(save_err)])
		return

	print("Moonside track generated successfully at %s" % OUTPUT_SCENE_PATH)


func _make_black_material() -> StandardMaterial3D:
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = BLACK_COLOR
	return mat


func _make_neon_material(color: Color, energy: float, render_priority: int) -> StandardMaterial3D:
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	# Drive HDR luminance above 1.0 in unshaded albedo while also setting emission fields.
	mat.albedo_color = Color(color.r * energy, color.g * energy, color.b * energy, 1.0)
	mat.emission_enabled = true
	mat.emission = color
	mat.emission_energy_multiplier = energy
	mat.no_depth_test = false
	mat.render_priority = render_priority
	return mat


func _apply_track_materials(root: Node, black_mat: StandardMaterial3D, yellow_mat: StandardMaterial3D) -> void:
	var road := root.get_node_or_null("CSGPolygon3D") as CSGPolygon3D
	if road != null:
		road.material = black_mat

	var grass := root.get_node_or_null("Grass") as MeshInstance3D
	if grass != null:
		grass.material_override = black_mat

	for edge_name in ["InnerEdge", "OuterEdge"]:
		var edge := root.get_node_or_null(edge_name) as CSGPolygon3D
		if edge != null:
			edge.material = yellow_mat

	var start_line := root.get_node_or_null("StartLine") as CSGBox3D
	if start_line != null:
		start_line.material = yellow_mat


func _configure_world_environment(root: Node) -> void:
	var we := root.get_node_or_null("WorldEnvironment") as WorldEnvironment
	if we == null:
		we = WorldEnvironment.new()
		we.name = "WorldEnvironment"
		root.add_child(we)
		we.owner = root

	var env := Environment.new()
	env.background_mode = Environment.BG_COLOR
	env.background_color = BG_COLOR
	env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.ambient_light_color = AMBIENT_COLOR
	env.glow_enabled = true
	env.glow_intensity = 0.75
	env.glow_strength = 0.95
	env.glow_bloom = 0.12
	env.glow_hdr_threshold = 0.95
	env.glow_blend_mode = Environment.GLOW_BLEND_MODE_SCREEN
	we.environment = env


func _process_environment_props(root: Node, black_mat: StandardMaterial3D) -> void:
	var props := root.get_node_or_null("EnvironmentProps")
	if props == null:
		return

	# Ensure instanced .glb children save material_override changes when packed.
	for child in props.get_children():
		if not child.scene_file_path.is_empty():
			root.set_editable_instance(child, true)

	var neon_materials := {
		"magenta": _make_neon_material(COLOR_MAGENTA, 1.65, 1),
		"purple": _make_neon_material(COLOR_PURPLE, 1.95, 1),
		"yellow": _make_neon_material(COLOR_YELLOW, 1.75, 1),
		"yellow_fill": _make_neon_material(COLOR_YELLOW, 1.55, 0),
		"green": _make_neon_material(COLOR_GREEN, 1.95, 1),
	}
	var edge_mesh_cache: Dictionary = {}

	# Snapshot the MeshInstance3D list before adding NeonEdges children.
	var mesh_nodes := props.find_children("*", "MeshInstance3D", true, false)
	for node in mesh_nodes:
		var mesh_inst := node as MeshInstance3D
		if mesh_inst == null or mesh_inst.name == "NeonEdges" or mesh_inst.mesh == null:
			continue

		var prop_kind := _classify_prop_kind(mesh_inst, props)
		if prop_kind == "barrier":
			# Fill barricades with solid neon yellow so they stand out on turns.
			mesh_inst.material_override = neon_materials["yellow_fill"]
		else:
			mesh_inst.material_override = black_mat

		var half_width := _get_edge_tube_half_width(prop_kind)
		var cache_key := "%s|%.4f" % [str(mesh_inst.mesh.get_rid().get_id()), half_width]

		var edge_mesh: ArrayMesh
		if edge_mesh_cache.has(cache_key):
			edge_mesh = edge_mesh_cache[cache_key]
		else:
			edge_mesh = _build_crease_edge_mesh(mesh_inst.mesh, half_width)
			edge_mesh_cache[cache_key] = edge_mesh

		if edge_mesh == null:
			continue

		var existing_edges := mesh_inst.get_node_or_null("NeonEdges") as MeshInstance3D
		if existing_edges != null:
			existing_edges.free()

		var color_key := _color_key_for_kind(prop_kind)
		var edges_inst := MeshInstance3D.new()
		edges_inst.name = "NeonEdges"
		edges_inst.mesh = edge_mesh
		edges_inst.material_override = neon_materials[color_key]
		edges_inst.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		mesh_inst.add_child(edges_inst)
		edges_inst.owner = root


func _classify_prop_kind(mesh_inst: Node, props_root: Node) -> String:
	var tokens: Array[String] = []
	var cur: Node = mesh_inst
	while cur != null and cur != props_root:
		tokens.append(cur.name.to_lower())
		if not cur.scene_file_path.is_empty():
			tokens.append(cur.scene_file_path.get_file().get_basename().to_lower())
		cur = cur.get_parent()

	for t in tokens:
		if t.contains("grandstand"):
			return "grandstand"
	for t in tokens:
		if t.contains("pits") or t.contains("tent"):
			return "purple_struct"
	for t in tokens:
		if t.contains("tree"):
			return "tree"
	for t in tokens:
		if t.contains("barrier"):
			return "barrier"
	for t in tokens:
		if t.contains("flag"):
			return "flag"
	return "gate"


func _color_key_for_kind(prop_kind: String) -> String:
	match prop_kind:
		"grandstand":
			return "magenta"
		"purple_struct":
			return "purple"
		"tree":
			return "green"
		_:
			return "yellow"


func _get_edge_tube_half_width(prop_kind: String) -> float:
	match prop_kind:
		"tree":
			# Thicker 3D edge tubes on trees so their silhouette and facets pop clearly at a distance.
			return 0.0085
		"grandstand":
			return 0.0045
		"purple_struct":
			return 0.0065
		"flag":
			return 0.0025
		"barrier":
			return 0.0045
		_:
			return 0.0065


func _build_crease_edge_mesh(src_mesh: Mesh, half_width: float) -> ArrayMesh:
	var tri_verts := PackedVector3Array()

	for surf_idx in src_mesh.get_surface_count():
		if src_mesh.surface_get_primitive_type(surf_idx) != Mesh.PRIMITIVE_TRIANGLES:
			continue
		var arrays := src_mesh.surface_get_arrays(surf_idx)
		if arrays.is_empty():
			continue
		var raw_verts = arrays[Mesh.ARRAY_VERTEX]
		if not (raw_verts is PackedVector3Array):
			continue
		var verts: PackedVector3Array = raw_verts
		if verts.is_empty():
			continue
		var raw_indices = arrays[Mesh.ARRAY_INDEX]
		var indices: PackedInt32Array = raw_indices if raw_indices is PackedInt32Array else PackedInt32Array()
		var tri_count := (verts.size() / 3) if indices.is_empty() else (indices.size() / 3)

		var edge_map: Dictionary = {}
		for t in tri_count:
			var base := t * 3
			var i0 := base if indices.is_empty() else indices[base]
			var i1 := base + 1 if indices.is_empty() else indices[base + 1]
			var i2 := base + 2 if indices.is_empty() else indices[base + 2]

			var v0 := verts[i0]
			var v1 := verts[i1]
			var v2 := verts[i2]
			var face_n := (v1 - v0).cross(v2 - v0)
			var len_sq := face_n.length_squared()
			if len_sq < 1e-12:
				continue
			face_n /= sqrt(len_sq)

			_record_edge(edge_map, v0, v1, face_n)
			_record_edge(edge_map, v1, v2, face_n)
			_record_edge(edge_map, v2, v0, face_n)

		for edge_data in edge_map.values():
			var normals: Array = edge_data["normals"]
			var is_crease := normals.size() == 1
			if not is_crease:
				for a in normals.size():
					for b in range(a + 1, normals.size()):
						if (normals[a] as Vector3).dot(normals[b] as Vector3) < EDGE_CREASE_DOT_THRESHOLD:
							is_crease = true
							break
					if is_crease:
						break
			if not is_crease:
				continue

			var avg_n := Vector3.ZERO
			for n in normals:
				avg_n += n as Vector3
			if avg_n.length_squared() > 1e-8:
				avg_n = avg_n.normalized()
			else:
				avg_n = normals[0] as Vector3

			_append_edge_tube(
				tri_verts,
				edge_data["p0"] as Vector3,
				edge_data["p1"] as Vector3,
				avg_n,
				half_width
			)

	if tri_verts.is_empty():
		return null

	var out_mesh := ArrayMesh.new()
	var out_arrays := []
	out_arrays.resize(Mesh.ARRAY_MAX)
	out_arrays[Mesh.ARRAY_VERTEX] = tri_verts
	out_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, out_arrays)
	return out_mesh


func _append_edge_tube(verts: PackedVector3Array, p0: Vector3, p1: Vector3, outward_n: Vector3, w: float) -> void:
	var delta := p1 - p0
	var seg_len := delta.length()
	if seg_len < 1e-6:
		return
	var dir := delta / seg_len

	var up := outward_n - dir * outward_n.dot(dir)
	if up.length_squared() < 1e-6:
		var fallback := Vector3.UP if absf(dir.dot(Vector3.UP)) < 0.9 else Vector3.RIGHT
		up = dir.cross(fallback)
	up = up.normalized()
	var side := dir.cross(up).normalized()

	var ext := dir * (w * 0.45)
	var a := p0 - ext
	var b := p1 + ext

	var o_bl := -side * w - up * (w * 0.15)
	var o_br := side * w - up * (w * 0.15)
	var o_tl := -side * w + up * (w * 1.35)
	var o_tr := side * w + up * (w * 1.35)

	var a_bl := a + o_bl
	var a_br := a + o_br
	var a_tl := a + o_tl
	var a_tr := a + o_tr

	var b_bl := b + o_bl
	var b_br := b + o_br
	var b_tl := b + o_tl
	var b_tr := b + o_tr

	_append_quad(verts, a_tl, b_tl, b_tr, a_tr)
	_append_quad(verts, a_bl, b_bl, b_tl, a_tl)
	_append_quad(verts, a_tr, b_tr, b_br, a_br)
	_append_quad(verts, a_br, b_br, b_bl, a_bl)


func _append_quad(verts: PackedVector3Array, v0: Vector3, v1: Vector3, v2: Vector3, v3: Vector3) -> void:
	verts.append(v0)
	verts.append(v1)
	verts.append(v2)
	verts.append(v0)
	verts.append(v2)
	verts.append(v3)


func _record_edge(edge_map: Dictionary, a: Vector3, b: Vector3, face_normal: Vector3) -> void:
	var qa := _quantize(a)
	var qb := _quantize(b)
	if qa == qb:
		return

	var p0 := a
	var p1 := b
	var k0 := qa
	var k1 := qb
	if _vec3i_less(qb, qa):
		p0 = b
		p1 = a
		k0 = qb
		k1 = qa

	var key := "%d,%d,%d|%d,%d,%d" % [k0.x, k0.y, k0.z, k1.x, k1.y, k1.z]
	if edge_map.has(key):
		(edge_map[key]["normals"] as Array).append(face_normal)
	else:
		edge_map[key] = {
			"p0": p0,
			"p1": p1,
			"normals": [face_normal],
		}


func _quantize(v: Vector3) -> Vector3i:
	return Vector3i(
		roundi(v.x * POSITION_QUANTIZE_SCALE),
		roundi(v.y * POSITION_QUANTIZE_SCALE),
		roundi(v.z * POSITION_QUANTIZE_SCALE)
	)


func _vec3i_less(a: Vector3i, b: Vector3i) -> bool:
	if a.x != b.x:
		return a.x < b.x
	if a.y != b.y:
		return a.y < b.y
	return a.z < b.z


func _build_moonside_skyline(root: Node, black_mat: StandardMaterial3D) -> void:
	var existing := root.get_node_or_null("MoonsideSkyline")
	if existing != null:
		existing.free()

	var skyline := Node3D.new()
	skyline.name = "MoonsideSkyline"
	root.add_child(skyline)
	skyline.owner = root

	# 1. Cyan neon grid floor across the outer perimeter (occluded beneath the solid black road)
	var grid_mat := _make_neon_material(COLOR_CYAN, 1.25, 0)
	var grid_mesh := _build_cyan_grid_mesh()
	var grid_inst := MeshInstance3D.new()
	grid_inst.name = "CyanGridFloor"
	grid_inst.mesh = grid_mesh
	grid_inst.material_override = grid_mat
	grid_inst.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	skyline.add_child(grid_inst)
	grid_inst.owner = root

	# 2. Procedurally generate two concentric rings of Moonside neon wireframe skyscrapers
	var occluder_mat := black_mat.duplicate() as StandardMaterial3D
	occluder_mat.cull_mode = BaseMaterial3D.CULL_DISABLED

	var palette_mats := {
		"Cyan": _make_neon_material(COLOR_CYAN, 1.65, 1),
		"Magenta": _make_neon_material(COLOR_MAGENTA, 1.6, 1),
		"Purple": _make_neon_material(COLOR_PURPLE, 1.85, 1),
		"Yellow": _make_neon_material(COLOR_YELLOW, 1.6, 1),
		"Green": _make_neon_material(COLOR_GREEN, 1.65, 1),
	}
	var color_cycle := ["Cyan", "Magenta", "Purple", "Cyan", "Yellow", "Magenta", "Purple", "Green"]

	var occluder_verts := PackedVector3Array()
	var wire_buckets := {
		"Cyan": PackedVector3Array(),
		"Magenta": PackedVector3Array(),
		"Purple": PackedVector3Array(),
		"Yellow": PackedVector3Array(),
		"Green": PackedVector3Array(),
	}

	var rng := RandomNumberGenerator.new()
	rng.seed = SKYLINE_SEED

	# Inner ring: 24 mid-rise & tall towers outside all EnvironmentProps (clear of pitsOfficeCorner & outer trees)
	_generate_skyline_ring(rng, 24, 2.75, 3.25, 0.45, 0.95, 3.0, 0.42, 0.82, color_cycle, occluder_verts, wire_buckets, 0.0)
	# Outer ring: 28 towering hero skyscrapers behind the inner ring for layered skyline silhouettes
	_generate_skyline_ring(rng, 28, 4.35, 4.85, 0.75, 2.1, 5.1, 0.58, 1.15, color_cycle, occluder_verts, wire_buckets, PI / 28.0)

	var occ_mesh := _array_mesh_from_triangles(occluder_verts)
	if occ_mesh != null:
		var occ_inst := MeshInstance3D.new()
		occ_inst.name = "SkylineOccluders"
		occ_inst.mesh = occ_mesh
		occ_inst.material_override = occluder_mat
		occ_inst.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		skyline.add_child(occ_inst)
		occ_inst.owner = root

	for color_name in wire_buckets.keys():
		var wire_mesh := _array_mesh_from_triangles(wire_buckets[color_name] as PackedVector3Array)
		if wire_mesh == null:
			continue
		var wire_inst := MeshInstance3D.new()
		wire_inst.name = "SkylineWire_%s" % color_name
		wire_inst.mesh = wire_mesh
		wire_inst.material_override = palette_mats[color_name]
		wire_inst.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		skyline.add_child(wire_inst)
		wire_inst.owner = root


func _build_cyan_grid_mesh() -> ArrayMesh:
	var verts := PackedVector3Array()
	var cx := SKYLINE_CENTER.x
	var cz := SKYLINE_CENTER.z
	var min_x := cx - GRID_HALF_EXTENT
	var max_x := cx + GRID_HALF_EXTENT
	var min_z := cz - GRID_HALF_EXTENT
	var max_z := cz + GRID_HALF_EXTENT
	var y := SKYLINE_FLOOR_Y
	var hw := GRID_LINE_HALF_WIDTH

	var steps := int(round((GRID_HALF_EXTENT * 2.0) / GRID_SPACING))
	for i in range(steps + 1):
		var offset := -GRID_HALF_EXTENT + float(i) * GRID_SPACING

		# Line parallel to Z axis at x = cx + offset
		var lx := cx + offset
		_append_quad(
			verts,
			Vector3(lx - hw, y, min_z),
			Vector3(lx + hw, y, min_z),
			Vector3(lx + hw, y, max_z),
			Vector3(lx - hw, y, max_z)
		)

		# Line parallel to X axis at z = cz + offset
		var lz := cz + offset
		_append_quad(
			verts,
			Vector3(min_x, y, lz - hw),
			Vector3(max_x, y, lz - hw),
			Vector3(max_x, y, lz + hw),
			Vector3(min_x, y, lz + hw)
		)

	return _array_mesh_from_triangles(verts)


func _generate_skyline_ring(
	rng: RandomNumberGenerator,
	count: int,
	rx: float,
	rz: float,
	radial_jitter: float,
	min_h: float,
	max_h: float,
	min_w: float,
	max_w: float,
	color_cycle: Array,
	occluder_verts: PackedVector3Array,
	wire_buckets: Dictionary,
	angle_offset: float
) -> void:
	for i in count:
		var base_angle := angle_offset + (TAU * float(i) / float(count))
		var angle := base_angle + rng.randf_range(-0.04, 0.04)
		var r_jit := rng.randf_range(0.0, radial_jitter)
		var bx := SKYLINE_CENTER.x + (rx + r_jit) * cos(angle)
		var bz := SKYLINE_CENTER.z + (rz + r_jit) * sin(angle)

		var bw := rng.randf_range(min_w, max_w)
		var bd := rng.randf_range(min_w, max_w)
		var bh := rng.randf_range(min_h, max_h)

		var color_name: String = color_cycle[(i + rng.randi_range(0, 2)) % color_cycle.size()]
		var wire_verts: PackedVector3Array = wire_buckets[color_name]

		# Main tower body
		var base_center := Vector3(bx, SKYLINE_FLOOR_Y, bz)
		_append_building_box(occluder_verts, wire_verts, base_center, Vector3(bw, bh, bd), 0.012, rng.randi_range(0, 2))

		# Optional stepped upper penthouse tier (~55% of towers)
		var roof_y := SKYLINE_FLOOR_Y + bh
		if rng.randf() < 0.55:
			var tw := bw * rng.randf_range(0.5, 0.72)
			var td := bd * rng.randf_range(0.5, 0.72)
			var th := bh * rng.randf_range(0.18, 0.34)
			_append_building_box(occluder_verts, wire_verts, Vector3(bx, roof_y, bz), Vector3(tw, th, td), 0.010, 0)
			roof_y += th

		# Optional glowing rooftop spire (~35% of towers)
		if rng.randf() < 0.35:
			var spire_h := rng.randf_range(0.35, 0.95)
			_append_edge_tube(
				wire_verts,
				Vector3(bx, roof_y, bz),
				Vector3(bx, roof_y + spire_h, bz),
				Vector3(1.0, 0.0, 0.0),
				0.0085
			)

		wire_buckets[color_name] = wire_verts


func _append_building_box(
	occluder_verts: PackedVector3Array,
	wire_verts: PackedVector3Array,
	base_center: Vector3,
	size: Vector3,
	edge_half_w: float,
	facade_style: int
) -> void:
	var hx := size.x * 0.5
	var hz := size.z * 0.5
	var y0 := base_center.y
	var y1 := base_center.y + size.y
	var cx := base_center.x
	var cz := base_center.z

	var b00 := Vector3(cx - hx, y0, cz - hz)
	var b10 := Vector3(cx + hx, y0, cz - hz)
	var b11 := Vector3(cx + hx, y0, cz + hz)
	var b01 := Vector3(cx - hx, y0, cz + hz)

	var t00 := Vector3(cx - hx, y1, cz - hz)
	var t10 := Vector3(cx + hx, y1, cz - hz)
	var t11 := Vector3(cx + hx, y1, cz + hz)
	var t01 := Vector3(cx - hx, y1, cz + hz)

	# Solid pitch-black occluder walls + roof
	_append_quad(occluder_verts, b00, b10, t10, t00) # North (-Z)
	_append_quad(occluder_verts, b11, b01, t01, t11) # South (+Z)
	_append_quad(occluder_verts, b01, b00, t00, t01) # West (-X)
	_append_quad(occluder_verts, b10, b11, t11, t10) # East (+X)
	_append_quad(occluder_verts, t00, t10, t11, t01) # Top (+Y)

	# 4 vertical corner edges
	_append_edge_tube(wire_verts, b00, t00, Vector3(-1, 0, -1).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, b10, t10, Vector3(1, 0, -1).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, b11, t11, Vector3(1, 0, 1).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, b01, t01, Vector3(-1, 0, 1).normalized(), edge_half_w)

	# 4 roof edges
	_append_edge_tube(wire_verts, t00, t10, Vector3(0, 1, -1).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, t10, t11, Vector3(1, 1, 0).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, t11, t01, Vector3(0, 1, 1).normalized(), edge_half_w)
	_append_edge_tube(wire_verts, t01, t00, Vector3(-1, 1, 0).normalized(), edge_half_w)

	# 4 base perimeter edges
	_append_edge_tube(wire_verts, b00, b10, Vector3(0, 0, -1), edge_half_w * 0.85)
	_append_edge_tube(wire_verts, b10, b11, Vector3(1, 0, 0), edge_half_w * 0.85)
	_append_edge_tube(wire_verts, b11, b01, Vector3(0, 0, 1), edge_half_w * 0.85)
	_append_edge_tube(wire_verts, b01, b00, Vector3(-1, 0, 0), edge_half_w * 0.85)

	# Architectural facade neon accents (horizontal floor bands or vertical ribs)
	var detail_w := edge_half_w * 0.52
	if facade_style == 1:
		var band_step := 0.42
		var cur_y := y0 + band_step
		while cur_y < y1 - 0.18:
			var r00 := Vector3(cx - hx, cur_y, cz - hz)
			var r10 := Vector3(cx + hx, cur_y, cz - hz)
			var r11 := Vector3(cx + hx, cur_y, cz + hz)
			var r01 := Vector3(cx - hx, cur_y, cz + hz)
			_append_edge_tube(wire_verts, r00, r10, Vector3(0, 0, -1), detail_w)
			_append_edge_tube(wire_verts, r10, r11, Vector3(1, 0, 0), detail_w)
			_append_edge_tube(wire_verts, r11, r01, Vector3(0, 0, 1), detail_w)
			_append_edge_tube(wire_verts, r01, r00, Vector3(-1, 0, 0), detail_w)
			cur_y += band_step
	elif facade_style == 2:
		var cols := 2
		for c in range(1, cols + 1):
			var frac := float(c) / float(cols + 1)
			var vx := lerpf(cx - hx, cx + hx, frac)
			var vz := lerpf(cz - hz, cz + hz, frac)
			var wy0 := y0 + 0.08
			var wy1 := y1 - 0.08
			if wy1 > wy0:
				_append_edge_tube(wire_verts, Vector3(vx, wy0, cz - hz), Vector3(vx, wy1, cz - hz), Vector3(0, 0, -1), detail_w)
				_append_edge_tube(wire_verts, Vector3(vx, wy0, cz + hz), Vector3(vx, wy1, cz + hz), Vector3(0, 0, 1), detail_w)
				_append_edge_tube(wire_verts, Vector3(cx - hx, wy0, vz), Vector3(cx - hx, wy1, vz), Vector3(-1, 0, 0), detail_w)
				_append_edge_tube(wire_verts, Vector3(cx + hx, wy0, vz), Vector3(cx + hx, wy1, vz), Vector3(1, 0, 0), detail_w)


func _array_mesh_from_triangles(tri_verts: PackedVector3Array) -> ArrayMesh:
	if tri_verts.is_empty():
		return null
	var out_mesh := ArrayMesh.new()
	var out_arrays := []
	out_arrays.resize(Mesh.ARRAY_MAX)
	out_arrays[Mesh.ARRAY_VERTEX] = tri_verts
	out_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, out_arrays)
	return out_mesh
