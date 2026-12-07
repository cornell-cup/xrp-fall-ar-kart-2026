extends Control

# The finish popup's map of the new track: the road, the start, and the AprilTags
# with the way each one faces, on a grid. Everything is in metres in the track's
# own frame: (0, 0) on the start line, +y the way the karts face there (drawn up)

const NAVY := Color("#0B0F17")
const ROAD := Color("#2A3242")
const LIGHT_GREY := Color("#C3CCDA")
const WHITE := Color("#FFFFFF")
const TAG := Color("#FFC93C")

const CORNER := 28
# Space between the panel's edge and what's on it, in pixels (room for tag numbers)
const PADDING := 52.0
# Grid squares, in metres: the big ones once the track is too large for the small
const GRID_M := 0.5
const BIG_GRID_M := 1.0
const BIG_GRID_FROM_M := 10.0

@export var font: Font

var _road := PackedVector2Array()
var _half_width := 0.0
var _tags: Array = []   # [{"id": String, "at": Vector2, "facing": Vector2}, ...]
var _panel := StyleBoxFlat.new()
var _scale := 1.0
var _middle := Vector2.ZERO


func _ready() -> void:
	clip_contents = true
	_panel.bg_color = NAVY
	_panel.border_color = LIGHT_GREY
	_panel.set_border_width_all(4)
	_panel.set_corner_radius_all(CORNER)
	resized.connect(queue_redraw)


func show_track(road: PackedVector2Array, half_width: float, tags: Array) -> void:
	_road = road
	_half_width = half_width
	_tags = tags
	queue_redraw()


func _to_panel(at: Vector2) -> Vector2:
	return size / 2.0 + Vector2(at.x - _middle.x, _middle.y - at.y) * _scale


func _draw() -> void:
	draw_style_box(_panel, Rect2(Vector2.ZERO, size))
	if _road.size() < 2:
		return
	var box := Rect2(_road[0], Vector2.ZERO)
	for p in _road:
		box = box.expand(p)
	box = box.grow(_half_width)
	for tag in _tags:
		box = box.expand(tag["at"])
	_middle = box.get_center()
	_scale = minf((size.x - 2.0 * PADDING) / box.size.x, (size.y - 2.0 * PADDING) / box.size.y)

	var grid := BIG_GRID_M if maxf(box.size.x, box.size.y) > BIG_GRID_FROM_M else GRID_M
	_draw_grid(grid)

	var width := maxf(_half_width * 2.0 * _scale, 8.0)
	var line := PackedVector2Array()
	for p in _road:
		line.append(_to_panel(p))
	line.append(line[0])
	for layer in [[LIGHT_GREY, width + 5.0], [ROAD, width]]:
		draw_polyline(line, layer[0], layer[1], true)
		for p in line:
			draw_circle(p, layer[1] / 2.0, layer[0])

	_draw_start(width)
	for tag in _tags:
		_draw_tag(tag)
	_draw_text("1 square = %s" % ("1 m" if grid == BIG_GRID_M else "50 cm"), Vector2(22, size.y - 20), 22, LIGHT_GREY)


func _draw_grid(step: float) -> void:
	var half := size / 2.0 / _scale
	var inset := 4.0   # inside the border
	for i in range(int(ceil((_middle.x - half.x) / step)), int(floor((_middle.x + half.x) / step)) + 1):
		var x := _to_panel(Vector2(i * step, 0)).x
		draw_line(Vector2(x, inset), Vector2(x, size.y - inset), Color(LIGHT_GREY, 0.35 if i == 0 else 0.13), 2.0 if i == 0 else 1.0)
	for i in range(int(ceil((_middle.y - half.y) / step)), int(floor((_middle.y + half.y) / step)) + 1):
		var y := _to_panel(Vector2(0, i * step)).y
		draw_line(Vector2(inset, y), Vector2(size.x - inset, y), Color(LIGHT_GREY, 0.35 if i == 0 else 0.13), 2.0 if i == 0 else 1.0)


# A white line across the road at the start, with an arrow the way the race goes
func _draw_start(width: float) -> void:
	var at := _to_panel(Vector2.ZERO)
	draw_line(at - Vector2(width / 2.0, 0), at + Vector2(width / 2.0, 0), WHITE, 5.0)
	var tip := at - Vector2(0, 30)
	draw_line(at, tip, WHITE, 4.0, true)
	draw_colored_polygon(PackedVector2Array([tip - Vector2(0, 12), tip + Vector2(9, 3), tip + Vector2(-9, 3)]), WHITE)


# The tag seen from above: a bar for the tag, an arrow the way it faces, and its
# number behind it
func _draw_tag(tag: Dictionary) -> void:
	var at := _to_panel(tag["at"])
	var facing := Vector2(tag["facing"].x, -tag["facing"].y)
	var side := facing.orthogonal()
	var tip := at + facing * 20.0
	for layer in [[NAVY, 4.0], [TAG, 0.0]]:
		draw_line(at - side * (13.0 + layer[1] / 2.0), at + side * (13.0 + layer[1] / 2.0), layer[0], 7.0 + layer[1])
		draw_line(at, tip, layer[0], 3.0 + layer[1], true)
	draw_colored_polygon(PackedVector2Array([tip + facing * 9.0, tip + side * 7.0, tip - side * 7.0]), TAG)
	var text_size := font.get_string_size(tag["id"], HORIZONTAL_ALIGNMENT_LEFT, -1, 26)
	var middle := at - facing * 24.0
	_draw_text(tag["id"], middle + Vector2(-text_size.x / 2.0, 9.0), 26, TAG)


func _draw_text(text: String, at: Vector2, font_size: int, color: Color) -> void:
	draw_string_outline(font, at, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, 8, NAVY)
	draw_string(font, at, text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size, color)
