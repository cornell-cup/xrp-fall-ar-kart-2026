extends Node

# Lets the steering wheel (NetworkReceiver's wheel_* values, from wheel_bridge.py)
# run every menu, popup and the pause menu, with no mouse or keyboard:
#   - turning the wheel moves between the buttons on screen (right = next,
#     left = previous, in reading order); the d-pad does the same
#   - the gas pedal or A / cross presses the selected button
#   - B / circle backs out (ui_cancel: closes popups, pauses a race); so does
#     Options / menu
# Steering and the gas only do this when not driving (menus, popups, paused),
# so they still drive in a race; the wheel's buttons work everywhere (that's how
# the Track Builder's buttons are reached while driving).
# Only the buttons in front are used: when a popup covers the screen, just its own.

# Turning past this many degrees steps once; it has to come back under
# STEER_REARM_DEG before stepping again, or be held for STEER_REPEAT_S
const STEER_STEP_DEG: float = 35.0
const STEER_REARM_DEG: float = 15.0
const STEER_REPEAT_S: float = 0.45
# The gas pedal presses the selected button past PEDAL_PRESS and has to come back
# under PEDAL_RELEASE first (so a pedal held from driving doesn't press anything)
const PEDAL_PRESS: float = 0.6
const PEDAL_RELEASE: float = 0.2

# The wheel's buttons (wheel_bridge.py sends the TMX's bits for both wheels)
const BUTTON_A: int = 0x0010
const BUTTON_B: int = 0x0020
const BUTTON_MENU: int = 0x0004
const BUTTON_UP: int = 0x0100
const BUTTON_DOWN: int = 0x0200
const BUTTON_LEFT: int = 0x0400
const BUTTON_RIGHT: int = 0x0800

# A screen-covering backdrop (a popup's dim, the pause menu's background) is
# anything visible that catches the mouse and covers this much of the screen
const COVER_FRACTION: float = 0.9

# The mouse cursor hides after this many seconds without the mouse moving, and
# comes back as soon as it moves
const CURSOR_HIDE_S: float = 3.0
var _mouse_still_s := 0.0

var _steer_dir := 0              # -1 / 0 / 1: which way the wheel last stepped
var _steer_held_s := 0.0
var _gas_armed := false
var _last_buttons := 0


func _ready() -> void:
	# keeps going while the game is paused, to run the pause menu
	process_mode = Node.PROCESS_MODE_ALWAYS


func _input(event: InputEvent) -> void:
	if event is InputEventMouseMotion:
		_mouse_still_s = 0.0
		if Input.mouse_mode == Input.MOUSE_MODE_HIDDEN:
			Input.mouse_mode = Input.MOUSE_MODE_VISIBLE


func _hide_still_cursor(delta: float) -> void:
	_mouse_still_s += delta
	if _mouse_still_s >= CURSOR_HIDE_S and Input.mouse_mode == Input.MOUSE_MODE_VISIBLE:
		Input.mouse_mode = Input.MOUSE_MODE_HIDDEN


func _process(delta: float) -> void:
	_hide_still_cursor(delta)
	var receiver = get_node_or_null("/root/NetworkReceiver")
	if receiver == null:
		return
	# NetworkReceiver stops while the game is paused, so read the wheel here then
	if get_tree().paused:
		receiver._process_wheel()
	if not receiver.wheel_connected():
		_steer_dir = 0
		_gas_armed = false
		_last_buttons = 0
		return
	var driving: bool = receiver._in_gameplay()

	# ---- buttons (everywhere) ----
	var buttons: int = receiver.wheel_buttons
	var pressed := buttons & ~_last_buttons
	_last_buttons = buttons
	if pressed & (BUTTON_RIGHT | BUTTON_DOWN):
		_step(1)
	if pressed & (BUTTON_LEFT | BUTTON_UP):
		_step(-1)
	if pressed & BUTTON_A:
		_press_selected()
	if pressed & (BUTTON_B | BUTTON_MENU):
		_send_action("ui_cancel")

	# ---- steering and gas (only when not driving) ----
	if driving:
		_steer_dir = 0
		_gas_armed = false
		return
	var degrees: float = receiver.wheel_steer * receiver.WHEEL_ROTATION_DEG / 2.0
	if absf(degrees) < STEER_REARM_DEG:
		_steer_dir = 0
	elif absf(degrees) > STEER_STEP_DEG:
		var dir := 1 if degrees > 0.0 else -1
		if dir != _steer_dir:
			_steer_dir = dir
			_steer_held_s = 0.0
			_step(dir)
		else:
			_steer_held_s += delta
			if _steer_held_s >= STEER_REPEAT_S:
				_steer_held_s = 0.0
				_step(dir)

	var gas: float = receiver.wheel_gas
	if gas < PEDAL_RELEASE:
		_gas_armed = true
	elif gas > PEDAL_PRESS and _gas_armed:
		_gas_armed = false
		_press_selected()


# Moves the selection to the next (1) or previous (-1) button in front. The
# first step just selects one
func _step(dir: int) -> void:
	var choices := _buttons_in_front()
	if choices.is_empty():
		return
	var current := get_viewport().gui_get_focus_owner()
	var at := choices.find(current)
	var next: Control
	if at < 0:
		next = choices[0] if dir > 0 else choices[-1]
	else:
		next = choices[posmod(at + dir, choices.size())]
	next.focus_mode = Control.FOCUS_ALL
	next.grab_focus()


# Presses the selected button (or selects the first one, if none is)
func _press_selected() -> void:
	var current := get_viewport().gui_get_focus_owner()
	if current == null or not _buttons_in_front().has(current):
		_step(1)
		return
	_send_action("ui_accept")


func _send_action(action: String) -> void:
	for pressed in [true, false]:
		var event := InputEventAction.new()
		event.action = action
		event.pressed = pressed
		Input.parse_input_event(event)


# The buttons (and text boxes) that can be used right now, in reading order:
# visible, enabled, and in front of the last screen-covering backdrop
func _buttons_in_front() -> Array[Control]:
	var drawn: Array = []   # [layer, order, control], in the order they're drawn
	_collect(get_tree().root, 0, drawn)
	drawn.sort_custom(func(a, b): return a[0] < b[0] or (a[0] == b[0] and a[1] < b[1]))
	var screen := get_viewport().get_visible_rect().size
	var start := 0
	for i in drawn.size():
		var c: Control = drawn[i][2]
		if c.mouse_filter == Control.MOUSE_FILTER_STOP and not (c is BaseButton or c is LineEdit):
			var r := c.get_global_rect()
			if r.size.x >= screen.x * COVER_FRACTION and r.size.y >= screen.y * COVER_FRACTION:
				start = i
	var out: Array[Control] = []
	for i in range(start, drawn.size()):
		var c: Control = drawn[i][2]
		if (c is BaseButton and not c.disabled) or (c is LineEdit and c.editable):
			out.append(c)
	# reading order: rows top to bottom (within half a button's height), then left to right
	out.sort_custom(func(a: Control, b: Control) -> bool:
		var pa: Vector2 = a.get_global_rect().get_center()
		var pb: Vector2 = b.get_global_rect().get_center()
		if absf(pa.y - pb.y) > minf(a.size.y, b.size.y) / 2.0:
			return pa.y < pb.y
		return pa.x < pb.x)
	return out


func _collect(node: Node, layer: int, drawn: Array) -> void:
	if node is CanvasLayer:
		if not node.visible:
			return
		layer = node.layer
	if node is Control:
		if not node.is_visible_in_tree():
			return
		drawn.append([layer, drawn.size(), node])
	elif node is Node3D or node is Window and node != get_tree().root:
		return
	for child in node.get_children():
		_collect(child, layer, drawn)
