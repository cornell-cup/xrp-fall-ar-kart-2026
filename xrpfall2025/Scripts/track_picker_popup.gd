extends Control

# The race setup's list of Track Builder tracks: click one to race on it
signal track_chosen(path: String)
signal canceled
# A track's file was deleted from the list
signal track_deleted(path: String)

const TRACKS_DIR := "user://tracks"
const HOVER_BUTTON := preload("res://Scripts/hover_button.gd")
const ROW_FONT := preload("res://UI/rubik_black.tres")
const UI_THEME := preload("res://Assets/ar_kart_ui/godot/ar_kart_theme.tres")

@onready var dim: ColorRect = $Dim
@onready var card: PanelContainer = $Card
@onready var list: VBoxContainer = $Card/Column/Scroll/Margin/List
@onready var empty_label: Label = $Card/Column/Empty
@onready var scroll: ScrollContainer = $Card/Column/Scroll
@onready var cancel_button: Button = $Card/Column/CancelButton
# "DELETE TRACK?", over the list
@onready var confirm: Control = $Confirm
@onready var confirm_card: PanelContainer = $Confirm/Card
@onready var confirm_title: Label = $Confirm/Card/Column/Title
@onready var confirm_details: Label = $Confirm/Card/Column/Details

# The track the confirm popup is asking about
var _confirm_path := ""


func _ready() -> void:
	visible = false
	cancel_button.pressed.connect(_close.bind(canceled.emit))
	$Confirm/Card/Column/ButtonRow/KeepButton.pressed.connect(_close_confirm)
	$Confirm/Card/Column/ButtonRow/DeleteButton.pressed.connect(_delete_confirmed)


func _unhandled_input(event: InputEvent) -> void:
	if visible and event.is_action_pressed("ui_cancel"):
		get_viewport().set_input_as_handled()
		# Esc backs out of the confirm first, then the list
		if confirm.visible:
			_close_confirm()
		else:
			_close(canceled.emit)


func open() -> void:
	confirm.visible = false
	_fill_list()
	visible = true
	dim.modulate.a = 0.0
	card.modulate.a = 0.0
	await get_tree().process_frame
	card.pivot_offset = card.size / 2.0
	card.scale = Vector2.ONE * 0.85
	var intro := create_tween().set_parallel()
	intro.tween_property(dim, "modulate:a", 1.0, 0.2)
	intro.tween_property(card, "modulate:a", 1.0, 0.15)
	intro.tween_property(card, "scale", Vector2.ONE, 0.3) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


# One button per saved track, newest first
func _fill_list() -> void:
	for child in list.get_children():
		child.queue_free()
	DirAccess.make_dir_recursive_absolute(TRACKS_DIR)
	var tracks: Array = []
	for file in DirAccess.get_files_at(TRACKS_DIR):
		if file.ends_with(".tscn"):
			var path := TRACKS_DIR.path_join(file)
			tracks.append([FileAccess.get_modified_time(path), path])
	tracks.sort_custom(func(a, b): return a[0] > b[0])
	for entry in tracks:
		var path: String = entry[1]
		var row := HBoxContainer.new()
		row.add_theme_constant_override("separation", 20)
		var pick := _row_button(path.get_file().get_basename(), &"WhiteButton", 34)
		pick.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		pick.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
		pick.add_to_group("confirm_sfx")
		_square_corners(pick, "WhiteButton", false)
		pick.pressed.connect(_close.bind(track_chosen.emit.bind(path)))
		row.add_child(pick)
		# a square red X (the theme's default button) that asks before deleting
		var delete := _row_button("X", &"", 48)
		delete.custom_minimum_size.x = 80
		# without the theme's padding, so it's square
		_square_corners(delete, "Button", true)
		_centre_on_face(delete)
		delete.add_to_group("back_sfx")
		delete.pressed.connect(_open_confirm.bind(path))
		row.add_child(delete)
		list.add_child(row)
	empty_label.visible = tracks.is_empty()
	scroll.visible = not tracks.is_empty()


# The theme's button look for type_name, but a rounded rectangle (ROW_CORNER)
# instead of a pill; no_padding drops the space around the text
const ROW_CORNER := 16

func _square_corners(button: Button, type_name: String, no_padding: bool) -> void:
	for state in ["normal", "hover", "pressed", "hover_pressed", "focus", "disabled"]:
		if not UI_THEME.has_stylebox(state, type_name):
			continue
		var box := UI_THEME.get_stylebox(state, type_name).duplicate() as StyleBox
		if no_padding:
			box.content_margin_left = 0
			box.content_margin_right = 0
			box.content_margin_top = 0
			box.content_margin_bottom = 0
		if box is StyleBoxFlat:
			(box as StyleBoxFlat).set_corner_radius_all(ROW_CORNER)
		button.add_theme_stylebox_override(state, box)


# The text in the middle of the button's face, above its darker bottom edge (it
# sinks with the face while pressed, like the theme's own buttons)
func _centre_on_face(button: Button) -> void:
	for state : String in ["normal", "hover", "pressed", "hover_pressed", "focus", "disabled"]:
		var box := button.get_theme_stylebox(state)
		if not (box is StyleBoxFlat) or not button.has_theme_stylebox_override(state):
			continue
		var pressed := state == "pressed" or state == "hover_pressed"
		box.content_margin_top = 6.0 if pressed else 0.0
		box.content_margin_bottom = (box as StyleBoxFlat).border_width_bottom


func _row_button(text: String, variation: StringName, font_size: int) -> Button:
	var button := Button.new()
	button.custom_minimum_size = Vector2(0, 80)
	button.mouse_default_cursor_shape = Control.CURSOR_POINTING_HAND
	button.theme_type_variation = variation
	button.add_theme_font_override("font", ROW_FONT)
	button.add_theme_font_size_override("font_size", font_size)
	button.text = text
	button.set_script(HOVER_BUTTON)
	return button


func _open_confirm(path: String) -> void:
	_confirm_path = path
	confirm_title.text = "DELETE %s?" % path.get_file().get_basename().to_upper()
	confirm_details.text = "Your track will be deleted forever!"
	confirm.visible = true
	confirm.modulate.a = 0.0
	await get_tree().process_frame
	confirm_card.pivot_offset = confirm_card.size / 2.0
	confirm_card.scale = Vector2.ONE * 0.85
	var intro := create_tween().set_parallel()
	intro.tween_property(confirm, "modulate:a", 1.0, 0.12)
	intro.tween_property(confirm_card, "scale", Vector2.ONE, 0.25) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)


func _close_confirm() -> void:
	var outro := create_tween()
	outro.tween_property(confirm, "modulate:a", 0.0, 0.12)
	await outro.finished
	confirm.visible = false


func _delete_confirmed() -> void:
	var path := _confirm_path
	_close_confirm()
	var err := DirAccess.remove_absolute(path)
	if err != OK:
		push_error("[TrackPicker] couldn't delete %s (error %d)" % [path, err])
		return
	# its tag map too, if it has one
	var tag_map := path.get_basename() + ".json"
	if FileAccess.file_exists(tag_map):
		DirAccess.remove_absolute(tag_map)
	track_deleted.emit(path)
	_fill_list()


func _close(then: Callable) -> void:
	var outro := create_tween().set_parallel()
	outro.tween_property(card, "scale", Vector2.ONE * 0.92, 0.12) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(card, "modulate:a", 0.0, 0.12)
	outro.tween_property(dim, "modulate:a", 0.0, 0.15)
	await outro.finished
	visible = false
	then.call()
