extends Control

# The race setup's list of Track Builder tracks: click one to race on it
signal track_chosen(path: String)
signal canceled

const TRACKS_DIR := "user://tracks"
const HOVER_BUTTON := preload("res://Scripts/hover_button.gd")
const ROW_FONT := preload("res://UI/rubik_black.tres")

@onready var dim: ColorRect = $Dim
@onready var card: PanelContainer = $Card
@onready var list: VBoxContainer = $Card/Column/Scroll/Margin/List
@onready var empty_label: Label = $Card/Column/Empty
@onready var scroll: ScrollContainer = $Card/Column/Scroll
@onready var cancel_button: Button = $Card/Column/CancelButton


func _ready() -> void:
	visible = false
	cancel_button.pressed.connect(_close.bind(canceled.emit))


func _unhandled_input(event: InputEvent) -> void:
	if visible and event.is_action_pressed("ui_cancel"):
		get_viewport().set_input_as_handled()
		_close(canceled.emit)


func open() -> void:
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
		var row := Button.new()
		row.custom_minimum_size = Vector2(0, 76)
		row.mouse_default_cursor_shape = Control.CURSOR_POINTING_HAND
		row.theme_type_variation = &"WhiteButton"
		row.add_theme_font_override("font", ROW_FONT)
		row.add_theme_font_size_override("font_size", 34)
		row.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
		row.text = entry[1].get_file().get_basename()
		row.set_script(HOVER_BUTTON)
		row.add_to_group("confirm_sfx")
		row.pressed.connect(_close.bind(track_chosen.emit.bind(entry[1])))
		list.add_child(row)
	empty_label.visible = tracks.is_empty()
	scroll.visible = not tracks.is_empty()


func _close(then: Callable) -> void:
	var outro := create_tween().set_parallel()
	outro.tween_property(card, "scale", Vector2.ONE * 0.92, 0.12) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(card, "modulate:a", 0.0, 0.12)
	outro.tween_property(dim, "modulate:a", 0.0, 0.15)
	await outro.finished
	visible = false
	then.call()
