extends Control

# Shown when a Track Builder lap closes: a map of the track with its AprilTags, to
# check before naming and saving it, or starting over
signal save_pressed(track_name: String)
signal restart_pressed

const CARD_IN_S := 0.4
const CARD_START_SCALE := 0.8

@onready var dim: ColorRect = $Dim
@onready var card: PanelContainer = $Card
@onready var details: Label = $Card/Column/Body/Side/Details
@onready var name_field: LineEdit = $Card/Column/Body/Side/NameField
@onready var save_button: Button = $Card/Column/Body/Side/ButtonRow/SaveButton
@onready var restart_button: Button = $Card/Column/Body/Side/ButtonRow/RestartButton
@onready var preview: Control = $Card/Column/Body/Preview

# Still working out where the tags are: no saving yet (restarting is fine)
var working := false


func _ready() -> void:
	visible = false
	save_button.pressed.connect(_on_save)
	restart_button.pressed.connect(_close.bind(restart_pressed.emit))
	# Enter in the name box saves too
	name_field.text_submitted.connect(func(_text): _on_save())
	# no saving without a name
	name_field.text_changed.connect(func(_text): _update_save())


func _update_save() -> void:
	save_button.disabled = working or name_field.text.strip_edges().is_empty()


# The map and what it says about it. tags as in track_preview.gd; is_working: the
# tags aren't known yet, and this is called again once they are
func show_track(road: PackedVector2Array, half_width: float, tags: Array, lap_m: float, is_working: bool) -> void:
	working = is_working
	preview.show_track(road, half_width, tags)
	var lap := "Your lap is %.1f m long" % lap_m
	if working:
		details.text = lap + ". Working out where the AprilTags are..."
	elif tags.is_empty():
		details.text = lap + ", but no AprilTags were mapped, so the kart will drift when you race on it. Save it anyway, or restart to try again."
	else:
		details.text = lap + " with %d AprilTag%s. If a tag is missing or in the wrong place, restart and drive it again." % [tags.size(), "" if tags.size() == 1 else "s"]
	_update_save()


# default_name: what the name box starts with
func open(default_name: String) -> void:
	name_field.text = default_name
	_update_save()
	restart_button.disabled = false
	visible = true
	dim.modulate.a = 0.0
	card.modulate.a = 0.0
	await get_tree().process_frame
	card.pivot_offset = card.size / 2.0
	card.scale = Vector2.ONE * CARD_START_SCALE
	var intro := create_tween().set_parallel()
	intro.tween_property(dim, "modulate:a", 1.0, 0.25)
	intro.tween_property(card, "modulate:a", 1.0, 0.2)
	intro.tween_property(card, "scale", Vector2.ONE, CARD_IN_S) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_OUT)
	# ready to type over the suggested name
	name_field.grab_focus()
	name_field.select_all()


func _on_save() -> void:
	var track_name := name_field.text.strip_edges()
	if track_name.is_empty() or save_button.disabled:
		return
	_close(save_pressed.emit.bind(track_name))


func _close(then: Callable) -> void:
	save_button.disabled = true
	restart_button.disabled = true
	name_field.release_focus()
	var outro := create_tween().set_parallel()
	outro.tween_property(card, "scale", Vector2.ONE * 0.9, 0.15) \
		.set_trans(Tween.TRANS_BACK).set_ease(Tween.EASE_IN)
	outro.tween_property(card, "modulate:a", 0.0, 0.15)
	outro.tween_property(dim, "modulate:a", 0.0, 0.2)
	await outro.finished
	visible = false
	then.call()
