extends Node

# Track Builder uses real_track.tscn, the same course without scenery.
const DEFAULT_LEVEL_PATH : String = "res://real_track_design.tscn"
const MOONSIDE_LEVEL_PATH : String = "res://real_track_moonside.tscn"

var level_path : String = DEFAULT_LEVEL_PATH

# Tracks shipped in a "tracks" folder beside the game (package_windows.py) are added to
# the Track Builder's list once, so one the player deletes stays deleted
const TRACKS_DIR := "user://tracks"
const BUNDLED_ADDED_FILE := "user://bundled_tracks_added"

func _ready() -> void:
	_add_bundled_tracks(OS.get_executable_path().get_base_dir().path_join("tracks"))


func _add_bundled_tracks(from: String) -> void:
	if not DirAccess.dir_exists_absolute(from) or FileAccess.file_exists(BUNDLED_ADDED_FILE):
		return
	DirAccess.make_dir_recursive_absolute(TRACKS_DIR)
	for track in DirAccess.get_files_at(from):
		if not track.ends_with(".tscn") or FileAccess.file_exists(TRACKS_DIR.path_join(track)):
			continue
		# the track and its tag map
		for file in [track, track.get_basename() + ".json"]:
			var err := DirAccess.copy_absolute(from.path_join(file), TRACKS_DIR.path_join(file))
			if err != OK:
				push_error("[LevelData] couldn't add the bundled track file %s (error %d)" % [file, err])
				return
	FileAccess.open(BUNDLED_ADDED_FILE, FileAccess.WRITE)
