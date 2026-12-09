extends Node

# The physical track from Car Map.pdf with scenery around it. real_track.tscn is the same
# track without any (the Track Builder's template)
const DEFAULT_LEVEL_PATH : String = "res://real_track_design.tscn"
# The same track again, at night in neon
const MOONSIDE_LEVEL_PATH : String = "res://real_track_moonside.tscn"

# The track the race loads. The kart select screen points this at a Track Builder save
var level_path : String = DEFAULT_LEVEL_PATH
