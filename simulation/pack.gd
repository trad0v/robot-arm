extends SceneTree

func _init():
	var pack := PCKPacker.new()
	if pack.pck_start("res://build/wrist.pck")!=OK: quit(1); return
	var files := ["project.godot","arm.tscn","arm.gd","sensors.gd","build/run.txt","build/arm.bin"]
	for i in FileAccess.get_file_as_string("res://build/run.txt").strip_edges().split("\n").size():
		files.append("build/frames/%03d.bin"%i)
	for name in files:
		if pack.add_file("res://"+name,"res://"+name)!=OK:
			printerr("Missing ",name)
			quit(1)
			return
	quit(pack.flush())
