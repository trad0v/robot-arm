extends Node3D
# Recorded closed-loop motion from the C host simulator. One Godot unit is one mm.
const Sensors = preload("res://sensors.gd")
const Z := Vector3(0,0,1)
const PHASE := ["Idle","Approach","Descend","Grip","Lift","Done"]
var samples := []
var parts := []
var vertices := []
var colors := []
var rest := []
var sensors := Sensors.new()
var flags := OS.get_cmdline_user_args()
var camera_on := not flags.has("--no-camera")
var lidar_on := not flags.has("--no-lidar")
var streaming := flags.has("--stream")
var tcp := StreamPeerTCP.new()
var pending := PackedByteArray()
var retry := 0
var headless := DisplayServer.get_name()=="headless" and not flags.has("--test-ui")
var playing := true
var cursor := 0.0
var rate := 0.25
var index := -1
var orbit := -0.92
var elevation := 0.34
var distance := 615.0
var camera := Camera3D.new()
var slider := HSlider.new()
var panel := VBoxContainer.new()
var feeds := []
var status := Label.new()
var phase := Label.new()

func _ready():
	if not FileAccess.file_exists("res://build/arm.bin") or not FileAccess.file_exists("res://build/run.txt"):
		printerr("Missing assets. Run sh build.sh in simulation.")
		get_tree().quit(1)
		return
	for line in FileAccess.get_file_as_string("res://build/run.txt").strip_edges().split("\n"):
		samples.append(line.split_floats(" ",false))
	rest = poses(samples[0])
	load_arm()
	if not headless:
		setup_view()
	else:
		for node in [camera,slider,panel,status,phase]: add_child(node)
	if flags.has("--capture"):
		DirAccess.make_dir_recursive_absolute("res://build/frames")
		for i in samples.size():
			update_pose(i)
			var file := FileAccess.open("res://build/frames/%03d.bin"%i,FileAccess.WRITE)
			file.store_buffer(sensors.packet(int(samples[i][0]),camera_on,lidar_on))
			file.close()
			if i%30==0: print("Sample ",i)
		get_tree().quit()
		return
	update_pose(0)

func poses(s: PackedFloat64Array) -> Array:
	var yaw := Basis(Z,s[7])
	var shoulder := Vector3(0,0,100)
	var upper := yaw*Basis(Vector3.DOWN,s[8])
	var fore := yaw*Basis(Vector3.DOWN,s[8]+s[9])
	var elbow := shoulder+upper.x*200
	var tip := Vector3(s[2],s[3],s[4])
	var obj := tip-Z*20 if s[11] else Vector3(250,50,0)
	var hand := Transform3D(yaw,tip)
	var offset := yaw.y*s[5]*0.5
	return [Transform3D.IDENTITY,Transform3D(yaw,Vector3.ZERO),Transform3D(upper,shoulder),
		Transform3D(fore,elbow),hand,hand.translated(-offset),hand.translated(offset),
		Transform3D(Basis.IDENTITY,obj),hand]

func load_arm():
	var file := FileAccess.open("res://build/arm.bin",FileAccess.READ)
	var mat := StandardMaterial3D.new()
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	mat.vertex_color_use_as_albedo = true
	mat.vertex_color_is_srgb = true
	mat.roughness = 0.54
	for i in rest.size():
		var count := file.get_32()
		var data := file.get_buffer(count*84).to_float32_array()
		var v := PackedVector3Array()
		var normals := PackedVector3Array()
		var col := PackedColorArray()
		var per_face := PackedColorArray()
		for j in count:
			var a := 21*j
			var c := Color(data[a+18]/255,data[a+19]/255,data[a+20]/255)
			per_face.append(c)
			for k in range(a,a+9,3):
				v.append(Vector3(data[k],data[k+1],data[k+2]))
				normals.append(Vector3(data[k+9],data[k+10],data[k+11]))
				col.append(c)
		vertices.append(v)
		colors.append(per_face)
		var part := MeshInstance3D.new()
		if not headless:
			var arrays := []
			arrays.resize(Mesh.ARRAY_MAX)
			arrays[Mesh.ARRAY_VERTEX]=v
			arrays[Mesh.ARRAY_NORMAL]=normals
			arrays[Mesh.ARRAY_COLOR]=col
			var mesh := ArrayMesh.new()
			mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES,arrays)
			part.mesh=mesh
			part.material_override=mat
		add_child(part)
		parts.append(part)

func update_pose(i:int):
	index=i
	var s: PackedFloat64Array=samples[i]
	var transforms := poses(s)
	for j in parts.size(): parts[j].transform=transforms[j]*rest[j].inverse()
	var path := "res://build/frames/%03d.bin"%i
	var cached := not flags.has("--capture") and not flags.has("--live") and FileAccess.file_exists(path)
	if not cached or not sensors.restore(FileAccess.get_file_as_bytes(path),transforms[4],int(s[0]),camera_on,lidar_on):
		sensors.capture(transforms[4],parts,vertices,colors,camera_on,lidar_on)
	if streaming and tcp.get_status()==StreamPeerTCP.STATUS_CONNECTED and pending.is_empty() and (camera_on or lidar_on):
		pending=sensors.packet(int(s[0]),camera_on,lidar_on)
	if headless: return
	slider.set_value_no_signal(i)
	phase.text="%s    %.2f s\nTip %.1f mm    Grip %.2f N"%[PHASE[int(s[1])],s[0]/1000.0,s[4],s[6]]
	for j in 2:
		feeds[j].visible=[camera_on,lidar_on][j]
		if feeds[j].visible: feeds[j].texture.update([sensors.rgb,sensors.heat][j])

func pump():
	if not streaming:
		if tcp.get_status()!=StreamPeerTCP.STATUS_NONE: tcp.disconnect_from_host()
		pending.clear()
		status.text="ROS output off"
		return
	tcp.poll()
	if tcp.get_status() == StreamPeerTCP.STATUS_CONNECTED:
		status.text="Bridge connected"
		if not pending.is_empty():
			var sent := tcp.put_partial_data(pending)
			if sent[0]==OK: pending=pending.slice(sent[1])
			else: tcp.disconnect_from_host()
	elif tcp.get_status()!=StreamPeerTCP.STATUS_CONNECTING:
		status.text="Waiting for local bridge"
		pending.clear()
		if Time.get_ticks_msec()>retry:
			tcp.disconnect_from_host()
			tcp.connect_to_host("127.0.0.1",9732)
			retry=Time.get_ticks_msec()+1000

func _process(delta):
	if samples.is_empty() or flags.has("--capture"): return
	pump()
	if playing:
		cursor+=delta*rate*100
		if cursor>=samples.size()+25: cursor=0
	var next := mini(int(cursor),samples.size()-1)
	if next!=index: update_pose(next)

func aim():
	var target := Vector3(180,65,142)
	camera.position=target+distance*Vector3(cos(orbit)*cos(elevation),sin(orbit)*cos(elevation),sin(elevation))
	camera.look_at(target,Z)

func _unhandled_input(e):
	if headless:return
	if e is InputEventMouseMotion and e.button_mask & MOUSE_BUTTON_MASK_LEFT:
		orbit-=e.relative.x*0.007
		elevation=clampf(elevation+e.relative.y*0.006,0.07,1.48)
		aim()
	if e is InputEventMouseButton and e.pressed and e.button_index in [4,5]:
		distance=clampf(distance*(0.9 if e.button_index==4 else 1.11),330,1250)
		aim()

func setup_view():
	add_child(camera)
	camera.fov=43
	camera.near=1
	camera.far=5000
	aim()
	var env := Environment.new()
	env.background_mode=Environment.BG_COLOR
	env.background_color=Color("e9f0f2")
	env.ambient_light_source=Environment.AMBIENT_SOURCE_COLOR
	env.ambient_light_color=Color.WHITE
	env.ambient_light_energy=0.62
	camera.environment=env
	var light := DirectionalLight3D.new()
	add_child(light)
	light.look_at(Vector3(.3,.5,-1),Z)
	light.shadow_enabled=true
	light.directional_shadow_max_distance=1100
	var floor_mesh := MeshInstance3D.new()
	var box:=BoxMesh.new()
	box.size=Vector3(3200,3200,5)
	floor_mesh.mesh=box
	floor_mesh.position.z=-2.5
	add_child(floor_mesh)
	var canvas := CanvasLayer.new()
	add_child(canvas)
	var card := PanelContainer.new()
	canvas.add_child(card)
	card.position=Vector2(918,16)
	card.custom_minimum_size=Vector2(345,0)
	card.add_child(panel)
	phase.add_theme_font_size_override("font_size",21)
	panel.add_child(phase)
	for j in 3:
		var toggle := CheckButton.new()
		toggle.text=["Wrist camera  /  RGB","LiDAR  /  16 × 16 ToF","Send to ROS 2 bridge"][j]
		toggle.button_pressed=[camera_on,lidar_on,streaming][j]
		panel.add_child(toggle)
		toggle.toggled.connect(change_channel.bind(j))
		if j<2:
			var view:=TextureRect.new()
			view.texture=ImageTexture.create_from_image([sensors.rgb,sensors.heat][j])
			view.texture_filter=CanvasItem.TEXTURE_FILTER_NEAREST
			view.stretch_mode=TextureRect.STRETCH_KEEP_ASPECT_CENTERED
			view.custom_minimum_size.y=210
			panel.add_child(view)
			feeds.append(view)
	panel.add_child(status)
	var controls:=HBoxContainer.new()
	canvas.add_child(controls)
	controls.position=Vector2(22,731)
	controls.custom_minimum_size=Vector2(880,48)
	var pause:=Button.new()
	pause.text=" Play / pause "
	pause.pressed.connect(func(): playing=not playing)
	controls.add_child(pause)
	slider.max_value=samples.size()-1
	slider.size_flags_horizontal=Control.SIZE_EXPAND_FILL
	slider.value_changed.connect(func(v): playing=false;cursor=v)
	controls.add_child(slider)
	for speed in [0.1,0.25,1.0]:
		var button:=Button.new()
		button.text=" %s× "%speed
		button.pressed.connect(func(): rate=speed)
		controls.add_child(button)

func change_channel(value:bool,j:int):
	if j==0:camera_on=value
	if j==1:lidar_on=value
	if j==2:streaming=value
	index=-1
