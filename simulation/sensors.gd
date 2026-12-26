extends RefCounted
# Coordinates in mm. Both imagers use optical axes right, down, forward.
const RGB_SIZE := Vector2i(160,120)
const GRID := 16
const RGB_FOV := 82.0
const TOF_FOV := 68.0
var scene := TriangleMesh.new()
var face_colors := PackedColorArray()
var rgb := Image.create_empty(160,120,false,Image.FORMAT_RGB8)
var heat := Image.create_empty(16,16,false,Image.FORMAT_RGB8)
var ranges := PackedFloat32Array()
var lens: Transform3D
var lidar: Transform3D
var light := Vector3(-0.35,-0.45,1).normalized()

func optical(hand: Transform3D, offset: Vector3) -> Transform3D:
	var a := deg_to_rad(24.0)
	return hand * Transform3D(Basis(Vector3(0,1,0),Vector3(cos(a),0,-sin(a)),Vector3(-sin(a),0,-cos(a))),offset)

func capture(hand: Transform3D, parts: Array, vertices: Array, colors: Array, camera_on: bool, lidar_on: bool):
	lens = optical(hand,Vector3(23,-5,41))
	lidar = optical(hand,Vector3(23,5,48))
	if not (camera_on or lidar_on): return
	# Hand housing, both jaws and fixture are the foreground. The table is analytic.
	var faces := PackedVector3Array()
	face_colors.clear()
	for i in [4,5,6,7]:
		faces.append_array(parts[i].transform * vertices[i])
		face_colors.append_array(colors[i])
	scene.create_from_faces(faces)
	if camera_on: camera_image()
	if lidar_on: range_image()

func camera_image():
	var focal := 80.0/tan(deg_to_rad(RGB_FOV/2))
	var origin := lens.origin
	for y in RGB_SIZE.y:
		for x in RGB_SIZE.x:
			var d := lens.basis * Vector3((x-79.5)/focal,(y-59.5)/focal,1)
			var p := origin - d*(origin.z/d.z)
			var hit := scene.intersect_ray(origin,d.normalized())
			var color := Color(0.90,0.92,0.94)
			if hit and hit.position.z >= 0:
				var n: Vector3 = hit.normal
				var k := 0.64 + 0.44*maxf(0,n.dot(light))
				color = face_colors[hit.face_index]*k
			else:
				var dy := absf(p.y-snappedf(p.y,25))
				var dx := absf(p.x-snappedf(p.x,25))
				if minf(dx,dy) < 0.48: color = Color(0.73,0.78,0.81)
				var radius := Vector2(p.x-250,p.y-50).length()
				if absf(radius-34)<0.6: color = Color(0.56,0.65,0.70)
			rgb.set_pixel(x,y,color)

func range_image():
	var focal := 8.0/tan(deg_to_rad(TOF_FOV/2))
	ranges.resize(256)
	for y in GRID:
		for x in GRID:
			var d := (lidar.basis * Vector3((x-7.5)/focal,(y-7.5)/focal,1)).normalized()
			var r := -lidar.origin.z/d.z
			var hit := scene.intersect_ray(lidar.origin,d)
			if hit: r = minf(r,lidar.origin.distance_to(hit.position))
			if r < 5 or r > 600: r = NAN
			ranges[y*GRID+x] = r
			paint_zone(x,y,r)

func paint_zone(x:int, y:int, r:float):
	var k := clampf((r-15)/235,0,1)
	var col := Color("ffb444").lerp(Color("15baa5"),k*2) if k<0.5 else Color("15baa5").lerp(Color("18365b"),2*k-1)
	heat.set_pixel(x,y,Color.BLACK if is_nan(r) else col)

func packet(t: int, camera_on: bool, lidar_on: bool) -> PackedByteArray:
	var buf := PackedByteArray()
	buf.resize(64)
	buf.encode_u32(0,t)
	buf.encode_u32(4,int(camera_on)+2*int(lidar_on))
	for i in 2:
		var pose: Transform3D = [lens,lidar][i]
		var q := pose.basis.get_rotation_quaternion()
		var values := [pose.origin.x,pose.origin.y,pose.origin.z,q.x,q.y,q.z,q.w]
		for j in 7: buf.encode_float(8+28*i+4*j,values[j])
	if camera_on: buf.append_array(rgb.get_data())
	if lidar_on: buf.append_array(ranges.to_byte_array())
	return buf

# Consume only complete paired captures made with the same controller trace.
func restore(raw:PackedByteArray, hand:Transform3D, t:int, camera_on:bool, lidar_on:bool) -> bool:
	if raw.size()!=58688 or raw.decode_u32(0)!=t or raw.decode_u32(4)!=3: return false
	lens = optical(hand,Vector3(23,-5,41))
	lidar = optical(hand,Vector3(23,5,48))
	if camera_on: rgb.set_data(160,120,false,Image.FORMAT_RGB8,raw.slice(64,57664))
	if lidar_on:
		ranges=raw.slice(57664).to_float32_array()
		for i in 256: paint_zone(i%16,floori(i/16.0),ranges[i])
	return true
