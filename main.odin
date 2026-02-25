package gyropad

import "core:math"

Gamepad_Motion :: struct {
	settings:                 Gamepad_Motion_Settings,
	gyro:                     Vec3,
	raw_accel:                Vec3,
	motion:                   Motion,
	gyro_calibration:         Gyro_Calibration,
	auto_calibration:         Auto_Calibration,
	current_calibration_mode: Calibration_Mode_Set,
	is_calibrating:           bool,
}

// Call once after allocation. Do not move/copy the struct after init —
// internal pointers reference sibling fields.
gamepad_motion_init :: proc(gm: ^Gamepad_Motion) {
	gm^ = Gamepad_Motion {
		settings = DEFAULT_SETTINGS,
	}
	motion_reset(&gm.motion)
	auto_calibration_reset(&gm.auto_calibration)
	gm.auto_calibration.calibration_data = &gm.gyro_calibration
	gm.auto_calibration.settings = &gm.settings
	gm.motion.settings = &gm.settings
}

gamepad_motion_reset :: proc(gm: ^Gamepad_Motion) {
	gm.gyro_calibration = {}
	gm.gyro = {}
	gm.raw_accel = {}
	gm.settings = DEFAULT_SETTINGS
	motion_reset(&gm.motion)
}

gamepad_motion_process :: proc(
	gm: ^Gamepad_Motion,
	gyro_x, gyro_y, gyro_z: f32,
	accel_x, accel_y, accel_z: f32,
	delta_time: f32,
) {
	if gyro_x == 0 && gyro_y == 0 && gyro_z == 0 &&
	   accel_x == 0 && accel_y == 0 && accel_z == 0 {
		return
	}

	raw_accel_mag := math.sqrt(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z)

	if gm.is_calibrating {
		push_sensor_samples(gm, gyro_x, gyro_y, gyro_z, raw_accel_mag)
		auto_calibration_no_sample_sensor_fusion(&gm.auto_calibration)
		auto_calibration_no_sample_stillness(&gm.auto_calibration)
	} else if .Stillness in gm.current_calibration_mode {
		do_sf := .Sensor_Fusion in gm.current_calibration_mode
		auto_calibration_add_sample_stillness(
			&gm.auto_calibration,
			{gyro_x, gyro_y, gyro_z},
			{accel_x, accel_y, accel_z},
			delta_time,
			do_sf,
		)
		auto_calibration_no_sample_sensor_fusion(&gm.auto_calibration)
	} else {
		auto_calibration_no_sample_stillness(&gm.auto_calibration)
		if .Sensor_Fusion in gm.current_calibration_mode {
			auto_calibration_add_sample_sensor_fusion(
				&gm.auto_calibration,
				{gyro_x, gyro_y, gyro_z},
				{accel_x, accel_y, accel_z},
				delta_time,
			)
		} else {
			auto_calibration_no_sample_sensor_fusion(&gm.auto_calibration)
		}
	}

	gox, goy, goz, cal_accel_mag := get_calibrated_sensor(gm)

	cal_gx := gyro_x - gox
	cal_gy := gyro_y - goy
	cal_gz := gyro_z - goz

	motion_update(&gm.motion, cal_gx, cal_gy, cal_gz, accel_x, accel_y, accel_z, cal_accel_mag, delta_time)

	gm.gyro = {cal_gx, cal_gy, cal_gz}
	gm.raw_accel = {accel_x, accel_y, accel_z}
}

get_calibrated_gyro :: proc(gm: ^Gamepad_Motion) -> Vec3 {
	return gm.gyro
}

get_gravity :: proc(gm: ^Gamepad_Motion) -> Vec3 {
	return gm.motion.grav
}

get_processed_acceleration :: proc(gm: ^Gamepad_Motion) -> Vec3 {
	return gm.motion.accel
}

get_orientation :: proc(gm: ^Gamepad_Motion) -> Quat {
	return gm.motion.quaternion
}

get_player_space_gyro :: proc(gm: ^Gamepad_Motion, yaw_relax_factor: f32 = 1.41) -> (x, y: f32) {
	return calculate_player_space_gyro(
		gm.gyro.x, gm.gyro.y, gm.gyro.z,
		gm.motion.grav.x, gm.motion.grav.y, gm.motion.grav.z,
		yaw_relax_factor,
	)
}

calculate_player_space_gyro :: proc(
	gyro_x, gyro_y, gyro_z: f32,
	grav_x, grav_y, grav_z: f32,
	yaw_relax_factor: f32 = 1.41,
) -> (x, y: f32) {
	world_yaw := -(grav_y * gyro_y + grav_z * gyro_z)
	world_yaw_sign: f32 = -1 if world_yaw < 0 else 1
	y = world_yaw_sign * min(abs(world_yaw) * yaw_relax_factor, math.sqrt(gyro_y * gyro_y + gyro_z * gyro_z))
	x = gyro_x
	return
}

get_world_space_gyro :: proc(gm: ^Gamepad_Motion, side_reduction_threshold: f32 = 0.125) -> (x, y: f32) {
	return calculate_world_space_gyro(
		gm.gyro.x, gm.gyro.y, gm.gyro.z,
		gm.motion.grav.x, gm.motion.grav.y, gm.motion.grav.z,
		side_reduction_threshold,
	)
}

calculate_world_space_gyro :: proc(
	gyro_x, gyro_y, gyro_z: f32,
	grav_x, grav_y, grav_z: f32,
	side_reduction_threshold: f32 = 0.125,
) -> (out_x, out_y: f32) {
	world_yaw := -grav_x * gyro_x - grav_y * gyro_y - grav_z * gyro_z

	grav_dot_pitch := grav_x
	pitch_axis := Vec3 {
		1 - grav_x * grav_dot_pitch,
		-grav_y * grav_dot_pitch,
		-grav_z * grav_dot_pitch,
	}

	pa_len_sq := vec3_length_squared(pitch_axis)
	if pa_len_sq > 0 {
		pa_len := math.sqrt(pa_len_sq)
		pitch_axis = pitch_axis * (1.0 / pa_len)

		flatness := abs(grav_y)
		upness := abs(grav_z)
		side_reduction: f32 = 1 if side_reduction_threshold <= 0 else clamp(
			(max(flatness, upness) - side_reduction_threshold) / side_reduction_threshold,
			0,
			1,
		)

		out_x = side_reduction * vec3_dot(pitch_axis, Vec3 {gyro_x, gyro_y, gyro_z})
	} else {
		out_x = 0
	}

	out_y = world_yaw
	return
}

start_continuous_calibration :: proc(gm: ^Gamepad_Motion) {
	gm.is_calibrating = true
}

pause_continuous_calibration :: proc(gm: ^Gamepad_Motion) {
	gm.is_calibrating = false
}

reset_continuous_calibration :: proc(gm: ^Gamepad_Motion) {
	gm.gyro_calibration = {}
	auto_calibration_reset(&gm.auto_calibration)
}

get_calibration_offset :: proc(gm: ^Gamepad_Motion) -> Vec3 {
	ox, oy, oz, _ := get_calibrated_sensor(gm)
	return {ox, oy, oz}
}

set_calibration_offset :: proc(gm: ^Gamepad_Motion, x_offset, y_offset, z_offset: f32, weight: int) {
	if gm.gyro_calibration.num_samples > 1 {
		gm.gyro_calibration.accel_magnitude *= f32(weight) / f32(gm.gyro_calibration.num_samples)
	} else {
		gm.gyro_calibration.accel_magnitude = f32(weight)
	}
	gm.gyro_calibration.num_samples = weight
	gm.gyro_calibration.x = x_offset * f32(weight)
	gm.gyro_calibration.y = y_offset * f32(weight)
	gm.gyro_calibration.z = z_offset * f32(weight)
}

get_auto_calibration_confidence :: proc(gm: ^Gamepad_Motion) -> f32 {
	return gm.auto_calibration.confidence
}

set_auto_calibration_confidence :: proc(gm: ^Gamepad_Motion, confidence: f32) {
	gm.auto_calibration.confidence = confidence
}

get_auto_calibration_is_steady :: proc(gm: ^Gamepad_Motion) -> bool {
	return gm.auto_calibration.is_steady
}

get_calibration_mode :: proc(gm: ^Gamepad_Motion) -> Calibration_Mode_Set {
	return gm.current_calibration_mode
}

set_calibration_mode :: proc(gm: ^Gamepad_Motion, mode: Calibration_Mode_Set) {
	gm.current_calibration_mode = mode
}

reset_motion :: proc(gm: ^Gamepad_Motion) {
	motion_reset(&gm.motion)
}

@(private = "file")
push_sensor_samples :: proc(gm: ^Gamepad_Motion, gyro_x, gyro_y, gyro_z, accel_magnitude: f32) {
	gm.gyro_calibration.num_samples += 1
	gm.gyro_calibration.x += gyro_x
	gm.gyro_calibration.y += gyro_y
	gm.gyro_calibration.z += gyro_z
	gm.gyro_calibration.accel_magnitude += accel_magnitude
}

@(private = "file")
get_calibrated_sensor :: proc(gm: ^Gamepad_Motion) -> (gyro_offset_x, gyro_offset_y, gyro_offset_z, accel_magnitude: f32) {
	if gm.gyro_calibration.num_samples <= 0 {
		return 0, 0, 0, 1
	}
	inv := 1.0 / f32(gm.gyro_calibration.num_samples)
	return gm.gyro_calibration.x * inv,
		gm.gyro_calibration.y * inv,
		gm.gyro_calibration.z * inv,
		gm.gyro_calibration.accel_magnitude * inv
}
