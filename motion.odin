package gyropad

import "core:math"

SHORT_STEADINESS_HALF_TIME :: f32(0.25)
LONG_STEADINESS_HALF_TIME :: f32(1.0)

Motion :: struct {
	quaternion:   Quat,
	accel:        Vec3,
	grav:         Vec3,
	smooth_accel: Vec3,
	shakiness:    f32,
	settings:     ^Gamepad_Motion_Settings,
}

motion_reset :: proc(m: ^Motion) {
	m.quaternion = QUAT_IDENTITY
	m.accel = {}
	m.grav = {}
	m.smooth_accel = {}
	m.shakiness = 0
}

motion_update :: proc(
	m: ^Motion,
	in_gyro_x, in_gyro_y, in_gyro_z: f32,
	in_accel_x, in_accel_y, in_accel_z: f32,
	gravity_length, delta_time: f32,
) {
	if m.settings == nil {
		return
	}

	s := m.settings

	axis := Vec3 {in_gyro_x, in_gyro_y, in_gyro_z}
	accel := Vec3 {in_accel_x, in_accel_y, in_accel_z}
	angle_speed := vec3_length(axis) * math.PI / 180.0
	angle := angle_speed * delta_time

	rotation := angle_axis(angle, axis.x, axis.y, axis.z)
	m.quaternion = quat_mul(m.quaternion, rotation)

	accel_magnitude := vec3_length(accel)
	if accel_magnitude > 0 {
		accel_norm := accel * (1.0 / accel_magnitude)

		m.smooth_accel = vec3_rotate(m.smooth_accel, quat_inverse(rotation))

		smooth_factor: f32 = 0 if SHORT_STEADINESS_HALF_TIME <= 0 else math.exp(-delta_time / SHORT_STEADINESS_HALF_TIME * math.LN2)
		m.shakiness *= smooth_factor
		m.shakiness = max(m.shakiness, vec3_length(accel - m.smooth_accel))
		m.smooth_accel = vec3_lerp(accel, m.smooth_accel, smooth_factor)

		m.grav = vec3_rotate(m.grav, quat_inverse(rotation))

		grav_to_accel := (accel_norm * -gravity_length) - m.grav
		grav_to_accel_dir := vec3_normalize(grav_to_accel)

		grav_correction_speed: f32
		if s.gravity_correction_shakiness_min_threshold < s.gravity_correction_shakiness_max_threshold {
			grav_correction_speed =
				s.gravity_correction_still_speed +
				(s.gravity_correction_shaky_speed - s.gravity_correction_still_speed) *
					clamp(
						(m.shakiness - s.gravity_correction_shakiness_min_threshold) /
						(s.gravity_correction_shakiness_max_threshold - s.gravity_correction_shakiness_min_threshold),
						0,
						1,
					)
		} else {
			grav_correction_speed = s.gravity_correction_still_speed if m.shakiness < s.gravity_correction_shakiness_max_threshold else s.gravity_correction_shaky_speed
		}

		gyro_grav_correction_limit := max(
			angle_speed * s.gravity_correction_gyro_factor,
			s.gravity_correction_minimum_speed,
		)
		if grav_correction_speed > gyro_grav_correction_limit {
			close_enough_factor: f32
			if s.gravity_correction_gyro_min_threshold < s.gravity_correction_gyro_max_threshold {
				close_enough_factor = clamp(
					(vec3_length(grav_to_accel) - s.gravity_correction_gyro_min_threshold) /
					(s.gravity_correction_gyro_max_threshold - s.gravity_correction_gyro_min_threshold),
					0,
					1,
				)
			} else {
				close_enough_factor = 0 if vec3_length(grav_to_accel) < s.gravity_correction_gyro_max_threshold else 1
			}
			grav_correction_speed =
				gyro_grav_correction_limit +
				(grav_correction_speed - gyro_grav_correction_limit) * close_enough_factor
		}

		grav_to_accel_delta := grav_to_accel_dir * (grav_correction_speed * delta_time)
		if vec3_length_squared(grav_to_accel_delta) < vec3_length_squared(grav_to_accel) {
			m.grav += grav_to_accel_delta
		} else {
			m.grav = accel_norm * -gravity_length
		}

		gravity_direction := vec3_rotate(vec3_normalize(m.grav), quat_inverse(m.quaternion))
		error_angle := math.acos(clamp(vec3_dot(Vec3 {0, -1, 0}, gravity_direction), f32(-1), f32(1)))
		flattened := vec3_cross(Vec3 {0, -1, 0}, gravity_direction)
		correction_quat := angle_axis(error_angle, flattened.x, flattened.y, flattened.z)
		m.quaternion = quat_mul(m.quaternion, correction_quat)

		m.accel = accel + m.grav
	} else {
		m.grav = vec3_rotate(m.grav, quat_inverse(rotation))
		m.accel = m.grav
	}

	m.quaternion = quat_normalize(m.quaternion)
}
