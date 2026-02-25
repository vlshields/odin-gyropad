package gyropad

import "core:math"

Calibration_Mode :: enum u8 {
	Stillness,
	Sensor_Fusion,
}

Calibration_Mode_Set :: bit_set[Calibration_Mode; u8]

Gyro_Calibration :: struct {
	x, y, z:        f32,
	accel_magnitude: f32,
	num_samples:     int,
}

Sensor_Min_Max_Window :: struct {
	min_gyro, max_gyro, mean_gyro:    Vec3,
	min_accel, max_accel, mean_accel: Vec3,
	start_accel:                      Vec3,
	num_samples:                      int,
	time_sampled:                     f32,
}

sensor_window_reset :: proc(w: ^Sensor_Min_Max_Window, remainder: f32) {
	w.num_samples = 0
	w.time_sampled = remainder
}

sensor_window_add_sample :: proc(w: ^Sensor_Min_Max_Window, in_gyro, in_accel: Vec3, delta_time: f32) {
	if w.num_samples == 0 {
		w.max_gyro = in_gyro
		w.min_gyro = in_gyro
		w.mean_gyro = in_gyro
		w.max_accel = in_accel
		w.min_accel = in_accel
		w.mean_accel = in_accel
		w.start_accel = in_accel
		w.num_samples = 1
		w.time_sampled += delta_time
		return
	}

	w.max_gyro = vec3_max(w.max_gyro, in_gyro)
	w.min_gyro = vec3_min(w.min_gyro, in_gyro)
	w.max_accel = vec3_max(w.max_accel, in_accel)
	w.min_accel = vec3_min(w.min_accel, in_accel)

	w.num_samples += 1
	w.time_sampled += delta_time

	n := f32(w.num_samples)
	gyro_d := in_gyro - w.mean_gyro
	w.mean_gyro += gyro_d * (1.0 / n)
	accel_d := in_accel - w.mean_accel
	w.mean_accel += accel_d * (1.0 / n)
}

sensor_window_get_mid_gyro :: proc(w: ^Sensor_Min_Max_Window) -> Vec3 {
	return w.mean_gyro
}

Auto_Calibration :: struct {
	min_max_window:                  Sensor_Min_Max_Window,
	smoothed_angular_velocity_gyro:  Vec3,
	smoothed_angular_velocity_accel: Vec3,
	smoothed_previous_accel:         Vec3,
	previous_accel:                  Vec3,
	confidence:                      f32,
	is_steady:                       bool,
	min_delta_gyro:                  Vec3,
	min_delta_accel:                 Vec3,
	recalibrate_threshold:           f32,
	sensor_fusion_skipped_time:      f32,
	time_steady_sensor_fusion:       f32,
	time_steady_stillness:           f32,
	calibration_data:                ^Gyro_Calibration,
	settings:                        ^Gamepad_Motion_Settings,
}

auto_calibration_reset :: proc(ac: ^Auto_Calibration) {
	sensor_window_reset(&ac.min_max_window, 0)
	ac.confidence = 0
	ac.is_steady = false
	ac.min_delta_gyro = {1, 1, 1}
	ac.min_delta_accel = {0.25, 0.25, 0.25}
	ac.recalibrate_threshold = 1
	ac.sensor_fusion_skipped_time = 0
	ac.time_steady_sensor_fusion = 0
	ac.time_steady_stillness = 0
}

auto_calibration_add_sample_stillness :: proc(
	ac: ^Auto_Calibration,
	in_gyro, in_accel: Vec3,
	delta_time: f32,
	do_sensor_fusion: bool,
) -> bool {
	if in_gyro == {} && in_accel == {} {
		return false
	}
	if ac.settings == nil || ac.calibration_data == nil {
		return false
	}

	s := ac.settings
	stillness_cal_half_time := s.stillness_calibration_half_time * ac.confidence

	sensor_window_add_sample(&ac.min_max_window, in_gyro, in_accel, delta_time)

	gyro_delta := ac.min_max_window.max_gyro - ac.min_max_window.min_gyro
	accel_delta := ac.min_max_window.max_accel - ac.min_max_window.min_accel

	calibrated := false
	is_steady := false

	climb_this_tick := Vec3 {1, 1, 1} * (s.stillness_sample_deterioration_rate * delta_time)

	if s.stillness_gyro_delta < 0 {
		if ac.confidence < 1 {
			ac.min_delta_gyro += climb_this_tick
		}
	} else {
		d := s.stillness_gyro_delta
		ac.min_delta_gyro = {d, d, d}
	}

	if s.stillness_accel_delta < 0 {
		if ac.confidence < 1 {
			ac.min_delta_accel += climb_this_tick
		}
	} else {
		d := s.stillness_accel_delta
		ac.min_delta_accel = {d, d, d}
	}

	if ac.min_max_window.num_samples >= s.min_stillness_samples &&
	   ac.min_max_window.time_sampled >= s.min_stillness_collection_time {
		ac.min_delta_gyro = vec3_min(ac.min_delta_gyro, gyro_delta)
		ac.min_delta_accel = vec3_min(ac.min_delta_accel, accel_delta)
	} else {
		ac.recalibrate_threshold = min(
			ac.recalibrate_threshold + s.stillness_error_climb_rate * delta_time,
			s.max_stillness_error,
		)
		return false
	}

	thresh := ac.recalibrate_threshold
	if gyro_delta.x <= ac.min_delta_gyro.x * thresh &&
	   gyro_delta.y <= ac.min_delta_gyro.y * thresh &&
	   gyro_delta.z <= ac.min_delta_gyro.z * thresh &&
	   accel_delta.x <= ac.min_delta_accel.x * thresh &&
	   accel_delta.y <= ac.min_delta_accel.y * thresh &&
	   accel_delta.z <= ac.min_delta_accel.z * thresh {

		if ac.min_max_window.num_samples >= s.min_stillness_samples &&
		   ac.min_max_window.time_sampled >= s.min_stillness_correction_time {

			ac.time_steady_stillness = min(
				ac.time_steady_stillness + delta_time,
				s.stillness_calibration_ease_in_time,
			)
			calibration_ease_in: f32 = 1 if s.stillness_calibration_ease_in_time <= 0 else ac.time_steady_stillness / s.stillness_calibration_ease_in_time

			calibrated_gyro := sensor_window_get_mid_gyro(&ac.min_max_window)

			cd := ac.calibration_data
			n := max(f32(cd.num_samples), 1)
			old_gyro_bias := Vec3 {cd.x, cd.y, cd.z} * (1.0 / n)

			stillness_lerp := f32(0) if stillness_cal_half_time <= 0 else math.exp(-calibration_ease_in * delta_time / stillness_cal_half_time * math.LN2)

			new_gyro_bias := vec3_lerp(calibrated_gyro, old_gyro_bias, stillness_lerp)
			ac.confidence = min(ac.confidence + delta_time * s.stillness_confidence_rate, 1)
			is_steady = true

			if do_sensor_fusion {
				previous_normal := vec3_normalize(ac.min_max_window.start_accel)
				this_normal := vec3_normalize(in_accel)
				angular_velocity := vec3_cross(this_normal, previous_normal)
				cross_length := vec3_length(angular_velocity)
				if cross_length > 0 {
					this_dot_prev := clamp(vec3_dot(this_normal, previous_normal), f32(-1), f32(1))
					angle_change := math.acos(this_dot_prev) * 180.0 / math.PI
					angle_per_second := angle_change / ac.min_max_window.time_sampled
					angular_velocity = angular_velocity * (angle_per_second / cross_length)
				}

				axis_cal_strength := vec3_abs(this_normal)
				sensor_fusion_bias := vec3_lerp(
					calibrated_gyro - angular_velocity,
					old_gyro_bias,
					stillness_lerp,
				)

				if axis_cal_strength.x <= 0.7 {
					new_gyro_bias.x = sensor_fusion_bias.x
				}
				if axis_cal_strength.y <= 0.7 {
					new_gyro_bias.y = sensor_fusion_bias.y
				}
				if axis_cal_strength.z <= 0.7 {
					new_gyro_bias.z = sensor_fusion_bias.z
				}
			}

			cd.x = new_gyro_bias.x
			cd.y = new_gyro_bias.y
			cd.z = new_gyro_bias.z
			cd.accel_magnitude = vec3_length(ac.min_max_window.mean_accel)
			cd.num_samples = 1

			calibrated = true
		} else {
			ac.recalibrate_threshold = min(
				ac.recalibrate_threshold + s.stillness_error_climb_rate * delta_time,
				s.max_stillness_error,
			)
		}
	} else if ac.time_steady_stillness > 0 {
		ac.recalibrate_threshold -= s.stillness_error_drop_on_recalibrate
		if ac.recalibrate_threshold < 1 {
			ac.recalibrate_threshold = 1
		}
		ac.time_steady_stillness = 0
		sensor_window_reset(&ac.min_max_window, 0)
	} else {
		ac.recalibrate_threshold = min(
			ac.recalibrate_threshold + s.stillness_error_climb_rate * delta_time,
			s.max_stillness_error,
		)
		sensor_window_reset(&ac.min_max_window, 0)
	}

	ac.is_steady = is_steady
	return calibrated
}

auto_calibration_no_sample_stillness :: proc(ac: ^Auto_Calibration) {
	sensor_window_reset(&ac.min_max_window, 0)
}

auto_calibration_add_sample_sensor_fusion :: proc(
	ac: ^Auto_Calibration,
	in_gyro, in_accel: Vec3,
	delta_time: f32,
) -> bool {
	if delta_time <= 0 {
		return false
	}

	if in_gyro == {} && in_accel == {} {
		ac.time_steady_sensor_fusion = 0
		ac.sensor_fusion_skipped_time = 0
		ac.previous_accel = {}
		ac.smoothed_previous_accel = {}
		ac.smoothed_angular_velocity_gyro = {}
		ac.smoothed_angular_velocity_accel = {}
		return false
	}

	if ac.previous_accel == {} {
		ac.time_steady_sensor_fusion = 0
		ac.sensor_fusion_skipped_time = 0
		ac.previous_accel = in_accel
		ac.smoothed_previous_accel = in_accel
		ac.smoothed_angular_velocity_gyro = {}
		ac.smoothed_angular_velocity_accel = {}
		return false
	}

	if in_accel == ac.previous_accel {
		ac.sensor_fusion_skipped_time += delta_time
		return false
	}

	if ac.settings == nil {
		return false
	}

	s := ac.settings
	cd := ac.calibration_data

	dt := delta_time + ac.sensor_fusion_skipped_time
	ac.sensor_fusion_skipped_time = 0

	calibrated := false
	is_steady := false

	smoothing_lerp := math.exp(-s.sensor_fusion_calibration_smoothing_strength * dt * math.LN2)

	previous_gyro := ac.smoothed_angular_velocity_gyro
	ac.smoothed_angular_velocity_gyro = vec3_lerp(in_gyro, ac.smoothed_angular_velocity_gyro, smoothing_lerp)
	gyro_accel_mag := vec3_length(ac.smoothed_angular_velocity_gyro - previous_gyro) / dt

	previous_normal := vec3_normalize(ac.smoothed_previous_accel)
	this_accel := vec3_lerp(in_accel, ac.smoothed_previous_accel, smoothing_lerp)
	this_normal := vec3_normalize(this_accel)

	angular_velocity := vec3_cross(this_normal, previous_normal)
	cross_length := vec3_length(angular_velocity)
	if cross_length > 0 {
		this_dot_prev := clamp(vec3_dot(this_normal, previous_normal), f32(-1), f32(1))
		angle_change := math.acos(this_dot_prev) * 180.0 / math.PI
		angle_per_second := angle_change / dt
		angular_velocity = angular_velocity * (angle_per_second / cross_length)
	}
	ac.smoothed_angular_velocity_accel = angular_velocity

	if gyro_accel_mag > s.sensor_fusion_angular_acceleration_threshold || cd == nil {
		ac.time_steady_sensor_fusion = 0
	} else {
		sf_cal_half_time := s.sensor_fusion_calibration_half_time * ac.confidence

		ac.time_steady_sensor_fusion = min(
			ac.time_steady_sensor_fusion + dt,
			s.sensor_fusion_calibration_ease_in_time,
		)
		calibration_ease_in: f32 = 1 if s.sensor_fusion_calibration_ease_in_time <= 0 else ac.time_steady_sensor_fusion / s.sensor_fusion_calibration_ease_in_time

		n := max(f32(cd.num_samples), 1)
		old_gyro_bias := Vec3 {cd.x, cd.y, cd.z} * (1.0 / n)

		sf_lerp := f32(0) if sf_cal_half_time <= 0 else math.exp(-calibration_ease_in * dt / sf_cal_half_time * math.LN2)

		new_gyro_bias := vec3_lerp(
			ac.smoothed_angular_velocity_gyro - ac.smoothed_angular_velocity_accel,
			old_gyro_bias,
			sf_lerp,
		)
		ac.confidence = min(ac.confidence + dt * s.sensor_fusion_confidence_rate, 1)
		is_steady = true

		axis_cal_strength := vec3_abs(this_normal)
		if axis_cal_strength.x > 0.7 {
			axis_cal_strength.x = 1
		}
		if axis_cal_strength.y > 0.7 {
			axis_cal_strength.y = 1
		}
		if axis_cal_strength.z > 0.7 {
			axis_cal_strength.z = 1
		}
		new_gyro_bias = vec3_lerp_vec(
			new_gyro_bias,
			old_gyro_bias,
			vec3_min(axis_cal_strength, Vec3 {1, 1, 1}),
		)

		cd.x = new_gyro_bias.x
		cd.y = new_gyro_bias.y
		cd.z = new_gyro_bias.z
		cd.accel_magnitude = vec3_length(this_accel)
		cd.num_samples = 1

		calibrated = true
	}

	ac.smoothed_previous_accel = this_accel
	ac.previous_accel = in_accel
	ac.is_steady = is_steady

	return calibrated
}

auto_calibration_no_sample_sensor_fusion :: proc(ac: ^Auto_Calibration) {
	ac.time_steady_sensor_fusion = 0
	ac.sensor_fusion_skipped_time = 0
	ac.previous_accel = {}
	ac.smoothed_previous_accel = {}
	ac.smoothed_angular_velocity_gyro = {}
	ac.smoothed_angular_velocity_accel = {}
}
