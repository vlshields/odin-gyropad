// Copyright (c) 2026 Vince Shields
// MIT license


package gyropad

import "core:math"

Vec3 :: [3]f32

Quat :: struct {
	w, x, y, z: f32,
}

QUAT_IDENTITY :: Quat {w = 1, x = 0, y = 0, z = 0}

angle_axis :: proc(angle, ax, ay, az: f32) -> Quat {
	half := angle * 0.5
	sin_half := math.sin(half)
	axis := vec3_normalize({ax, ay, az})
	return Quat {
		w = math.cos(half),
		x = axis.x * sin_half,
		y = axis.y * sin_half,
		z = axis.z * sin_half,
	}
}

quat_mul :: proc(a, b: Quat) -> Quat {
	return Quat {
		w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
		x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
	}
}

quat_normalize :: proc(q: Quat) -> Quat {
	l := math.sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z)
	f := 1.0 / l
	return Quat {w = q.w * f, x = q.x * f, y = q.y * f, z = q.z * f}
}

quat_inverse :: proc(q: Quat) -> Quat {
	return Quat {w = q.w, x = -q.x, y = -q.y, z = -q.z}
}

// Rotate v by quaternion q (q * v * q⁻¹).
vec3_rotate :: proc(v: Vec3, q: Quat) -> Vec3 {
	t := quat_mul(quat_mul(q, Quat {0, v.x, v.y, v.z}), quat_inverse(q))
	return {t.x, t.y, t.z}
}

vec3_length :: proc(v: Vec3) -> f32 {
	return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
}

vec3_length_squared :: proc(v: Vec3) -> f32 {
	return v.x * v.x + v.y * v.y + v.z * v.z
}

vec3_normalize :: proc(v: Vec3) -> Vec3 {
	l := vec3_length(v)
	if l == 0 {
		return v
	}
	return v * (1.0 / l)
}

vec3_dot :: proc(a, b: Vec3) -> f32 {
	return a.x * b.x + a.y * b.y + a.z * b.z
}

vec3_cross :: proc(a, b: Vec3) -> Vec3 {
	return {
		a.y * b.z - a.z * b.y,
		a.z * b.x - a.x * b.z,
		a.x * b.y - a.y * b.x,
	}
}

vec3_min :: proc(a, b: Vec3) -> Vec3 {
	return {min(a.x, b.x), min(a.y, b.y), min(a.z, b.z)}
}

vec3_max :: proc(a, b: Vec3) -> Vec3 {
	return {max(a.x, b.x), max(a.y, b.y), max(a.z, b.z)}
}

vec3_abs :: proc(v: Vec3) -> Vec3 {
	return {abs(v.x), abs(v.y), abs(v.z)}
}

vec3_lerp :: proc(a, b: Vec3, t: f32) -> Vec3 {
	return a + (b - a) * t
}

vec3_lerp_vec :: proc(a, b, t: Vec3) -> Vec3 {
	return {
		a.x + (b.x - a.x) * t.x,
		a.y + (b.y - a.y) * t.y,
		a.z + (b.z - a.z) * t.z,
	}
}
