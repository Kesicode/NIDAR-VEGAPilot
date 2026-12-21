#ifndef VP_QUAT_H
#define VP_QUAT_H

#include "vp_types.h"

/* Scalar-first quaternion element indices: q = (w, x, y, z) */
enum {
    VP_QUAT_W = 0,
    VP_QUAT_X = 1,
    VP_QUAT_Y = 2,
    VP_QUAT_Z = 3
};

/* Numerical safety thresholds */
#define VP_QUAT_NORM_EPS        1e-6f
#define VP_QUAT_UNIT_TOL        1e-4f
#define VP_QUAT_SMALL_ANGLE_RAD 1e-4f

/*
 * Attitude quaternion q_ned_from_body stored in scalar-first (w, x, y, z) order.
 * Maps vectors from Body FRD (+X Forward, +Y Right, +Z Down) into World NED
 * (+X North, +Y East, +Z Down) via v_ned = q * [0, v_body] * q*.
 */
typedef struct {
    float q[4];
} vp_quat_t;

typedef struct {
    float x;
    float y;
    float z;
} vp_vec3_t;

/* Set q to identity (1, 0, 0, 0). */
vp_status_t vp_quat_identity(vp_quat_t *q);

/* Normalize q in-place; rejects non-finite or near-zero norms without mutating q. */
vp_status_t vp_quat_normalize(vp_quat_t *q);

/* Compute quaternion conjugate q* = (w, -x, -y, -z); supports aliasing (q == out). */
vp_status_t vp_quat_conjugate(const vp_quat_t *q, vp_quat_t *out);

/* Hamilton product out = a (*) b; supports aliasing, does not silently normalize. */
vp_status_t vp_quat_mul(const vp_quat_t *a, const vp_quat_t *b, vp_quat_t *out);

/* Rotate Body FRD vector into World NED: v_ned = q * [0, v_body] * q*. Requires unit q. */
vp_status_t vp_quat_rotate_body_to_ned(
    const vp_quat_t *q_ned_from_body,
    const vp_vec3_t *v_body,
    vp_vec3_t *v_ned_out
);

/* Rotate World NED vector into Body FRD: v_body = q* * [0, v_ned] * q. Requires unit q. */
vp_status_t vp_quat_rotate_ned_to_body(
    const vp_quat_t *q_ned_from_body,
    const vp_vec3_t *v_ned,
    vp_vec3_t *v_body_out
);

/*
 * Extract intrinsic ZYX Euler angles in radians from unit q_ned_from_body:
 *   roll_rad  in (-pi, +pi]
 *   pitch_rad in [-pi/2, +pi/2]
 *   yaw_rad   in (-pi, +pi]
 */
vp_status_t vp_quat_to_euler_rad(
    const vp_quat_t *q_ned_from_body,
    float *roll_rad_out,
    float *pitch_rad_out,
    float *yaw_rad_out
);

/*
 * Propagate q_ned_from_body over dt_s using exponential map for piecewise-constant
 * Body FRD angular velocity gyro_body_rad_s (rad/s): q_dot = 0.5 * q (*) [0, omega].
 *
 * Input policy:
 *   - Rejects degenerate (near-zero norm) and non-finite starting quaternions.
 *   - Normalizes non-degenerate starting quaternion values before propagation.
 *   - Commits the updated quaternion only after successful propagation; caller state
 *     is preserved unchanged on any failure.
 */
vp_status_t vp_quat_propagate(
    vp_quat_t *q_ned_from_body,
    const vp_vec3_t *gyro_body_rad_s,
    float dt_s,
    float max_dt_s
);

#endif /* VP_QUAT_H */
