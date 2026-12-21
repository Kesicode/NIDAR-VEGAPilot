#include "vp_quat.h"
#include <math.h>
#include <stddef.h>

#define VP_QUAT_PI_F 3.14159265358979323846f

static bool quat_is_finite(const vp_quat_t *q) {
    return isfinite(q->q[VP_QUAT_W]) && isfinite(q->q[VP_QUAT_X]) &&
           isfinite(q->q[VP_QUAT_Y]) && isfinite(q->q[VP_QUAT_Z]);
}

static bool vec3_is_finite(const vp_vec3_t *v) {
    return isfinite(v->x) && isfinite(v->y) && isfinite(v->z);
}

static vp_status_t quat_require_unit(const vp_quat_t *q) {
    if (!quat_is_finite(q)) {
        return VP_ERR_NAN;
    }
    float norm_sq = q->q[VP_QUAT_W] * q->q[VP_QUAT_W] +
                    q->q[VP_QUAT_X] * q->q[VP_QUAT_X] +
                    q->q[VP_QUAT_Y] * q->q[VP_QUAT_Y] +
                    q->q[VP_QUAT_Z] * q->q[VP_QUAT_Z];
    if (!isfinite(norm_sq)) {
        return VP_ERR_NAN;
    }
    if (norm_sq < (VP_QUAT_NORM_EPS * VP_QUAT_NORM_EPS)) {
        return VP_ERR_INVALID_ARG;
    }
    float norm = sqrtf(norm_sq);
    if (!isfinite(norm)) {
        return VP_ERR_NAN;
    }
    if (fabsf(norm - 1.0f) > VP_QUAT_UNIT_TOL) {
        return VP_ERR_INVALID_ARG;
    }
    return VP_OK;
}

static float clamp_unit_f32(float v) {
    if (v < -1.0f) {
        return -1.0f;
    }
    if (v > 1.0f) {
        return 1.0f;
    }
    return v;
}

static float canonicalize_pi(float angle_rad) {
    if (angle_rad <= -VP_QUAT_PI_F + 1e-7f) {
        return VP_QUAT_PI_F;
    }
    if (angle_rad == 0.0f) {
        return 0.0f;
    }
    return angle_rad;
}

vp_status_t vp_quat_identity(vp_quat_t *q) {
    if (q == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    q->q[VP_QUAT_W] = 1.0f;
    q->q[VP_QUAT_X] = 0.0f;
    q->q[VP_QUAT_Y] = 0.0f;
    q->q[VP_QUAT_Z] = 0.0f;
    return VP_OK;
}

vp_status_t vp_quat_normalize(vp_quat_t *q) {
    if (q == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!quat_is_finite(q)) {
        return VP_ERR_NAN;
    }

    float norm_sq = q->q[VP_QUAT_W] * q->q[VP_QUAT_W] +
                    q->q[VP_QUAT_X] * q->q[VP_QUAT_X] +
                    q->q[VP_QUAT_Y] * q->q[VP_QUAT_Y] +
                    q->q[VP_QUAT_Z] * q->q[VP_QUAT_Z];
    if (!isfinite(norm_sq)) {
        return VP_ERR_NAN;
    }
    if (norm_sq < (VP_QUAT_NORM_EPS * VP_QUAT_NORM_EPS)) {
        return VP_ERR_INVALID_ARG;
    }

    float inv_norm = 1.0f / sqrtf(norm_sq);
    if (!isfinite(inv_norm)) {
        return VP_ERR_NAN;
    }

    vp_quat_t cand;
    cand.q[VP_QUAT_W] = q->q[VP_QUAT_W] * inv_norm;
    cand.q[VP_QUAT_X] = q->q[VP_QUAT_X] * inv_norm;
    cand.q[VP_QUAT_Y] = q->q[VP_QUAT_Y] * inv_norm;
    cand.q[VP_QUAT_Z] = q->q[VP_QUAT_Z] * inv_norm;
    if (!quat_is_finite(&cand)) {
        return VP_ERR_NAN;
    }

    *q = cand;
    return VP_OK;
}

vp_status_t vp_quat_conjugate(const vp_quat_t *q, vp_quat_t *out) {
    if (q == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!quat_is_finite(q)) {
        return VP_ERR_NAN;
    }

    vp_quat_t cand;
    cand.q[VP_QUAT_W] = q->q[VP_QUAT_W];
    cand.q[VP_QUAT_X] = -q->q[VP_QUAT_X];
    cand.q[VP_QUAT_Y] = -q->q[VP_QUAT_Y];
    cand.q[VP_QUAT_Z] = -q->q[VP_QUAT_Z];
    *out = cand;
    return VP_OK;
}

vp_status_t vp_quat_mul(const vp_quat_t *a, const vp_quat_t *b, vp_quat_t *out) {
    if (a == NULL || b == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!quat_is_finite(a) || !quat_is_finite(b)) {
        return VP_ERR_NAN;
    }

    float aw = a->q[VP_QUAT_W];
    float ax = a->q[VP_QUAT_X];
    float ay = a->q[VP_QUAT_Y];
    float az = a->q[VP_QUAT_Z];

    float bw = b->q[VP_QUAT_W];
    float bx = b->q[VP_QUAT_X];
    float by = b->q[VP_QUAT_Y];
    float bz = b->q[VP_QUAT_Z];

    vp_quat_t cand;
    cand.q[VP_QUAT_W] = aw * bw - ax * bx - ay * by - az * bz;
    cand.q[VP_QUAT_X] = aw * bx + ax * bw + ay * bz - az * by;
    cand.q[VP_QUAT_Y] = aw * by - ax * bz + ay * bw + az * bx;
    cand.q[VP_QUAT_Z] = aw * bz + ax * by - ay * bx + az * bw;
    if (!quat_is_finite(&cand)) {
        return VP_ERR_NAN;
    }

    *out = cand;
    return VP_OK;
}

vp_status_t vp_quat_rotate_body_to_ned(
    const vp_quat_t *q_ned_from_body,
    const vp_vec3_t *v_body,
    vp_vec3_t *v_ned_out
) {
    if (q_ned_from_body == NULL || v_body == NULL || v_ned_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t st = quat_require_unit(q_ned_from_body);
    if (st != VP_OK) {
        return st;
    }
    if (!vec3_is_finite(v_body)) {
        return VP_ERR_NAN;
    }

    vp_quat_t q_conj;
    st = vp_quat_conjugate(q_ned_from_body, &q_conj);
    if (st != VP_OK) {
        return st;
    }

    vp_quat_t q_vec;
    q_vec.q[VP_QUAT_W] = 0.0f;
    q_vec.q[VP_QUAT_X] = v_body->x;
    q_vec.q[VP_QUAT_Y] = v_body->y;
    q_vec.q[VP_QUAT_Z] = v_body->z;

    vp_quat_t q_tmp;
    st = vp_quat_mul(q_ned_from_body, &q_vec, &q_tmp);
    if (st != VP_OK) {
        return st;
    }
    vp_quat_t q_res;
    st = vp_quat_mul(&q_tmp, &q_conj, &q_res);
    if (st != VP_OK) {
        return st;
    }

    v_ned_out->x = q_res.q[VP_QUAT_X];
    v_ned_out->y = q_res.q[VP_QUAT_Y];
    v_ned_out->z = q_res.q[VP_QUAT_Z];
    return VP_OK;
}

vp_status_t vp_quat_rotate_ned_to_body(
    const vp_quat_t *q_ned_from_body,
    const vp_vec3_t *v_ned,
    vp_vec3_t *v_body_out
) {
    if (q_ned_from_body == NULL || v_ned == NULL || v_body_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t st = quat_require_unit(q_ned_from_body);
    if (st != VP_OK) {
        return st;
    }
    if (!vec3_is_finite(v_ned)) {
        return VP_ERR_NAN;
    }

    vp_quat_t q_conj;
    st = vp_quat_conjugate(q_ned_from_body, &q_conj);
    if (st != VP_OK) {
        return st;
    }

    vp_quat_t q_vec;
    q_vec.q[VP_QUAT_W] = 0.0f;
    q_vec.q[VP_QUAT_X] = v_ned->x;
    q_vec.q[VP_QUAT_Y] = v_ned->y;
    q_vec.q[VP_QUAT_Z] = v_ned->z;

    vp_quat_t q_tmp;
    st = vp_quat_mul(&q_conj, &q_vec, &q_tmp);
    if (st != VP_OK) {
        return st;
    }
    vp_quat_t q_res;
    st = vp_quat_mul(&q_tmp, q_ned_from_body, &q_res);
    if (st != VP_OK) {
        return st;
    }

    v_body_out->x = q_res.q[VP_QUAT_X];
    v_body_out->y = q_res.q[VP_QUAT_Y];
    v_body_out->z = q_res.q[VP_QUAT_Z];
    return VP_OK;
}

vp_status_t vp_quat_to_euler_rad(
    const vp_quat_t *q_ned_from_body,
    float *roll_rad_out,
    float *pitch_rad_out,
    float *yaw_rad_out
) {
    if (q_ned_from_body == NULL || roll_rad_out == NULL ||
        pitch_rad_out == NULL || yaw_rad_out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_status_t st = quat_require_unit(q_ned_from_body);
    if (st != VP_OK) {
        return st;
    }

    float w = q_ned_from_body->q[VP_QUAT_W];
    float x = q_ned_from_body->q[VP_QUAT_X];
    float y = q_ned_from_body->q[VP_QUAT_Y];
    float z = q_ned_from_body->q[VP_QUAT_Z];

    float sinr_cosp = 2.0f * (w * x + y * z);
    float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    float roll = atan2f(sinr_cosp, cosr_cosp);

    float sinp = clamp_unit_f32(2.0f * (w * y - z * x));
    float pitch = asinf(sinp);

    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    float yaw = atan2f(siny_cosp, cosy_cosp);

    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        return VP_ERR_NAN;
    }

    *roll_rad_out = canonicalize_pi(roll);
    *pitch_rad_out = pitch;
    *yaw_rad_out = canonicalize_pi(yaw);
    return VP_OK;
}

vp_status_t vp_quat_propagate(
    vp_quat_t *q_ned_from_body,
    const vp_vec3_t *gyro_body_rad_s,
    float dt_s,
    float max_dt_s
) {
    if (q_ned_from_body == NULL || gyro_body_rad_s == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!quat_is_finite(q_ned_from_body) || !vec3_is_finite(gyro_body_rad_s) ||
        !isfinite(dt_s) || !isfinite(max_dt_s)) {
        return VP_ERR_NAN;
    }
    if (dt_s <= 0.0f || max_dt_s <= 0.0f || dt_s > max_dt_s) {
        return VP_ERR_INVALID_ARG;
    }

    vp_quat_t q_base = *q_ned_from_body;
    vp_status_t st = vp_quat_normalize(&q_base);
    if (st != VP_OK) {
        return st;
    }

    float dtheta_x = gyro_body_rad_s->x * dt_s;
    float dtheta_y = gyro_body_rad_s->y * dt_s;
    float dtheta_z = gyro_body_rad_s->z * dt_s;
    float theta_sq = dtheta_x * dtheta_x + dtheta_y * dtheta_y + dtheta_z * dtheta_z;
    if (!isfinite(theta_sq)) {
        return VP_ERR_NAN;
    }

    float theta = sqrtf(theta_sq);
    float dq_w;
    float scale;
    if (theta < VP_QUAT_SMALL_ANGLE_RAD) {
        /* Taylor series for cos(theta/2) and sin(theta/2)/theta near theta = 0 */
        dq_w = 1.0f - (theta_sq * 0.125f);
        scale = 0.5f - (theta_sq / 48.0f);
    } else {
        float half_theta = 0.5f * theta;
        dq_w = cosf(half_theta);
        scale = sinf(half_theta) / theta;
    }

    vp_quat_t dq;
    dq.q[VP_QUAT_W] = dq_w;
    dq.q[VP_QUAT_X] = dtheta_x * scale;
    dq.q[VP_QUAT_Y] = dtheta_y * scale;
    dq.q[VP_QUAT_Z] = dtheta_z * scale;

    vp_quat_t cand;
    st = vp_quat_mul(&q_base, &dq, &cand);
    if (st != VP_OK) {
        return st;
    }
    st = vp_quat_normalize(&cand);
    if (st != VP_OK) {
        return st;
    }

    *q_ned_from_body = cand;
    return VP_OK;
}
