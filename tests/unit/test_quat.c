#include "vp_test.h"
#include "vp_quat.h"
#include <math.h>

#define QUAT_PI_F     3.14159265358979323846f
#define TOL_EXACT       1e-6
#define TOL_ROT         1e-5
#define TOL_SINGULARITY 5e-4 /* asinf(1 - 1 ULP) ~ pi/2 - sqrt(2 * ULP) in float32 */
#define TOL_PROP_STEP   1e-4
#define TOL_PROP_LONG   1e-3

static vp_quat_t make_axis_angle(float ax, float ay, float az, float angle_rad) {
    float half = 0.5f * angle_rad;
    float s = sinf(half);
    vp_quat_t q;
    q.q[VP_QUAT_W] = cosf(half);
    q.q[VP_QUAT_X] = ax * s;
    q.q[VP_QUAT_Y] = ay * s;
    q.q[VP_QUAT_Z] = az * s;
    return q;
}

static float quat_norm(const vp_quat_t *q) {
    return sqrtf(q->q[0] * q->q[0] + q->q[1] * q->q[1] +
                 q->q[2] * q->q[2] + q->q[3] * q->q[3]);
}

static float vec3_norm(const vp_vec3_t *v) {
    return sqrtf(v->x * v->x + v->y * v->y + v->z * v->z);
}

static float vec3_dot(const vp_vec3_t *a, const vp_vec3_t *b) {
    return a->x * b->x + a->y * b->y + a->z * b->z;
}

static vp_vec3_t vec3_cross(const vp_vec3_t *a, const vp_vec3_t *b) {
    vp_vec3_t out;
    out.x = a->y * b->z - a->z * b->y;
    out.y = a->z * b->x - a->x * b->z;
    out.z = a->x * b->y - a->y * b->x;
    return out;
}

typedef struct {
    const char *label;
    vp_quat_t q;
    vp_vec3_t v_body;
    vp_vec3_t v_ned_exp;
    vp_vec3_t g_body_exp;
} coord_ref_case_t;

int main(void) {
    /* 1. Identity */
    vp_quat_t q;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    VP_ASSERT_NEAR(1.0, q.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Z], TOL_EXACT);

    /* 2. Normalization */
    vp_quat_t q_unnorm = { { 1.0f, 1.0f, 1.0f, 1.0f } };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_normalize(&q_unnorm));
    VP_ASSERT_NEAR(0.5, q_unnorm.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, q_unnorm.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, q_unnorm.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, q_unnorm.q[VP_QUAT_Z], TOL_EXACT);
    VP_ASSERT_NEAR(1.0, quat_norm(&q_unnorm), TOL_EXACT);

    /* 3. Conjugation */
    vp_quat_t q_c_in = { { 0.5f, 0.5f, -0.5f, 0.5f } };
    vp_quat_t q_conj;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_conjugate(&q_c_in, &q_conj));
    VP_ASSERT_NEAR(0.5, q_conj.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(-0.5, q_conj.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.5, q_conj.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(-0.5, q_conj.q[VP_QUAT_Z], TOL_EXACT);

    vp_quat_t q_prod;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&q_c_in, &q_conj, &q_prod));
    VP_ASSERT_NEAR(1.0, q_prod.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q_prod.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q_prod.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q_prod.q[VP_QUAT_Z], TOL_EXACT);

    /* 4 & 5. Hamilton multiplication & non-commutativity: i*j = k, j*i = -k */
    vp_quat_t qi = { { 0.0f, 1.0f, 0.0f, 0.0f } };
    vp_quat_t qj = { { 0.0f, 0.0f, 1.0f, 0.0f } };
    vp_quat_t qij, qji;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&qi, &qj, &qij));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&qj, &qi, &qji));
    VP_ASSERT_NEAR(0.0, qij.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, qij.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, qij.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(1.0, qij.q[VP_QUAT_Z], TOL_EXACT);
    VP_ASSERT_NEAR(-1.0, qji.q[VP_QUAT_Z], TOL_EXACT);

    /* 6. Aliasing (conjugate, mul, rotate) */
    vp_quat_t q_alias = q_c_in;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_conjugate(&q_alias, &q_alias));
    VP_ASSERT_NEAR(-0.5, q_alias.q[VP_QUAT_X], TOL_EXACT);
    vp_quat_t q_mul_alias = qi;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&q_mul_alias, &qj, &q_mul_alias));
    VP_ASSERT_NEAR(1.0, q_mul_alias.q[VP_QUAT_Z], TOL_EXACT);

    /* 7 & 8. Positive and negative 90-degree rotations around each axis + inverse */
    const float half_pi = 0.5f * QUAT_PI_F;
    vp_quat_t qr_pos = make_axis_angle(1.0f, 0.0f, 0.0f, half_pi);
    vp_quat_t qr_neg = make_axis_angle(1.0f, 0.0f, 0.0f, -half_pi);
    vp_vec3_t vy = { 0.0f, 1.0f, 0.0f };
    vp_vec3_t v_out, v_back;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qr_pos, &vy, &v_out));
    VP_ASSERT_NEAR(0.0, v_out.x, TOL_ROT);
    VP_ASSERT_NEAR(0.0, v_out.y, TOL_ROT);
    VP_ASSERT_NEAR(1.0, v_out.z, TOL_ROT);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&qr_pos, &v_out, &v_back));
    VP_ASSERT_NEAR(0.0, v_back.x, TOL_ROT);
    VP_ASSERT_NEAR(1.0, v_back.y, TOL_ROT);
    VP_ASSERT_NEAR(0.0, v_back.z, TOL_ROT);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qr_neg, &vy, &v_out));
    VP_ASSERT_NEAR(-1.0, v_out.z, TOL_ROT);

    vp_quat_t qp_pos = make_axis_angle(0.0f, 1.0f, 0.0f, half_pi);
    vp_quat_t qp_neg = make_axis_angle(0.0f, 1.0f, 0.0f, -half_pi);
    vp_vec3_t vx = { 1.0f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qp_pos, &vx, &v_out));
    VP_ASSERT_NEAR(0.0, v_out.x, TOL_ROT);
    VP_ASSERT_NEAR(0.0, v_out.y, TOL_ROT);
    VP_ASSERT_NEAR(-1.0, v_out.z, TOL_ROT);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qp_neg, &vx, &v_out));
    VP_ASSERT_NEAR(1.0, v_out.z, TOL_ROT);

    vp_quat_t qy_pos = make_axis_angle(0.0f, 0.0f, 1.0f, half_pi);
    vp_quat_t qy_neg = make_axis_angle(0.0f, 0.0f, 1.0f, -half_pi);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qy_pos, &vx, &v_out));
    VP_ASSERT_NEAR(0.0, v_out.x, TOL_ROT);
    VP_ASSERT_NEAR(1.0, v_out.y, TOL_ROT); /* East */
    VP_ASSERT_NEAR(0.0, v_out.z, TOL_ROT);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qy_neg, &vx, &v_out));
    VP_ASSERT_NEAR(-1.0, v_out.y, TOL_ROT); /* West */

    /* Aliased vector rotation */
    vp_vec3_t v_alias = vx;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&qy_pos, &v_alias, &v_alias));
    VP_ASSERT_NEAR(1.0, v_alias.y, TOL_ROT);

    /* 9. FRD/NED gravity transformation */
    const vp_vec3_t g_ned = { 0.0f, 0.0f, 9.80665f };
    vp_vec3_t g_body;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&q, &g_ned, &g_body));
    VP_ASSERT_NEAR(0.0, g_body.x, TOL_ROT);
    VP_ASSERT_NEAR(0.0, g_body.y, TOL_ROT);
    VP_ASSERT_NEAR(9.80665, g_body.z, TOL_ROT); /* -accel_mps2 = [0, 0, +9.80665] */
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&qr_pos, &g_ned, &g_body));
    VP_ASSERT_NEAR(0.0, g_body.x, TOL_ROT);
    VP_ASSERT_NEAR(9.80665, g_body.y, TOL_ROT);
    VP_ASSERT_NEAR(0.0, g_body.z, TOL_ROT);

    /* 10. Euler extraction and round-trip (ZYX: yaw=-45 deg, pitch=+20 deg, roll=+30 deg) */
    const float r_exp = 30.0f * (QUAT_PI_F / 180.0f);
    const float p_exp = 20.0f * (QUAT_PI_F / 180.0f);
    const float y_exp = -45.0f * (QUAT_PI_F / 180.0f);
    vp_quat_t q_r = make_axis_angle(1.0f, 0.0f, 0.0f, r_exp);
    vp_quat_t q_p = make_axis_angle(0.0f, 1.0f, 0.0f, p_exp);
    vp_quat_t q_y = make_axis_angle(0.0f, 0.0f, 1.0f, y_exp);
    vp_quat_t q_zyx;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&q_y, &q_p, &q_zyx));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&q_zyx, &q_r, &q_zyx));
    float r_got = 0.0f, p_got = 0.0f, y_got = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q_zyx, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(r_exp, r_got, TOL_ROT);
    VP_ASSERT_NEAR(p_exp, p_got, TOL_ROT);
    VP_ASSERT_NEAR(y_exp, y_got, TOL_ROT);

    /* Canonical -pi -> +pi mapping for 180-deg roll and yaw */
    vp_quat_t q_180_roll = { { 0.0f, 1.0f, 0.0f, 0.0f } };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q_180_roll, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(QUAT_PI_F, r_got, TOL_ROT);

    /* 11. Positive and negative pitch singularities (+/- 90 deg) */
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&qp_pos, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(half_pi, p_got, TOL_SINGULARITY);
    VP_ASSERT_TRUE(isfinite(r_got) && isfinite(y_got));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&qp_neg, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(-half_pi, p_got, TOL_SINGULARITY);
    VP_ASSERT_TRUE(isfinite(r_got) && isfinite(y_got));

    /* 12. q and -q represent the same rotation */
    vp_quat_t q_neg_zyx = { { -q_zyx.q[0], -q_zyx.q[1], -q_zyx.q[2], -q_zyx.q[3] } };
    vp_vec3_t v_pos, v_neg;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&q_zyx, &vx, &v_pos));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&q_neg_zyx, &vx, &v_neg));
    VP_ASSERT_NEAR(v_pos.x, v_neg.x, TOL_EXACT);
    VP_ASSERT_NEAR(v_pos.y, v_neg.y, TOL_EXACT);
    VP_ASSERT_NEAR(v_pos.z, v_neg.z, TOL_EXACT);

    /* 13. Non-unit quaternion rejected by rotation and Euler APIs */
    vp_quat_t q_scaled = { { 2.0f, 0.0f, 0.0f, 0.0f } };
    vp_vec3_t v_keep = { 42.0f, -7.0f, 3.0f };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_rotate_body_to_ned(&q_scaled, &vx, &v_keep));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_rotate_ned_to_body(&q_scaled, &vx, &v_keep));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_to_euler_rad(&q_scaled, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(42.0, v_keep.x, TOL_EXACT);

    /* 14. Constant-rate propagation around each axis (+90 deg in 1 s @ 250 Hz) */
    const vp_vec3_t w_roll = { half_pi, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    for (int i = 0; i < 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_roll, 0.004f, 0.05f));
    }
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(half_pi, r_got, TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, p_got, TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, y_got, TOL_PROP_STEP);

    /* Dedicated single-axis pitch propagation (+90 deg and -90 deg in 1 s @ 250 Hz) */
    const vp_vec3_t w_pitch_pos = { 0.0f, half_pi, 0.0f };
    const double inv_sqrt2 = 0.70710678118654752440;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    for (int i = 0; i < 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_pitch_pos, 0.004f, 0.05f));
    }
    VP_ASSERT_NEAR(inv_sqrt2, q.q[VP_QUAT_W], TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_X], TOL_PROP_STEP);
    VP_ASSERT_NEAR(inv_sqrt2, q.q[VP_QUAT_Y], TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Z], TOL_PROP_STEP);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(half_pi, p_got, TOL_SINGULARITY);

    const vp_vec3_t w_pitch_neg = { 0.0f, -half_pi, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    for (int i = 0; i < 250; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_pitch_neg, 0.004f, 0.05f));
    }
    VP_ASSERT_NEAR(inv_sqrt2, q.q[VP_QUAT_W], TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_X], TOL_PROP_STEP);
    VP_ASSERT_NEAR(-inv_sqrt2, q.q[VP_QUAT_Y], TOL_PROP_STEP);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Z], TOL_PROP_STEP);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(-half_pi, p_got, TOL_SINGULARITY);

    /* Zero angular velocity propagation keeps identity */
    const vp_vec3_t w_zero = { 0.0f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_zero, 0.004f, 0.05f));
    VP_ASSERT_NEAR(1.0, q.q[VP_QUAT_W], TOL_EXACT);

    /* 15. Higher-rate propagation stress test (10 rad/s over 0.2 s @ 250 Hz = 2.0 rad) */
    const vp_vec3_t w_fast = { 0.0f, 0.0f, 10.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    for (int i = 0; i < 50; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_fast, 0.004f, 0.05f));
    }
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_rad(&q, &r_got, &p_got, &y_got));
    VP_ASSERT_NEAR(2.0, y_got, TOL_PROP_LONG);

    /* 16. Long-duration normalization (10,000 steps @ 250 Hz) */
    const vp_vec3_t w_multi = { 1.2f, -0.7f, 2.3f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    for (int i = 0; i < 10000; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_propagate(&q, &w_multi, 0.004f, 0.05f));
    }
    VP_ASSERT_NEAR(1.0, quat_norm(&q), TOL_EXACT);

    /* 17-21. Null pointers, NaN/Inf, zero/near-zero, invalid dt, unchanged state on failure */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_identity(NULL));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_normalize(NULL));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_conjugate(NULL, &q_conj));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_mul(&qi, NULL, &q_prod));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_rotate_body_to_ned(NULL, &vx, &v_out));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_to_euler_rad(&q, NULL, &p_got, &y_got));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_propagate(NULL, &w_roll, 0.004f, 0.05f));

    vp_quat_t q_nan = { { NAN, 0.0f, 0.0f, 0.0f } };
    vp_quat_t q_inf = { { INFINITY, 0.0f, 0.0f, 0.0f } };
    vp_quat_t q_zero = { { 0.0f, 0.0f, 0.0f, 0.0f } };
    vp_quat_t q_tiny = { { 1e-7f, 0.0f, 0.0f, 0.0f } };
    vp_vec3_t w_nan = { NAN, 0.0f, 0.0f };

    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_normalize(&q_nan));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_normalize(&q_inf));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_normalize(&q_zero));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_normalize(&q_tiny));
    VP_ASSERT_NEAR(0.0, q_zero.q[VP_QUAT_W], TOL_EXACT);

    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_propagate(&q, &w_nan, 0.004f, 0.05f));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_propagate(&q, &w_roll, NAN, 0.05f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_propagate(&q, &w_roll, 0.0f, 0.05f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_propagate(&q, &w_roll, -0.004f, 0.05f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_propagate(&q, &w_roll, 0.10f, 0.05f));
    VP_ASSERT_NEAR(1.0, q.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_X], TOL_EXACT);

    /* Huge-finite intermediate overflow tests (preserving caller state) */
    vp_quat_t q_huge = { { 1e20f, 0.0f, 0.0f, 0.0f } };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_normalize(&q_huge));
    VP_ASSERT_TRUE(isfinite(q_huge.q[VP_QUAT_W]));
    VP_ASSERT_NEAR(1e20, q_huge.q[VP_QUAT_W], 1e14);
    VP_ASSERT_NEAR(0.0, q_huge.q[VP_QUAT_X], TOL_EXACT);

    /* (1e22f * 0.004f = 4e19f)^2 = 1.6e39f > FLT_MAX -> theta_sq overflows */
    const vp_vec3_t w_huge = { 1e22f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_identity(&q));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_propagate(&q, &w_huge, 0.004f, 0.05f));
    VP_ASSERT_TRUE(isfinite(q.q[VP_QUAT_W]));
    VP_ASSERT_NEAR(1.0, q.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(0.0, q.q[VP_QUAT_Z], TOL_EXACT);

    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_propagate(&q_huge, &w_roll, 0.004f, 0.05f));
    VP_ASSERT_TRUE(isfinite(q_huge.q[VP_QUAT_W]));
    VP_ASSERT_NEAR(1e20, q_huge.q[VP_QUAT_W], 1e14);

    vp_quat_t q_mul_keep = { { 1.0f, 2.0f, 3.0f, 4.0f } };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_mul(&q_huge, &q_huge, &q_mul_keep));
    VP_ASSERT_TRUE(isfinite(q_mul_keep.q[VP_QUAT_W]));
    VP_ASSERT_NEAR(1.0, q_mul_keep.q[VP_QUAT_W], TOL_EXACT);
    VP_ASSERT_NEAR(2.0, q_mul_keep.q[VP_QUAT_X], TOL_EXACT);
    VP_ASSERT_NEAR(3.0, q_mul_keep.q[VP_QUAT_Y], TOL_EXACT);
    VP_ASSERT_NEAR(4.0, q_mul_keep.q[VP_QUAT_Z], TOL_EXACT);

    /* 22. B4.1b independent DCM reference validation (combined FRD <-> NED) */
    const double tol_vec = 1e-5;
    const double tol_grav = 5e-5;
    const double tol_rt = 5e-5;
    const double tol_norm = 5e-5;
    const double tol_basis = 1e-5;
    const vp_vec3_t ex = { 1.0f, 0.0f, 0.0f };
    const vp_vec3_t ey = { 0.0f, 1.0f, 0.0f };
    const vp_vec3_t ez = { 0.0f, 0.0f, 1.0f };
    const vp_vec3_t a_ned = { 0.0f, 0.0f, -9.80665f };

    const coord_ref_case_t ref_cases[4] = {
        {
            "yaw=+90, pitch=+30, roll=0",
            { { 0.68301270f, -0.18301270f, 0.18301270f, 0.68301270f } },
            { 1.5f, -2.0f, 0.5f },
            { 2.00000000f, 1.54903811f, -0.31698730f },
            { -4.90332500f, 0.00000000f, 8.49280803f }
        },
        {
            "yaw=+30, pitch=-20, roll=+45",
            { { 0.86164244f, 0.40555043f, -0.05742244f, 0.29967286f } },
            { 1.0f, 2.0f, -3.0f },
            { -0.74452556f, 3.65263087f, -0.32244288f },
            { 3.35407184f, 6.51615632f, 6.51615632f }
        },
        {
            "yaw=-60, pitch=+35, roll=-25",
            { { 0.83890728f, -0.03197787f, 0.35745696f, -0.40919007f } },
            { -0.8f, 1.4f, 2.2f },
            { 1.97851266f, 0.97029770f, 1.60748562f },
            { -5.62486336f, -3.39495056f, 7.28049498f }
        },
        {
            "yaw=+135, pitch=+15, roll=-40",
            { { 0.31528396f, -0.24308368f, -0.26634427f, 0.87781950f } },
            { 3.0f, -1.5f, 4.0f },
            { -3.79184408f, 1.78071392f, 3.11463904f },
            { -2.53814779f, -6.08880339f, 7.25635331f }
        }
    };

    for (size_t i = 0; i < 4; ++i) {
        const coord_ref_case_t *tc = &ref_cases[i];
        vp_quat_t q_neg_ref = { { -tc->q.q[0], -tc->q.q[1], -tc->q.q[2], -tc->q.q[3] } };
        vp_vec3_t v_ned_got, v_rt, g_body_got, a_body_got, g_body_neg, v_ned_neg;
        vp_vec3_t bx, by, bz, b_cross;

        (void)tc->label;

        /* 1. Body-to-NED vector transformation */
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&tc->q, &tc->v_body, &v_ned_got));
        VP_ASSERT_NEAR(tc->v_ned_exp.x, v_ned_got.x, tol_vec);
        VP_ASSERT_NEAR(tc->v_ned_exp.y, v_ned_got.y, tol_vec);
        VP_ASSERT_NEAR(tc->v_ned_exp.z, v_ned_got.z, tol_vec);

        /* 2. NED-to-body gravity and independent stationary specific-force transformation */
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&tc->q, &g_ned, &g_body_got));
        VP_ASSERT_NEAR(tc->g_body_exp.x, g_body_got.x, tol_grav);
        VP_ASSERT_NEAR(tc->g_body_exp.y, g_body_got.y, tol_grav);
        VP_ASSERT_NEAR(tc->g_body_exp.z, g_body_got.z, tol_grav);
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&tc->q, &a_ned, &a_body_got));
        VP_ASSERT_NEAR(-tc->g_body_exp.x, a_body_got.x, tol_grav);
        VP_ASSERT_NEAR(-tc->g_body_exp.y, a_body_got.y, tol_grav);
        VP_ASSERT_NEAR(-tc->g_body_exp.z, a_body_got.z, tol_grav);

        /* 3. Forward/inverse round-trip */
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&tc->q, &v_ned_got, &v_rt));
        VP_ASSERT_NEAR(tc->v_body.x, v_rt.x, tol_rt);
        VP_ASSERT_NEAR(tc->v_body.y, v_rt.y, tol_rt);
        VP_ASSERT_NEAR(tc->v_body.z, v_rt.z, tol_rt);

        /* 4 & 5. Vector and gravity magnitude preservation */
        VP_ASSERT_NEAR(vec3_norm(&tc->v_body), vec3_norm(&v_ned_got), tol_norm);
        VP_ASSERT_NEAR(9.80665, vec3_norm(&g_body_got), tol_norm);

        /* 6. q and -q rotation equivalence */
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&q_neg_ref, &tc->v_body, &v_ned_neg));
        VP_ASSERT_NEAR(tc->v_ned_exp.x, v_ned_neg.x, tol_rt);
        VP_ASSERT_NEAR(tc->v_ned_exp.y, v_ned_neg.y, tol_rt);
        VP_ASSERT_NEAR(tc->v_ned_exp.z, v_ned_neg.z, tol_rt);
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_ned_to_body(&q_neg_ref, &g_ned, &g_body_neg));
        VP_ASSERT_NEAR(tc->g_body_exp.x, g_body_neg.x, tol_grav);
        VP_ASSERT_NEAR(tc->g_body_exp.y, g_body_neg.y, tol_grav);
        VP_ASSERT_NEAR(tc->g_body_exp.z, g_body_neg.z, tol_grav);

        /* Basis-vector unit norm, orthogonality, and right-handedness */
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&tc->q, &ex, &bx));
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&tc->q, &ey, &by));
        VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&tc->q, &ez, &bz));
        VP_ASSERT_NEAR(1.0, vec3_norm(&bx), tol_basis);
        VP_ASSERT_NEAR(1.0, vec3_norm(&by), tol_basis);
        VP_ASSERT_NEAR(1.0, vec3_norm(&bz), tol_basis);
        VP_ASSERT_NEAR(0.0, vec3_dot(&bx, &by), tol_basis);
        VP_ASSERT_NEAR(0.0, vec3_dot(&by, &bz), tol_basis);
        VP_ASSERT_NEAR(0.0, vec3_dot(&bz, &bx), tol_basis);
        b_cross = vec3_cross(&bx, &by);
        VP_ASSERT_NEAR(bz.x, b_cross.x, tol_basis);
        VP_ASSERT_NEAR(bz.y, b_cross.y, tol_basis);
        VP_ASSERT_NEAR(bz.z, b_cross.z, tol_basis);
    }

    /* 23. Non-commutative rotation composition order */
    vp_quat_t q_zy, q_yz;
    vp_vec3_t v_zy, v_yz;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&qy_pos, &qp_pos, &q_zy));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&q_zy, &vx, &v_zy));
    VP_ASSERT_NEAR(0.0, v_zy.x, tol_vec);
    VP_ASSERT_NEAR(0.0, v_zy.y, tol_vec);
    VP_ASSERT_NEAR(-1.0, v_zy.z, tol_vec);

    VP_ASSERT_EQ_INT(VP_OK, vp_quat_mul(&qp_pos, &qy_pos, &q_yz));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_body_to_ned(&q_yz, &vx, &v_yz));
    VP_ASSERT_NEAR(0.0, v_yz.x, tol_vec);
    VP_ASSERT_NEAR(1.0, v_yz.y, tol_vec);
    VP_ASSERT_NEAR(0.0, v_yz.z, tol_vec);

    VP_ASSERT_TRUE(fabsf(v_zy.y - v_yz.y) > 0.5f && fabsf(v_zy.z - v_yz.z) > 0.5f);

    VP_TEST_SUMMARY("test_quat");
}
