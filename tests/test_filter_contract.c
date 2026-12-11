/* Public filter contracts used when assessing component removal.
 * CHECK deliberately stays active in Release builds with NDEBUG defined. */
#include "fusion.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #condition); \
        return false; \
    } \
} while (0)

/* Cholesky of the symmetrized matrix plus a float-roundoff allowance checks
 * positive semidefiniteness, including matrices whose bias block is zero.
 * A positive diagonal alone would miss indefinite off-diagonal blocks. */
static bool covariance_ok(const float *p, int n)
{
    double largest = 0, lower[36] = {0};
    if (n < 1 || n > 6) return false;
    for (int i = 0; i < n*n; ++i) {
        if (!isfinite(p[i])) return false;
        if (fabs((double)p[i]) > largest) largest = fabs((double)p[i]);
    }
    const double tolerance = 1e-7*fmax(1., largest);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
            if (fabs((double)p[n*i+j]-p[n*j+i]) > tolerance) return false;
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double value = .5*((double)p[n*i+j]+p[n*j+i]);
            if (i == j) value += tolerance;
            for (int k = 0; k < j; ++k) value -= lower[n*i+k]*lower[n*j+k];
            if (i == j) {
                if (!(value > 0) || !isfinite(value)) return false;
                lower[n*i+j] = sqrt(value);
            } else lower[n*i+j] = value/lower[n*j+j];
        }
    }
    return true;
}

static bool state_ok(const Filter *f)
{
    double squared_norm = 0;
    for (int i = 0; i < 4; ++i) {
        if (!isfinite(f->q[i])) return false;
        squared_norm += (double)f->q[i]*f->q[i];
    }
    if (fabs(squared_norm-1) > 2e-5) return false;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(f->bias[i]) || fabsf(f->bias[i]) > BIAS_RATE_LIMIT+1e-7f)
            return false;
    return covariance_ok(f->P, 6);
}

static void options_for_test(fusion_options_t *o)
{
    options_default(o);
    o->adaptive.gyro_floor = .001f;
    o->adaptive.accel_floor = .04f;
    o->adaptive.mag_floor = .1f;
}

static fusion_sample_t stationary_sample(int index)
{
    fusion_sample_t s = {0};
    const float wave = sinf(.71f*index);
    s.dt_s = .01f;
    s.mag_fresh = true;
    s.accel_g[0] = .0002f*wave;
    s.accel_g[2] = 1;
    s.gyro_rad_s[0] = .002f+.0001f*wave;
    s.gyro_rad_s[1] = -.001f;
    s.gyro_rad_s[2] = .003f;
    s.mag_body[0] = .001f*wave;
    s.mag_body[1] = 40;
    s.mag_body[2] = 15;
    return s;
}

static bool test_covariance_guard(void)
{
    float p[36] = {0};
    for (int i = 0; i < 6; ++i) p[6*i+i] = 1;
    CHECK(covariance_ok(p, 6));
    p[1] = p[6] = 2; /* All diagonal entries positive, but eigenvalue -1. */
    CHECK(!covariance_ok(p, 6));
    p[1] = 0;
    CHECK(!covariance_ok(p, 6)); /* Asymmetry also fails. */
    memset(p, 0, sizeof(p));
    CHECK(covariance_ok(p, 6)); /* A bias-disabled block can be semidefinite. */
    p[0] = NAN;
    CHECK(!covariance_ok(p, 6));
    return true;
}

static bool test_6d_ignores_unused_mag(void)
{
    fusion_options_t o;
    options_for_test(&o);
    o.dof = FUSION_DOF_6;
    Filter missing, nonfinite, arbitrary;
    CHECK(filter_init(&missing, &o) == 0);
    CHECK(filter_init(&nonfinite, &o) == 0);
    CHECK(filter_init(&arbitrary, &o) == 0);
    const float invalid_mag[3] = {NAN, INFINITY, -INFINITY};
    for (int k = 0; k < 3000; ++k) {
        float angle = .01f*k*.3490658504f;
        const float accel[3] = {0, sinf(angle), cosf(angle)};
        const float gyro[3] = {.3490658504f, 0, 0};
        const float mag[3] = {100*sinf(3*angle), 1, -50};
        CHECK(filter_step(&missing, accel, gyro, NULL, .01f));
        CHECK(filter_step(&nonfinite, accel, gyro, invalid_mag, .01f));
        CHECK(filter_step(&arbitrary, accel, gyro, mag, .01f));
        CHECK(memcmp(&missing, &nonfinite, sizeof(missing)) == 0);
        CHECK(memcmp(&missing, &arbitrary, sizeof(missing)) == 0);
        CHECK(!missing.Mag && !missing.noise.mag_reference_valid);
        CHECK(state_ok(&missing));
    }
    return true;
}

static bool test_invalid_input_does_not_mutate(void)
{
    fusion_options_t o;
    options_for_test(&o);
    fusion_context_t ctx;
    CHECK(fusion_context_init(&ctx, &o) == 0);
    fusion_result_t out;
    for (int k = 0; k < 20; ++k) {
        fusion_sample_t s = stationary_sample(k);
        CHECK(fusion_process(&ctx, &s, &out));
    }
    const float bad_dt[] = {0, -.01f, NAN, INFINITY, MAX_SAMPLE_DT+.001f, FLT_MAX};
    for (int variant = 0; variant < 15; ++variant) {
        fusion_sample_t s = stationary_sample(20);
        s.mag_fresh = false; /* Pipeline must roll back the temporary freshness. */
        if (variant < 6) s.dt_s = bad_dt[variant];
        else if (variant == 6) s.accel_g[0] = NAN;
        else if (variant == 7) s.gyro_rad_s[0] = NAN;
        else if (variant == 8) s.mag_body[0] = NAN;
        else if (variant == 9) memset(s.accel_g, 0, sizeof(s.accel_g));
        else if (variant == 10) s.accel_g[0] = FLT_MAX;
        else if (variant == 11) s.gyro_rad_s[0] = FLT_MAX;
        else if (variant == 12) s.mag_body[0] = FLT_MAX;
        else if (variant == 13) s.accel_g[1] = INFINITY;
        else s.gyro_rad_s[2] = -INFINITY;
        fusion_context_t before;
        memcpy(&before, &ctx, sizeof(before));
        memset(&out, 0xa5, sizeof(out));
        fusion_result_t result_before;
        memcpy(&result_before, &out, sizeof(out));
        CHECK(!fusion_process(&ctx, &s, &out));
        CHECK(memcmp(&ctx, &before, sizeof(ctx)) == 0);
        CHECK(memcmp(&out, &result_before, sizeof(out)) == 0);
    }
    Filter before;
    memcpy(&before, &ctx.filter, sizeof(before));
    const float acc[3] = {0, 0, 1}, gyro[3] = {0};
    CHECK(!filter_step(&ctx.filter, acc, gyro, NULL, .01f));
    CHECK(memcmp(&ctx.filter, &before, sizeof(before)) == 0);
    return true;
}

static bool test_stale_and_missing_mag(void)
{
    fusion_options_t o;
    options_for_test(&o);
    fusion_context_t ctx;
    CHECK(fusion_context_init(&ctx, &o) == 0);
    fusion_result_t out;
    bool used_heading = false;
    for (int k = 0; k < 1200; ++k) {
        fusion_sample_t s = stationary_sample(k);
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(state_ok(&ctx.filter));
        used_heading |= out.heading_used;
    }
    CHECK(used_heading && ctx.filter.noise.mag_reference_valid);
    for (int k = 0; k < 300; ++k) {
        fusion_sample_t s = stationary_sample(1200+k);
        s.mag_fresh = false;
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(!out.heading_used);
        CHECK(state_ok(&ctx.filter));
    }
    CHECK(ctx.filter.noise.mag_weight == 0);
    for (int k = 0; k < 300; ++k) {
        fusion_sample_t s = stationary_sample(1500+k);
        memset(s.mag_body, 0, sizeof(s.mag_body));
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(!out.heading_used && ctx.filter.noise.mag_weight == 0);
        CHECK(state_ok(&ctx.filter));
    }
    used_heading = false;
    for (int k = 0; k < 400; ++k) {
        fusion_sample_t s = stationary_sample(1800+k);
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(state_ok(&ctx.filter));
        used_heading |= out.heading_used;
    }
    CHECK(used_heading);
    return true;
}

static bool test_enu_ned_fixed_basis(void)
{
    fusion_options_t o;
    options_for_test(&o);
    o.dof = FUSION_DOF_6;
    Filter enu, ned;
    CHECK(filter_init(&enu, &o) == 0);
    o.frame = FUSION_FRAME_NED;
    CHECK(filter_init(&ned, &o) == 0);
    const float acc[3] = {.3f, -.4f, .8660254038f}, gyro[3] = {0};
    for (int k = 0; k < 500; ++k) {
        CHECK(filter_step(&enu, acc, gyro, NULL, .01f));
        CHECK(filter_step(&ned, acc, gyro, NULL, .01f));
        CHECK(state_ok(&enu) && state_ok(&ned));
        float ce[9], cn[9];
        dcm(enu.q[0], enu.q[1], enu.q[2], enu.q[3], ce);
        dcm(ned.q[0], ned.q[1], ned.q[2], ned.q[3], cn);
        /* C_ned = [[0,1,0],[1,0,0],[0,0,-1]] * C_enu. */
        for (int j = 0; j < 3; ++j) {
            CHECK(fabsf(cn[j]-ce[3+j]) < 3e-5f);
            CHECK(fabsf(cn[3+j]-ce[j]) < 3e-5f);
            CHECK(fabsf(cn[6+j]+ce[6+j]) < 3e-5f);
        }
    }
    return true;
}

static bool test_stationary_learning_and_calibration(void)
{
    fusion_options_t o;
    options_for_test(&o);
    fusion_context_t ctx;
    CHECK(fusion_context_init(&ctx, &o) == 0);
    fusion_calibration_t learned;
    CHECK(!fusion_calibration_export(&ctx, &learned));
    fusion_result_t out;
    for (int k = 0; k < 1200; ++k) {
        fusion_sample_t s = stationary_sample(k);
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(state_ok(&ctx.filter));
    }
    CHECK(out.rest_detected && out.gyro_bias_initialized);
    CHECK(ctx.filter.noise.rest_bias_valid);
    for (int i = 0; i < 3; ++i) {
        CHECK(ctx.filter.noise.variance_learned[i]);
        CHECK(ctx.filter.noise.gyro_variance[i] >= o.adaptive.gyro_floor);
        CHECK(ctx.filter.noise.accel_variance[i] >= o.adaptive.accel_floor);
        CHECK(ctx.filter.noise.mag_variance[i] >= o.adaptive.mag_floor);
    }
    CHECK(fusion_calibration_export(&ctx, &learned));
    const float expected_bias[3] = {.002f, -.001f, .003f};
    for (int i = 0; i < 3; ++i) CHECK(fabsf(learned.gyro_bias[i]-expected_bias[i]) < .0002f);

    fusion_context_t restored;
    CHECK(fusion_context_init(&restored, &o) == 0);
    CHECK(fusion_calibration_restore(&restored, &learned) == 0);
    for (int i = 0; i < 3; ++i) {
        CHECK(restored.filter.bias[i] == learned.gyro_bias[i]);
        CHECK(restored.filter.noise.gyro_variance[i] == learned.gyro_variance[i]);
        CHECK(restored.filter.noise.accel_variance[i] == learned.accel_variance[i]);
        CHECK(restored.filter.noise.mag_variance[i] == learned.mag_variance[i]);
    }
    /* Restore seeds measurements; exporting still requires new qualification. */
    CHECK(!fusion_calibration_export(&restored, &learned));
    fusion_sample_t s = stationary_sample(1200);
    CHECK(fusion_process(&restored, &s, &out));
    fusion_context_t before;
    memcpy(&before, &restored, sizeof(before));
    CHECK(fusion_calibration_restore(&restored, &learned) != 0);
    CHECK(memcmp(&before, &restored, sizeof(before)) == 0);

    /* Sustained observable rotation ends rest; it must not export as stationary. */
    for (int k = 0; k < 400; ++k) {
        s = stationary_sample(1200+k);
        float yaw = .3490658504f*(k+1)*s.dt_s;
        s.gyro_rad_s[2] += .3490658504f;
        s.mag_body[0] = 40*sinf(yaw);
        s.mag_body[1] = 40*cosf(yaw);
        CHECK(fusion_process(&ctx, &s, &out));
        CHECK(state_ok(&ctx.filter));
    }
    CHECK(!out.rest_detected);
    CHECK(!fusion_calibration_export(&ctx, &learned));
    return true;
}

int main(void)
{
    static const struct { const char *name; bool (*run)(void); } tests[] = {
        {"covariance guard", test_covariance_guard},
        {"6D ignores unused magnetometer", test_6d_ignores_unused_mag},
        {"invalid inputs preserve context and output", test_invalid_input_does_not_mutate},
        {"9D stale/missing magnetometer and recovery", test_stale_and_missing_mag},
        {"ENU/NED fixed basis", test_enu_ned_fixed_basis},
        {"stationary learning, calibration, and motion", test_stationary_learning_and_calibration},
    };
    for (unsigned i = 0; i < sizeof(tests)/sizeof(tests[0]); ++i) {
        if (!tests[i].run()) {
            fprintf(stderr, "FAIL: %s\n", tests[i].name);
            return 1;
        }
        printf("PASS: %s\n", tests[i].name);
    }
    return 0;
}
