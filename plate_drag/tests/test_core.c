/*
 * Host unit tests for drag_core (run: make -C tests).
 * Inputs are synthetic forces from the default config's drag model, with or
 * without noise from a fixed-seed generator, so every run gives the same
 * result.  Sample-based tests run at 320 SPS (3125 us between samples).
 */
#include "drag_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static double gauss(void)
{
    /* Box-Muller with a fixed LCG so results are reproducible */
    static uint32_t s = 12345u;
    s = s * 1664525u + 1013904223u; double u1 = (s + 1.0) / 4294967297.0;
    s = s * 1664525u + 1013904223u; double u2 = (s + 1.0) / 4294967297.0;
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

/* raw ADC counts for airspeed v plus Gaussian force noise of std noise_N */
static int32_t counts_for(const dc_config_t *c, float v, float noise_N)
{
    float F = dc_force_model(c, c->rho_fixed, v) + noise_N * (float)gauss();
    return (int32_t)lrintf(c->zero_counts + F / c->newton_per_count);
}

static void test_inversion(void)
{
    dc_config_t c; dc_default_config(&c);
    c.c1 = 0.003f;
    for (float v = -10.0f; v <= 10.0f; v += 0.5f) {
        float F = dc_force_model(&c, 1.15f, v);
        float vi = dc_invert_force(&c, 1.15f, F);
        CHECK(fabsf(vi - v) < 1e-3f, "inversion v=%.2f got %.4f", v, vi);
    }
}

static void test_density(void)
{
    float r = dc_air_density(101325.0f, 15.0f, 0.0f);
    CHECK(fabsf(r - 1.2250f) < 0.002f, "ISA density %.4f", r);
    float rh = dc_air_density(101325.0f, 25.0f, 60.0f);
    CHECK(rh < dc_air_density(101325.0f, 25.0f, 0.0f), "humid air must be lighter");
}

static void test_format(void)
{
    char b[24];
    dc_format_float(b, 3.14159f, 3);  CHECK(!strcmp(b, "3.142"), "fmt %s", b);
    dc_format_float(b, 0.0f, 3);      CHECK(!strcmp(b, "0.000"), "fmt %s", b);
    dc_format_float(b, 10.0f, 2);     CHECK(!strcmp(b, "10.00"), "fmt %s", b);
    dc_format_float(b, -2.0049f, 2);  CHECK(!strcmp(b, "-2.00"), "fmt %s", b);
    dc_format_float(b, 9.9996f, 3);   CHECK(!strcmp(b, "10.000"), "fmt %s", b);
}

static void test_steady(void)
{
    dc_config_t c; dc_default_config(&c);
    c.zero_counts = 1000.0f;
    dc_state_t s; dc_init(&s, &c);
    const uint32_t dt = 3125; /* 320 SPS */
    for (float v = 2.0f; v <= 10.0f; v += 2.0f) {
        dc_init(&s, &c);
        double acc = 0; int n = 0;
        for (int k = 0; k < 3200; k++) {
            dc_push_sample(&s, k * dt, counts_for(&c, v, c.sigma_F));
            if (k > 1600) { acc += dc_output(&s, k * dt); n++; }
        }
        float m = (float)(acc / n);
        CHECK(fabsf(m - v) < 0.03f, "steady v=%.1f mean %.4f", v, m);
    }
}

static void test_tare(void)
{
    dc_config_t c; dc_default_config(&c);
    c.zero_counts = 0.0f;
    dc_state_t s; dc_init(&s, &c);
    dc_tare_begin(&s, 320);
    for (int k = 0; k < 320; k++) dc_push_sample(&s, k * 3125, 50000 + (k % 7) - 3);
    CHECK(dc_tare_result(&s, 50.0f) == 1, "tare should be accepted");
    CHECK(fabsf(s.zero_counts - 50000.0f) < 1.0f, "tare zero %.1f", s.zero_counts);

    /* noisy (fan running) tare must be rejected and keep the old zero */
    dc_tare_begin(&s, 320);
    for (int k = 0; k < 320; k++) dc_push_sample(&s, k * 3125, 50000 + (k % 2 ? 4000 : -4000));
    CHECK(dc_tare_result(&s, 50.0f) == 0, "noisy tare should be rejected");
    CHECK(fabsf(s.zero_counts - 50000.0f) < 1.0f, "zero must be unchanged");
}

static void test_ramp_lag(void)
{
    /* 1 m/s^2 ramp 2 -> 10 m/s: the 2-state EKF should have ~zero lag */
    dc_config_t c; dc_default_config(&c);
    dc_state_t s; dc_init(&s, &c);
    double se = 0; int n = 0;
    for (int k = 0; k < 320 * 10; k++) {
        float t = k / 320.0f;
        float v = t < 1.0f ? 2.0f : (t < 9.0f ? 2.0f + (t - 1.0f) : 10.0f);
        dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, v, 0.0f));
        if (t > 3.0f && t < 8.5f) { float e = dc_output(&s, k * 3125) - v; se += e * e; n++; }
    }
    float rmse = (float)sqrt(se / n);
    CHECK(rmse < 0.03f, "ramp rmse %.4f", rmse);
}

static void test_step(void)
{
    dc_config_t c; dc_default_config(&c);
    dc_state_t s; dc_init(&s, &c);
    int k90 = -1;
    for (int k = 0; k < 320 * 3; k++) {
        float v = k < 320 ? 3.0f : 8.0f;
        dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, v, c.sigma_F));
        if (k >= 320 && k90 < 0 && dc_output(&s, k * 3125) > 3.0f + 0.9f * 5.0f) k90 = k - 320;
    }
    CHECK(k90 >= 0 && k90 < 64, "step response too slow to reach 90 %%: %d samples", k90);
    printf("  step 3->8 m/s: 90%% reached after %.1f ms\n", k90 / 0.32);
}

static void test_wraparound(void)
{
    dc_config_t c; dc_default_config(&c);
    dc_state_t s; dc_init(&s, &c);
    uint32_t t0 = 0xFFFFFFFFu - 320u * 3125u;   /* timer wraps mid-test */
    for (int k = 0; k < 640; k++) dc_push_sample(&s, t0 + (uint32_t)k * 3125u, counts_for(&c, 6.0f, 0.0f));
    float v = dc_output(&s, t0 + 640u * 3125u);
    CHECK(fabsf(v - 6.0f) < 0.02f, "wraparound v %.4f", v);
}

static void test_low_speed(void)
{
    /* 0..10 m/s range: at rest the output must stay near 0 (clamped noise),
       and 0.5 / 1 m/s holds must be unbiased to within a few cm/s */
    dc_config_t c; dc_default_config(&c);
    const float levels[] = {0.0f, 0.5f, 1.0f};
    for (int i = 0; i < 3; i++) {
        dc_state_t s; dc_init(&s, &c);
        double acc = 0; int n = 0;
        for (int k = 0; k < 320 * 10; k++) {
            dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, levels[i], c.sigma_F));
            if (k > 320 * 4) { acc += dc_output(&s, k * 3125); n++; }
        }
        float m = (float)(acc / n);
        float tol = (i == 0) ? 0.12f : 0.06f;
        CHECK(fabsf(m - levels[i]) < tol, "low-speed hold v=%.1f mean %.4f", levels[i], m);
        printf("  hold %.1f m/s -> mean output %.3f m/s, step re-inits %u\n", levels[i], m, (unsigned)s.ekf.n_jumps);
    }
}

static void test_start_from_rest(void)
{
    /* fan off -> 3 m/s step: must not overshoot wildly or lock at zero */
    dc_config_t c; dc_default_config(&c);
    dc_state_t s; dc_init(&s, &c);
    float vmax = 0.0f, v_end = 0.0f;
    for (int k = 0; k < 320 * 4; k++) {
        float v = k < 320 ? 0.0f : 3.0f;
        dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, v, c.sigma_F));
        float o = dc_output(&s, k * 3125);
        if (k > 320 && o > vmax) vmax = o;
        v_end = o;
    }
    CHECK(vmax < 3.6f, "start-from-rest overshoot %.3f", vmax);
    CHECK(fabsf(v_end - 3.0f) < 0.15f, "start-from-rest final %.3f", v_end);
}

static void test_deadband(void)
{
    dc_config_t c; dc_default_config(&c);
    c.v_deadband = 0.2f;
    dc_state_t s; dc_init(&s, &c);
    for (int k = 0; k < 320 * 3; k++) dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, 0.0f, 0.0f));
    CHECK(dc_output(&s, 320 * 3 * 3125) == 0.0f, "deadband must give exactly 0 at rest");
    dc_init(&s, &c);
    for (int k = 0; k < 320 * 3; k++) dc_push_sample(&s, (uint32_t)(k * 3125), counts_for(&c, 2.0f, 0.0f));
    CHECK(fabsf(dc_output(&s, 320 * 3 * 3125) - 2.0f) < 0.01f, "deadband must not touch 2 m/s");
}

int main(void)
{
    test_inversion();
    test_density();
    test_format();
    test_steady();
    test_tare();
    test_ramp_lag();
    test_step();
    test_wraparound();
    test_low_speed();
    test_start_from_rest();
    test_deadband();
    if (failures) { printf("%d FAILURE(S)\n", failures); return 1; }
    printf("all core tests passed\n");
    return 0;
}
