/*
 * drag_core.c - see drag_core.h for the signal-chain overview.
 * Units: force in N, speed in m/s, time in s (timestamps in us), density in
 * kg/m^3, temperature in degC.
 */
#include "drag_core.h"
#include <math.h>
#include <string.h>

#define DC_PI 3.14159265f

/* ------------------------------------------------------------- defaults */

void dc_default_config(dc_config_t *c)
{
    memset(c, 0, sizeof(*c));
    /* Nominal gain: 1 kg straight-bar cell with sensitivity S_r ~1 mV/V, PGA
       128, 24-bit ADC with input span +/-0.5 AVDD/PGA.  The bridge is excited
       from the ADC reference, so N/count = F_max * 0.5 / (S_r * 2^23 * PGA)
       for both the HX711 and the NAU7802 at any excitation voltage.  The
       firmware uses the dead-weight calibration instead. */
    c->newton_per_count = 9.80665f * 0.5f / (1.0e-3f * 8388608.0f * 128.0f);
    c->zero_counts      = 0.0f;
    c->zero_tc          = 0.0f;
    c->T_ref            = 22.0f;

    /* 80 mm disc (size limited by tunnel blockage), flat-disc Cd = 1.17,
       rho = 1.20: c2 = 0.5 rho Cd A, no linear term */
    {
        const float D = 0.080f, Cd = 1.17f, rho = 1.20f;
        const float A = 0.25f * DC_PI * D * D;
        c->c2 = 0.5f * rho * Cd * A;
        c->c1 = 0.0f;
        c->rho_cal = rho;
    }
    c->use_measured_rho = 0;
    c->rho_fixed        = 1.20f;

    c->use_imu  = 0;
    c->m_eff    = 0.033f;      /* moving mass above the cell: disc, free block, sting, M4 bolts */

    c->notch_hz = 0.0f;
    c->notch_q  = 2.0f;
    c->fs_adc   = 320.0f;      /* NAU7802 (firmware overrides with the measured rate) */

    c->sigma_F    = 4.4e-3f;   /* ~1 mN ADC noise at 3.0 V excitation and an assumed 4.3 mN of mount vibration, root-sum-square */
    c->sigma_rel  = 0.02f;     /* vortex shedding and turbulence */
    c->q_jerk     = 3.0f;      /* best value in simulation at 320 SPS */
    c->tau_a      = 1.0f;
    c->v_floor    = 0.1f;      /* small, because the range starts at 0 m/s */
    c->gate_sigma = 6.0f;
    c->out_lead_s = 0.0f;
    c->v_deadband = 0.0f;
    c->v_max      = 15.0f;
}

/* ---------------------------------------------------------------- biquad */

void dc_biquad_notch(dc_biquad_t *f, float fs, float f0, float q)
{
    memset(f, 0, sizeof(*f));
    if (f0 <= 0.0f || f0 >= 0.5f * fs || q <= 0.0f) {
        f->enabled = 0;
        return;
    }
    /* RBJ cookbook notch */
    float w0 = 2.0f * DC_PI * f0 / fs;
    float alpha = sinf(w0) / (2.0f * q);
    float a0 = 1.0f + alpha;
    f->b0 = 1.0f / a0;
    f->b1 = -2.0f * cosf(w0) / a0;
    f->b2 = 1.0f / a0;
    f->a1 = -2.0f * cosf(w0) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->enabled = 1;
}

void dc_biquad_reset(dc_biquad_t *f, float x)
{
    /* transposed DF-II steady state for constant input x (DC gain = 1) */
    f->z1 = x - f->b0 * x;
    f->z2 = f->b2 * x - f->a2 * x;
}

float dc_biquad_step(dc_biquad_t *f, float x)
{
    if (!f->enabled) return x;
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

/* ------------------------------------------------------------- physics */

float dc_air_density(float p, float T, float rh)
{
    /* p [Pa], T [degC], rh [%].  Moist air as an ideal mixture of dry air
       and water vapour; Magnus formula for the saturation pressure. */
    const float Rd = 287.058f, Rv = 461.495f;
    float Tk = T + 273.15f;
    if (rh < 0.0f) rh = 0.0f;
    if (rh > 100.0f) rh = 100.0f;
    float psat = 610.94f * expf(17.625f * T / (T + 243.04f));
    float pv = 0.01f * rh * psat;
    return (p - pv) / (Rd * Tk) + pv / (Rv * Tk);
}

float dc_force_model(const dc_config_t *c, float rho, float v)
{
    float s = rho / c->rho_cal;
    return s * (c->c2 * v * fabsf(v) + c->c1 * v);
}

/* dF/dv (the EKF's H).  |v| is floored at v_floor so H stays non-zero at rest
   when c1 = 0. */
static float force_slope(const dc_config_t *c, float rho, float v)
{
    float av = fabsf(v);
    if (av < c->v_floor) av = c->v_floor;
    return (rho / c->rho_cal) * (2.0f * c->c2 * av + c->c1);
}

float dc_invert_force(const dc_config_t *c, float rho, float F)
{
    /* exact inverse of dc_force_model(): positive root of
       c2 v^2 + c1 v = |F| rho_cal / rho, with the sign of F */
    float Fn = F * c->rho_cal / rho;
    float sgn = 1.0f;
    if (Fn < 0.0f) { sgn = -1.0f; Fn = -Fn; }
    if (c->c2 <= 0.0f) return (c->c1 > 0.0f) ? sgn * Fn / c->c1 : 0.0f;
    float disc = c->c1 * c->c1 + 4.0f * c->c2 * Fn;
    return sgn * (-c->c1 + sqrtf(disc)) / (2.0f * c->c2);
}

/* ----------------------------------------------------------------- init */

static float active_rho(const dc_state_t *s)
{
    return s->cfg.use_measured_rho ? s->rho : s->cfg.rho_fixed;
}

void dc_init(dc_state_t *s, const dc_config_t *cfg)
{
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->zero_counts = cfg->zero_counts;
    s->temp_c = cfg->T_ref;
    s->rho = cfg->rho_fixed;
    dc_biquad_notch(&s->notch, cfg->fs_adc, cfg->notch_hz, cfg->notch_q);
}

void dc_set_temperature(dc_state_t *s, float t) { s->temp_c = t; }
void dc_set_accel(dc_state_t *s, float a) { s->accel_x = a; }

void dc_set_pressure(dc_state_t *s, float p, float rh)
{
    float r = dc_air_density(p, s->temp_c, rh);
    if (r > 0.9f && r < 1.4f) s->rho = r;     /* reject sensor glitches */
}

/* ----------------------------------------------------------------- tare */

void dc_tare_begin(dc_state_t *s, uint32_t n)
{
    s->tare_sum = 0.0;
    s->tare_sum2 = 0.0;
    s->tare_n = 0;
    s->tare_target = n;
}

int dc_tare_busy(const dc_state_t *s) { return s->tare_n < s->tare_target; }

int dc_tare_result(dc_state_t *s, float max_std)
{
    if (s->tare_n == 0) return 0;
    double m = s->tare_sum / s->tare_n;
    double var = s->tare_sum2 / s->tare_n - m * m;
    s->tare_target = 0;
    if (var < 0.0) var = 0.0;
    if (sqrt(var) > (double)max_std) return 0;   /* fan probably running: keep stored zero */
    if (s->cfg.tare_max_shift > 0.0f) {          /* a calibrated zero exists: a big jump means load on the disc */
        double z = (double)(s->cfg.zero_counts + s->cfg.zero_tc * (s->temp_c - s->cfg.T_ref));
        if (fabs(m - z) > (double)s->cfg.tare_max_shift) return 0;
    }
    /* store zero referred to T_ref so the temperature model stays valid */
    s->zero_counts = (float)m - s->cfg.zero_tc * (s->temp_c - s->cfg.T_ref);
    s->ekf.initialised = 0;
    return 1;
}

/* --------------------------------------------------------------- forces */

float dc_counts_to_force(const dc_state_t *s, int32_t raw)
{
    float zero = s->zero_counts + s->cfg.zero_tc * (s->temp_c - s->cfg.T_ref);
    float F = ((float)raw - zero) * s->cfg.newton_per_count;
    if (s->cfg.use_imu) F += s->cfg.m_eff * s->accel_x;   /* remove the inertial force of the moving mass */
    return F;
}

/* ------------------------------------------------------------------ EKF */

static void ekf_predict(dc_ekf_t *e, const dc_config_t *c, float dt)
{
    if (dt <= 0.0f) return;
    if (dt > 0.5f) dt = 0.5f;                 /* long gap: rejected tare or ADC stall */
    /* Singer model: the acceleration decays with time constant tau_a.  Q is
       the white-jerk form, which is close enough for dt << tau_a. */
    float al  = expf(-dt / c->tau_a);
    float f01 = c->tau_a * (1.0f - al);
    float q = c->q_jerk;
    float Q00 = q * dt * dt * dt / 3.0f;
    float Q01 = q * dt * dt / 2.0f;
    float Q11 = q * dt;

    e->v += f01 * e->a;
    e->a *= al;

    float P00 = e->P00 + 2.0f * f01 * e->P01 + f01 * f01 * e->P11 + Q00;
    float P01 = al * (e->P01 + f01 * e->P11) + Q01;
    float P11 = al * al * e->P11 + Q11;
    e->P00 = P00; e->P01 = P01; e->P11 = P11;
}

/* Start from the speed that explains force F, with the measurement noise
   mapped to speed for P00 and a loose 2 m/s^2 std on the acceleration. */
static void ekf_reinit(dc_ekf_t *e, const dc_config_t *c, float rho, float F, uint32_t t)
{
    e->v = dc_invert_force(c, rho, F);
    e->a = 0.0f;
    float H = force_slope(c, rho, e->v);
    float sv = sqrtf(c->sigma_F * c->sigma_F + c->sigma_rel * F * c->sigma_rel * F) / H;
    e->P00 = sv * sv + 0.01f;
    e->P01 = 0.0f;
    e->P11 = 4.0f;
    e->t_us = t;
    e->initialised = 1;
    e->n_consec_rej = 0;
    e->rej_sum = 0.0f;
    e->rej_sign = 0;
}

static void ekf_update(dc_ekf_t *e, const dc_config_t *c, float rho, float z)
{
    float h = dc_force_model(c, rho, e->v);
    float H = force_slope(c, rho, e->v);
    /* noise grows with the force: R = sigma_F^2 + (sigma_rel h)^2 */
    float Rm = c->sigma_rel * h;
    float R = c->sigma_F * c->sigma_F + Rm * Rm;
    float S = H * H * e->P00 + R;
    float y = z - h;

    if (c->gate_sigma > 0.0f && y * y > c->gate_sigma * c->gate_sigma * S) {
        int sg = (y > 0.0f) ? 1 : -1;
        e->n_rejected++;
        if (sg != e->rej_sign) {                    /* new run (or noise flipping sign) */
            e->rej_sign = sg;
            e->n_consec_rej = 0;
            e->rej_sum = 0.0f;
        }
        e->rej_sum += z;
        if (++e->n_consec_rej < 3) return;         /* isolated spike: ignore it */
        /* Three same-sign gated samples mean a real step or gust: restart the
           speed from the exact inverse of the force model at the run's mean
           force.  A y/H correction instead would blow up near v = 0, where H
           is small. */
        float zm = e->rej_sum / (float)e->n_consec_rej;
        uint32_t t = e->t_us;
        float a_keep = 0.0f;
        ekf_reinit(e, c, rho, zm, t);
        e->a = a_keep;                              /* acceleration restarts at zero */
        e->P00 *= 1.0f / 3.0f + 0.5f;               /* variance of a 3-sample mean, plus margin */
        e->n_jumps++;
        return;
    }
    e->n_consec_rej = 0;
    e->rej_sign = 0;
    e->rej_sum = 0.0f;

    float K0 = e->P00 * H / S;
    float K1 = e->P01 * H / S;
    e->v += K0 * y;
    e->a += K1 * y;

    float P00 = (1.0f - K0 * H) * e->P00;
    float P01 = (1.0f - K0 * H) * e->P01;
    float P11 = e->P11 - K1 * H * e->P01;
    e->P00 = P00; e->P01 = P01; e->P11 = P11;
}

void dc_push_sample(dc_state_t *s, uint32_t t_us, int32_t raw)
{
    if (dc_tare_busy(s)) {                    /* tare samples bypass the filter */
        s->tare_sum += raw;
        s->tare_sum2 += (double)raw * raw;
        s->tare_n++;
        return;
    }

    float F = dc_counts_to_force(s, raw);
    float rho = active_rho(s);

    if (!s->ekf.initialised) {
        if (s->notch.enabled) dc_biquad_reset(&s->notch, F);
        s->last_force = F;
        ekf_reinit(&s->ekf, &s->cfg, rho, F, t_us);
        return;
    }

    F = dc_biquad_step(&s->notch, F);
    s->last_force = F;

    float dt = (float)(uint32_t)(t_us - s->ekf.t_us) * 1e-6f;
    ekf_predict(&s->ekf, &s->cfg, dt);
    s->ekf.t_us = t_us;
    ekf_update(&s->ekf, &s->cfg, rho, F);
}

float dc_output(const dc_state_t *s, uint32_t t_us)
{
    if (!s->ekf.initialised) return 0.0f;
    float dt = (float)(int32_t)(t_us - s->ekf.t_us) * 1e-6f + s->cfg.out_lead_s;
    if (dt < 0.0f) dt = 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    /* Singer-model prediction, same as ekf_predict() */
    float v = s->ekf.v + s->cfg.tau_a * (1.0f - expf(-dt / s->cfg.tau_a)) * s->ekf.a;
    if (v < 0.0f) v = 0.0f;                   /* the tunnel flow does not reverse */
    /* soft dead-band, continuous: 0 below d, slope 2 on [d, 2d], identity above */
    float d = s->cfg.v_deadband;
    if (d > 0.0f && v < 2.0f * d) v = (v < d) ? 0.0f : 2.0f * (v - d);
    if (v > s->cfg.v_max) v = s->cfg.v_max;
    return v;
}

/* ------------------------------------------------------------ formatter */

int dc_format_float(char *buf, float x, int decimals)
{
    static const uint32_t p10[] = {1, 10, 100, 1000, 10000, 100000};
    if (decimals < 0) decimals = 0;
    if (decimals > 5) decimals = 5;
    int n = 0;
    if (x != x) { buf[0] = 'n'; buf[1] = 'a'; buf[2] = 'n'; buf[3] = 0; return 3; }
    if (x < 0.0f) { buf[n++] = '-'; x = -x; }
    {   /* keep x * 10^decimals inside uint32 */
        const float xmax = 4.0e9f / (float)p10[decimals];
        if (!(x <= xmax)) x = xmax;                  /* also catches +inf */
    }
    uint32_t scaled = (uint32_t)(x * (float)p10[decimals] + 0.5f);
    uint32_t ip = scaled / p10[decimals];
    uint32_t fp = scaled % p10[decimals];
    char tmp[12];
    int k = 0;
    do { tmp[k++] = (char)('0' + ip % 10); ip /= 10; } while (ip);
    while (k) buf[n++] = tmp[--k];
    if (decimals) {
        buf[n++] = '.';
        for (int d = decimals - 1; d >= 0; --d) {
            buf[n + d] = (char)('0' + fp % 10);
            fp /= 10;
        }
        n += decimals;
    }
    buf[n] = 0;
    return n;
}
