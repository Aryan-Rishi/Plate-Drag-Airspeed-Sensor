/*
 * sim_shim.c - flat C API over drag_core for tools/simulate.py (ctypes).
 * Config is passed as named key/value pairs so Python never needs to mirror
 * the struct layout.  sim_set() re-initialises the filter and returns 0 for
 * an unknown key.
 */
#include "drag_core.h"
#include <stdlib.h>
#include <string.h>

void *sim_new(void)
{
    dc_state_t *s = (dc_state_t *)calloc(1, sizeof(dc_state_t));
    dc_config_t c;
    dc_default_config(&c);
    dc_init(s, &c);
    return s;
}

void sim_free(void *p) { free(p); }

int sim_set(void *p, const char *key, double val)
{
    dc_state_t *s = (dc_state_t *)p;
    dc_config_t c = s->cfg;
    float v = (float)val;
#define K(name) if (!strcmp(key, #name)) { c.name = v; goto ok; }
#define KI(name) if (!strcmp(key, #name)) { c.name = (int)val; goto ok; }
    K(newton_per_count) K(zero_counts) K(zero_tc) K(T_ref) K(c2) K(c1) K(rho_cal)
    KI(use_measured_rho) K(rho_fixed) KI(use_imu) K(m_eff) K(notch_hz) K(notch_q)
    K(fs_adc) K(sigma_F) K(sigma_rel) K(q_jerk) K(tau_a) K(v_floor) K(gate_sigma) K(out_lead_s) K(v_deadband) K(v_max)
    return 0;
ok:
    dc_init(s, &c);
    return 1;
}

void  sim_push(void *p, unsigned t_us, int raw) { dc_push_sample((dc_state_t *)p, t_us, raw); }
float sim_out(void *p, unsigned t_us) { return dc_output((dc_state_t *)p, t_us); }
void  sim_accel(void *p, float a) { dc_set_accel((dc_state_t *)p, a); }
void  sim_rho(void *p, float pa, float t, float rh)
{
    dc_set_temperature((dc_state_t *)p, t);
    dc_set_pressure((dc_state_t *)p, pa, rh);
}
float sim_force(void *p) { return ((dc_state_t *)p)->last_force; }
