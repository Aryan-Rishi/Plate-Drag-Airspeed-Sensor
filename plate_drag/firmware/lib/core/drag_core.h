/*
 * drag_core.h - hardware-independent signal chain for the plate-drag
 * airspeed sensor (COMP0219 Stage 1).
 *
 * Plain C99 with no HAL dependency, so the same code is flashed to the
 * Nucleo-F411RE and compiled on a PC for the unit tests and the Python
 * simulator (tests/sim_shim.c, via ctypes).
 *
 * Signal chain, one dc_push_sample() call per ADC sample (~320 Hz):
 *
 *   raw counts --(tare, temperature drift, gain)--> F_meas [N]
 *              --(optional IMU inertial correction)--> F_aero [N]
 *              --(optional notch, 50 Hz mains hum on the rig)--> F_filt [N]
 *              --(EKF, state [v, dv/dt])--> v_hat [m/s]
 *
 * The EKF uses the drag model F = (rho/rho_cal)(c2 v|v| + c1 v), a Singer
 * acceleration model, force-dependent measurement noise and an innovation
 * gate.  Three gated samples of the same sign are taken as a real step and
 * restart the filter from the exact inverse of the force model.
 *
 * The firmware's output tick (OUTPUT_RATE_HZ, 320 Hz) calls dc_output(), which
 * extrapolates the EKF state to the output instant plus an optional lead.
 */
#ifndef DRAG_CORE_H
#define DRAG_CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- config */

typedef struct {
    /* --- load cell / ADC ------------------------------------------------ */
    float newton_per_count;  /* static gain, from dead-weight calibration [N/count] */
    float zero_counts;       /* zero offset at T_ref (fallback if boot tare fails) */
    float zero_tc;           /* zero drift [counts/degC] */
    float T_ref;             /* reference temperature for zero_counts [degC] */
    float tare_max_shift;    /* reject a tare that moves the zero by more than this [counts]
                                (guards against a tare with the fan on); 0 = no check */

    /* --- aerodynamic calibration: F = (rho/rho_cal)(c2 v|v| + c1 v) ----- */
    float c2;                /* [N s^2/m^2]  = 0.5 rho_cal Cd A */
    float c1;                /* [N s/m]      low-Re / support-drag correction */
    float rho_cal;           /* density during calibration [kg/m^3] */

    /* --- density policy ------------------------------------------------ */
    int   use_measured_rho;  /* 0: use rho_fixed (match ground-truth convention) */
    float rho_fixed;         /* [kg/m^3] */

    /* --- inertial (vibration) compensation ----------------------------- */
    int   use_imu;
    float m_eff;             /* effective moving mass seen by the cell [kg] */

    /* --- notch on the force signal (notch_hz = 0 disables) ------------- */
    float notch_hz;          /* [Hz] */
    float notch_q;
    float fs_adc;            /* nominal ADC rate used to design the notch [Hz] */

    /* --- EKF tuning ----------------------------------------------------- */
    float sigma_F;           /* additive (ADC) noise std [N] per ADC sample */
    float sigma_rel;         /* multiplicative aero noise (shedding/turbulence), fraction of F */
    float q_jerk;            /* process noise PSD on dv/dt [(m/s^2)^2/s] */
    float tau_a;             /* acceleration decorrelation time (Singer) [s] */
    float v_floor;           /* Jacobian floor near v=0 [m/s] */
    float gate_sigma;        /* innovation gate in sigmas (<=0 disables) */
    float out_lead_s;        /* extra extrapolation time added in dc_output() [s] */
    float v_deadband;        /* soft dead-band at zero speed [m/s] (0 disables) */
    float v_max;             /* output clamp [m/s] */
} dc_config_t;

/* nominal defaults for the host tests and simulator; the firmware overrides
   most fields from calibration.h */
void dc_default_config(dc_config_t *cfg);

/* ---------------------------------------------------------------- biquad */

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
    int   enabled;
} dc_biquad_t;

void  dc_biquad_notch(dc_biquad_t *f, float fs, float f0, float q);
float dc_biquad_step(dc_biquad_t *f, float x);
void  dc_biquad_reset(dc_biquad_t *f, float x_steady);

/* ------------------------------------------------------------------- EKF */

typedef struct {
    float v, a;              /* state: airspeed [m/s], its rate [m/s^2] */
    float P00, P01, P11;     /* symmetric covariance */
    uint32_t t_us;           /* timestamp of the state */
    int   initialised;
    uint32_t n_rejected;     /* gated outliers (diagnostic) */
    uint32_t n_consec_rej;   /* consecutive same-sign gated samples */
    float    rej_sum;        /* sum of z over the current gated run */
    int      rej_sign;       /* sign of the current gated run */
    uint32_t n_jumps;        /* re-initialisations on detected steps (diagnostic) */
} dc_ekf_t;

/* ------------------------------------------------------------- top level */

typedef struct {
    dc_config_t cfg;
    dc_ekf_t    ekf;
    dc_biquad_t notch;
    float zero_counts;       /* active tare */
    float temp_c;            /* latest structure temperature */
    float rho;               /* latest density estimate */
    float accel_x;           /* latest base acceleration along flow axis [m/s^2] */
    float last_force;        /* diagnostic: F after all corrections [N] */
    /* tare accumulator */
    double tare_sum, tare_sum2;
    uint32_t tare_n, tare_target;
} dc_state_t;

void  dc_init(dc_state_t *s, const dc_config_t *cfg);

/* environmental inputs (call whenever new values exist, rate does not matter) */
void  dc_set_temperature(dc_state_t *s, float temp_c);
void  dc_set_pressure(dc_state_t *s, float pressure_pa, float humidity_rh);
void  dc_set_accel(dc_state_t *s, float accel_x);

/* tare: the next n samples pushed are accumulated as raw counts instead of
   being filtered; dc_tare_busy() returns 1 until all n have arrived */
void  dc_tare_begin(dc_state_t *s, uint32_t n_samples);
int   dc_tare_busy(const dc_state_t *s);
/* returns 1 and restarts the EKF if the tare was accepted (std below
   max_std_counts and, when cfg.tare_max_shift > 0, close to the calibrated
   zero); returns 0 and keeps the stored zero otherwise */
int   dc_tare_result(dc_state_t *s, float max_std_counts);

/* one ADC sample (timestamp in microseconds, wraps safely) */
void  dc_push_sample(dc_state_t *s, uint32_t t_us, int32_t raw_counts);

/* airspeed estimate at time t_us (does not modify the state) */
float dc_output(const dc_state_t *s, uint32_t t_us);

/* helpers exposed for testing */
float dc_counts_to_force(const dc_state_t *s, int32_t raw_counts);
float dc_air_density(float pressure_pa, float temp_c, float humidity_rh);
float dc_force_model(const dc_config_t *c, float rho, float v);
float dc_invert_force(const dc_config_t *c, float rho, float F);

/* float -> ASCII with 0..5 decimals, so the firmware needs no printf float
   support; writes a terminated string and returns its length */
int   dc_format_float(char *buf, float x, int decimals);

#ifdef __cplusplus
}
#endif
#endif /* DRAG_CORE_H */
