/*
 * sensors.h - blocking drivers for the bridge ADC and the I2C environment
 * sensors.  Functions returning int give 1 for success (or "yes") and 0
 * otherwise.
 */
#ifndef SENSORS_H
#define SENSORS_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

extern I2C_HandleTypeDef hi2c1;

typedef struct {
    int nau_ok, mcp_ok, lps_ok, sht_ok, imu_ok, hx_ok;
    float adc_sps;                      /* measured bridge-ADC output rate */
    uint8_t lps_addr, imu_addr;
    uint32_t i2c_errors;
} sensors_status_t;

extern sensors_status_t g_sens;
extern int g_nau_poll;                  /* NAU7802: 1 if the DRDY wire is absent */

/* called during long waits; weak default does nothing, main.c feeds the
   watchdog in it */
void     sensors_wait_hook(void);

void     i2c_bus_init(void);
void     i2c_bus_recover(void);
int      i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n);
int      i2c_write(uint8_t addr, uint8_t reg, uint8_t val);
int      i2c_probe(uint8_t addr);

/* NAU7802 (24-bit bridge ADC) */
int      nau7802_init(void);            /* 320 SPS, PGA 128, LDO per NAU_VLDO_CODE, offset cal */
int      nau7802_data_ready(void);
int      nau7802_read(int32_t *counts);

/* HX711 (24-bit bridge ADC, bit-banged; channel A, gain 128) */
int      hx711_init(void);              /* also measures the output rate */
int      hx711_data_ready(void);
int      hx711_read(int32_t *counts);

/* whichever bridge ADC BRIDGE_ADC selects in board.h */
int      bridge_adc_init(void);         /* sets g_sens.adc_sps */
int      bridge_adc_ready(void);
int      bridge_adc_read(int32_t *counts);
int      bridge_adc_ok(void);

/* environment */
int      mcp9808_init(void);
int      mcp9808_read(float *temp_c);
int      lps22df_init(void);
int      lps22df_read(float *pressure_pa, float *temp_c);
int      sht40_init(void);
int      sht40_trigger(void);           /* start a measurement ... */
int      sht40_fetch(float *temp_c, float *rh);  /* ... read it >= 9 ms later */

/* IMU (LSM6DSV16X) */
int      imu_init(void);
int      imu_read_flow_accel(float *a_ms2);     /* along IMU_FLOW_AXIS [m/s^2] */

#endif
