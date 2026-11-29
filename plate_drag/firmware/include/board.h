/*
 * board.h - pin map, bus addresses and build options.
 *
 * Hardware: Nucleo-F411RE, Adafruit NAU7802 STEMMA QT (#4538) bridge ADC,
 * optional X-NUCLEO-IKS4A1 and MCP9808 on the same I2C bus, TMP36 on the
 * load cell.  The Lab 2 HX711 is kept as a build option.
 */
#ifndef BOARD_H
#define BOARD_H

/* ---- bridge ADC ---------------------------------------------------------
 * Default: NAU7802 on I2C1 with DRDY on D7 (see below).
 * Option:  HX711 as in Lab 2, bit-banged 2-wire interface.
 *   SCK -> D2 = PA10, DOUT -> D4 = PB5 (Lab 2 wiring).
 *   VDD (logic) -> 3V3.  If the breakout has separate VCC/VDD pins, VCC
 *   (analog) -> 5V gives E+ ~4.3 V and better SNR; otherwise both on 3V3.
 *   RATE pin high = 80 SPS; most boards tie it low (10 SPS).  The firmware
 *   measures the actual rate at boot and 'i' reports it.
 */
#define ADC_HX711           1
#define ADC_NAU7802         2
#define BRIDGE_ADC          ADC_NAU7802     /* 320 SPS, against 80 SPS for the HX711 */
#define HX711_SCK_PORT      GPIOA
#define HX711_SCK_PIN       GPIO_PIN_10
#define HX711_DOUT_PORT     GPIOB
#define HX711_DOUT_PIN      GPIO_PIN_5

/* I2C1 on the Arduino header: D15 = PB8 (SCL), D14 = PB9 (SDA).  The IKS4A1
 * (if stacked), the NAU7802 board and the MCP9808 all share this bus.  The
 * Adafruit board has its own 10 k pull-ups to its 3.3 V regulator, which is
 * fine alongside one other set.
 * 100 kHz because the bus runs about 1 m out of the tunnel on loose wires with
 * only those 10 k pull-ups; NAU7802 reads at 320 SPS take ~19 % of the bus. */
#define I2C_SPEED_HZ        100000u

/* NAU7802 data-ready (Adafruit "DRDY" pin) -> D7 = PA8.  Set to 0 to poll the
 * CR bit over I2C instead.  If 1 but the pin never goes high (wire missing),
 * the driver falls back to polling by itself. */
#define NAU_USE_DRDY_PIN    1

/* NAU7802 internal LDO, which excites the bridge.  The datasheet requires
 * DVDD >= LDO output + 0.3 V.  The Adafruit board makes DVDD with its own
 * 3.3 V regulator from VIN, so VIN must come from the Nucleo's 5V pin (from
 * 3V3 the regulator drops out and DVDD sits below 3.3 V).  The highest valid
 * setting is then 3.0 V; 3.3 V (code 4) and 3.6 V (code 3) would both run
 * the LDO in dropout.  The measurement is ratiometric, so the N/count
 * calibration does not depend on this choice. */
#define NAU_VLDO_CODE       5u          /* 5 = 3.0 V, 4 = 3.3 V (needs DVDD >= 3.6 V) */
#define NAU_DRDY_PORT       GPIOA
#define NAU_DRDY_PIN        GPIO_PIN_8

/* 7-bit addresses.  For the IKS4A1 parts, _A is the shield default and init
 * also tries _B. */
#define NAU7802_ADDR        0x2A
#define MCP9808_ADDR        0x18      /* A0..A2 = 0 */
#define LPS22DF_ADDR_A      0x5D      /* SA0 high */
#define LPS22DF_ADDR_B      0x5C
#define SHT40_ADDR          0x44
#define LSM6DSV16X_ADDR_A   0x6B
#define LSM6DSV16X_ADDR_B   0x6A

/* IMU axis along the flow (the load cell's sensitive axis): 0=X 1=Y 2=Z, sign
 * +1/-1.  Only used for inertial compensation (CAL_USE_IMU); confirm with a tap
 * test on the mounted rig before enabling it. */
#define IMU_FLOW_AXIS       0
#define IMU_FLOW_SIGN       (+1.0f)

/* user LED / button on the Nucleo */
#define LED_PORT            GPIOA
#define LED_PIN             GPIO_PIN_5
#define BTN_PORT            GPIOC
#define BTN_PIN             GPIO_PIN_13      /* blue button = tare */

/* Load-cell (structure) temperature for the zero-drift model.  Only the
 * sensing head is inside the tunnel, so the default is a TMP36 glued to the
 * fixed block next to the cell's fixed end, with 3 analog wires (3V3, GND,
 * Vout) to A0 = PA0 and no I2C into the tunnel.
 *   1 = TMP36 on PA0, 0 = MCP9808 on the fixed block (I2C), 2 = none (boot
 *   tare only).
 * Air temperature for density is measured outside the tunnel: SHT40, else
 * MCP9808, else LPS22DF, whichever is present.
 *
 * The bridge cable to the sensor head should be shielded and twisted.  If the
 * IKS4A1 is moved under the plate for inertial compensation, its I2C shares
 * that harness; check the I2C error count from 'i'. */
#define STRUCT_TEMP_SENSOR  1

/* timing */
#define OUTPUT_RATE_HZ      320u             /* = NAU7802 SPS, so every line carries a new sample.  The tunnel
                                                logger flags a stream below 98 % of 200 Hz and the TA laptop loses
                                                ~1.5 % of lines, so this leaves a margin.  Must divide 1 MHz
                                                (TIM2 period). */
#define ENV_PERIOD_MS       500u
#define BOOT_TARE_SECONDS   2u               /* tare length; samples = seconds x measured SPS */
#define TARE_MAX_STD_COUNTS 6000.0f          /* still-air std was 254 counts on the bench but 2270-2730 on the
                                                mounted rig (50 Hz mains hum); ~2x the rig value still rejects
                                                a touch on the disc */
#define TARE_MAX_SHIFT_N    3.5e-3f          /* reject a tare that moves the zero by more than this (fan left
                                                on).  3.5 mN is F(1 m/s) for the nominal disc model.  Only
                                                applied when CAL_ZERO_COUNTS is non-zero. */
#define ADC_STALL_MS        50u              /* no bridge sample for this long -> recover + re-init */

/* stream format: 0 = ASCII "%.3f\n" (default), 1 = raw little-endian float32 */
#define STREAM_BINARY       0
#define STREAM_DECIMALS     3

#endif
