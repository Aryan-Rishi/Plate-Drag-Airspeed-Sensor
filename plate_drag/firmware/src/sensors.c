/*
 * sensors.c - minimal blocking drivers for the bridge ADC (NAU7802 or HX711)
 * and the I2C environment sensors.  Register maps from the vendor datasheets
 * (NAU7802 rev 1.7, MCP9808 DS20005095, LPS22DF DS13665, SHT40 v6,
 * LSM6DSV16X DS13510).  Each init checks the part's ID register where it has
 * one.  The SHT40 is detected by ACK only, and the NAU7802 by ACK, its
 * power-up-ready bit and a successful offset calibration.
 */
#include "sensors.h"
#include "board.h"

I2C_HandleTypeDef hi2c1;
sensors_status_t g_sens;
int g_nau_poll;                         /* 1 = DRDY wire absent: poll CR over I2C */

/* called inside long waits so main.c can keep the watchdog fed */
__attribute__((weak)) void sensors_wait_hook(void) {}

static void wait_ms(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms) sensors_wait_hook();
}

#define I2C_TIMEOUT_MS 5u

/* ------------------------------------------------------------------ bus */

void i2c_bus_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;               /* weak backup; board pull-ups do the work */
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = I2C_SPEED_HZ;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

void i2c_bus_recover(void)
{
    /* clock out a stuck slave: 9 SCL pulses with SDA released, then STOP */
    HAL_I2C_DeInit(&hi2c1);
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++) {}
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; d++) {}
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    i2c_bus_init();
}

int i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                         buf, n, I2C_TIMEOUT_MS) != HAL_OK) {
        g_sens.i2c_errors++;
        return 0;
    }
    return 1;
}

int i2c_write(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1, I2C_TIMEOUT_MS) != HAL_OK) {
        g_sens.i2c_errors++;
        return 0;
    }
    return 1;
}

int i2c_probe(uint8_t addr)
{
    return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 2) == HAL_OK;
}

static int set_bits(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t r;
    if (!i2c_read(addr, reg, &r, 1)) return 0;
    r = (uint8_t)((r & ~mask) | (val & mask));
    return i2c_write(addr, reg, r);
}

/* -------------------------------------------------------------- NAU7802 */

#define NAU_PU_CTRL  0x00
#define NAU_CTRL1    0x01
#define NAU_CTRL2    0x02
#define NAU_ADCO_B2  0x12
#define NAU_ADC      0x15
#define NAU_PGA      0x1B
#define NAU_PGA_PWR  0x1C
#define NAU_REV      0x1F

#define PU_RR    (1u << 0)
#define PU_PUD   (1u << 1)
#define PU_PUA   (1u << 2)
#define PU_PUR   (1u << 3)
#define PU_CS    (1u << 4)
#define PU_CR    (1u << 5)
#define PU_AVDDS (1u << 7)
#define CTRL2_CALS (1u << 2)
#define CTRL2_CALERR (1u << 3)

int nau7802_init(void)
{
    uint8_t r;
    const uint8_t a = NAU7802_ADDR;
    g_sens.nau_ok = 0;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter: poll throttle and rate measurement */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    if (!i2c_probe(a)) return 0;

    /* reset, then power up digital and wait for PUR */
    if (!i2c_write(a, NAU_PU_CTRL, PU_RR)) return 0;
    HAL_Delay(1);
    if (!i2c_write(a, NAU_PU_CTRL, PU_PUD)) return 0;
    uint32_t t0 = HAL_GetTick();
    do {
        if (!i2c_read(a, NAU_PU_CTRL, &r, 1)) return 0;
        if (HAL_GetTick() - t0 > 50) return 0;
    } while (!(r & PU_PUR));

    /* analog power from the internal LDO (NAU_VLDO_CODE in board.h), PGA gain 128 (0b111) */
    if (!set_bits(a, NAU_PU_CTRL, PU_PUA | PU_AVDDS, PU_PUA | PU_AVDDS)) return 0;
    if (!i2c_write(a, NAU_CTRL1, (uint8_t)(((NAU_VLDO_CODE & 0x7u) << 3) | 0x7u))) return 0;

    /* 320 SPS (CRS=0b111), channel 1 */
    if (!set_bits(a, NAU_CTRL2, 0x70u | 0x80u, (uint8_t)(0x7u << 4))) return 0;

    /* datasheet power-on sequence: disable ADC chopper clock (REG_CHPS=0b11),
       enable the 330 pF PGA output cap on Vin2 (unused channel) */
    if (!i2c_write(a, NAU_ADC, 0x30)) return 0;
    if (!set_bits(a, NAU_PGA_PWR, 0x80u, 0x80u)) return 0;

    wait_ms(250);    /* LDO + reference settle */

    /* start conversions, then internal offset calibration (CALMOD=00) */
    if (!set_bits(a, NAU_PU_CTRL, PU_CS, PU_CS)) return 0;
    if (!set_bits(a, NAU_CTRL2, 0x03u | CTRL2_CALS, CTRL2_CALS)) return 0;
    t0 = HAL_GetTick();
    do {
        if (!i2c_read(a, NAU_CTRL2, &r, 1)) return 0;
        if (HAL_GetTick() - t0 > 1000) return 0;
        sensors_wait_hook();
    } while (r & CTRL2_CALS);
    if (r & CTRL2_CALERR) return 0;

#if NAU_USE_DRDY_PIN
    /* DRDY wiring check: the pin must go high within a few conversions,
       otherwise poll the CR bit over I2C */
    {
        GPIO_InitTypeDef g = {0};
        g.Pin = NAU_DRDY_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN;
        HAL_GPIO_Init(NAU_DRDY_PORT, &g);
        uint32_t t1 = HAL_GetTick();
        g_nau_poll = 1;
        while (HAL_GetTick() - t1 < 60) {
            if (HAL_GPIO_ReadPin(NAU_DRDY_PORT, NAU_DRDY_PIN) == GPIO_PIN_SET) { g_nau_poll = 0; break; }
        }
    }
#endif
    g_sens.nau_ok = 1;
    return 1;
}

int nau7802_data_ready(void)
{
#if NAU_USE_DRDY_PIN
    if (!g_nau_poll)
        return HAL_GPIO_ReadPin(NAU_DRDY_PORT, NAU_DRDY_PIN) == GPIO_PIN_SET;
    {
        static uint32_t last_us_tick;                 /* CPU cycles; poll at most every 0.5 ms */
        uint32_t now = DWT->CYCCNT;
        if ((now - last_us_tick) < SystemCoreClock / 2000u) return 0;
        last_us_tick = now;
        uint8_t r;
        if (!i2c_read(NAU7802_ADDR, NAU_PU_CTRL, &r, 1)) return 0;
        return (r & PU_CR) != 0;
    }
#else
    uint8_t r;
    if (!i2c_read(NAU7802_ADDR, NAU_PU_CTRL, &r, 1)) return 0;
    return (r & PU_CR) != 0;
#endif
}

int nau7802_read(int32_t *counts)
{
    uint8_t b[3];
    if (!i2c_read(NAU7802_ADDR, NAU_ADCO_B2, b, 3)) return 0;
    uint32_t u = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    if (u & 0x800000u) u |= 0xFF000000u;  /* sign-extend 24 -> 32 bit */
    *counts = (int32_t)u;
    return 1;
}

/* ---------------------------------------------------------------- HX711 */
/* Ported from the team's Lab 2 driver.  DOUT low = data ready; 24 clocks
 * MSB first, then 1 more clock selects channel A, gain 128 for the next
 * conversion.  SCK high for more than 60 us powers the chip down, so the
 * transfer (~50 us) runs with interrupts masked. */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT, cycles = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < cycles) {}
}

static inline void hx_sck(int on)
{
    HAL_GPIO_WritePin(HX711_SCK_PORT, HX711_SCK_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

int hx711_data_ready(void)
{
    return HAL_GPIO_ReadPin(HX711_DOUT_PORT, HX711_DOUT_PIN) == GPIO_PIN_RESET;
}

static int hx711_wait(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (!hx711_data_ready()) {
        if (HAL_GetTick() - t0 > timeout_ms) return 0;
        sensors_wait_hook();                         /* keeps the watchdog fed during a re-init */
    }
    return 1;
}

int hx711_read(int32_t *counts)
{
    uint32_t data = 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < 24; i++) {
        hx_sck(1); delay_us(1);
        data = (data << 1) | (hx711_data_ready() ? 0u : 1u);
        hx_sck(0); delay_us(1);
    }
    hx_sck(1); delay_us(1); hx_sck(0); delay_us(1);     /* 25th clock: A, gain 128 */
    __set_PRIMASK(primask);
    if (data == 0xFFFFFFu) return 0;                    /* DOUT stuck high: no chip */
    if (data & 0x800000u) data |= 0xFF000000u;
    *counts = (int32_t)data;
    return 1;
}

int hx711_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = HX711_SCK_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(HX711_SCK_PORT, &g);
    g.Pin = HX711_DOUT_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(HX711_DOUT_PORT, &g);
    dwt_init();

    g_sens.hx_ok = 0;
    g_sens.adc_sps = 0.0f;
    hx_sck(1); delay_us(100);                           /* > 60 us high: power down */
    hx_sck(0);                                          /* power up = reset to ch A, gain 128 */
    if (!hx711_wait(1000)) return 0;
    int32_t dummy;
    for (int i = 0; i < 5; i++) {                       /* settle after reset */
        if (!hx711_wait(500) || !hx711_read(&dummy)) return 0;
    }
    /* measure the output rate over 8 conversions (RATE pin: 10 or 80 SPS) */
    uint32_t c0 = DWT->CYCCNT;
    for (int i = 0; i < 8; i++) {
        if (!hx711_wait(500) || !hx711_read(&dummy)) return 0;
    }
    float sec = (float)(DWT->CYCCNT - c0) / (float)SystemCoreClock;
    g_sens.adc_sps = 8.0f / sec;
    g_sens.hx_ok = 1;
    return 1;
}

/* ------------------------------------------------------- bridge ADC switch */

int bridge_adc_init(void)
{
#if BRIDGE_ADC == ADC_HX711
    return hx711_init();
#else
    int ok = nau7802_init();
    g_sens.adc_sps = 0.0f;
    if (ok) {
        /* measure the real rate: the internal RC oscillator is only +/-3 %.
           Time 32 periods from sample 1 to 33; sample 0 may be stale. */
        int32_t dummy;
        uint32_t c0 = 0;
        int n = 0;
        uint32_t t0 = HAL_GetTick();
        while (n < 34 && HAL_GetTick() - t0 < 500) {
            if (nau7802_data_ready() && nau7802_read(&dummy)) {
                if (n == 1) c0 = DWT->CYCCNT;
                n++;
            }
        }
        if (n == 34)
            g_sens.adc_sps = 32.0f / ((float)(DWT->CYCCNT - c0) / (float)SystemCoreClock);
    }
    return ok;
#endif
}

int bridge_adc_ready(void)
{
#if BRIDGE_ADC == ADC_HX711
    return hx711_data_ready();
#else
    return nau7802_data_ready();
#endif
}

int bridge_adc_read(int32_t *counts)
{
#if BRIDGE_ADC == ADC_HX711
    return hx711_read(counts);
#else
    return nau7802_read(counts);
#endif
}

int bridge_adc_ok(void)
{
#if BRIDGE_ADC == ADC_HX711
    return g_sens.hx_ok;
#else
    return g_sens.nau_ok;
#endif
}

/* -------------------------------------------------------------- MCP9808 */

int mcp9808_init(void)
{
    uint8_t id[2];
    g_sens.mcp_ok = 0;
    if (!i2c_read(MCP9808_ADDR, 0x06, id, 2)) return 0;      /* manufacturer ID */
    if (id[0] != 0x00 || id[1] != 0x54) return 0;
    /* resolution register 0x08: 0x03 = 0.0625 degC (250 ms conversion) */
    i2c_write(MCP9808_ADDR, 0x08, 0x03);
    g_sens.mcp_ok = 1;
    return 1;
}

int mcp9808_read(float *t)
{
    uint8_t b[2];
    if (!i2c_read(MCP9808_ADDR, 0x05, b, 2)) return 0;
    int16_t raw = (int16_t)(((b[0] & 0x1F) << 8) | b[1]);
    if (raw & 0x1000) raw = (int16_t)(raw - 0x2000);           /* 13-bit two's complement */
    *t = (float)raw * 0.0625f;
    return 1;
}

/* -------------------------------------------------------------- LPS22DF */

int lps22df_init(void)
{
    const uint8_t cand[2] = {LPS22DF_ADDR_A, LPS22DF_ADDR_B};
    g_sens.lps_ok = 0;
    for (int i = 0; i < 2; i++) {
        uint8_t who;
        if (i2c_probe(cand[i]) && i2c_read(cand[i], 0x0F, &who, 1) && who == 0xB4) {
            g_sens.lps_addr = cand[i];
            i2c_write(cand[i], 0x11, 0x08);          /* CTRL_REG2: BDU */
            i2c_write(cand[i], 0x10, (uint8_t)((0x2u << 3) | 0x3u)); /* 4 Hz, AVG 32 */
            g_sens.lps_ok = 1;
            return 1;
        }
    }
    return 0;
}

int lps22df_read(float *p_pa, float *t_c)
{
    uint8_t b[5];
    if (!g_sens.lps_ok || !i2c_read(g_sens.lps_addr, 0x28, b, 5)) return 0;
    int32_t p = (int32_t)(((uint32_t)b[2] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[0] << 8)) >> 8;
    int16_t t = (int16_t)((b[4] << 8) | b[3]);
    *p_pa = (float)p / 4096.0f * 100.0f;     /* 4096 LSB/hPa */
    *t_c = (float)t / 100.0f;
    return 1;
}

/* ---------------------------------------------------------------- SHT40 */

int sht40_init(void)
{
    g_sens.sht_ok = i2c_probe(SHT40_ADDR);
    return g_sens.sht_ok;
}

int sht40_trigger(void)
{
    uint8_t cmd = 0xFD;                       /* high precision, ~9 ms; main.c fetches on the next env update */
    return HAL_I2C_Master_Transmit(&hi2c1, SHT40_ADDR << 1, &cmd, 1, I2C_TIMEOUT_MS) == HAL_OK;
}

static uint8_t sht_crc(const uint8_t *d)
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (uint8_t)((crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1);
    }
    return crc;
}

int sht40_fetch(float *t_c, float *rh)
{
    uint8_t b[6];
    if (HAL_I2C_Master_Receive(&hi2c1, SHT40_ADDR << 1, b, 6, I2C_TIMEOUT_MS) != HAL_OK) return 0;
    if (sht_crc(&b[0]) != b[2] || sht_crc(&b[3]) != b[5]) return 0;
    float st = (float)((b[0] << 8) | b[1]);
    float sr = (float)((b[3] << 8) | b[4]);
    *t_c = -45.0f + 175.0f * st / 65535.0f;
    float h = -6.0f + 125.0f * sr / 65535.0f;
    *rh = h < 0.0f ? 0.0f : (h > 100.0f ? 100.0f : h);
    return 1;
}

/* ----------------------------------------------------------- LSM6DSV16X */

int imu_init(void)
{
    const uint8_t cand[2] = {LSM6DSV16X_ADDR_A, LSM6DSV16X_ADDR_B};
    g_sens.imu_ok = 0;
    for (int i = 0; i < 2; i++) {
        uint8_t who;
        if (i2c_probe(cand[i]) && i2c_read(cand[i], 0x0F, &who, 1) && who == 0x70) {
            const uint8_t a = cand[i];
            g_sens.imu_addr = a;
            i2c_write(a, 0x12, 0x44);   /* CTRL3: BDU | IF_INC */
            i2c_write(a, 0x17, 0x00);   /* CTRL8: +/-2 g */
            i2c_write(a, 0x10, 0x08);   /* CTRL1: high-perf, ODR 480 Hz */
            g_sens.imu_ok = 1;
            return 1;
        }
    }
    return 0;
}

int imu_read_flow_accel(float *a)
{
    uint8_t b[6];
    if (!g_sens.imu_ok || !i2c_read(g_sens.imu_addr, 0x28, b, 6)) return 0;
    int16_t v = (int16_t)((b[2 * IMU_FLOW_AXIS + 1] << 8) | b[2 * IMU_FLOW_AXIS]);
    *a = IMU_FLOW_SIGN * (float)v * 0.061e-3f * 9.80665f;   /* 0.061 mg/LSB @ 2 g */
    return 1;
}
