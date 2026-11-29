/*
 * main.c - COMP0219 Stage 1 plate-drag airspeed sensor, Nucleo-F411RE.
 *
 * Super-loop, no RTOS:
 *   - bridge ADC data-ready is polled (NAU7802 at 320 SPS, or the HX711
 *     option at 80 SPS) and each sample goes to dc_push_sample() (EKF update)
 *   - the TIM2 interrupt at OUTPUT_RATE_HZ (320 Hz) sets a flag; the loop then
 *     takes the EKF estimate, low-pass filters and delays it to match the
 *     tunnel reference's lag, and sends one line
 *   - every ENV_PERIOD_MS: temperature, pressure and humidity for the
 *     zero-drift model and air density
 *   - USART2 (ST-LINK virtual COM port) 115200 8N1 with a DMA TX ring, and
 *     single-character commands on RX (see print_help())
 *
 * The output rate comes from TIM2, clocked from the ST-LINK's 8 MHz crystal
 * via HSE bypass, so it is exact and does not depend on the bridge ADC's RC
 * oscillator.
 */
#include "stm32f4xx_hal.h"
#include "board.h"
#include <math.h>
#include "calibration.h"
#include "sensors.h"
#include "drag_core.h"
#include <string.h>

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;
TIM_HandleTypeDef htim2, htim5;
IWDG_HandleTypeDef hiwdg;
ADC_HandleTypeDef hadc1;

static dc_state_t g_dc;
static volatile uint32_t g_tick_pending;
static volatile uint32_t g_tick_missed;
static volatile uint8_t g_rx_byte;
static volatile int g_cmd = -1;

typedef enum { MODE_STREAM = 0, MODE_RAW = 1, MODE_QUIET = 2 } out_mode_t;
static out_mode_t g_mode = MODE_STREAM;

/* latest environment readings, for the raw log and the 'c' printout */
static float g_T_mcp = 22.0f, g_T_lps = 22.0f, g_T_sht = 22.0f;
static float g_T_struct = 22.0f;   /* load-cell temperature (zero-drift model) */
static int   g_tmp36_ok;
static float g_p_pa = 101325.0f, g_rh = 40.0f;
static float g_acc_lp = 0.0f;
static uint32_t g_adc_samples, g_out_samples, g_tx_dropped;

/* ===================================================== UART TX ring (DMA) */

/* The main loop appends at tx_head; the DMA-complete interrupt advances
 * tx_tail.  Each DMA transfer sends one contiguous chunk up to the end of the
 * buffer. */
#define TX_RING 2048u
static uint8_t tx_buf[TX_RING];
static volatile uint32_t tx_head, tx_tail, tx_inflight;

static void tx_kick(void)
{
    if (tx_inflight || huart2.gState != HAL_UART_STATE_READY) return;
    uint32_t h = tx_head, t = tx_tail;
    if (h == t) return;
    uint32_t n = (h > t) ? (h - t) : (TX_RING - t);   /* contiguous chunk */
    tx_inflight = n;
    if (HAL_UART_Transmit_DMA(&huart2, &tx_buf[t], (uint16_t)n) != HAL_OK) tx_inflight = 0;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    tx_tail = (tx_tail + tx_inflight) % TX_RING;
    tx_inflight = 0;
    tx_kick();
}

static void tx_write(const void *data, uint32_t n)
{
    const uint8_t *p = (const uint8_t *)data;
    __disable_irq();
    uint32_t used = (tx_head + TX_RING - tx_tail) % TX_RING;
    if (used + n >= TX_RING) { g_tx_dropped++; __enable_irq(); return; }  /* whole message or nothing */
    for (uint32_t i = 0; i < n; i++) { tx_buf[tx_head] = p[i]; tx_head = (tx_head + 1) % TX_RING; }
    tx_kick();
    __enable_irq();
}

static void tx_str(const char *s) { tx_write(s, (uint32_t)strlen(s)); }

static void tx_flush(void)
{
    uint32_t t0 = HAL_GetTick();
    while ((tx_head != tx_tail || tx_inflight) && HAL_GetTick() - t0 < 500) {}
}

/* number formatting without printf (newlib-nano's printf has no float support);
   each returns the new end of the buffer */
static char *put_u(char *p, uint32_t v)
{
    char t[11]; int k = 0;
    do { t[k++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (k) *p++ = t[--k];
    return p;
}
static char *put_i(char *p, int32_t v)
{
    if (v < 0) { *p++ = '-'; return put_u(p, (uint32_t)(-(int64_t)v)); }
    return put_u(p, (uint32_t)v);
}
static char *put_s(char *p, const char *s) { while (*s) *p++ = *s++; return p; }
static char *put_f(char *p, float x, int d) { return p + dc_format_float(p, x, d); }
static char *put_e(char *p, float x)
{
    /* scientific notation with 5 significant digits */
    if (x == 0.0f) { *p++ = '0'; return p; }
    if (!isfinite(x)) return put_s(p, x != x ? "nan" : (x > 0.0f ? "inf" : "-inf"));
    int e = 0;
    float m = x < 0.0f ? -x : x;
    while (m >= 10.0f) { m /= 10.0f; e++; }
    while (m < 1.0f)   { m *= 10.0f; e--; }
    if (x < 0.0f) *p++ = '-';
    p = put_f(p, m, 4);
    *p++ = 'e';
    return put_i(p, e);
}

/* ========================================================== clock/periph */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 8 MHz from the ST-LINK MCO (HSE bypass) -> 100 MHz.  Falls back to the
       16 MHz HSI, also 100 MHz, if the board's solder bridges do not route MCO. */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_BYPASS;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 400;
    osc.PLL.PLLP = RCC_PLLP_DIV4;
    osc.PLL.PLLQ = 8;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        osc.HSEState = RCC_HSE_OFF;
        osc.HSIState = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
        osc.PLL.PLLM = 16;
        HAL_RCC_OscConfig(&osc);
    }
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;   /* 50 MHz, timers 100 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3);
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin = LED_PIN; g.Mode = GPIO_MODE_OUTPUT_PP; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);
    g.Pin = BTN_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BTN_PORT, &g);
#if BRIDGE_ADC == ADC_NAU7802
    g.Pin = NAU_DRDY_PIN; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(NAU_DRDY_PORT, &g);
#endif
}

static void uart_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &g);

    hdma_usart2_tx.Instance = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_usart2_tx);
    __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    g_cmd = g_rx_byte;
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    /* overrun/noise on RX: restart reception */
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rx_byte, 1);
    /* if the error also ended a TX transfer, resend from the current tail */
    if (tx_inflight && huart2.gState == HAL_UART_STATE_READY) { tx_inflight = 0; tx_kick(); }
}

static void timers_init(void)
{
    /* TIM5: free-running 32-bit microsecond timestamp (wraps after ~71 min;
       drag_core handles the wrap) */
    __HAL_RCC_TIM5_CLK_ENABLE();
    htim5.Instance = TIM5;
    htim5.Init.Prescaler = 100 - 1;
    htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim5.Init.Period = 0xFFFFFFFFu;
    htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim5);
    HAL_TIM_Base_Start(&htim5);

    /* TIM2: OUTPUT_RATE_HZ output tick */
    __HAL_RCC_TIM2_CLK_ENABLE();
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 100 - 1;                     /* 1 MHz */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = (1000000u / OUTPUT_RATE_HZ) - 1; /* 3125 us at 320 Hz */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim2);
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_TIM_Base_Start_IT(&htim2);
}

static inline uint32_t now_us(void) { return TIM5->CNT; }

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h)
{
    if (h->Instance == TIM2) {
        if (g_tick_pending) g_tick_missed++;
        g_tick_pending = 1;
    }
}

/* keeps the watchdog fed during blocking sensor waits once it is running */
static int g_wdg_on;
void sensors_wait_hook(void) { if (g_wdg_on) HAL_IWDG_Refresh(&hiwdg); }

static void watchdog_init(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;   /* ~1 kHz from LSI */
    hiwdg.Init.Reload = 500;                     /* ~0.5 s */
    HAL_IWDG_Init(&hiwdg);
    g_wdg_on = 1;
}

/* ============================================================ application */

static void load_config(dc_config_t *c)
{
    dc_default_config(c);
    c->newton_per_count = CAL_NEWTON_PER_COUNT;
    c->zero_counts = CAL_ZERO_COUNTS;
    c->zero_tc = CAL_ZERO_TC;
    c->T_ref = CAL_T_REF;
    c->c2 = CAL_C2;
    c->c1 = CAL_C1;
    c->rho_cal = CAL_RHO_CAL;
    c->use_measured_rho = CAL_USE_MEASURED_RHO;
    c->rho_fixed = CAL_RHO_FIXED;
    c->use_imu = CAL_USE_IMU;
    c->m_eff = CAL_M_EFF;
    c->notch_hz = CAL_NOTCH_HZ;
    c->notch_q = CAL_NOTCH_Q;
    c->sigma_F = CAL_SIGMA_F;
    c->sigma_rel = CAL_SIGMA_REL;
    c->q_jerk = CAL_Q_JERK;
    c->tau_a = CAL_TAU_A;
    c->v_floor = CAL_V_FLOOR;
    c->gate_sigma = CAL_GATE_SIGMA;
    c->out_lead_s = CAL_OUT_LEAD_S;
    c->v_deadband = CAL_V_DEADBAND;
    /* with a calibrated zero, reject boot/button tares that move it by more
       than TARE_MAX_SHIFT_N (fan left running); with the placeholder zero of
       0, no check */
    c->tare_max_shift = (CAL_ZERO_COUNTS != 0.0f && CAL_NEWTON_PER_COUNT != 0.0f)
                        ? TARE_MAX_SHIFT_N / fabsf(CAL_NEWTON_PER_COUNT) : 0.0f;
}

static void print_help(void)
{
    tx_str("\n# plate-drag airspeed sensor - commands:\n"
           "#  s stream (320 Hz float)   r raw log   q quiet\n"
           "#  c print calibration       t tare (fan OFF!)\n"
           "#  i i2c scan / status       h help\n");
}

static void print_calibration(void)
{
    static char b[1024];
    const dc_config_t *c = &g_dc.cfg;
    char *p = b;
    p = put_s(p, "\n{\"cal_id\":\"" CAL_ID "\"");
    p = put_s(p, ",\"newton_per_count\":"); p = put_e(p, c->newton_per_count);
    p = put_s(p, ",\"zero_counts_cal\":");  p = put_e(p, c->zero_counts);
    p = put_s(p, ",\"zero_counts_active\":"); p = put_e(p, g_dc.zero_counts);
    p = put_s(p, ",\"zero_tc\":");          p = put_e(p, c->zero_tc);
    p = put_s(p, ",\"T_ref\":");            p = put_f(p, c->T_ref, 2);
    p = put_s(p, ",\"c2\":");               p = put_e(p, c->c2);
    p = put_s(p, ",\"c1\":");               p = put_e(p, c->c1);
    p = put_s(p, ",\"rho_cal\":");          p = put_f(p, c->rho_cal, 4);
    p = put_s(p, ",\"use_measured_rho\":"); p = put_i(p, c->use_measured_rho);
    p = put_s(p, ",\"rho_fixed\":");        p = put_f(p, c->rho_fixed, 4);
    p = put_s(p, ",\"rho_live\":");         p = put_f(p, g_dc.rho, 4);
    p = put_s(p, ",\"use_imu\":");          p = put_i(p, c->use_imu);
    p = put_s(p, ",\"m_eff\":");            p = put_e(p, c->m_eff);
    p = put_s(p, ",\"notch_hz\":");         p = put_f(p, c->notch_hz, 2);
    p = put_s(p, ",\"sigma_F\":");          p = put_e(p, c->sigma_F);
    p = put_s(p, ",\"sigma_rel\":");        p = put_e(p, c->sigma_rel);
    p = put_s(p, ",\"q_jerk\":");           p = put_e(p, c->q_jerk);
    p = put_s(p, ",\"tau_a\":");            p = put_e(p, c->tau_a);
    p = put_s(p, ",\"out_lead_s\":");       p = put_e(p, c->out_lead_s);
    p = put_s(p, ",\"out_delay_s\":");      p = put_e(p, CAL_OUT_DELAY_S);
    p = put_s(p, ",\"out_tau_s\":");        p = put_e(p, CAL_OUT_TAU_S);
    p = put_s(p, ",\"v_floor\":");          p = put_e(p, c->v_floor);
    p = put_s(p, ",\"v_deadband\":");       p = put_e(p, c->v_deadband);
    p = put_s(p, ",\"T_struct\":");         p = put_f(p, g_T_struct, 2);
    p = put_s(p, ",\"T_mcp\":");            p = put_f(p, g_T_mcp, 2);
    p = put_s(p, ",\"p_pa\":");             p = put_f(p, g_p_pa, 1);
    p = put_s(p, ",\"rh\":");               p = put_f(p, g_rh, 1);
    p = put_s(p, ",\"build\":\"" __DATE__ " " __TIME__ "\"}\n");
    tx_write(b, (uint32_t)(p - b));
}

static void print_status(void)
{
    static char b[400];
    char *p = b;
    p = put_s(p, "\n# i2c:");
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        HAL_IWDG_Refresh(&hiwdg);                    /* a stuck bus makes each probe slow */
        if (i2c_probe(a) && found++ < 16) {
            static const char hx[] = "0123456789ABCDEF";
            p = put_s(p, " 0x"); *p++ = hx[a >> 4]; *p++ = hx[a & 15];
        }
    }
    if (found > 16) p = put_s(p, " ... (bus fault?)");
    p = put_s(p, "\n# adc=");
    p = put_s(p, BRIDGE_ADC == ADC_HX711 ? "HX711" : "NAU7802");
    p = put_s(p, " ok="); p = put_i(p, bridge_adc_ok());
    p = put_s(p, " sps="); p = put_f(p, g_sens.adc_sps, 1);
#if BRIDGE_ADC == ADC_HX711
    if (g_sens.adc_sps > 0.0f && g_sens.adc_sps < 40.0f) p = put_s(p, " (WARNING: RATE pin low - set it high for 80 SPS)");
#else
    p = put_s(p, g_nau_poll ? " drdy=I2C-poll (INT wire not detected)" : " drdy=pin");
#endif
    p = put_s(p, " mcp=");  p = put_i(p, g_sens.mcp_ok);
    p = put_s(p, " lps=");  p = put_i(p, g_sens.lps_ok);
    p = put_s(p, " sht=");  p = put_i(p, g_sens.sht_ok);
    p = put_s(p, " imu=");  p = put_i(p, g_sens.imu_ok);
    p = put_s(p, " tmp36="); p = put_i(p, g_tmp36_ok);
    p = put_s(p, " i2c_err="); p = put_u(p, g_sens.i2c_errors);
    p = put_s(p, " adc_n="); p = put_u(p, g_adc_samples);
    p = put_s(p, " out_n="); p = put_u(p, g_out_samples);
    p = put_s(p, " missed="); p = put_u(p, g_tick_missed);
    p = put_s(p, " txdrop="); p = put_u(p, g_tx_dropped);
    p = put_s(p, " ekf_rej="); p = put_u(p, g_dc.ekf.n_rejected);
    p = put_s(p, " ekf_jumps="); p = put_u(p, g_dc.ekf.n_jumps);
    p = put_s(p, "\n");
    tx_write(b, (uint32_t)(p - b));
}

static void do_tare_blocking(void)
{
    /* dc_push_sample() accumulates raw counts while a tare is pending.  The
       LED blinks fast meanwhile; give up after 5 s and use what arrived. */
    uint32_t n = (uint32_t)(BOOT_TARE_SECONDS * (g_sens.adc_sps > 1.0f ? g_sens.adc_sps : 10.0f));
    dc_tare_begin(&g_dc, n < 8u ? 8u : n);
    uint32_t t0 = HAL_GetTick();
    while (dc_tare_busy(&g_dc) && HAL_GetTick() - t0 < 5000) {
        HAL_IWDG_Refresh(&hiwdg);
        if (bridge_adc_ready()) {
            int32_t raw;
            if (bridge_adc_read(&raw)) dc_push_sample(&g_dc, now_us(), raw);
        }
        HAL_GPIO_WritePin(LED_PORT, LED_PIN, ((HAL_GetTick() / 50) & 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    int ok = dc_tare_result(&g_dc, TARE_MAX_STD_COUNTS);
    if (!ok && g_dc.zero_counts == 0.0f)        /* no zero at all yet: a noisy zero beats none */
        ok = dc_tare_result(&g_dc, 1e30f);
    /* status text only outside stream mode, so the stream stays numbers only */
    if (g_mode != MODE_STREAM) tx_str(ok ? "# tare OK\n" : "# tare REJECTED (noisy, or zero moved: fan on?) - kept stored zero\n");
}

/* ---- TMP36 on PA0 (ADC1_IN0).  VDDA is found from VREFINT and its factory
 * calibration value, which ST measures at VDDA = 3.3 V. */
#define VREFINT_CAL_ADDR_F4 ((const uint16_t *)0x1FFF7A2AU)

static void tmp36_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();
    g.Pin = GPIO_PIN_0; g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;     /* 25 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    g_tmp36_ok = (HAL_ADC_Init(&hadc1) == HAL_OK);
}

static float adc_average(uint32_t channel, int n)
{
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = channel; ch.Rank = 1; ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) return -1.0f;
    uint32_t acc = 0;
    for (int i = 0; i < n; i++) {            /* ~20 us each: 16 -> 0.3 ms */
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) return -1.0f;
        acc += HAL_ADC_GetValue(&hadc1);
    }
    return (float)acc / (float)n;
}

static int tmp36_read(float *t_c)
{
    if (!g_tmp36_ok) return 0;
    float vref = adc_average(ADC_CHANNEL_VREFINT, 4);
    float raw = adc_average(ADC_CHANNEL_0, 16);
    if (vref <= 0.0f || raw < 0.0f) return 0;
    float vdda = 3.3f * (float)(*VREFINT_CAL_ADDR_F4) / vref;
    float v = raw * vdda / 4095.0f;
    if (v < 0.1f || v > 1.75f) return 0;      /* open / shorted wire: keep last value */
    *t_c = (v - 0.5f) * 100.0f;               /* 10 mV/degC, 500 mV at 0 degC */
    return 1;
}

static void env_update(void)
{
    static int sht_phase = 0;
    float t, p, rh;
    if (g_sens.mcp_ok && mcp9808_read(&t)) g_T_mcp = t;
    if (g_sens.lps_ok && lps22df_read(&p, &t)) { g_p_pa = p; g_T_lps = t; }
    if (g_sens.sht_ok) {
        if (sht_phase == 0) sht40_trigger();
        else if (sht40_fetch(&t, &rh)) { g_rh = rh; g_T_sht = t; }
        sht_phase ^= 1;
    }
    /* structure temperature drives the zero-drift model (STRUCT_TEMP_SENSOR in board.h) */
#if STRUCT_TEMP_SENSOR == 1
    {
        static int seeded;
        if (tmp36_read(&t)) {
            if (!seeded) { g_T_struct = t; seeded = 1; }           /* first reading: no lag before the tare */
            else g_T_struct += 0.3f * (t - g_T_struct);            /* light smoothing */
        }
    }
#elif STRUCT_TEMP_SENSOR == 0
    g_T_struct = g_sens.mcp_ok ? g_T_mcp : g_T_lps;
#else
    g_T_struct = g_dc.cfg.T_ref;
#endif
    dc_set_temperature(&g_dc, g_T_struct);
    {
        /* Density needs the air temperature (measured outside the tunnel), but
           dc_set_pressure() reads it from the state, which holds the structure
           temperature.  Swap it in for the call.  RH defaults to 40 %. */
        float t_air = g_sens.sht_ok ? g_T_sht : (g_sens.mcp_ok ? g_T_mcp : g_T_lps);
        float saved = g_dc.temp_c;
        g_dc.temp_c = t_air;
        dc_set_pressure(&g_dc, g_p_pa, g_sens.sht_ok ? g_rh : 40.0f);
        g_dc.temp_c = saved;
    }
}

/* Stream shaping: first-order low-pass (CAL_OUT_TAU_S) then a pure delay
 * (CAL_OUT_DELAY_S).  The tunnel's VDAS reference lags the airflow by ~0.5 s;
 * matching that lag roughly halved the 2-10 m/s MSE on both tunnel runs. */
#define OUT_DELAY_MAX 641u                     /* up to 2 s at 320 Hz */
#define OUT_DELAY_N ((uint32_t)(CAL_OUT_DELAY_S * OUTPUT_RATE_HZ + 0.5f) < OUT_DELAY_MAX \
                     ? (uint32_t)(CAL_OUT_DELAY_S * OUTPUT_RATE_HZ + 0.5f) : OUT_DELAY_MAX - 1u)
static float g_delay_buf[OUT_DELAY_MAX];
static uint32_t g_delay_i;

static float shape_output(float v)
{
    static float lp;
    static int init;
    /* backward-Euler low-pass: a = T / (tau + T), T = output period */
    const float a = (1.0f / OUTPUT_RATE_HZ) / (CAL_OUT_TAU_S + 1.0f / OUTPUT_RATE_HZ);
    if (!init) {
        lp = v;
        for (uint32_t i = 0; i <= OUT_DELAY_N; i++) g_delay_buf[i] = v;
        init = 1;
    }
    lp += a * (v - lp);
    g_delay_buf[g_delay_i] = lp;
    g_delay_i = (g_delay_i + 1u) % (OUT_DELAY_N + 1u);
    return g_delay_buf[g_delay_i];             /* oldest = written OUT_DELAY_N ticks ago */
}

static void emit_output(uint32_t t)
{
    float v_est = dc_output(&g_dc, t);
    float v = shape_output(v_est);             /* every tick, so the delay line stays in time */
    g_out_samples++;
    if (g_mode == MODE_STREAM) {
#if STREAM_BINARY
        tx_write(&v, 4);
#else
        char b[16];
        int n = dc_format_float(b, v, STREAM_DECIMALS);
        b[n++] = '\n';
        tx_write(b, (uint32_t)n);
#endif
    } else if (g_mode == MODE_RAW) {
        /* V,<t_us>,<v>,<F_mN> at 20 Hz, with v the unshaped EKF estimate.
           R lines at 320 Hz already use ~60 % of 115200 baud, so a V line
           every tick would overflow it. */
        static uint32_t dec;
        if (++dec < OUTPUT_RATE_HZ / 20u) return;
        dec = 0;
        char b[48], *p = b;
        p = put_s(p, "V,"); p = put_u(p, t); *p++ = ',';
        p = put_f(p, v_est, 3); *p++ = ',';
        p = put_f(p, g_dc.last_force * 1000.0f, 2); *p++ = '\n';
        tx_write(b, (uint32_t)(p - b));
    }
}

static void emit_raw_sample(uint32_t t, int32_t raw, float acc)
{
    /* R,<t_us>,<counts>[,<acc mm/s^2>], one per ADC sample, for offline calibration */
    char b[48], *p = b;
    p = put_s(p, "R,"); p = put_u(p, t); *p++ = ','; p = put_i(p, raw);
    if (g_sens.imu_ok) { *p++ = ','; p = put_i(p, (int32_t)(acc * 1000.0f)); }
    *p++ = '\n';
    tx_write(b, (uint32_t)(p - b));
}

static void emit_env(void)
{
    char b[96], *p = b;
    p = put_s(p, "E,"); p = put_u(p, now_us()); *p++ = ',';
    p = put_f(p, g_T_struct, 3); *p++ = ',';
    p = put_f(p, g_T_mcp, 3); *p++ = ',';
    p = put_f(p, g_T_lps, 2); *p++ = ',';
    p = put_f(p, g_p_pa, 1); *p++ = ',';
    p = put_f(p, g_rh, 1); *p++ = ',';
    p = put_f(p, g_dc.rho, 4); *p++ = '\n';
    tx_write(b, (uint32_t)(p - b));
}

/* Text replies drain the TX ring first and wait until they are sent, so they
 * are not mixed into the stream. */
static void handle_command(int c)
{
    switch (c) {
    case 's': g_mode = MODE_STREAM; break;
    case 'r': g_mode = MODE_RAW; tx_str("# raw: R,t_us,counts[,acc_mm_s2] | V,t_us,v,F_mN | E,t_us,T_struct,T_mcp,T_lps,p_Pa,RH,rho\n"); break;
    case 'q': g_mode = MODE_QUIET; break;
    case 'c': { out_mode_t m = g_mode; g_mode = MODE_QUIET; tx_flush(); print_calibration(); tx_flush(); g_mode = m; } break;
    case 'i': { out_mode_t m = g_mode; g_mode = MODE_QUIET; tx_flush(); print_status(); tx_flush(); g_mode = m; } break;
    case 't': do_tare_blocking(); break;
    case 'h': case '?': { out_mode_t m = g_mode; g_mode = MODE_QUIET; tx_flush(); print_help(); tx_flush(); g_mode = m; } break;
    default: break;
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    gpio_init();
    uart_init();
    i2c_bus_init();
#if STRUCT_TEMP_SENSOR == 1
    tmp36_init();
#endif

    dc_config_t cfg;
    load_config(&cfg);
    dc_init(&g_dc, &cfg);

    HAL_Delay(20);
    /* Bridge ADC before the watchdog: NAU7802 init (LDO settling and offset
       calibration) or HX711 init at 10 SPS can take over a second, longer
       than the 0.5 s watchdog period. */
    for (int attempt = 0; attempt < 3 && !bridge_adc_init(); attempt++) {
#if BRIDGE_ADC == ADC_NAU7802
        i2c_bus_recover();
#endif
        HAL_Delay(50);
    }
    if (g_sens.adc_sps > 1.0f) {                       /* notch design uses the real rate */
        cfg.fs_adc = g_sens.adc_sps;
        dc_init(&g_dc, &cfg);
    }
    watchdog_init();
    HAL_IWDG_Refresh(&hiwdg);
    mcp9808_init();
    lps22df_init();
    sht40_init();
    imu_init();                 /* logged in raw mode when present; used in the EKF only if CAL_USE_IMU */
    env_update();

    /* boot tare, accepted only if the signal is quiet (fan off); the first
       0.5 s of samples is discarded */
    for (int i = 0; i < (int)(0.5f * g_sens.adc_sps) && bridge_adc_ok(); i++) {
        uint32_t t0 = HAL_GetTick();
        HAL_IWDG_Refresh(&hiwdg);
        while (!bridge_adc_ready() && HAL_GetTick() - t0 < 150) {}
        int32_t dummy; bridge_adc_read(&dummy);
    }
    do_tare_blocking();

    timers_init();
    uint32_t last_env = HAL_GetTick();
    uint32_t btn_t = 0;
    uint32_t consec_i2c_fail = 0;
    uint32_t last_sample_ms = HAL_GetTick(), stall_wait = ADC_STALL_MS;
    uint32_t discard = 0;                              /* samples to drop after a re-init */

    for (;;) {
        HAL_IWDG_Refresh(&hiwdg);

        /* 1) ADC sample -> EKF */
        if (bridge_adc_ok() && bridge_adc_ready()) {
            uint32_t t = now_us();
            int32_t raw;
            int got = bridge_adc_read(&raw);
            if (got && discard) {
                discard--;                             /* first conversions after a re-init are invalid */
                last_sample_ms = HAL_GetTick();
            } else if (got) {
                float acc = 0.0f;
                if (g_sens.imu_ok && imu_read_flow_accel(&acc)) {
                    /* remove gravity/tilt with a ~2 s low-pass; keep vibration */
                    g_acc_lp += 0.0016f * (acc - g_acc_lp);
                    dc_set_accel(&g_dc, acc - g_acc_lp);
                }
                g_adc_samples++;
                dc_push_sample(&g_dc, t, raw);
                if (g_mode == MODE_RAW) emit_raw_sample(t, raw, acc);
                consec_i2c_fail = 0;
                last_sample_ms = HAL_GetTick();
                stall_wait = ADC_STALL_MS;
            } else if (++consec_i2c_fail >= 8) {
#if BRIDGE_ADC == ADC_NAU7802
                i2c_bus_recover();
#else
                bridge_adc_init();                     /* HX711: power-cycle and re-measure rate */
#endif
                consec_i2c_fail = 0;
            }
        }

#if BRIDGE_ADC == ADC_NAU7802
        /* 1b) ADC stalled (brown-out reset, INT wire off, bus hung): recover */
        if (HAL_GetTick() - last_sample_ms > stall_wait) {
            i2c_bus_recover();
            int ok = nau7802_init();                   /* re-detects DRDY; falls back to polling */
            if (g_mode != MODE_STREAM) tx_str(ok ? "# NAU7802 stalled - re-initialised\n" : "# NAU7802 not responding\n");
            stall_wait = ok ? ADC_STALL_MS : 1000u;    /* absent: retry once a second */
            discard = 8u;                              /* ~25 ms of settling conversions */
            last_sample_ms = HAL_GetTick();
        }
#endif

        /* 2) output tick: dc_output() extrapolates the EKF to the time the
              tick is serviced */
        if (g_tick_pending) {
            uint32_t t = now_us();
            g_tick_pending = 0;
            emit_output(t);
        }

        /* 3) slow environment */
        if (HAL_GetTick() - last_env >= ENV_PERIOD_MS) {
            last_env += ENV_PERIOD_MS;
            env_update();
            if (g_mode == MODE_RAW) emit_env();
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        }

        /* 4) commands and the blue button (tare, active low, 1 s lockout).
              Both can block, so restart the stall timer afterwards. */
        if (g_cmd >= 0) { int c = g_cmd; g_cmd = -1; handle_command(c); last_sample_ms = HAL_GetTick(); }
        if (HAL_GPIO_ReadPin(BTN_PORT, BTN_PIN) == GPIO_PIN_RESET && HAL_GetTick() - btn_t > 1000) {
            btn_t = HAL_GetTick();
            do_tare_blocking();
            last_sample_ms = HAL_GetTick();
        }
    }
}

/* ============================================================ interrupts */

void SysTick_Handler(void)        { HAL_IncTick(); }
void TIM2_IRQHandler(void)        { HAL_TIM_IRQHandler(&htim2); }
void USART2_IRQHandler(void)      { HAL_UART_IRQHandler(&huart2); }
void DMA1_Stream6_IRQHandler(void){ HAL_DMA_IRQHandler(&hdma_usart2_tx); }
void HardFault_Handler(void)      { NVIC_SystemReset(); }   /* reboot rather than hang */
