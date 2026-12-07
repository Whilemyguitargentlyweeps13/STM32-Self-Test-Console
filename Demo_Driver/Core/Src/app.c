/*
 * STM32F401 Nucleo-F401RE driver qualification firmware.
 *
 * Frame:
 *   @,1,CMD,SEQ,LEN,PAYLOAD,CRC<LF>
 *
 * CRC-16/CCITT-FALSE covers the bytes after "@," and before the
 * comma that introduces the four uppercase hexadecimal CRC characters.
 * Payloads cannot contain commas.
 */

#include "main.h"
#include "app.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim3;
extern IWDG_HandleTypeDef hiwdg;

#define BUILD_ID              "F401-REG-3"
#define CRC_REQUIRED          1
#define MAX_PAYLOAD           128
#define MAX_FRAME             200
#define RING_SIZE             512
#define FRAME_TMO_MS          200
#define DEBOUNCE_MS           50
#define ADC_CH                2
#define ADC_SETS              16
#define ADC_WORDS_PER_HALF    (ADC_CH * ADC_SETS / 2u)
#define U(x)                  ((unsigned long)(x))

/* ---------- Statistics and counters ---------- */

typedef struct {
    uint32_t n;
    uint32_t min;
    uint32_t max;
    uint64_t sum;
} stat_t;

static void stat_add(stat_t *s, uint32_t value)
{
    if (!s->n || value < s->min) {
        s->min = value;
    }

    if (value > s->max) {
        s->max = value;
    }

    s->sum += value;
    s->n++;
}

static uint32_t stat_avg(const stat_t *s)
{
    return s->n ? (uint32_t)(s->sum / s->n) : 0u;
}

static volatile struct {
    uint32_t ok;
    uint32_t bad;
    uint32_t ver;
    uint32_t len;
    uint32_t crc;
    uint32_t unk;
    uint32_t dup;
    uint32_t ovf;
    uint32_t ring_ovf;
    uint32_t frame_ovf;
    uint32_t rep;
    uint32_t uerr;
} c;

static stat_t st_tim;
static stat_t st_uart;
static stat_t st_frame;

/* ---------- State ---------- */

static volatile uint8_t ring[RING_SIZE];
static volatile uint16_t rhead;
static volatile uint16_t rtail;

static char line[MAX_FRAME + 1];
static uint16_t llen;
static uint32_t last_rx_ms;

static uint32_t last_seq;
static int have_seq;

static const char *reset_cause = "UNKNOWN";
static volatile int wdg_stop;

static volatile uint32_t tim_ticks;

static volatile uint32_t btn_raw;
static volatile uint32_t btn_raw_ms;
static uint32_t btn_seen;
static uint32_t btn_cnt;
static uint32_t btn_ms;
static uint32_t btn_acc_ms;

/*
 * DMA buffer order:
 * temperature, VREFINT, temperature, VREFINT, ...
 */
static volatile uint16_t adcbuf[ADC_CH * ADC_SETS];

/* Copy of the most recently completed DMA half-buffer. */
static volatile uint16_t adc_snapshot[ADC_WORDS_PER_HALF];

static volatile uint32_t adc_half;
static volatile uint32_t adc_full;
static volatile uint32_t adc_err;
static volatile uint8_t adc_ready;

/* Requested foreground receive pause for the ring-overflow test. */
static uint16_t rx_pause_ms;

static const char *const cmds[] = {
    "HELLO",
    "STATUS",
    "STATS",
    "OVF",
    "RXPAUSE",
    "GPIO",
    "BTN",
    "TIM",
    "CYC",
    "ADC",
    "WDG"
};

/* ---------- CRC-16/CCITT-FALSE ---------- */

static uint16_t crc16(const char *p, size_t n)
{
    uint16_t crc = 0xFFFFu;

    while (n--) {
        crc ^= (uint16_t)((uint8_t)*p++ << 8);

        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000u)
                ? (uint16_t)((crc << 1) ^ 0x1021u)
                : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

/* ---------- Driver callbacks ---------- */

void app_rx_byte(uint8_t b)
{
    uint16_t next =
        (uint16_t)((rhead + 1u) & (RING_SIZE - 1u));

    if (next == rtail) {
        c.ring_ovf++;
        c.ovf++;
        return;
    }

    ring[rhead] = b;
    rhead = next;
}

void app_uart_err(void)
{
    c.uerr++;
}

void app_isr_cycles(uint32_t cycles)
{
    stat_add(&st_uart, cycles);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h)
{
    if (h->Instance == TIM3) {
        uint32_t start = DWT->CYCCNT;

        tim_ticks++;

        stat_add(&st_tim, DWT->CYCCNT - start);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == GPIO_PIN_13) {
        /* Record the event here. Debounce it in the foreground loop. */
        btn_raw++;
        btn_raw_ms = HAL_GetTick();
    }
}

static void adc_capture_half(uint16_t offset)
{
    for (uint16_t i = 0; i < ADC_WORDS_PER_HALF; i++) {
        adc_snapshot[i] = adcbuf[offset + i];
    }

    __DMB();
    adc_ready = 1u;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h)
{
    if (h->Instance != ADC1) {
        return;
    }

    /* DMA has finished writing the first half. */
    adc_capture_half(0u);
    adc_half++;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)
{
    if (h->Instance != ADC1) {
        return;
    }

    /* DMA has finished writing the second half. */
    adc_capture_half(ADC_WORDS_PER_HALF);
    adc_full++;
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h)
{
    if (h->Instance == ADC1) {
        adc_err++;
    }
}

/* ---------- Reply ---------- */

static void reply(const char *cmd, uint32_t seq, const char *payload)
{
    char frame[MAX_FRAME + 32];

    int n = snprintf(frame, sizeof frame,
                     "@,1,%s_RSP,%lu,%u,%s",
                     cmd,
                     U(seq),
                     (unsigned)strlen(payload),
                     payload);

    uint16_t crc = crc16(frame + 2, (size_t)(n - 2));

    n += snprintf(frame + n,
                  sizeof frame - (size_t)n,
                  ",%04X\n",
                  (unsigned)crc);

    uart_tx((const uint8_t *)frame, (uint16_t)n);
    c.rep++;
}

/* ---------- Commands ---------- */

static void handle(const char *cmd, const char *payload, char *reply_payload)
{
    const size_t capacity = MAX_PAYLOAD + 1u;

    if (!strcmp(cmd, "HELLO")) {
        snprintf(reply_payload, capacity, "OK COMPUTER");

    } else if (!strcmp(cmd, "STATUS")) {
        snprintf(reply_payload, capacity,
                 "OK;reset=%s;up=%lu;build=%s",
                 reset_cause,
                 U(HAL_GetTick()),
                 BUILD_ID);

    } else if (!strcmp(cmd, "STATS")) {
        snprintf(reply_payload, capacity,
                 "OK;ok=%lu;bad=%lu;ver=%lu;len=%lu;crc=%lu;"
                 "unk=%lu;dup=%lu;ovf=%lu;rep=%lu;uerr=%lu",
                 U(c.ok),
                 U(c.bad),
                 U(c.ver),
                 U(c.len),
                 U(c.crc),
                 U(c.unk),
                 U(c.dup),
                 U(c.ovf),
                 U(c.rep),
                 U(c.uerr));

    } else if (!strcmp(cmd, "OVF")) {
        snprintf(reply_payload, capacity,
                 "OK;ring_ovf=%lu;frame_ovf=%lu;total_ovf=%lu",
                 U(c.ring_ovf),
                 U(c.frame_ovf),
                 U(c.ovf));

    } else if (!strcmp(cmd, "RXPAUSE")) {
        char *end;
        unsigned long ms = strtoul(payload, &end, 10);

        if (payload[0] == '\0' || *end != '\0' ||
            ms < 1u || ms > 250u) {
            snprintf(reply_payload, capacity, "ERR;arg");
        } else {
            rx_pause_ms = (uint16_t)ms;
            snprintf(reply_payload, capacity,
                     "OK;paused=%lu", U(ms));
        }

    } else if (!strcmp(cmd, "GPIO")) {
        /* Payload: LED=1, LED=0, LED?, or BTN? */

        if (!strcmp(payload, "LED=1") ||
            !strcmp(payload, "LED=0")) {
            HAL_GPIO_WritePin(GPIOA,
                              GPIO_PIN_5,
                              payload[4] == '1'
                                  ? GPIO_PIN_SET
                                  : GPIO_PIN_RESET);
        } else if (strcmp(payload, "LED?") &&
                   strcmp(payload, "BTN?")) {
            snprintf(reply_payload, capacity, "ERR;arg");
            return;
        }

        snprintf(reply_payload, capacity,
                 "OK;LED=%d;BTN=%d",
                 (int)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5),
                 (int)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13));

    } else if (!strcmp(cmd, "BTN")) {
        snprintf(reply_payload, capacity,
                 "OK;cnt=%lu;t=%lu;raw=%lu",
                 U(btn_cnt),
                 U(btn_ms),
                 U(btn_raw));

    } else if (!strcmp(cmd, "TIM")) {
        stat_t timer_stats;

        __disable_irq();
        timer_stats = st_tim;
        __enable_irq();

        snprintf(reply_payload, capacity,
                 "OK;cpu=%lu;ticks=%lu;n=%lu;min=%lu;max=%lu;avg=%lu",
                 U(SystemCoreClock),
                 U(tim_ticks),
                 U(timer_stats.n),
                 U(timer_stats.min),
                 U(timer_stats.max),
                 U(stat_avg(&timer_stats)));

    } else if (!strcmp(cmd, "CYC")) {
        stat_t uart_stats;

        __disable_irq();
        uart_stats = st_uart;
        __enable_irq();

        snprintf(reply_payload, capacity,
                 "OK;un=%lu;umin=%lu;umax=%lu;uavg=%lu;"
                 "fn=%lu;fmin=%lu;fmax=%lu;favg=%lu",
                 U(uart_stats.n),
                 U(uart_stats.min),
                 U(uart_stats.max),
                 U(stat_avg(&uart_stats)),
                 U(st_frame.n),
                 U(st_frame.min),
                 U(st_frame.max),
                 U(stat_avg(&st_frame)));

    } else if (!strcmp(cmd, "ADC")) {
        uint16_t sample[ADC_WORDS_PER_HALF];
        uint32_t half_count;
        uint32_t full_count;
        uint32_t error_count;
        uint8_t ready;

        /*
         * Stop callbacks briefly while copying the snapshot.
         * Calculate averages after interrupts are enabled again.
         */
        __disable_irq();

        for (uint16_t i = 0; i < ADC_WORDS_PER_HALF; i++) {
            sample[i] = adc_snapshot[i];
        }

        half_count = adc_half;
        full_count = adc_full;
        error_count = adc_err;
        ready = adc_ready;

        __enable_irq();

        if (!ready) {
            snprintf(reply_payload, capacity,
                     "OK;ready=0;half=%lu;full=%lu;dma_err=%lu;ok=0",
                     U(half_count),
                     U(full_count),
                     U(error_count));
            return;
        }

        uint32_t temp_sum = 0u;
        uint32_t vref_sum = 0u;
        const uint32_t sample_sets = ADC_SETS / 2u;

        for (uint32_t i = 0; i < sample_sets; i++) {
            temp_sum += sample[ADC_CH * i];
            vref_sum += sample[ADC_CH * i + 1u];
        }

        uint32_t temp_raw = temp_sum / sample_sets;
        uint32_t vref_raw = vref_sum / sample_sets;

        /* Factory VREFINT calibration value at 3.3 volts. */
        const uint32_t vcal =
            *(const uint16_t *)0x1FFF7A2AUL;

        const int calibration_valid =
            (vref_raw != 0u &&
             vcal > 0u &&
             vcal < 4096u);

        const uint32_t vdda_mv =
            calibration_valid
                ? (3300u * vcal + vref_raw / 2u) / vref_raw
                : 0u;

        const int ok =
            temp_raw >= 800u &&
            temp_raw <= 1300u &&
            vref_raw >= 1300u &&
            vref_raw <= 1700u &&
            calibration_valid &&
            vdda_mv >= 3000u &&
            vdda_mv <= 3600u &&
            error_count == 0u;

        snprintf(reply_payload, capacity,
                 "OK;t=%lu;v=%lu;vcal=%lu;vdda_mv=%lu;"
                 "half=%lu;full=%lu;dma_err=%lu;ready=1;ok=%d",
                 U(temp_raw),
                 U(vref_raw),
                 U(vcal),
                 U(vdda_mv),
                 U(half_count),
                 U(full_count),
                 U(error_count),
                 ok);

    } else if (!strcmp(cmd, "WDG")) {
        if (!strcmp(payload, "STOP")) {
            wdg_stop = 1;
            snprintf(reply_payload, capacity, "OK;stopping");
        } else {
            snprintf(reply_payload, capacity, "ERR;arg");
        }
    }
}

/* ---------- Parser ---------- */

static int is_hex4(const char *s)
{
    if (strlen(s) != 4u) {
        return 0;
    }

    for (int i = 0; i < 4; i++) {
        if (!((s[i] >= '0' && s[i] <= '9') ||
              (s[i] >= 'A' && s[i] <= 'F'))) {
            return 0;
        }
    }

    return 1;
}

static void process(char *s)
{
    uint32_t start_cycles = DWT->CYCCNT;

    /* CRC covers text after "@," up to the comma before the CRC. */
    char *last_comma = strrchr(s, ',');
    uint16_t calculated_crc =
        (last_comma && last_comma >= s + 2)
            ? crc16(s + 2, (size_t)(last_comma - (s + 2)))
            : 0u;

    char *fields[8];
    int field_count = 1;
    fields[0] = s;

    for (char *q = s; *q; q++) {
        if (*q == ',') {
            *q = '\0';

            if (field_count < 8) {
                fields[field_count++] = q + 1;
            } else {
                field_count = 9;
                break;
            }
        }
    }

    const char *payload;
    int has_crc;

    if (field_count == 7) {
        payload = fields[5];
        has_crc = 1;
    } else if (field_count == 5 && !CRC_REQUIRED) {
        payload = "";
        has_crc = 0;
    } else {
        c.bad++;
        return;
    }

    if (strcmp(fields[0], "@")) {
        c.bad++;
        return;
    }

    if (strcmp(fields[1], "1")) {
        c.ver++;
        return;
    }

    char *end;

    unsigned long seq = strtoul(fields[3], &end, 10);
    if (!*fields[3] || *end) {
        c.bad++;
        return;
    }

    unsigned long length = strtoul(fields[4], &end, 10);
    if (!*fields[4] ||
        *end ||
        length > MAX_PAYLOAD ||
        length != strlen(payload)) {
        c.len++;
        return;
    }

    if (has_crc) {
        if (!is_hex4(fields[6]) ||
            strtoul(fields[6], NULL, 16) != calculated_crc) {
            c.crc++;
            return;
        }
    }

    int known = 0;

    for (unsigned i = 0; i < sizeof cmds / sizeof cmds[0]; i++) {
        if (!strcmp(fields[2], cmds[i])) {
            known = 1;
            break;
        }
    }

    if (!known) {
        c.unk++;
        return;
    }

    /* Reject the most recently accepted sequence number. */
    if (have_seq && (uint32_t)seq == last_seq) {
        c.dup++;
        return;
    }

    have_seq = 1;
    last_seq = (uint32_t)seq;

    char reply_payload[MAX_PAYLOAD + 1];

    handle(fields[2], payload, reply_payload);

    c.ok++;
    stat_add(&st_frame, DWT->CYCCNT - start_cycles);
    reply(fields[2], (uint32_t)seq, reply_payload);
}

/* ---------- Line collector ---------- */

static void collect(uint8_t b)
{
    last_rx_ms = HAL_GetTick();

    if (b == '\r') {
        return;
    }

    if (llen == 0u && b != '@') {
        return;
    }

    if (b == '\n') {
        line[llen] = '\0';
        process(line);
        llen = 0u;
        return;
    }

    if (llen >= MAX_FRAME) {
        c.frame_ovf++;
        c.ovf++;
        llen = 0u;
        return;
    }

    line[llen++] = (char)b;
}

/* ---------- Public functions ---------- */

void app_init(void)
{
    /*
     * Read reset flags before clearing them.
     * PORRSTF takes priority because BORRSTF is also set for POR/PDR.
     */
    uint32_t csr = RCC->CSR;

    if      (csr & RCC_CSR_IWDGRSTF) reset_cause = "IWDG";
    else if (csr & RCC_CSR_WWDGRSTF) reset_cause = "WWDG";
    else if (csr & RCC_CSR_SFTRSTF)  reset_cause = "SOFT";
    else if (csr & RCC_CSR_PORRSTF)  reset_cause = "POR/PDR";
    else if (csr & RCC_CSR_BORRSTF)  reset_cause = "BOR";
    else if (csr & RCC_CSR_PINRSTF)  reset_cause = "PIN";

    RCC->CSR |= RCC_CSR_RMVF;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    btn_acc_ms = 0u - DEBOUNCE_MS;

    uart_start();

    HAL_ADC_Start_DMA(&hadc1,
                      (uint32_t *)(void *)adcbuf,
                      ADC_CH * ADC_SETS);

    HAL_TIM_Base_Start_IT(&htim3);
}

void app_loop(void)
{
    while (rtail != rhead) {
        uint8_t b = ring[rtail];

        rtail = (uint16_t)((rtail + 1u) & (RING_SIZE - 1u));
        collect(b);

        /*
         * Pause only the foreground reader for the ring-overflow test.
         * USART interrupts remain active and can fill the receive ring.
         */
        if (rx_pause_ms != 0u) {
            uint16_t pause = rx_pause_ms;
            rx_pause_ms = 0u;
            HAL_Delay(pause);
        }
    }

    if (llen &&
        (HAL_GetTick() - last_rx_ms) > FRAME_TMO_MS) {
        llen = 0u;
        c.bad++;
    }

    /* Debounce button events outside the interrupt handler. */
    if (btn_raw != btn_seen) {
        btn_seen = btn_raw;
        uint32_t event_time = btn_raw_ms;

        if ((event_time - btn_acc_ms) >= DEBOUNCE_MS) {
            btn_cnt++;
            btn_ms = event_time;
            btn_acc_ms = event_time;
        }
    }

    if (!wdg_stop) {
        HAL_IWDG_Refresh(&hiwdg);
    }
}
