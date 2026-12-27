/*
 * Motor test stand - throttle command + RPM via bidirectional DShot + HX711 thrust
 * Target: ESP32-C3 SuperMini (single core), ESP-IDF v5.3+ / v6
 * ESC: Bluejay / AM32 / BLHeli_32 (bidirectional DShot is auto-detected from the inverted signal)
 *
 * Wiring: GPIO4 -> ESC signal, board GND -> ESC GND (common ground only, never ESC power).
 *         HX711: VCC 3V3, GND, DT -> GPIO5, SCK -> GPIO6.
 *         BOOT button (GPIO9) = emergency stop.
 *
 * Serial (USB-C), 115200 or any baud, end lines with Enter:
 *   t <pct>                      set throttle 0..MAX_PCT %
 *   s                            stop NOW (no ramp), aborts sweep
 *   sweep <from> <to> <step> <hold_ms>   stepped test, e.g. sweep 10 30 5 3000
 *   p <poles>                    motor magnet poles (default 14)
 *   log <hz>                     CSV rate, 0 = off (default 10)
 *   tare                         zero the thrust reading (motor stopped, nothing extra on the arm)
 *   cal <grams>                  known weight on the arm -> sets the grams scale (stored in flash)
 *   max <pct>                    raise/lower the throttle cap (default 30 on every boot)
 *   ilimit <amps>                overcurrent trip: cut throttle if INA226 current stays above it ~50 ms (default 7, 0 = off)
 *   wd <0|1>                     host watchdog on/off (default on)
 *   dshot <300|600>              DShot bit rate (default 600; power-cycle the ESC after changing)
 *   shunt <mohm>                 INA226 shunt resistor value (default 2.0; module on GPIO7 SDA / GPIO10 SCL)
 *   k                            heartbeat (silent); the PC viewer sends it 5x per second
 *   h                            help + CSV header
 *
 * Safety: if the motor is running and nothing has been received from the PC for 1.5 s,
 * throttle is cut to zero (watchdog). Use `wd 0` only for manual terminal tests.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"

/* ---------- configuration ---------- */
#define DSHOT_GPIO        GPIO_NUM_4
#define HX_DT             GPIO_NUM_5
#define HX_SCK            GPIO_NUM_6
#define ESTOP_GPIO        GPIO_NUM_9     /* BOOT button, active low */
#define DSHOT_KBPS        600            /* default rate, 300 or 600 (`dshot <n>` changes it at runtime) */
#define TX_RES_HZ         40000000       /* 25 ns ticks */
#define RX_RES_HZ         10000000       /* 100 ns ticks */
#define ARM_MS            3000           /* send zero throttle this long at boot */
#define SLEW_PCT_PER_S    200.0f         /* throttle ramp limit: 0->100 % in 0.5 s */
#define MAX_PCT           30.0f          /* hard cap: raise only after telemetry is verified */
#define WATCHDOG_US       1500000        /* host silent this long while running -> stop */

static const char *TAG = "stand";

/* ---------- shared state ---------- */
static volatile float target_pct = 0.0f;
static volatile float out_pct = 0.0f;
static volatile bool  stop_now = false;      /* set to force out_pct = 0 without ramping */
static volatile int   motor_poles = 14;
static volatile int   log_hz = 10;
static volatile bool  armed = false;
static volatile bool  wd_enabled = true;
static volatile bool  sweep_abort = false;
static volatile int64_t last_rx_us = 0;

static volatile int32_t hx_raw = 0;          /* latest HX711 sample */
static volatile bool    hx_valid = false;
static volatile int32_t hx_offset = 0;
static volatile float   hx_scale = 0.0f;     /* grams per count */

static portMUX_TYPE stat_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE hx_mux = portMUX_INITIALIZER_UNLOCKED;
static struct { uint32_t frames, ok; double erpm_sum; } acc;

/* debug: last failed capture, for the `dbg` command */
static volatile uint32_t dbg_evts, dbg_fails, dbg_timeouts;
static volatile int dbg_n;
static rmt_symbol_word_t dbg_sym[40];

static rmt_channel_handle_t tx_chan, rx_chan;
static rmt_encoder_handle_t copy_enc;
static QueueHandle_t rx_queue;
static int8_t gcr_dec[32];

/* ---------- serial output ---------- */
static volatile bool quiet = false;          /* set when an ESC configurator talks MSP: no text output at all */
static void out(const char *fmt, ...)
{
    if (quiet) return;
    char b[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof b) n = sizeof b - 1;
    usb_serial_jtag_write_bytes(b, n, pdMS_TO_TICKS(20));
}

/* Bus voltage gain correction (bench: 4.30 V meter vs 4.52 V module, then 4.22 vs 4.47 = 0.945; a second voltage point could separate gain from offset). `vscale <f>` overrides until reset. */
static volatile float vscale = 0.945f;
static volatile float ilimit_a = 7.0f;       /* overcurrent trip, `ilimit <amps>` (0 = off), default on every boot */
static volatile float max_pct = MAX_PCT;     /* runtime cap, raised on purpose with the `max` command, reset on boot */

static void set_target(float pct)
{
    if (pct < 0) pct = 0;
    if (pct > max_pct) pct = max_pct;
    target_pct = pct;
}

static void emergency_stop(void)
{
    target_pct = 0.0f;
    stop_now = true;                         /* dshot task zeroes the output on its next loop */
}

/* ---------- calibration storage ---------- */
static void store_calib(void)
{
    nvs_handle_t h;
    if (nvs_open("hx", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "offset", hx_offset);
    uint32_t s;
    float f = hx_scale;
    memcpy(&s, &f, sizeof s);
    nvs_set_u32(h, "scale", s);
    nvs_commit(h);
    nvs_close(h);
}

static void load_calib(void)
{
    nvs_handle_t h;
    if (nvs_open("hx", NVS_READONLY, &h) != ESP_OK) return;
    int32_t o;
    uint32_t s;
    if (nvs_get_i32(h, "offset", &o) == ESP_OK) hx_offset = o;
    if (nvs_get_u32(h, "scale", &s) == ESP_OK) {
        float f;
        memcpy(&f, &s, sizeof f);
        hx_scale = f;
    }
    nvs_close(h);
}

/* ---------- HX711 ---------- */
static void hx_init(void)
{
    gpio_config_t o = { .pin_bit_mask = 1ULL << HX_SCK, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&o);
    gpio_set_level(HX_SCK, 0);
    gpio_config_t i = { .pin_bit_mask = 1ULL << HX_DT, .mode = GPIO_MODE_INPUT };
    gpio_config(&i);
}

/* Interrupts are off for ~40 us: SCK must not stay high > 60 us or the chip powers down. */
static int32_t hx_read(void)
{
    uint32_t v = 0;
    portENTER_CRITICAL(&hx_mux);
    for (int i = 0; i < 24; i++) {
        gpio_set_level(HX_SCK, 1);
        esp_rom_delay_us(1);
        gpio_set_level(HX_SCK, 0);
        v = (v << 1) | (uint32_t)gpio_get_level(HX_DT);
    }
    gpio_set_level(HX_SCK, 1);               /* 25th pulse: channel A, gain 128 next */
    esp_rom_delay_us(1);
    gpio_set_level(HX_SCK, 0);
    portEXIT_CRITICAL(&hx_mux);
    if (v & 0x800000) v |= 0xFF000000;       /* sign extend 24 -> 32 bit */
    return (int32_t)v;
}

static void hx_task(void *arg)
{
    while (1) {
        if (gpio_get_level(HX_DT) == 0) {    /* data ready */
            hx_raw = hx_read();
            hx_valid = true;
            vTaskDelay(pdMS_TO_TICKS(20));
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

/* ---------- INA226 battery voltage / current (I2C, optional) ----------
 * Module in series with the battery + lead (VIN+ = battery, VIN- = ESC). Computes current from the shunt
 * voltage itself (no calibration register), so only the shunt value matters: `shunt <mohm>`. Averages ~8.8 ms
 * per reading (4 x 1.1 ms); the logger averages the readings over each log interval. If no module answers,
 * voltage/current/power stay 0 and the task keeps probing every 2 s. */
#define INA_SDA        GPIO_NUM_7
#define INA_SCL        GPIO_NUM_10
#define INA_ADDR       0x40
#define INA_CFG        0x4327                /* avg 4, 1.1 ms bus + shunt, continuous */
static volatile float shunt_mohm = 2.0f;
static i2c_master_dev_handle_t ina_dev;
static volatile bool ina_present = false;
static volatile float ina_last_v = 0.0f;       /* latest bus voltage, for the MSP battery reply */
static i2c_master_bus_handle_t ina_bus;
static volatile esp_err_t ina_err = ESP_ERR_NOT_FOUND;   /* result of the last probe, for the `ina` diagnostic */
static volatile uint16_t ina_id = 0;
static volatile uint8_t ina_addr = INA_ADDR;
static portMUX_TYPE ina_mux = portMUX_INITIALIZER_UNLOCKED;
static struct { double v, i, p; uint32_t n; } ina_acc;

static esp_err_t ina_read(uint8_t reg, uint16_t *val)
{
    uint8_t r[2];
    esp_err_t e = i2c_master_transmit_receive(ina_dev, &reg, 1, r, 2, 20);
    if (e == ESP_OK) *val = (uint16_t)((r[0] << 8) | r[1]);
    return e;
}

static esp_err_t ina_write(uint8_t reg, uint16_t val)
{
    uint8_t b[3] = { reg, (uint8_t)(val >> 8), (uint8_t)val };
    return i2c_master_transmit(ina_dev, b, 3, 20);
}

static void ina_task(void *arg)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = I2C_NUM_0, .sda_io_num = INA_SDA, .scl_io_num = INA_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_device_config_t dc = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = INA_ADDR, .scl_speed_hz = 400000 };
    if (i2c_new_master_bus(&bc, &ina_bus) != ESP_OK || i2c_master_bus_add_device(ina_bus, &dc, &ina_dev) != ESP_OK) {
        ESP_LOGE(TAG, "I2C init failed, INA226 disabled");
        ina_err = ESP_FAIL;
        vTaskDelete(NULL);
    }
    while (1) {
        uint16_t id = 0, sh, bv;
        if (!ina_present) {
            bool ok = false;
            for (int k = 0; k < 16 && !ok; k++) {                    /* A0/A1 pads give 0x40..0x4F: try them all */
                uint8_t a = INA_ADDR + k;
                if (k > 0) {                                         /* move the device handle to the next address */
                    i2c_master_bus_rm_device(ina_dev);
                    dc.device_address = a;
                    if (i2c_master_bus_add_device(ina_bus, &dc, &ina_dev) != ESP_OK) continue;
                }
                ina_err = ina_read(0xFE, &id);                       /* manufacturer ID, 0x5449 = "TI" */
                ina_id = id;
                ok = ina_err == ESP_OK && id == 0x5449 && ina_write(0x00, INA_CFG) == ESP_OK;
                if (ok) ina_addr = a;
            }
            if (ok) {
                ina_present = true;
                ESP_LOGI(TAG, "INA226 found at 0x%02X, shunt %.2f mohm", ina_addr, shunt_mohm);
            } else {
                dc.device_address = INA_ADDR;                        /* back to the first address for the next round */
                i2c_master_bus_rm_device(ina_dev);
                i2c_master_bus_add_device(ina_bus, &dc, &ina_dev);
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        }
        if (ina_read(0x01, &sh) == ESP_OK && ina_read(0x02, &bv) == ESP_OK) {
            float v = bv * 0.00125f * vscale;                        /* 1.25 mV per bit */
            float i = (int16_t)sh * 2.5e-6f / (shunt_mohm * 1e-3f);  /* 2.5 uV per bit */
            static int oc_n = 0;                                     /* overcurrent: > limit for 5 samples (~50 ms) */
            if (ilimit_a > 0.0f && fabsf(i) > ilimit_a) {
                if (++oc_n == 5 && (out_pct > 0.0f || target_pct > 0.0f)) {
                    sweep_abort = true;
                    emergency_stop();
                    out("# OVERCURRENT: %.2f A > limit %.2f A, throttle cut\n", fabsf(i), ilimit_a);
                }
            } else {
                oc_n = 0;
            }
            ina_last_v = v;
            taskENTER_CRITICAL(&ina_mux);
            ina_acc.v += v; ina_acc.i += i; ina_acc.p += v * i; ina_acc.n++;
            taskEXIT_CRITICAL(&ina_mux);
        } else {
            ina_present = false;                                     /* unplugged: probe again */
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ---------- DShot TX ---------- */
/* 0 = plain DShot (no RPM reply)
 * 1 = bidirectional, open drain + pull-ups (weak high level)
 * 2 = bidirectional push-pull, never released (bring-up test only: an ESC reply would fight the ESP)
 * 3 = bidirectional push-pull during the frame, pad released right after it (like a flight controller):
 *     strong high for the ESC, then the ESC can answer with RPM */
static volatile int bidir_cmd = 3;
static volatile int dshot_kbps = DSHOT_KBPS;   /* 300 or 600, `dshot <n>` changes it (power-cycle the ESC after) */
static int bidir_cur = 1;                 /* rmt_setup() starts in mode 1; the task switches to bidir_cmd */
/* DShot waveform tuning (debug): `dtim <period_ticks> <t1_pct> <t0_pct>`, period in 25 ns ticks, 0 = from the rate.
 * `dreps <n>`: in plain mode (bidir 0) send n frames per ms, 200 us apart. */
static volatile int tx_period = 0;
static volatile float tx_t1 = 0.0f, tx_t0 = 0.0f;   /* 0 = auto (depends on the DShot rate) */
static volatile int tx_reps = 1;
static volatile float slew_pct_s = SLEW_PCT_PER_S;   /* `slew <pct/s>`: throttle ramp limit */
/* DShot frame rate: a flight controller sends 4-8k frames/s, not 1k. `frate <hz>` (1000..8000). A periodic esp_timer
 * wakes the dshot task for each frame (bidir mode needs ~90 us per frame for the capture, so 8k is the limit). */
static volatile int frate_hz = 4000;       /* Betaflight was measured at ~3.8k frames/s */
static volatile bool listen_cmd = false;   /* `listen 1`: stop transmitting, measure the DShot a flight controller sends */
static bool listen_cur = false;
static TaskHandle_t dshot_handle;
static esp_timer_handle_t frame_timer;

static void frame_timer_cb(void *arg)
{
    xTaskNotifyGive(dshot_handle);
}

static void frame_timer_set(int hz)
{
    if (hz < 1000) hz = 1000;
    if (hz > 8000) hz = 8000;
    frate_hz = hz;
    esp_timer_stop(frame_timer);                         /* ignore "not running" */
    esp_timer_start_periodic(frame_timer, 1000000 / hz);
}
static volatile bool release_after_tx = false;

static bool IRAM_ATTR on_tx_done(rmt_channel_handle_t ch, const rmt_tx_done_event_data_t *ed, void *ctx)
{
    if (release_after_tx) {               /* frame is out: let go of the line for the ESC's reply */
        gpio_ll_set_output_enable_ctrl(&GPIO, DSHOT_GPIO, false, false);
        gpio_ll_output_disable(&GPIO, DSHOT_GPIO);
    }
    return false;
}

static uint16_t dshot_packet(uint16_t value, bool bidir)
{
    uint16_t pkt = (uint16_t)(value << 1);               /* telemetry request bit = 0 */
    uint16_t x = pkt ^ (pkt >> 4) ^ (pkt >> 8);
    uint16_t crc = (bidir ? ~x : x) & 0x0F;              /* inverted CRC = bidirectional */
    return (uint16_t)((pkt << 4) | crc);
}

static uint16_t pct_to_dshot(float pct)
{
    if (pct <= 0.0f) return 0;                           /* 0 = motor stop */
    return (uint16_t)(48 + lroundf(pct / 100.0f * 1999.0f)); /* 48..2047 */
}

static void build_symbols(rmt_symbol_word_t *sym, uint16_t frame)
{
    /* auto period: at 600 the ESC (Bluejay, HAKRC) only accepted a 64-tick (1.6 us) bit, not the nominal 67 */
    /* Scanned with telemetry (bidir 3, throttle 0): this ESC decodes at 600 only for a bit of 60..64 ticks and a
     * 0-bit high time of ~22..36 %; the nominal 67 ticks / 37.5 % fail. Defaults sit in the middle of those windows. */
    const bool r600 = dshot_kbps == 600;
    /* UPDATE: measured with `listen` on Betaflight's DShot600 (bidir, ~3.8k frames/s): bit 1649 ns, 1-bit 69.4 %, 0-bit 36.2 %.
     * `own 1` shows 66 ticks / t1 70 / t0 36 reproduces exactly that waveform at the pad, so those are the 600 defaults. */
    const float bit_ticks = tx_period > 0 ? (float)tx_period : r600 ? 66.0f : (float)TX_RES_HZ / (dshot_kbps * 1000.0f);
    const float p1 = tx_t1 > 0 ? tx_t1 : r600 ? 70.0f : 75.0f;
    const float p0 = tx_t0 > 0 ? tx_t0 : r600 ? 36.0f : 37.5f;
    const uint16_t t1h = lroundf(bit_ticks * p1 / 100.0f), t0h = lroundf(bit_ticks * p0 / 100.0f);
    const uint16_t total = lroundf(bit_ticks);
    for (int i = 0; i < 16; i++) {
        bool one = frame & (0x8000 >> i);
        uint16_t h = one ? t1h : t0h;
        /* logical high = active; invert_out makes the pad active-low as bidir DShot requires */
        sym[i] = (rmt_symbol_word_t){ .level0 = 1, .duration0 = h, .level1 = 0, .duration1 = total - h };
    }
}

/* ---------- DShot telemetry RX ---------- */
static void gcr_init(void)
{
    memset(gcr_dec, -1, sizeof gcr_dec);
    const uint8_t codes[16] = { 0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
                                0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F };
    for (int i = 0; i < 16; i++) gcr_dec[codes[i]] = i;
}

/* Capture contains our own frame (loopback), a ~30 us idle gap, then the 21-bit reply. */
static bool decode_reply(const rmt_symbol_word_t *s, size_t n, uint32_t *erpm)
{
    const float bit_ticks = (float)RX_RES_HZ / (dshot_kbps * 1000.0f * 5.0f / 4.0f);
    const uint32_t gap_ticks = RX_RES_HZ / 100000;      /* 10 us */
    bool after_gap = false;
    uint32_t raw = 0;
    int nbits = 0;

    for (size_t i = 0; i < n && nbits < 21; i++) {
        for (int half = 0; half < 2 && nbits < 21; half++) {
            uint32_t dur = half ? s[i].duration1 : s[i].duration0;
            uint32_t lvl = half ? s[i].level1 : s[i].level0;
            if (dur == 0) goto done;                     /* end marker */
            if (!after_gap) {
                if (lvl == 1 && dur >= gap_ticks) after_gap = true;
                continue;
            }
            int bits = (int)lroundf(dur / bit_ticks);
            if (bits < 1) bits = 1;
            while (bits-- && nbits < 21) { raw = (raw << 1) | lvl; nbits++; }
        }
    }
done:
    if (!after_gap || nbits < 10) return false;
    while (nbits < 21) { raw = (raw << 1) | 1; nbits++; }   /* trailing idle-high bits */

    uint32_t gcr = (raw ^ (raw >> 1)) & 0xFFFFF;         /* NRZI -> GCR */
    uint32_t v = 0;
    for (int k = 3; k >= 0; k--) {
        int8_t nib = gcr_dec[(gcr >> (k * 5)) & 0x1F];
        if (nib < 0) return false;
        v = (v << 4) | (uint32_t)nib;
    }
    uint32_t cs = v ^ (v >> 8);
    cs ^= cs >> 4;
    if ((cs & 0xF) != 0xF) return false;

    uint32_t data = v >> 4;                              /* eee m mmmm mmmm */
    if (data == 0x0FFF) { *erpm = 0; return true; }      /* motor stopped */
    uint32_t period_us = (data & 0x1FF) << (data >> 9);
    if (period_us == 0) return false;
    *erpm = 60000000UL / period_us;
    return true;
}

static bool IRAM_ATTR on_rx_done(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *ed, void *ctx)
{
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR(rx_queue, ed, &hp);
    return hp == pdTRUE;
}

static void rmt_setup(void)
{
    /* RX first: creating it after TX could reset the pad to input-only */
    rmt_rx_channel_config_t rxc = {
        .gpio_num = DSHOT_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RX_RES_HZ,
        .mem_block_symbols = 48,
    };
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rxc, &rx_chan));

    rmt_tx_channel_config_t txc = {
        .gpio_num = DSHOT_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = TX_RES_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 4,
        .flags.invert_out = true,   /* bidirectional DShot is inverted: idle high */
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&txc, &tx_chan));
    /* IDF v6 dropped the io_loop_back / io_od_mode flags: do it on the pad directly.
     * Input enabled = RX channel sees the pad (own frame + ESC reply); open drain so the ESC can drive it. */
    /* NOT gpio_set_direction(): in v6 it re-routes the pad to plain GPIO and unplugs the RMT output.
     * The RX channel already enabled the input; only open-drain is left to turn on. */
    ESP_ERROR_CHECK(gpio_input_enable(DSHOT_GPIO));
    ESP_ERROR_CHECK(gpio_od_enable(DSHOT_GPIO));
    gpio_pullup_en(DSHOT_GPIO);
    /* Workaround for a weak pull-up (no resistor at hand): GPIO0-3 as inputs with their internal pull-ups,
     * wired to the DShot signal line they act as extra parallel pull-ups (~45k / 5 = ~9k). Harmless if unwired. */
    for (int p = 0; p <= 3; p++) {
        gpio_config_t pu = { .pin_bit_mask = 1ULL << p, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
        gpio_config(&pu);
    }

    rmt_copy_encoder_config_t ec = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&ec, &copy_enc));

    rx_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_rx_done };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx_chan, &cbs, NULL));
    rmt_tx_event_callbacks_t tcbs = { .on_trans_done = on_tx_done };
    ESP_ERROR_CHECK(rmt_tx_register_event_callbacks(tx_chan, &tcbs, NULL));

    ESP_ERROR_CHECK(rmt_enable(rx_chan));
    ESP_ERROR_CHECK(rmt_enable(tx_chan));
}

/* ---------- listen mode: measure the DShot signal of another source (e.g. Betaflight) ----------
 * Wire GPIO4 + GND to the FC's motor output pad (the ESC stays connected to the FC). Nothing is transmitted. Once a second
 * it prints the frame rate, bit period (100 ns capture ticks, averaged over many frames), the 1-bit and 0-bit high times as a
 * percentage of the period, and the polarity. */
static void listen_step(rmt_symbol_word_t *buf, size_t cap_syms, const rmt_receive_config_t *rcv)
{
    static double sum_p, sum_h1, sum_h0, sum_gap;
    static uint32_t n_p, n1, n0, frames, n_inv, n_gap;
    static int64_t last_us, t_rep;
    rmt_rx_done_event_data_t ed;
    int64_t now = esp_timer_get_time();

    if (rmt_receive(rx_chan, buf, cap_syms * sizeof(rmt_symbol_word_t), rcv) != ESP_OK) {
        vTaskDelay(1);
        return;
    }
    if (xQueueReceive(rx_queue, &ed, pdMS_TO_TICKS(20)) == pdTRUE) {
        now = esp_timer_get_time();
        if (ed.num_symbols >= 16) {
            const rmt_symbol_word_t *s = ed.received_symbols;
            frames++;
            if (s[0].level0 == 0) n_inv++;
            for (int i = 0; i < 15; i++) {                       /* full periods only (the last low is cut by idle) */
                double a = s[i].duration0, p = (double)s[i].duration0 + s[i].duration1;
                sum_p += p; n_p++;
                if (a * 2 > p) { sum_h1 += a / p; n1++; } else { sum_h0 += a / p; n0++; }
            }
            if (last_us) { sum_gap += (double)(now - last_us); n_gap++; }
            last_us = now;
        }
    } else {
        rmt_disable(rx_chan);
        rmt_enable(rx_chan);
    }
    if (now - t_rep >= 1000000) {
        if (frames && n_p) {
            out("# listen: %lu frames/s (interval %.0f us)  bit %.2f ticks = %.0f ns = %.0f kbit/s  1-bit %.1f%%  0-bit %.1f%%  %s\n",
                (unsigned long)frames, n_gap ? sum_gap / n_gap : 0.0, sum_p / n_p, sum_p / n_p * 100.0,
                1e6 / (sum_p / n_p * 100.0) * 1000.0, n1 ? 100.0 * sum_h1 / n1 : 0.0, n0 ? 100.0 * sum_h0 / n0 : 0.0,
                n_inv > frames / 2 ? "inverted (bidir)" : "plain");
        } else {
            out("# listen: no frames seen\n");
        }
        sum_p = sum_h1 = sum_h0 = sum_gap = 0;
        n_p = n1 = n0 = frames = n_inv = n_gap = 0;
        t_rep = now;
    }
}

/* `own 1`: measure our own transmitted frames (RMT RX loopback) with the same arithmetic as listen_step, so the pad
 * waveform can be tuned (`dtim`) until it matches what a flight controller sends. Printed once a second. */
static volatile bool own_meas = false;

static void own_add(const rmt_symbol_word_t *s, size_t n)
{
    static double sum_p, sum_h1, sum_h0;
    static uint32_t n_p, n1, n0, frames;
    static int64_t t_rep;
    int64_t now = esp_timer_get_time();
    if (n >= 16) {
        frames++;
        for (int i = 0; i < 15; i++) {
            double a = s[i].duration0, p = (double)s[i].duration0 + s[i].duration1;
            sum_p += p; n_p++;
            if (a * 2 > p) { sum_h1 += a / p; n1++; } else { sum_h0 += a / p; n0++; }
        }
    }
    if (now - t_rep >= 1000000) {
        if (n_p)
            out("# own: %lu frames/s  bit %.2f ticks = %.0f ns  1-bit %.1f%%  0-bit %.1f%%  (dtim target: 1649 ns, 69.4%%, 36.2%%)\n",
                (unsigned long)frames, sum_p / n_p, sum_p / n_p * 100.0, n1 ? 100.0 * sum_h1 / n1 : 0.0,
                n0 ? 100.0 * sum_h0 / n0 : 0.0);
        sum_p = sum_h1 = sum_h0 = 0;
        n_p = n1 = n0 = frames = 0;
        t_rep = now;
    }
}

/* ---------- 1 kHz control loop (highest priority) ---------- */
static void dshot_task(void *arg)
{
    static rmt_symbol_word_t tx_sym[16];
    static rmt_symbol_word_t rx_buf[64];
    const rmt_receive_config_t rcv = {
        .signal_range_min_ns = 150,     /* glitch filter */
        .signal_range_max_ns = 80000,   /* idle > 80 us ends a capture (gap is ~30 us) */
    };
    const rmt_transmit_config_t tcfg = { .loop_count = 0, .flags.eot_level = 0 };
    float max_step = slew_pct_s / (float)frate_hz;
    const int64_t t_arm = esp_timer_get_time() + ARM_MS * 1000LL;
    const esp_timer_create_args_t fta = { .callback = frame_timer_cb, .name = "dshot_frame" };
    ESP_ERROR_CHECK(esp_timer_create(&fta, &frame_timer));
    frame_timer_set(frate_hz);

    while (1) {
        if (listen_cmd != listen_cur) {
            listen_cur = listen_cmd;
            if (listen_cur) {                 /* stop driving the pad; the FC's frames come in on the RX channel */
                rmt_disable(tx_chan);
                release_after_tx = false;
                gpio_ll_set_output_enable_ctrl(&GPIO, DSHOT_GPIO, false, false);
                gpio_ll_output_disable(&GPIO, DSHOT_GPIO);
                gpio_pullup_dis(DSHOT_GPIO);
                gpio_pulldown_dis(DSHOT_GPIO);
                gpio_input_enable(DSHOT_GPIO);
                vTaskPrioritySet(NULL, 2);    /* below serial/log tasks: listening must never starve them */
            } else {
                vTaskPrioritySet(NULL, configMAX_PRIORITIES - 2);
                bidir_cur = -1;               /* forces the mode switch below to restore the transmitter */
            }
        }
        if (listen_cur) {
            listen_step(rx_buf, sizeof rx_buf / sizeof rx_buf[0], &rcv);
            continue;
        }
        if (!armed && esp_timer_get_time() >= t_arm) {
            armed = true;
            out("# armed\n");
        }
        max_step = slew_pct_s / (float)frate_hz;
        float tgt = armed ? target_pct : 0.0f;
        float cur = out_pct;
        if (stop_now) {                 /* emergency / watchdog stop: no ramp */
            stop_now = false;
            cur = 0.0f;
            tgt = 0.0f;
        } else if (tgt > cur + max_step) cur += max_step;
        else if (tgt < cur - max_step) cur -= max_step;
        else cur = tgt;
        out_pct = cur;

        if (bidir_cmd != bidir_cur) {   /* switch DShot mode, see bidir_cmd */
            int m = bidir_cmd;
            rmt_disable(tx_chan);
            rmt_tx_switch_gpio(tx_chan, DSHOT_GPIO, m != 0);   /* invert_out for both bidirectional modes */
            gpio_input_enable(DSHOT_GPIO);
            release_after_tx = false;
            gpio_ll_set_output_enable_ctrl(&GPIO, DSHOT_GPIO, true, false);   /* peripheral drives the pad again */
            if (m == 1)      { gpio_od_enable(DSHOT_GPIO);  gpio_pullup_en(DSHOT_GPIO);  gpio_pulldown_dis(DSHOT_GPIO); }
            else if (m == 2 || m == 3) { gpio_od_disable(DSHOT_GPIO); gpio_pullup_en(DSHOT_GPIO);  gpio_pulldown_dis(DSHOT_GPIO); }
            else             { gpio_od_disable(DSHOT_GPIO); gpio_pullup_dis(DSHOT_GPIO); gpio_pulldown_en(DSHOT_GPIO); }
            rmt_enable(tx_chan);
            bidir_cur = m;
            release_after_tx = (m == 3);
        }
        if (release_after_tx)             /* take the pad back for the next frame */
            gpio_ll_set_output_enable_ctrl(&GPIO, DSHOT_GPIO, true, false);
        build_symbols(tx_sym, dshot_packet(pct_to_dshot(cur), bidir_cur != 0));

        bool rx_armed = rmt_receive(rx_chan, rx_buf, sizeof rx_buf, &rcv) == ESP_OK;
        rmt_transmit(tx_chan, copy_enc, tx_sym, sizeof tx_sym, &tcfg);

        uint32_t erpm = 0;
        bool ok = false;
        rmt_rx_done_event_data_t ed;
        if (rx_armed) {
            if (xQueueReceive(rx_queue, &ed, pdMS_TO_TICKS(2)) == pdTRUE) {
                ok = decode_reply(ed.received_symbols, ed.num_symbols, &erpm);
                if (own_meas) own_add(ed.received_symbols, ed.num_symbols);
                dbg_evts++;
                if (!ok) {
                    dbg_fails++;
                    dbg_n = ed.num_symbols < 40 ? ed.num_symbols : 40;
                    for (int i = 0; i < dbg_n; i++) dbg_sym[i] = ed.received_symbols[i];
                }
            } else {               /* stuck capture: reset RX */
                dbg_timeouts++;
                rmt_disable(rx_chan);
                rmt_enable(rx_chan);
            }
        }
        rmt_tx_wait_all_done(tx_chan, 2);
        if (bidir_cur == 0) {                 /* optional extra plain frames, like a flight controller's higher rate */
            for (int r = 1; r < tx_reps && r < 8; r++) {
                esp_rom_delay_us(200);
                rmt_transmit(tx_chan, copy_enc, tx_sym, sizeof tx_sym, &tcfg);
                rmt_tx_wait_all_done(tx_chan, 2);
            }
        }

        taskENTER_CRITICAL(&stat_mux);
        acc.frames++;
        if (ok) { acc.ok++; acc.erpm_sum += erpm; }
        taskEXIT_CRITICAL(&stat_mux);

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));      /* next frame: woken by frame_timer */
    }
}

/* ---------- safety: BOOT-button e-stop + host watchdog ---------- */
static void guard_task(void *arg)
{
    gpio_config_t b = { .pin_bit_mask = 1ULL << ESTOP_GPIO, .mode = GPIO_MODE_INPUT,
                        .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&b);
    bool was_pressed = false;
    while (1) {
        bool pressed = gpio_get_level(ESTOP_GPIO) == 0;
        if (pressed && !was_pressed) {
            sweep_abort = true;
            emergency_stop();
            out("# ESTOP (button)\n");
        }
        was_pressed = pressed;

        if (wd_enabled && (out_pct > 0.0f || target_pct > 0.0f) &&
            esp_timer_get_time() - last_rx_us > WATCHDOG_US) {
            emergency_stop();
            out("# WATCHDOG: no data from PC for 1.5 s, throttle cut\n");
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ---------- CSV logger ---------- */
static void print_header(void)
{
    out("time_ms,throttle_set_pct,throttle_out_pct,erpm,rpm,telem_ok_pct,raw,thrust_g,voltage_v,current_a,power_w\n");
}

static void log_task(void *arg)
{
    while (1) {
        int hz = log_hz;
        if (hz <= 0) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
        vTaskDelay(pdMS_TO_TICKS(1000 / hz));

        taskENTER_CRITICAL(&stat_mux);
        uint32_t frames = acc.frames, okn = acc.ok;
        double sum = acc.erpm_sum;
        acc.frames = acc.ok = 0;
        acc.erpm_sum = 0;
        taskEXIT_CRITICAL(&stat_mux);

        double erpm = okn ? sum / okn : -1;
        double rpm = okn ? erpm / (motor_poles / 2) : -1;
        int32_t raw = hx_raw;
        float grams = hx_valid ? (float)(raw - hx_offset) * hx_scale + 0.0f : 0.0f;
        taskENTER_CRITICAL(&ina_mux);
        double vs = ina_acc.v, is = ina_acc.i, ps = ina_acc.p;
        uint32_t ina_n = ina_acc.n;
        ina_acc.v = ina_acc.i = ina_acc.p = 0;
        ina_acc.n = 0;
        taskEXIT_CRITICAL(&ina_mux);
        out("%lld,%.1f,%.1f,%.0f,%.0f,%.0f,%ld,%.2f,%.3f,%.3f,%.3f\n",
            esp_timer_get_time() / 1000, target_pct, out_pct, erpm, rpm,
            frames ? 100.0 * okn / frames : 0.0, (long)raw, grams,
            ina_n ? vs / ina_n : 0.0, ina_n ? is / ina_n : 0.0, ina_n ? ps / ina_n : 0.0);
    }
}

/* ---------- stepped sweep ---------- */
typedef struct { float from, to, step; int hold_ms; } sweep_args_t;
static TaskHandle_t sweep_handle;

static void sweep_task(void *arg)
{
    sweep_args_t a = *(sweep_args_t *)arg;
    free(arg);
    float dir = a.to >= a.from ? 1.0f : -1.0f;
    float step = fabsf(a.step) * dir;
    for (float p = a.from; dir > 0 ? p <= a.to + 1e-3f : p >= a.to - 1e-3f; p += step) {
        if (sweep_abort) break;
        set_target(p);
        out("# step %.1f\n", p);
        for (int t = 0; t < a.hold_ms && !sweep_abort; t += 10) vTaskDelay(pdMS_TO_TICKS(10));
    }
    set_target(0);
    out(sweep_abort ? "# sweep aborted\n" : "# sweep done\n");
    sweep_handle = NULL;
    vTaskDelete(NULL);
}

/* ---------- command parser ---------- */
static void help(void)
{
    out("# t <pct> | s | sweep <from> <to> <step> <hold_ms> | p <poles> | log <hz> | tare | cal <g> | wd <0|1> | dshot <300|600> | h\n");
    out("# dshot=%d kbit/s  INA226 %s (addr 0x%02X), shunt %.2f mohm (`shunt <mohm>`, `ina` = diagnostic)\n", dshot_kbps,
        ina_present ? "found" : "not found", ina_addr, shunt_mohm);
    out("# tx timing: period=%d ticks, t1=%.1f%% t0=%.1f%% (0 = auto: 66 / 70 / 36 at 600) reps=%d slew=%.0f%%/s frate=%d/s"
        "  (`dtim <ticks> <t1> <t0>`, `dtim 0 0 0` = auto, `dreps <n>`, `slew <pct/s>`, `frate <hz>`, `listen <0|1>`)\n",
        tx_period, tx_t1, tx_t0, tx_reps, slew_pct_s, frate_hz);
    out("# max=%.0f%% (default %.0f, `max <pct>` to change)  scale=%.6f g/count  offset=%ld\n", max_pct, MAX_PCT, hx_scale, (long)hx_offset);
    print_header();
}

static void pt_debug(int variant);

static void handle_line(char *line)
{
    float a, b, c;
    int d, n;
    if (line[0] == 0) return;
    if (line[0] == 'k' && line[1] == 0) return;          /* heartbeat */
    if (sscanf(line, "ptdbg %d", &n) == 1) { pt_debug(n); return; }
    if (sscanf(line, "vscale %f", &a) == 1) {            /* voltage gain correction, 0.5..1.5, forgotten on reset */
        if (a >= 0.5f && a <= 1.5f) vscale = a;
        out("# vscale %.4f (shown V = module V x vscale)\n", vscale);
        return;
    }
    if (sscanf(line, "ilimit %f", &a) == 1) {            /* overcurrent trip in amps, 0 = off, forgotten on reset */
        if (a < 0) a = 0;
        ilimit_a = a;
        out("# ilimit %.2f A%s (INA226 reads up to +-%.1f A with this shunt)\n", a, a > 0 ? "" : " (OFF)",
            0.08192f / (shunt_mohm * 1e-3f));
        return;
    }
    if (sscanf(line, "max %f", &a) == 1) {               /* throttle cap, 5..100 %, forgotten on reset */
        if (a < 5) a = 5;
        if (a > 100) a = 100;
        max_pct = a;
        if (target_pct > a) target_pct = a;
        out("# max_pct %.0f\n", a);
        return;
    }
    if (sscanf(line, "dtim %d %f %f", &n, &b, &c) == 3) {  /* waveform tuning, see tx_period */
        if (n == 0 && b == 0 && c == 0) {                  /* back to all-auto */
            tx_period = 0; tx_t1 = 0; tx_t0 = 0;
            out("# dtim auto\n");
            return;
        }
        if (n != 0 && (n < 40 || n > 200)) { out("# dtim: period 0 or 40..200 ticks\n"); return; }
        if (b < 20 || b > 90 || c < 10 || c > 60 || c >= b) { out("# dtim: t1 20..90 %%, t0 10..60 %%, t0 < t1 (or `dtim 0 0 0` = auto)\n"); return; }
        tx_period = n; tx_t1 = b; tx_t0 = c;
        out("# dtim period=%d ticks (%.0f ns) t1=%.1f%% t0=%.1f%%\n", n, n * 25.0, b, c);
        return;
    }
    if (strncmp(line, "ina", 3) == 0 && line[3] == 0) {   /* INA226 diagnostic: lines, last probe, bus scan */
        out("# ina: %s, last probe: %s, id 0x%04X (expect 0x5449), SDA(GPIO%d)=%d SCL(GPIO%d)=%d (both should idle at 1)\n",
            ina_present ? "FOUND" : "not found", esp_err_to_name(ina_err), ina_id, INA_SDA, gpio_get_level(INA_SDA),
            INA_SCL, gpio_get_level(INA_SCL));
        int found = 0;
        for (int a = 0x08; a <= 0x77 && ina_bus; a++) {
            if (i2c_master_probe(ina_bus, a, 20) == ESP_OK) { out("# ina: device answers at 0x%02X\n", a); found++; }
        }
        out("# ina: bus scan found %d device(s)\n", found);
        return;
    }
    if (sscanf(line, "own %d", &n) == 1) {                /* print our own pad waveform stats, see own_add */
        own_meas = n != 0;
        out("# own measurement %s\n", n ? "ON" : "OFF");
        return;
    }
    if (sscanf(line, "listen %d", &n) == 1) {             /* measure another DShot source, see listen_step */
        if (n) { target_pct = 0; out_pct = 0; }
        listen_cmd = n != 0;
        out("# listen %s\n", n ? "ON: transmitter off, connect GPIO4 + GND to the FC motor pad" : "OFF: transmitting again");
        return;
    }
    if (sscanf(line, "frate %d", &n) == 1) {              /* DShot frames per second, 1000..8000 */
        if (n < 1000 || n > 8000) { out("# frate: 1000..8000\n"); return; }
        frame_timer_set(n);
        out("# frate %d frames/s\n", frate_hz);
        return;
    }
    if (sscanf(line, "slew %f", &a) == 1) {              /* throttle ramp limit in %/s (default 200) */
        if (a < 10) a = 10;
        if (a > 100000) a = 100000;
        slew_pct_s = a;
        out("# slew %.0f %%/s\n", a);
        return;
    }
    if (sscanf(line, "dreps %d", &n) == 1) {
        if (n < 1 || n > 8) { out("# dreps: 1..8\n"); return; }
        tx_reps = n;
        out("# dreps %d frames per ms (plain mode only)\n", n);
        return;
    }
    if (sscanf(line, "shunt %f", &a) == 1) {             /* INA226 shunt resistor in milliohm */
        if (a < 0.1f || a > 1000.0f) { out("# shunt: 0.1..1000 mohm\n"); return; }
        shunt_mohm = a;
        out("# shunt %.2f mohm\n", a);
        return;
    }
    if (sscanf(line, "dshot %d", &n) == 1) {             /* DShot bit rate; the ESC detects it at start-up */
        if (n != 300 && n != 600) { out("# dshot: use 300 or 600\n"); return; }
        dshot_kbps = n;
        out("# dshot %d (power-cycle the ESC if it does not arm)\n", n);
        return;
    }
    if (sscanf(line, "bidir %d", &n) == 1) {
        if (n < 0 || n > 3) n = 3;
        bidir_cmd = n;
        out("# bidir %d (%s)\n", n, n == 3 ? "inverted push-pull, released for reply" : n == 2 ? "inverted push-pull TEST, no release" :
            n ? "inverted open drain + RPM reply" : "plain DShot, no RPM");
        return;
    }
    if (strncmp(line, "dbg", 3) == 0) {                  /* last failed RX capture, 100 ns ticks */
        out("# dbg captures=%lu decode_fail=%lu no_capture=%lu symbols=%d gpio4_level=%d\n",
            (unsigned long)dbg_evts, (unsigned long)dbg_fails, (unsigned long)dbg_timeouts,
            dbg_n, gpio_get_level(DSHOT_GPIO));
        for (int i = 0; i < dbg_n; i++)
            out("# %2d  L%d %4u  L%d %4u\n", i, dbg_sym[i].level0, dbg_sym[i].duration0,
                dbg_sym[i].level1, dbg_sym[i].duration1);
        return;
    }
    if (strncmp(line, "tare", 4) == 0) {
        if (!hx_valid) { out("# tare: no HX711 data\n"); return; }
        hx_offset = hx_raw;
        store_calib();
        out("# tare: offset=%ld\n", (long)hx_offset);
    } else if (sscanf(line, "cal %f", &a) == 1 && a > 0) {
        int32_t rel = hx_raw - hx_offset;
        if (!hx_valid || (rel > -50 && rel < 50)) { out("# cal: no change from tare, is the weight on?\n"); return; }
        hx_scale = a / (float)rel;
        store_calib();
        out("# cal: %.1f g = %ld counts, scale=%.6f g/count\n", a, (long)rel, hx_scale);
    } else if (sscanf(line, "wd %d", &n) == 1) {
        wd_enabled = n != 0;
        out("# watchdog %s\n", wd_enabled ? "on" : "OFF");
    } else if (sscanf(line, "sweep %f %f %f %d", &a, &b, &c, &d) == 4) {
        if (!armed)              { out("# not armed yet\n"); return; }
        if (sweep_handle)        { out("# sweep already running, 's' to stop\n"); return; }
        if (c <= 0 || d < 100)   { out("# step must be > 0, hold >= 100 ms\n"); return; }
        sweep_args_t *args = malloc(sizeof *args);
        *args = (sweep_args_t){ a, b, c, d };
        sweep_abort = false;
        xTaskCreate(sweep_task, "sweep", 3072, args, 4, &sweep_handle);
    } else if (sscanf(line, "t %f", &a) == 1) {
        if (!armed)       { out("# not armed yet\n"); return; }
        if (sweep_handle) { out("# sweep running, 's' to stop first\n"); return; }
        set_target(a);
        out("# throttle %.1f\n", target_pct);
    } else if (line[0] == 's' && (line[1] == 0 || line[1] == ' ')) {
        sweep_abort = true;
        emergency_stop();
        out("# stop\n");
    } else if (sscanf(line, "p %d", &n) == 1 && n >= 2 && n % 2 == 0) {
        motor_poles = n;
        out("# poles %d\n", n);
    } else if (sscanf(line, "log %d", &n) == 1 && n >= 0 && n <= 100) {
        log_hz = n;
        out("# log %d Hz\n", n);
    } else if (line[0] == 'h') {
        help();
    } else {
        out("# ? '%s'  (h for help)\n", line);
    }
}

/* ================================================================================================
 * ESC passthrough: MSP + BLHeli "4-way" interface, so the Bluejay / ESC configurator in a browser
 * (WebSerial) can read and write the ESC settings through this board. No extra command: the
 * configurator opens the port and sends MSP frames; text output stops at the first frame.
 * Only the SiLabs BLHeli bootloader is implemented (BLHeli_S and Bluejay ESCs). One channel, on the
 * DShot pad. Protocol and bootloader sequence follow Betaflight's serial_4way (GPL) as ported in
 * https://codeberg.org/fluxin/blheli_passthrough . After the session the board reboots.
 * ================================================================================================ */
#define PT_GPIO DSHOT_GPIO
#define BIT_US 52                      /* 19200 baud */

enum { IM_C2 = 0, IM_SIL_BLB = 1 };
enum { ACK_OK = 0, ACK_I_INVALID_CMD = 2, ACK_I_INVALID_CRC = 3, ACK_I_INVALID_CHANNEL = 8, ACK_I_INVALID_PARAM = 9,
       ACK_D_GENERAL_ERROR = 15 };
enum { BR_SUCCESS = 0x30, BR_ERRORCOMMAND = 0xC1, BR_ERRORCRC = 0xC2, BR_NONE = 0xFF };
enum { BLC_RESTART = 0, BLC_PROG_FLASH = 1, BLC_ERASE_FLASH = 2, BLC_READ_FLASH_SIL = 3, BLC_PROG_EEPROM = 5,
       BLC_KEEP_ALIVE = 0xFD, BLC_SET_ADDRESS = 0xFF, BLC_SET_BUFFER = 0xFE };

typedef union { uint8_t b[4]; uint16_t w[2]; uint32_t d; } u32_t;
typedef struct { uint8_t n; uint8_t ah, al; uint8_t *p; } iomem_t;

static portMUX_TYPE bb_mux = portMUX_INITIALIZER_UNLOCKED;
static u32_t pt_dev;                   /* device info from the bootloader (b[0] != 0 = connected) */
static uint8_t pt_mode = IM_C2;
static uint16_t pt_crc16;              /* BLHeli bootloader CRC (poly 0xA001) */
static uint16_t crc_in, crc_out;       /* 4-way host link CRC (xmodem) */

static inline void pt_hi(void)  { gpio_ll_set_level(&GPIO, PT_GPIO, 1); }
static inline void pt_lo(void)  { gpio_ll_set_level(&GPIO, PT_GPIO, 0); }
static inline int  pt_rd(void)  { return gpio_ll_get_level(&GPIO, PT_GPIO); }
static inline void pt_out(void) { gpio_ll_output_enable(&GPIO, PT_GPIO); }
static inline void pt_in(void)  { gpio_ll_output_disable(&GPIO, PT_GPIO); }
static inline void wait_until(int64_t t) { while (esp_timer_get_time() < t) { } }
static inline bool pt_connected(void) { return pt_dev.b[0] > 0; }

static uint16_t crc_xmodem(uint16_t crc, uint8_t d)
{
    crc ^= (uint16_t)d << 8;
    for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    return crc;
}

static void bl_crc(uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        if (((b & 1) ^ (pt_crc16 & 1)) != 0) { pt_crc16 >>= 1; pt_crc16 ^= 0xA001; } else pt_crc16 >>= 1;
        b >>= 1;
    }
}

static void suart_putc(uint8_t d)
{
    portENTER_CRITICAL(&bb_mux);
    int64_t t = esp_timer_get_time();
    pt_lo();                                   /* start bit */
    t += BIT_US; wait_until(t);
    for (int i = 0; i < 8; i++) {              /* LSB first */
        if (d & 1) pt_hi(); else pt_lo();
        d >>= 1;
        t += BIT_US; wait_until(t);
    }
    pt_hi();                                   /* stop bit */
    t += BIT_US; wait_until(t);
    portEXIT_CRITICAL(&bb_mux);
}

static bool suart_getc(uint8_t *b)
{
    portENTER_CRITICAL(&bb_mux);
    int64_t t0 = esp_timer_get_time();
    while (pt_rd()) {                          /* wait for the start bit, 2 ms */
        if (esp_timer_get_time() - t0 > 2000) { portEXIT_CRITICAL(&bb_mux); return false; }
    }
    int64_t te = esp_timer_get_time();
    uint16_t m = 0;
    for (int i = 0; i < 10; i++) {             /* start, 8 data, stop: sample in the middle of each bit */
        wait_until(te + BIT_US / 2 + (int64_t)i * BIT_US);
        if (pt_rd()) m |= (uint16_t)(1u << i);
    }
    wait_until(te + 10 * BIT_US - 8);          /* end of the stop bit: a following command must not start inside it */
    portEXIT_CRITICAL(&bb_mux);
    if ((m & 1) || !(m & (1u << 9))) return false;
    *b = (uint8_t)(m >> 1);
    return true;
}

static void pt_idle(void) { pt_hi(); pt_out(); }

static bool bl_read_inner(uint8_t *p, uint8_t len)
{
    uint8_t ack = BR_NONE;
    uint16_t mycrc, lastcrc = 0;
    pt_crc16 = 0;
    do {
        if (!suart_getc(p)) { pt_idle(); return false; }
        bl_crc(*p);
        p++;
    } while (--len > 0);
    mycrc = pt_crc16;
    if (pt_connected()) {
        uint8_t lo, hi;
        if (!suart_getc(&lo) || !suart_getc(&hi) || !suart_getc(&ack)) { pt_idle(); return false; }
        lastcrc = (uint16_t)(lo | (hi << 8));
        if (mycrc != lastcrc) ack = BR_ERRORCRC;
    } else if (!suart_getc(&ack)) { pt_idle(); return false; }
    pt_idle();
    return ack == BR_SUCCESS;
}

/* Whole reply with interrupts off (up to ~130 ms, the interrupt watchdog allows 300 ms): the ESC sends the bytes
 * back to back and a late interrupt would make us miss a start bit. */
static bool bl_read(uint8_t *p, uint8_t len)
{
    portENTER_CRITICAL(&bb_mux);
    bool r = bl_read_inner(p, len);
    portEXIT_CRITICAL(&bb_mux);
    return r;
}

static void bl_send(const uint8_t *p, uint8_t len)
{
    pt_out();
    pt_crc16 = 0;
    do { suart_putc(*p); bl_crc(*p); p++; } while (--len > 0);
    if (pt_connected()) { suart_putc((uint8_t)pt_crc16); suart_putc((uint8_t)(pt_crc16 >> 8)); }
    pt_in();                                   /* release the line so the ESC can answer */
}

static bool bl_connect(u32_t *di)
{
    static const uint8_t init[] = { 0,0,0,0,0,0,0,0,0,0,0,0, 0x0D, 'B','L','H','e','l','i', 0xF4, 0x7D };
    uint8_t info[9];
    bl_send(init, sizeof init);
    if (!bl_read(info, 8)) return false;
    if (info[0] != '4' || info[1] != '7' || info[2] != '1') return false;
    di->b[2] = info[3];
    di->b[1] = info[4];
    di->b[0] = info[5];
    return true;
}

static uint8_t bl_ack(uint32_t tries)
{
    uint8_t a = BR_NONE;
    while (!suart_getc(&a) && tries) tries--;
    return a;
}

static bool bl_keepalive(void) { const uint8_t c[] = { BLC_KEEP_ALIVE, 0 }; bl_send(c, 2); return bl_ack(1) == BR_ERRORCOMMAND; }

static bool bl_set_addr(iomem_t *m)
{
    if (m->ah == 0xFF && m->al == 0xFF) return true;
    const uint8_t c[] = { BLC_SET_ADDRESS, 0, m->ah, m->al };
    bl_send(c, 4);
    return bl_ack(2) == BR_SUCCESS;
}

static bool bl_set_buffer(iomem_t *m)
{
    uint8_t c[] = { BLC_SET_BUFFER, 0, 0, m->n };
    if (m->n == 0) c[2] = 1;
    bl_send(c, 4);
    if (bl_ack(2) != BR_NONE) return false;
    bl_send(m->p, m->n ? m->n : 0);            /* n == 0 means 256 bytes: the uint8 length wraps like the original */
    return bl_ack(40) == BR_SUCCESS;
}

static bool bl_read_mem(uint8_t cmd, iomem_t *m)
{
    if (!bl_set_addr(m)) return false;
    const uint8_t c[] = { cmd, m->n };
    bl_send(c, 2);
    return bl_read(m->p, m->n);
}

static bool bl_write_mem(uint8_t cmd, iomem_t *m, uint32_t tries)
{
    if (!bl_set_addr(m)) return false;
    if (!bl_set_buffer(m)) return false;
    const uint8_t c[] = { cmd, 1 };
    bl_send(c, 2);
    return bl_ack(tries) == BR_SUCCESS;
}

static bool bl_page_erase(iomem_t *m)
{
    if (!bl_set_addr(m)) return false;
    const uint8_t c[] = { BLC_ERASE_FLASH, 1 };
    bl_send(c, 2);
    return bl_ack(3000 / 2) == BR_SUCCESS;
}

static bool pt_try(int n)
{
    for (int i = 0; i < n; i++) {
        pt_dev.d = 0;
        if (bl_connect(&pt_dev) && pt_dev.w[0] > 0xE800 && pt_dev.w[0] < 0xF900) { pt_mode = IM_SIL_BLB; return true; }
    }
    return false;
}

static bool pt_connect(void)
{
    if (pt_try(2)) return true;                 /* already in the bootloader */
    /* The ESC application does not listen for the init message: reset it with a long low pulse, then the
     * bootloader is running for a moment and answers (found on the bench with `ptdbg 1`). */
    for (int round = 0; round < 3; round++) {
        pt_out(); pt_lo();
        vTaskDelay(pdMS_TO_TICKS(300));
        pt_idle();
        if (pt_try(8)) return true;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return false;
}

/* ---- host side (USB serial) ---- */
static bool host_rd(uint8_t *c, uint32_t timeout_us)
{
    int64_t end = esp_timer_get_time() + timeout_us;
    for (;;) {
        if (timeout_us >= 100000) {                           /* long wait: sleep in the driver, other tasks keep running */
            if (usb_serial_jtag_read_bytes(c, 1, pdMS_TO_TICKS(50)) == 1) return true;
        } else if (usb_serial_jtag_read_bytes(c, 1, 0) == 1) return true;
        else esp_rom_delay_us(20);
        if (esp_timer_get_time() > end) return false;
    }
}

static bool host_rd_crc(uint8_t *c, uint32_t timeout_us)
{
    if (!host_rd(c, timeout_us)) return false;
    crc_in = crc_xmodem(crc_in, *c);
    return true;
}

static void host_wr(const uint8_t *p, size_t n) { usb_serial_jtag_write_bytes(p, n, pdMS_TO_TICKS(200)); }
static void host_wr_crc(uint8_t b) { host_wr(&b, 1); crc_out = crc_xmodem(crc_out, b); }

static void pt_enter(bool silent)
{
    if (silent) quiet = true;                  /* no CSV / text on the wire from now on */
    target_pct = 0.0f;
    stop_now = true;
    esp_timer_stop(frame_timer);
    vTaskSuspend(dshot_handle);                /* the DShot task must not touch the pad any more */
    vTaskDelay(pdMS_TO_TICKS(30));
    rmt_disable(tx_chan);                      /* errors ignored: may already be disabled */
    rmt_disable(rx_chan);
    gpio_reset_pin(PT_GPIO);                   /* plain GPIO again (unplugs the RMT routing) */
    gpio_set_direction(PT_GPIO, GPIO_MODE_INPUT_OUTPUT);
    gpio_pullup_en(PT_GPIO);
    pt_idle();
    pt_dev.d = 0;
    pt_mode = IM_C2;
}

static void four_way(void)
{
    static uint8_t pb[256];
    bool exit_req = false;
    for (;;) {
        uint8_t esc = 0, cmd = 0, plen = 0, ack = ACK_OK;
        uint8_t olen = 1;
        uint8_t dummy[2] = { 0, 0 };
        uint8_t *op = dummy;
        iomem_t io = { 0, 0, 0, pb };
        uint8_t crc_hi = 0, crc_lo = 0;

        do {                                                  /* wait for the 4-way start byte, 10 s */
            crc_in = 0;
            if (!host_rd_crc(&esc, 10000000UL)) goto leave;
            if (esc == '$') goto leave;                       /* new MSP session: reboot and start clean */
        } while (esc != 0x2F);

        bool ok = host_rd_crc(&cmd, 50000) && host_rd_crc(&io.ah, 25000) && host_rd_crc(&io.al, 25000) &&
                  host_rd_crc(&plen, 25000);
        if (ok) {
            for (int i = 0; i < (plen ? plen : 256) && ok; i++) ok = host_rd_crc(&pb[i], 10000);
            if (plen == 0 && ok) { /* length 0 = 256 bytes, already read */ }
            ok = ok && host_rd(&crc_hi, 10000) && host_rd(&crc_lo, 10000);
        }
        if (!ok || (uint16_t)((crc_hi << 8) | crc_lo) != crc_in) ack = ACK_I_INVALID_CRC;

        if (ack == ACK_OK) {
            io.p = pb;
            switch (cmd) {
            case 0x30:                                        /* InterfaceTestAlive */
                if (pt_connected() && !bl_keepalive()) { ack = ACK_D_GENERAL_ERROR; pt_dev.w[0] = 0; }
                break;
            case 0x31: dummy[0] = 108; break;                 /* ProtocolGetVersion */
            case 0x32: { static const char nm[] = "m4wFCIntf"; olen = sizeof nm - 1; op = (uint8_t *)nm; break; }
            case 0x33: olen = 2; dummy[0] = 200; dummy[1] = 6; break;   /* InterfaceGetVersion 20006 */
            case 0x34: exit_req = true; break;                /* InterfaceExit */
            case 0x3F:                                        /* InterfaceSetMode */
                if (pb[0] == IM_SIL_BLB) pt_mode = IM_SIL_BLB; else ack = ACK_I_INVALID_PARAM;
                break;
            case 0x35:                                        /* DeviceReset: restart the ESC application */
                if (pb[0] != 0) { ack = ACK_I_INVALID_CHANNEL; break; }
                if (pt_mode == IM_SIL_BLB) {
                    const uint8_t c[] = { BLC_RESTART, 0 };
                    pt_dev.b[0] = 1;
                    bl_send(c, 2);
                    if (io.al == 1) { pt_out(); pt_lo(); vTaskDelay(pdMS_TO_TICKS(300)); }
                    pt_idle();
                } else ack = ACK_I_INVALID_CMD;
                pt_dev.w[0] = 0;
                break;
            case 0x37:                                        /* DeviceInitFlash: connect to the bootloader */
                pt_dev.w[0] = 0;
                if (pb[0] != 0) { ack = ACK_I_INVALID_CHANNEL; break; }
                olen = 4; op = pt_dev.b;
                if (pt_connect()) pt_dev.b[3] = pt_mode; else { pt_dev.w[0] = 0; ack = ACK_D_GENERAL_ERROR; }
                break;
            case 0x39:                                        /* DevicePageErase */
                if (pt_mode == IM_SIL_BLB) {
                    dummy[0] = pb[0];
                    io.ah = (uint8_t)(pb[0] << 1);
                    io.al = 0;
                    if (!bl_page_erase(&io)) ack = ACK_D_GENERAL_ERROR;
                } else ack = ACK_I_INVALID_CMD;
                break;
            case 0x3A:                                        /* DeviceRead */
                io.n = pb[0];
                if (pt_mode == IM_SIL_BLB) { if (!bl_read_mem(BLC_READ_FLASH_SIL, &io)) ack = ACK_D_GENERAL_ERROR; }
                else ack = ACK_I_INVALID_CMD;
                if (ack == ACK_OK) { olen = io.n; op = pb; }  /* n == 0 -> 256, olen wraps to 0 like the original */
                break;
            case 0x3B:                                        /* DeviceWrite */
                io.n = plen;
                if (pt_mode == IM_SIL_BLB) { if (!bl_write_mem(BLC_PROG_FLASH, &io, 500 / 2)) ack = ACK_D_GENERAL_ERROR; }
                else ack = ACK_I_INVALID_CMD;
                break;
            default: ack = ACK_I_INVALID_CMD; break;          /* EEPROM / erase-all / verify: not for SiLabs ESCs */
            }
        }

        crc_out = 0;
        host_wr_crc(0x2E);
        host_wr_crc(cmd);
        host_wr_crc(io.ah);
        host_wr_crc(io.al);
        host_wr_crc(olen);
        int cnt = olen ? olen : 256;
        if (olen == 0 && !(cmd == 0x3A && ack == ACK_OK)) cnt = 0;
        for (int i = 0; i < cnt; i++) host_wr_crc(op[i]);
        host_wr_crc(ack);
        uint8_t tail[2] = { (uint8_t)(crc_out >> 8), (uint8_t)crc_out };
        host_wr(tail, 2);
        usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(200));
        if (exit_req) break;
    }
leave:
    pt_idle();
}


/* `ptdbg <variant>`: bench diagnostic for the ESC link, prints what the line does. Reboots afterwards.
 *   0 = send the BLHeli init once and trace the reply
 *   1 = hold the line low 300 ms first (ESC reset), then try to connect for 3 s */
static void pt_debug(int variant)
{
    static uint8_t tr_lvl[160];
    static int64_t tr_t[160];
    pt_enter(false);
    out("# ptdbg %d: line idle level %d\n", variant, pt_rd());
    if (variant == 1) { pt_out(); pt_lo(); vTaskDelay(pdMS_TO_TICKS(300)); pt_idle(); }
    int64_t end = esp_timer_get_time() + (variant == 1 ? 3000000 : 0);
    int tries = 0, ok = 0;
    do {
        static const uint8_t init[] = { 0,0,0,0,0,0,0,0,0,0,0,0, 0x0D, 'B','L','H','e','l','i', 0xF4, 0x7D };
        tries++;
        bl_send(init, sizeof init);                      /* ends with the line released */
        int n = 0, last = -1;
        int64_t t0 = esp_timer_get_time();
        portENTER_CRITICAL(&bb_mux);
        while (esp_timer_get_time() - t0 < 30000 && n < 160) {   /* trace 30 ms of the reply */
            int v = pt_rd();
            if (v != last) { tr_lvl[n] = (uint8_t)v; tr_t[n] = esp_timer_get_time() - t0; n++; last = v; }
        }
        portEXIT_CRITICAL(&bb_mux);
        if (tries <= 2 || variant == 0) {
            out("# try %d: %d transitions after the init:", tries, n);
            for (int i = 0; i < n && i < 24; i++) out(" %d@%d", tr_lvl[i], (int)tr_t[i]);
            out("\n");
        }
        pt_idle();
        if (variant == 0) break;
        pt_dev.d = 0;
        if (pt_connect()) { ok = 1; break; }
        vTaskDelay(pdMS_TO_TICKS(50));
    } while (esp_timer_get_time() < end);
    if (variant == 6) {                                   /* the real erase function, with timing */
        bool c = pt_connect();
        iomem_t io = { 0, 0x1A, 0x00, NULL };
        int64_t t0 = esp_timer_get_time();
        bool r = c && bl_page_erase(&io);
        out("# real erase: connect %d, erase %d, %d ms\n", c, r, (int)((esp_timer_get_time() - t0) / 1000));
        pt_idle();
    }
    if (variant == 5) {                                   /* trace the line around a page erase of the settings page */
        static uint8_t tl[200]; static int64_t tt[200];
        bool c = pt_connect();
        out("# connect %d\n", c);
        if (c) {
            uint8_t a1[] = { BLC_SET_ADDRESS, 0, 0x1A, 0x00 };
            bl_send(a1, 4);
            uint8_t ack = bl_ack(2);
            out("# set address ack 0x%02X\n", ack);
            uint8_t er[] = { BLC_ERASE_FLASH, 1 };
            bl_send(er, 2);
            int n = 0, last = -1;
            int64_t t0 = esp_timer_get_time();
            while (esp_timer_get_time() - t0 < 400000 && n < 200) {
                int v = pt_rd();
                if (v != last) { tl[n] = (uint8_t)v; tt[n] = esp_timer_get_time() - t0; n++; last = v; }
            }
            out("# erase trace (%d transitions, us):", n);
            for (int i = 0; i < n && i < 40; i++) out(" %d@%d", tl[i], (int)tt[i]);
            out("\n");
            pt_idle();
        }
    }
    if (variant == 4) {                                   /* the real read function, as the 4-way loop calls it */
        static uint8_t buf2[256];
        bool c = pt_connect();
        iomem_t io = { 0x70, 0x1A, 0x00, buf2 };
        bool r = c && bl_read_mem(BLC_READ_FLASH_SIL, &io);
        out("# real path: connect %d, read %d, first bytes %02X %02X %02X\n", c, r, buf2[0], buf2[1], buf2[2]);
        pt_idle();
    }
    if (variant >= 2 && variant <= 3) {                                   /* connect, then read the settings page step by step (3 = 112 bytes) */
        const int RL = variant == 3 ? 0x70 : 0x10;
        ok = pt_connect();
        out("# connect: %s sig 0x%04X ver 0x%02X\n", ok ? "ok" : "FAIL", pt_dev.w[0], pt_dev.b[2]);
        if (ok) {
            uint8_t a1[] = { BLC_SET_ADDRESS, 0, 0x1A, 0x00 };
            bl_send(a1, 4);
            uint8_t ack = bl_ack(2);
            out("# set address ack 0x%02X (0x30 = ok)\n", ack);
            uint8_t cmd[] = { BLC_READ_FLASH_SIL, (uint8_t)RL };
            bl_send(cmd, 2);
            uint8_t buf[0x80];
            int got = 0, last = -1;
            pt_crc16 = 0;
            for (int i = 0; i < RL; i++) { if (!suart_getc(&buf[i])) break; bl_crc(buf[i]); got++; }
            uint8_t c1 = 0, c2 = 0, ak = 0;
            bool g1 = suart_getc(&c1), g2 = suart_getc(&c2), g3 = suart_getc(&ak);
            (void)last;
            out("# read %d: got %d bytes, crc bytes %d/%d (%02X %02X) ack %d (%02X), my crc %04X\n", RL, got, g1, g2, c1, c2, g3, ak, pt_crc16);
            for (int i = 0; i < got; i++) out(" %02X", buf[i]);
            out("\n");
            pt_idle();
        }
    }
    out("# ptdbg: %d tries, %s (sig 0x%04X, boot ver 0x%02X)\n", tries, ok ? "CONNECTED" : "no answer", pt_dev.w[0], pt_dev.b[2]);
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

/* ---- MSP (v1) frames from the configurator ---- */
static struct { uint8_t st, len, cmd, idx, ck; uint8_t buf[256]; } msp;

static void msp_reply(uint8_t cmd, const uint8_t *d, uint8_t n, uint8_t dir)
{
    static uint8_t fr[270];
    uint8_t ck = n ^ cmd;
    fr[0] = '$'; fr[1] = 'M'; fr[2] = dir; fr[3] = n; fr[4] = cmd;
    for (int i = 0; i < n; i++) { fr[5 + i] = d[i]; ck ^= d[i]; }
    fr[5 + n] = ck;
    host_wr(fr, 6 + n);
}

static void msp_command(void)
{
    uint8_t r[24] = { 0 };
    uint8_t n = 0;
    quiet = true;
    switch (msp.cmd) {
    case 1:   r[0] = 0; r[1] = 1; r[2] = 43; n = 3; break;                              /* API version 1.43 */
    case 2:   memcpy(r, "BTFL", 4); n = 4; break;                                       /* FC variant */
    case 3:   r[0] = 4; r[1] = 3; r[2] = 0; n = 3; break;                               /* FC version */
    case 4:   memcpy(r, "ESPC", 4); r[4] = 0; r[5] = 0; n = 6; break;                   /* board info */
    case 5:   memcpy(r, "Dec 12 2026", 11); memcpy(r + 11, "12:00:00", 8); n = 19; break; /* build info */
    case 160: for (int i = 0; i < 12; i++) r[i] = (uint8_t)(0x10 + i); n = 12; break;   /* UID */
    case 36:  memset(r, 0, 4); n = 4; break;                                            /* feature config */
    case 130: {                                                                         /* battery state: real voltage from the INA226 */
        float v = ina_last_v;
        uint16_t cv = (uint16_t)(v * 100.0f);                                           /* 0.01 V */
        r[0] = v < 4.5f ? 1 : (uint8_t)(v / 4.0f + 0.9f);                                /* cell count guess */
        r[3] = (uint8_t)(cv / 10);                                                      /* 0.1 V */
        r[9] = (uint8_t)cv; r[10] = (uint8_t)(cv >> 8);
        n = 11;
        break;
    }
    case 101: memset(r, 0, 22); r[13] = 1; r[16] = 4; r[17] = 0x04; n = 22; break;      /* status */
    case 104: memset(r, 0, 2); r[0] = 0xE8; r[1] = 0x03; n = 2; break;                  /* motor values: 1000 */
    case 214: break;                                                                    /* set motor: ignored on purpose, never spin the motor here */
    case 245:                                                                           /* set passthrough */
        r[0] = 1; n = 1;
        pt_enter(true);
        msp_reply(msp.cmd, r, n, '>');
        four_way();
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();                                                                  /* back to normal DShot operation */
        return;
    default: msp_reply(msp.cmd, r, 0, '!'); return;
    }
    msp_reply(msp.cmd, r, n, '>');
}

/* returns true while the byte belongs to an MSP frame */
static bool msp_byte(uint8_t c)
{
    switch (msp.st) {
    case 0: if (c == '$') { msp.st = 1; return true; } return false;
    case 1: msp.st = (c == 'M') ? 2 : 0; return true;
    case 2: msp.st = (c == '<') ? 3 : 0; return true;
    case 3: msp.len = c; msp.ck = c; msp.idx = 0; msp.st = 4; return true;
    case 4: msp.cmd = c; msp.ck ^= c; msp.st = msp.len ? 5 : 6; return true;
    case 5: msp.buf[msp.idx++] = c; msp.ck ^= c; if (msp.idx >= msp.len) msp.st = 6; return true;
    case 6: if (c == msp.ck) msp_command(); msp.st = 0; return true;
    }
    msp.st = 0;
    return false;
}

static void serial_task(void *arg)
{
    char line[64];
    int len = 0;
    uint8_t ch;
    while (1) {
        if (usb_serial_jtag_read_bytes(&ch, 1, portMAX_DELAY) != 1) continue;
        last_rx_us = esp_timer_get_time();
        if (len == 0 && (msp.st != 0 || ch == '$')) {       /* binary MSP frame from an ESC configurator */
            msp_byte(ch);
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            line[len] = 0;
            handle_line(line);
            len = 0;
        } else if (len < (int)sizeof line - 1) {
            line[len++] = (char)ch;
        }
    }
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    load_calib();
    last_rx_us = esp_timer_get_time();

    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));

    gcr_init();
    hx_init();
    rmt_setup();
    ESP_LOGI(TAG, "DShot%d on GPIO%d, HX711 on GPIO%d/%d", dshot_kbps, DSHOT_GPIO, HX_DT, HX_SCK);

    xTaskCreate(dshot_task, "dshot", 4096, NULL, configMAX_PRIORITIES - 2, &dshot_handle);
    xTaskCreate(guard_task, "guard", 3072, NULL, configMAX_PRIORITIES - 3, NULL);
    xTaskCreate(serial_task, "serial", 4096, NULL, 5, NULL);
    xTaskCreate(hx_task, "hx711", 3072, NULL, 4, NULL);
    xTaskCreate(ina_task, "ina226", 3072, NULL, 4, NULL);
    xTaskCreate(log_task, "log", 3072, NULL, 3, NULL);

    vTaskDelay(pdMS_TO_TICKS(500));
    out("# motor stand ready, arming for %d ms\n", ARM_MS);
    help();
}
