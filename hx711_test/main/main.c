/*
 * HX711 load cell test - ESP32-C3 SuperMini, ESP-IDF v5.3+
 * No motor, no ESC. Just the load cell + HX711 board.
 *
 * Wiring: HX711 VCC -> 3V3, GND -> GND, DT -> GPIO5, SCK -> GPIO6
 *         load cell: red E+, black E-, white A-, green A+ (check your cell)
 *
 * Serial = USB-C port (USB Serial/JTAG), any baud, end lines with Enter:
 *   tare              zero the reading (do this with nothing on the cell)
 *   cal <grams>       put a known weight on, then run this to set the scale
 *   raw               toggle: print only raw counts (no scaling)
 *   h                 help
 *
 * CSV: time_ms,raw,offset_raw,thrust_g
 *   raw        = signed 24-bit counts straight from the HX711
 *   offset_raw = raw minus tare offset
 *   thrust_g   = offset_raw * scale (grams); until calibrated, scale = 0
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "nvs.h"

#define HX_DT   GPIO_NUM_5
#define HX_SCK  GPIO_NUM_6
#define HX_EXTRA_PULSES 1   /* 1 = channel A gain 128 on the next read */

static portMUX_TYPE hx_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile int32_t offset_counts = 0;
static volatile float   scale_g_per_count = 0.0f;
static volatile bool    raw_only = false;
static int32_t          last_raw = 0;      /* most recent sample, for tare/cal */

static void out(const char *fmt, ...)
{
    char b[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof b) n = sizeof b - 1;
    usb_serial_jtag_write_bytes(b, n, pdMS_TO_TICKS(20));
}

/* ---------- storage ---------- */
static void store_calib(void)
{
    nvs_handle_t h;
    if (nvs_open("hx", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "offset", offset_counts);
    uint32_t s;
    float f = scale_g_per_count;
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
    if (nvs_get_i32(h, "offset", &o) == ESP_OK) offset_counts = o;
    if (nvs_get_u32(h, "scale", &s) == ESP_OK) {
        float f;
        memcpy(&f, &s, sizeof f);
        scale_g_per_count = f;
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

static bool hx_ready(void) { return gpio_get_level(HX_DT) == 0; }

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
    for (int i = 0; i < HX_EXTRA_PULSES; i++) {
        gpio_set_level(HX_SCK, 1);
        esp_rom_delay_us(1);
        gpio_set_level(HX_SCK, 0);
    }
    portEXIT_CRITICAL(&hx_mux);
    if (v & 0x800000) v |= 0xFF000000;      /* sign extend 24 -> 32 bit */
    return (int32_t)v;
}

static void print_header(void)
{
    out("time_ms,raw,offset_raw,thrust_g\n");
}

static void hx_task(void *arg)
{
    int none = 0;
    while (1) {
        if (!hx_ready()) {
            vTaskDelay(pdMS_TO_TICKS(2));
            if (++none > 1000) {            /* ~2 s of no data */
                out("# no data from HX711: check VCC/GND/DT/SCK wiring\n");
                none = 0;
            }
            continue;
        }
        none = 0;
        int32_t raw = hx_read();
        last_raw = raw;
        int32_t rel = raw - offset_counts;
        if (raw_only)
            out("%lld,%ld,%ld,\n", esp_timer_get_time() / 1000, (long)raw, (long)rel);
        else
            out("%lld,%ld,%ld,%.2f\n", esp_timer_get_time() / 1000, (long)raw, (long)rel,
                rel * scale_g_per_count);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ---------- commands ---------- */
static void handle_line(char *line)
{
    float g;
    if (line[0] == 0) return;
    if (strncmp(line, "tare", 4) == 0) {
        offset_counts = last_raw;
        store_calib();
        out("# tare: offset=%ld\n", (long)offset_counts);
    } else if (sscanf(line, "cal %f", &g) == 1 && g > 0) {
        int32_t rel = last_raw - offset_counts;
        if (rel > -50 && rel < 50) { out("# cal: no change from tare, is the weight on the cell?\n"); return; }
        scale_g_per_count = g / (float)rel;
        store_calib();
        out("# cal: %.1f g = %ld counts, scale=%.6f g/count\n", g, (long)rel, scale_g_per_count);
    } else if (strncmp(line, "raw", 3) == 0) {
        raw_only = !raw_only;
        out("# raw_only=%d\n", raw_only);
    } else if (line[0] == 'h') {
        out("# tare | cal <grams> | raw | h\n");
        print_header();
    } else {
        out("# ? '%s'  (h for help)\n", line);
    }
}

static void serial_task(void *arg)
{
    char line[48];
    int len = 0;
    uint8_t ch;
    while (1) {
        if (usb_serial_jtag_read_bytes(&ch, 1, portMAX_DELAY) != 1) continue;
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

    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));

    hx_init();
    xTaskCreate(serial_task, "serial", 3072, NULL, 5, NULL);
    xTaskCreate(hx_task, "hx711", 3072, NULL, 4, NULL);

    vTaskDelay(pdMS_TO_TICKS(500));
    out("# hx711 test ready, offset=%ld scale=%.6f\n", (long)offset_counts, scale_g_per_count);
    out("# tare | cal <grams> | raw | h\n");
    print_header();
}
