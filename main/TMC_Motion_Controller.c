#include <stdio.h>
#include <math.h>
#include "tmc2209.h"
#include "stepper_motion.h"
#include "ramp.h"
#include "diff_drive.h"
#include "uart_cmd.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

static const char *TAG = "main";

// Stepper Driver Configurations
#define TMC_RMS_CURRENT     1000
#define TMC_HOLD_PERCENT    50
#define TMC_MICROSTEP       16
#define TMC_SPREADCYCLE     1

#define TMC_TX_SHARED       43
#define TMC_RX_SHARED       44
#define TMC_UART            UART_NUM_1
#define TMC_EN_SHARED       14
#define TMC_CHECK_MS        500     // how often each driver is polled / retried

#define LEFT_DRIVER_ADDR    0
#define LEFT_DRIVER_STEP    10
#define LEFT_DRIVER_DIR     9
#define RIGHT_DRIVER_ADDR   1
#define RIGHT_DRIVER_STEP   17
#define RIGHT_DRIVER_DIR    21

// Robot Configuration
#define WHEEL_RADIUS_M      0.0325f
#define TRACK_WIDTH_M       0.2f
#define FULL_STEPS_PER_REV  200

#define MAX_STEPS_PER_SEC   50000
#define MAX_ACCEL           50000

// UART Configuration
#define CMD_UART            UART_NUM_2
#define CMD_TX_PIN          11
#define CMD_RX_PIN          12
#define CMD_BAUD            115200
#define CMD_TIMEOUT_MS      250
#define CONTROL_HZ          100

// Onboard RGB LED (Arduino Nano ESP32), active low
#define LED_RED_PIN         46
#define LED_GREEN_PIN       0
#define LED_BLUE_PIN        45
#define LED_FLICKER_MS      25      // green blip per valid packet

// LED meaning:
//   blue          initialising. Stuck blue = crashed / reboot loop during init.
//   off           initialised OK, idle
//   green flicker one blip per valid command packet
//   red           a TMC2209 isn't answering (or is being reconfigured); drivers are held off
//   red + green   (yellow) packets are arriving but a driver is down

typedef struct {
    const char *name;
    uint8_t addr;
    bool invert;
} tmc_info_t;

static const tmc_info_t tmc_info[2] = {
    { "left",  LEFT_DRIVER_ADDR,  false },
    { "right", RIGHT_DRIVER_ADDR, true  },
};
static tmc2209_t tmc[2];
static volatile bool tmc_ok[2];     // written by tmc_check(), read by the control loop
static bool tmc_fail_logged[2];

static stepper_t left, right;

// ---------------- LED ----------------
static void led_init(void)
{
    const int pins[] = { LED_RED_PIN, LED_GREEN_PIN, LED_BLUE_PIN };
    for (int i = 0; i < 3; i++) {
        gpio_reset_pin(pins[i]);
        gpio_set_level(pins[i], 1);                     // off
        gpio_set_direction(pins[i], GPIO_MODE_OUTPUT);
    }
}

static void led_set(bool r, bool g, bool b)
{
    gpio_set_level(LED_RED_PIN,   !r);
    gpio_set_level(LED_GREEN_PIN, !g);
    gpio_set_level(LED_BLUE_PIN,  !b);
}

// ---------------- TMC2209 supervision ----------------
static esp_err_t tmc_configure(int i)
{
    tmc2209_t *d = &tmc[i];
    esp_err_t err = tmc2209_init(d, TMC_UART, TMC_TX_SHARED, TMC_RX_SHARED, tmc_info[i].addr);
    if (err == ESP_OK) err = tmc2209_set_current(d, TMC_RMS_CURRENT, TMC_HOLD_PERCENT);
    if (err == ESP_OK) err = tmc2209_set_microsteps(d, TMC_MICROSTEP);
    if (err == ESP_OK) err = tmc2209_set_spreadcycle(d, TMC_SPREADCYCLE);
    if (err == ESP_OK) err = tmc2209_set_inverted(d, tmc_info[i].invert);
    if (err != ESP_OK) return err;

    // Writes aren't acknowledged on this bus, so read the bits that matter back
    uint32_t gconf, chop;
    err = tmc2209_read_reg(d, TMC2209_GCONF, &gconf);
    if (err == ESP_OK) err = tmc2209_read_reg(d, TMC2209_CHOPCONF, &chop);
    if (err != ESP_OK) return err;

    const uint32_t chop_mask = (0x0Fu << 24) | (1u << 17);     // MRES + vsense
    if ((gconf & 0x3FF) != (d->gconf & 0x3FF) || (chop & chop_mask) != (d->chopconf & chop_mask)) {
        ESP_LOGW(TAG, "%s TMC2209 readback mismatch: GCONF 0x%03lx (want 0x%03lx), CHOPCONF 0x%08lx (want 0x%08lx)",
                 tmc_info[i].name, (unsigned long)gconf, (unsigned long)d->gconf,
                 (unsigned long)chop, (unsigned long)d->chopconf);
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

// Checks one driver; (re)configures it if it's new, lost, or was reset.
// Only ever called from one task at a time (app_main at boot, then tmc_watch_task).
static void tmc_check(int i)
{
    tmc2209_t *d = &tmc[i];
    const char *name = tmc_info[i].name;

    if (tmc_ok[i]) {
        uint32_t gstat;
        if (tmc2209_read_reg(d, TMC2209_GSTAT, &gstat) != ESP_OK) {
            ESP_LOGE(TAG, "%s TMC2209 stopped answering", name);
            tmc_ok[i] = false;
        } else if (gstat & 0x1) {
            // Reset since we configured it (VM dip?): current/microsteps/inversion are back to defaults
            ESP_LOGW(TAG, "%s TMC2209 was reset, reconfiguring", name);
            tmc_ok[i] = false;
        } else if (gstat & 0x2) {
            // Overtemp or short: outputs are latched off until EN is cycled. Report not-ok for one
            // check period so the control loop stops and drops EN; reconfigured next pass.
            ESP_LOGE(TAG, "%s TMC2209 drv_err (overtemperature or short)", name);
            tmc_ok[i] = false;
            return;
        } else {
            if (gstat & 0x4) {
                ESP_LOGW(TAG, "%s TMC2209 charge-pump undervoltage (VM low?)", name);
                tmc2209_write_reg(d, TMC2209_GSTAT, 0x4);
            }
            return;     // healthy
        }
    }

    esp_err_t err = tmc_configure(i);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "%s TMC2209 configured", name);
        tmc_fail_logged[i] = false;
        tmc_ok[i] = true;
    } else if (!tmc_fail_logged[i]) {
        ESP_LOGE(TAG, "%s TMC2209 (addr %u) not ready: %s. Retrying every %d ms",
                 name, tmc_info[i].addr, esp_err_to_name(err), TMC_CHECK_MS);
        tmc_fail_logged[i] = true;
    }
}

static void tmc_watch_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(TMC_CHECK_MS));
        tmc_check(0);
        tmc_check(1);
    }
}

// ---------------- Main ----------------
void app_main(void)
{
    led_init();
    led_set(false, false, true);        // blue: initialising

    // Drivers off (EN is active low) before anything else touches them
    gpio_reset_pin(TMC_EN_SHARED);
    gpio_set_level(TMC_EN_SHARED, 1);
    gpio_set_direction(TMC_EN_SHARED, GPIO_MODE_OUTPUT);

    ESP_ERROR_CHECK(stepper_init(&left,  LEFT_DRIVER_STEP,  LEFT_DRIVER_DIR));
    ESP_ERROR_CHECK(stepper_init(&right, RIGHT_DRIVER_STEP, RIGHT_DRIVER_DIR));

    // First attempt here so a healthy boot goes straight to "LED off".
    // A failure no longer reboots: the watch task keeps retrying.
    tmc_check(0);
    tmc_check(1);
    if (xTaskCreatePinnedToCore(tmc_watch_task, "tmc_watch", 4096, NULL, 2, NULL, 0) != pdPASS)
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);

    const ramp_config_t rc = {
        .left = &left, .right = &right,
        .accel = MAX_ACCEL,
        .max_rate = MAX_STEPS_PER_SEC,
    };
    ESP_ERROR_CHECK(ramp_start(&rc));

    const diff_drive_config_t dd = {
        .wheel_radius_m = WHEEL_RADIUS_M,
        .track_width_m  = TRACK_WIDTH_M,
        .steps_per_rev  = FULL_STEPS_PER_REV * TMC_MICROSTEP,
    };
    ESP_ERROR_CHECK(diff_drive_init(&dd));

    const uart_cmd_config_t uc = {
        .port = CMD_UART,
        .tx_pin = CMD_TX_PIN,
        .rx_pin = CMD_RX_PIN,
        .baud = CMD_BAUD,
    };
    ESP_ERROR_CHECK(uart_cmd_start(&uc));

    ESP_LOGI(TAG, "init done (TMC left %s, right %s)",
             tmc_ok[0] ? "ok" : "DOWN", tmc_ok[1] ? "ok" : "DOWN");

    const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    bool timed_out = true;
    bool drivers_on = false;
    bool tmc_was_ok = tmc_ok[0] && tmc_ok[1];
    int64_t last_frame_us = 0, green_until = 0;

    for (;;) {
        xTaskDelayUntil(&last_wake, period);
        int64_t now = esp_timer_get_time();

        uart_cmd_t cmd;
        uart_cmd_get(&cmd);
        bool stale = cmd.last_rx_us == 0 || now - cmd.last_rx_us > CMD_TIMEOUT_MS * 1000LL;
        bool tmc_all_ok = tmc_ok[0] && tmc_ok[1];

        // LED: red = driver down, green blip = new valid packet
        if (cmd.last_rx_us != last_frame_us) {
            last_frame_us = cmd.last_rx_us;
            green_until = now + LED_FLICKER_MS * 1000LL;
        }
        led_set(!tmc_all_ok, now < green_until, false);

        if (stale != timed_out) {
            if (stale) ESP_LOGW(TAG, "command timeout, stopping");
            else       ESP_LOGI(TAG, "command link up");
        }
        timed_out = stale;

        if (tmc_all_ok != tmc_was_ok) {
            if (tmc_all_ok) ESP_LOGI(TAG, "TMC2209s ready");
            else            ESP_LOGW(TAG, "TMC2209 down, holding stopped");
        }
        tmc_was_ok = tmc_all_ok;

        if (!stale && tmc_all_ok) {
            if (!drivers_on) {
                gpio_set_level(TMC_EN_SHARED, 0);
                drivers_on = true;
                ESP_LOGI(TAG, "drivers enabled");
            }
            diff_drive_set(cmd.v, cmd.w);
        } else {
            diff_drive_set(0.0f, 0.0f);

            // Let the ramp bring both wheels to a stop, then cut the drivers
            if (drivers_on) {
                float l, r;
                ramp_get_current(&l, &r);
                if (fabsf(l) < STEPPER_MIN_RATE && fabsf(r) < STEPPER_MIN_RATE) {
                    gpio_set_level(TMC_EN_SHARED, 1);
                    drivers_on = false;
                    ESP_LOGI(TAG, "drivers disabled");
                }
            }
        }
    }
}
