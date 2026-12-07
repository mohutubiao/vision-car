#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>

#include "../config.h"

namespace {
constexpr char kTag[] = "OledStress";
constexpr uint32_t kSpeedHz = 100000;
constexpr int64_t kDurationUs = 30LL * 60 * 1000000;
constexpr int64_t kReportUs = 5LL * 1000000;
constexpr gpio_num_t kMotorPins[] = {MOTOR_LF_GPIO, MOTOR_LB_GPIO, MOTOR_RF_GPIO,
                                    MOTOR_RB_GPIO};
constexpr const char* kPatterns[] = {"checker", "columns", "rows", "noise", "white", "black"};
static_assert(DISPLAY_WIDTH == 128 && DISPLAY_HEIGHT == 64);

struct Counters {
    uint32_t attempted = 0;
    uint32_t successful = 0;
    int64_t transfer_us = 0;
    int64_t max_transfer_us = 0;
};

void Report(const char* state, const Counters& counters, int64_t started_us) {
    const int64_t elapsed_ms = (esp_timer_get_time() - started_us) / 1000;
    // The configured nano printf cannot print 64-bit values; these bounded totals fit 32 bits.
    ESP_LOGI(kTag,
             "%s elapsed_ms=%lu attempted=%lu ok=%lu failed=%lu bytes=%lu "
             "avg_us=%lu max_us=%lu heap=%lu min_heap=%lu SDA=%d SCL=%d",
             state, static_cast<unsigned long>(elapsed_ms),
             static_cast<unsigned long>(counters.attempted),
             static_cast<unsigned long>(counters.successful),
             static_cast<unsigned long>(counters.attempted - counters.successful),
             static_cast<unsigned long>(counters.successful) * 1024UL,
             static_cast<unsigned long>(counters.attempted
                                            ? counters.transfer_us / counters.attempted
                                            : 0),
             static_cast<unsigned long>(counters.max_transfer_us),
             static_cast<unsigned long>(esp_get_free_heap_size()),
             static_cast<unsigned long>(esp_get_minimum_free_heap_size()),
             gpio_get_level(DISPLAY_SDA_PIN), gpio_get_level(DISPLAY_SCL_PIN));
}

[[noreturn]] void Hold(const char* state, const Counters& counters, int64_t started_us) {
    // No more application traffic; IDF may already have cleared the bus on timeout.
    vTaskDelay(pdMS_TO_TICKS(20));
    for (;;) {
        Report(state, counters, started_us);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void Check(esp_err_t err, const char* stage, const Counters& counters, int64_t started_us) {
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "LATCHED stage=%s error=%s; no application retry/reinit/reset", stage,
                 esp_err_to_name(err));
        Hold("INIT_FAILED", counters, started_us);
    }
}

void Render(uint8_t* frame, uint32_t sequence, unsigned pattern) {
    uint32_t noise = sequence + 1;
    // SSD1306 page format: each byte is eight vertical pixels, not eight columns.
    for (int page = 0; page < DISPLAY_HEIGHT / 8; ++page) {
        for (int x = 0; x < DISPLAY_WIDTH; ++x) {
            uint8_t value = 0;
            switch (pattern) {
                case 0:
                    value = ((x / 8 + page + sequence) & 1) ? 0xAA : 0x55;
                    break;
                case 1:
                    value = ((x + sequence) & 8) ? 0xFF : 0;
                    break;
                case 2:
                    value = static_cast<uint8_t>(0x0101U << (sequence & 7));
                    break;
                case 3:
                    noise ^= noise << 13;
                    noise ^= noise >> 17;
                    noise ^= noise << 5;
                    value = static_cast<uint8_t>(noise);
                    break;
                case 4:
                    value = 0xFF;
                    break;
                case 5:
                    value = 0;
                    break;
            }
            frame[page * DISPLAY_WIDTH + x] = value;
        }
    }
    // A moving marker and a binary frame number remain visible even on solid patterns.
    for (int x = 0; x < DISPLAY_WIDTH; ++x) {
        frame[x] = ((sequence >> (x / 4)) & 1) ? 0x7E : 0x18;
    }
    frame[sequence % DISPLAY_WIDTH] = 0xFF;
}
}  // namespace

extern "C" void app_main(void) {
    // Never construct Board/Application: neither normal rendering nor motion may start.
    for (gpio_num_t pin : kMotorPins) {
        ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    }
    gpio_config_t motors = {};
    for (gpio_num_t pin : kMotorPins) {
        motors.pin_bit_mask |= 1ULL << pin;
    }
    motors.mode = GPIO_MODE_OUTPUT;
    motors.pull_down_en = GPIO_PULLDOWN_ENABLE;
    motors.pull_up_en = GPIO_PULLUP_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&motors));

    const int64_t boot_us = esp_timer_get_time();
    Counters counters;
    ESP_LOGW(kTag, "ISOLATED OLED STRESS: 30 minutes, I2C1 SDA=%d SCL=%d 0x3C %luHz",
             static_cast<int>(DISPLAY_SDA_PIN), static_cast<int>(DISPLAY_SCL_PIN),
             static_cast<unsigned long>(kSpeedHz));
    ESP_LOGW(kTag, "Motor outputs LOW; no WiFi/audio/camera/NVS writes; brownout unchanged");
    ESP_LOGW(kTag, "GPIO logs are digital levels, NOT voltages; no pixel readback/visual proof");
    ESP_LOGW(kTag, "IDF may clear the bus on timeout; GPIO samples are post-driver-return");

    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = I2C_NUM_1;
    bus_config.sda_io_num = DISPLAY_SDA_PIN;
    bus_config.scl_io_num = DISPLAY_SCL_PIN;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus = nullptr;
    Check(i2c_new_master_bus(&bus_config, &bus), "bus", counters, boot_us);

    esp_lcd_panel_io_i2c_config_t io_config = {};
    io_config.dev_addr = 0x3C;
    io_config.scl_speed_hz = kSpeedHz;
    io_config.control_phase_bytes = 1;
    io_config.dc_bit_offset = 6;
    io_config.lcd_cmd_bits = 8;
    io_config.lcd_param_bits = 8;
    esp_lcd_panel_io_handle_t io = nullptr;
    Check(esp_lcd_new_panel_io_i2c(bus, &io_config, &io), "panel_io", counters, boot_us);

    esp_lcd_panel_ssd1306_config_t ssd1306 = {};
    ssd1306.height = DISPLAY_HEIGHT;
    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = GPIO_NUM_NC;
    panel_config.bits_per_pixel = 1;
    panel_config.vendor_config = &ssd1306;
    esp_lcd_panel_handle_t panel = nullptr;
    Check(esp_lcd_new_panel_ssd1306(io, &panel_config, &panel), "panel", counters, boot_us);
    Check(esp_lcd_panel_reset(panel), "reset", counters, boot_us);
    Check(esp_lcd_panel_init(panel), "init", counters, boot_us);
    Check(esp_lcd_panel_invert_color(panel, false), "invert", counters, boot_us);
    Check(esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y), "mirror",
          counters, boot_us);
    Check(esp_lcd_panel_disp_on_off(panel, true), "display_on", counters, boot_us);

    alignas(4) static uint8_t frame[DISPLAY_WIDTH * DISPLAY_HEIGHT / 8];
    const int64_t started_us = esp_timer_get_time();
    int64_t report_us = started_us;
    unsigned previous_pattern = 6;
    while (esp_timer_get_time() - started_us < kDurationUs) {
        const unsigned pattern = ((esp_timer_get_time() - started_us) / kReportUs) % 6;
        if (pattern != previous_pattern) {
            ESP_LOGI(kTag, "pattern=%s", kPatterns[pattern]);
            previous_pattern = pattern;
        }
        Render(frame, counters.attempted, pattern);
        ++counters.attempted;
        const int64_t before_us = esp_timer_get_time();
        const esp_err_t err = esp_lcd_panel_draw_bitmap(panel, 0, 0, DISPLAY_WIDTH,
                                                       DISPLAY_HEIGHT, frame);
        const int64_t elapsed_us = esp_timer_get_time() - before_us;
        counters.transfer_us += elapsed_us;
        if (elapsed_us > counters.max_transfer_us) {
            counters.max_transfer_us = elapsed_us;
        }
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "LATCHED frame=%lu pattern=%s error=%s transfer_us=%lu; "
                          "stopping OLED traffic without application retry/reinit/reset",
                     static_cast<unsigned long>(counters.attempted), kPatterns[pattern],
                     esp_err_to_name(err), static_cast<unsigned long>(elapsed_us));
            Hold("TRANSFER_FAILED", counters, started_us);
        }
        ++counters.successful;
        if (esp_timer_get_time() - report_us >= kReportUs) {
            Report("RUNNING", counters, started_us);
            report_us = esp_timer_get_time();
        }
        // Saturate the existing 100kHz bus, but always let idle/watchdog tasks run.
        vTaskDelay(1);
    }
    ESP_LOGW(kTag, "30-minute transmission test complete; visually verify the OLED separately");
    Hold("COMPLETE_BUS_ONLY", counters, started_us);
}
