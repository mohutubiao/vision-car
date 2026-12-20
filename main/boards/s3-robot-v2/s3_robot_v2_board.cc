#include "wifi_board.h"
#include "smart_wifi.h"
#include "codecs/es8388_audio_codec.h"
#include "display/car_oled_display.h"   // C3 小车移植版：RoboEyes 表情 + 待机时钟（framebuffer 自绘）
#include "application.h"
#include "button.h"
#include "conversation_key_filter.h"
#include "config.h"
#include "mcp_server.h"
#include "esp32_camera.h"
#include "motor_controller.h"   // C3 小车移植版：差速混控+软启动+多段动作序列
#include "green_follow.h"
#include "distance_guard.h"     // C3 小车移植版：VL53L0X 防撞保护（挂屏幕总线 0x29）
#include "web_server/web_server.h"   // 网页配置桥接（MotorActionConfig）
#include "settings.h"           // NVS：接线修正/动作时长/速度上限断电保持

#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_ssd1306.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_random.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <led_strip.h>
#include <atomic>
#include <cmath>  // fabsf（音量键电压比对）
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <string_view>
#include <utility>
#include "driver/gpio.h"
#include "font/fmt_txt/lv_font_fmt_txt.h"

#include <wifi_manager.h>
#include <esp_ota_ops.h>
#include <functional>
#include "robot_release.h"
bool CheckRobotRelease(robot_release::Candidate& candidate);
const esp_partition_t* StageRobotRelease(const robot_release::Candidate&, const std::atomic<bool>&,
                                         const std::function<void(int)>& progress);

#define TAG "S3RobotV2Board"

extern const uint8_t power_link_start[] asm("_binary_power_link_ogg_start");
extern const uint8_t power_link_end[] asm("_binary_power_link_ogg_end");
extern const char explore_ogg_start[] asm("_binary_explore_ogg_start");
extern const char explore_ogg_end[] asm("_binary_explore_ogg_end");

static constexpr uint32_t kOledI2cSpeedHz = 100 * 1000;
// Conservative policy from the existing single-cell curve; validate under actual load.
static constexpr int kBatteryStartMv = 3500;
static constexpr int kBatteryRecoverMv = 3700;
static constexpr int kBatteryShutdownMv = 3300;
static constexpr gpio_num_t kMotorPins[] = {
    MOTOR_LF_GPIO, MOTOR_LB_GPIO, MOTOR_RF_GPIO, MOTOR_RB_GPIO};
RTC_DATA_ATTR static bool battery_recovery_latched = false;
// Confirmed GY530/VL53L0X shares OLED I2C1 (SDA47/SCL48), powered at 3.3 V.
static constexpr bool kStartDistanceGuard = true;
static_assert(MANUAL_RGB_LAMP_GPIO == GPIO_NUM_39 && MANUAL_RGB_LAMP_GPIO != MOTOR_LF_GPIO &&
              MANUAL_RGB_LAMP_GPIO != MOTOR_LB_GPIO && MANUAL_RGB_LAMP_GPIO != MOTOR_RF_GPIO &&
              MANUAL_RGB_LAMP_GPIO != MOTOR_RB_GPIO, "RGB must not claim a motor pin");
static_assert(DISPLAY_SDA_PIN != DISPLAY_SCL_PIN, "OLED pins must be distinct");
static_assert(DISPLAY_SDA_PIN != MOTOR_LF_GPIO && DISPLAY_SDA_PIN != MOTOR_LB_GPIO &&
                  DISPLAY_SDA_PIN != MOTOR_RF_GPIO && DISPLAY_SDA_PIN != MOTOR_RB_GPIO &&
                  DISPLAY_SCL_PIN != MOTOR_LF_GPIO && DISPLAY_SCL_PIN != MOTOR_LB_GPIO &&
                  DISPLAY_SCL_PIN != MOTOR_RF_GPIO && DISPLAY_SCL_PIN != MOTOR_RB_GPIO,
              "OLED and motor pins must not overlap");

static int EstimateBatteryPercent(int mv) {
    // Approximate resting-voltage curve; charging and load affect the estimate.
    static constexpr int volts[] = {3300, 3500, 3600, 3700, 3750, 3800,
                                    3850, 3900, 4000, 4100, 4200};
    static constexpr int levels[] = {0, 5, 10, 20, 30, 40, 50, 60, 75, 90, 100};
    int pct = 0;
    for (int i = 1; i < 11; ++i) {
        if (mv >= volts[i]) {
            pct = levels[i];
        } else if (mv > volts[i - 1]) {
            pct = levels[i - 1] +
                  (mv - volts[i - 1]) * (levels[i] - levels[i - 1]) / (volts[i] - volts[i - 1]);
            break;
        } else {
            break;
        }
    }
    return pct;
}

extern const lv_font_t font_noto_sans_basic_14_1;

// Constructor gate only: synchronous I2C, no display object, task or timer.
class BatteryWaitPage {
public:
    ~BatteryWaitPage() { Close(); }

    esp_err_t Close(i2c_master_bus_handle_t bus = nullptr) {
        esp_err_t err = ESP_OK;
        // A previous failed off attempt may have already released its handles.
        if (!io_ && bus)
            err = CreateIo(bus);
        if (io_) {
            err = esp_lcd_panel_io_tx_param(io_, 0xAE, nullptr, 0);
            if (err != ESP_OK)
                ESP_LOGW(TAG, "battery page off failed: %s", esp_err_to_name(err));
        }
        if (panel_)
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_del(panel_));
        if (io_)
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_del(io_));
        panel_ = nullptr;
        io_ = nullptr;
        visible_ = false;
        return err;
    }

    bool Ready() const { return panel_ != nullptr; }

    esp_err_t Initialize(i2c_master_bus_handle_t bus) {
        if (!bus)
            return ESP_ERR_INVALID_STATE;
        if (!frame_)
            frame_.reset(new (std::nothrow) uint8_t[DISPLAY_WIDTH * DISPLAY_HEIGHT / 8]);
        if (!frame_)
            return ESP_ERR_NO_MEM;
        esp_err_t err = CreateIo(bus);
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        panel_config.vendor_config = &ssd1306_config;
        if (err == ESP_OK)
            err = esp_lcd_new_panel_ssd1306(io_, &panel_config, &panel_);
        // No reset wire: panel reset is a no-op; this is command reinitialization only.
        if (err == ESP_OK)
            err = esp_lcd_panel_reset(panel_);
        if (err == ESP_OK)
            err = esp_lcd_panel_init(panel_);
        if (err == ESP_OK)
            err = esp_lcd_panel_invert_color(panel_, false);
        if (err == ESP_OK)
            err = esp_lcd_panel_mirror(panel_, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        const uint8_t contrast = 0x08;
        if (err == ESP_OK)
            err = esp_lcd_panel_io_tx_param(io_, 0x81, &contrast, 1);
        if (err != ESP_OK)
            Close();
        return err;
    }

    esp_err_t Draw(bool valid, int battery_mv) {
        memset(frame_.get(), 0, DISPLAY_WIDTH * DISPLAY_HEIGHT / 8);
        Text(0, 0, valid ? U"USB已连接" : U"USB --");
        char line[32];
        if (valid) {
            snprintf(line, sizeof(line), "~%d%%", EstimateBatteryPercent(battery_mv));
            Text(0, 16, U"电量");
            Ascii(32, 16, line);
            snprintf(line, sizeof(line), "%d.%03d V", battery_mv / 1000, battery_mv % 1000);
            Ascii(0, 32, line);
        } else {
            Text(0, 16, U"电量 --");
            Ascii(0, 32, "-- V");
        }
        Text(0, 48, valid && battery_mv < kBatteryStartMv ? U"低电量 等待充电" : U"等待电源");
        esp_err_t err =
            esp_lcd_panel_draw_bitmap(panel_, 0, 0, DISPLAY_WIDTH, DISPLAY_HEIGHT, frame_.get());
        // Reveal only a complete frame. The I2C backend is synchronous (500ms timeout).
        if (err == ESP_OK && !visible_) {
            err = esp_lcd_panel_disp_on_off(panel_, true);
            visible_ = err == ESP_OK;
        }
        return err;
    }

private:
    esp_lcd_panel_io_handle_t io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    std::unique_ptr<uint8_t[]> frame_;
    bool visible_ = false;

    esp_err_t CreateIo(i2c_master_bus_handle_t bus) {
        esp_lcd_panel_io_i2c_config_t io_config = {};
        io_config.dev_addr = 0x3C;
        io_config.scl_speed_hz = kOledI2cSpeedHz;
        io_config.control_phase_bytes = 1;
        io_config.dc_bit_offset = 6;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        return esp_lcd_new_panel_io_i2c(bus, &io_config, &io_);
    }

    int Glyph(int x, int y, uint32_t codepoint) {
        lv_font_glyph_dsc_t glyph = {};
        // Descriptor lookup needs no LVGL draw buffers; never call its bitmap conversion API.
        if (!lv_font_get_glyph_dsc_fmt_txt(&font_noto_sans_basic_14_1, &glyph, codepoint, 0))
            return 8;
        const auto* font = static_cast<const lv_font_fmt_txt_dsc_t*>(font_noto_sans_basic_14_1.dsc);
        if (font->bpp != 1 || font->bitmap_format != 0 || font->stride != 0)
            return glyph.adv_w;
        const uint8_t* bitmap = font->glyph_bitmap + font->glyph_dsc[glyph.gid.index].bitmap_index;
        const int top = y + font_noto_sans_basic_14_1.line_height -
                        font_noto_sans_basic_14_1.base_line - glyph.box_h - glyph.ofs_y;
        for (int row = 0; row < glyph.box_h; ++row) {
            for (int col = 0; col < glyph.box_w; ++col) {
                const int bit = row * glyph.box_w + col;
                const int px = x + glyph.ofs_x + col, py = top + row;
                if (px >= 0 && px < DISPLAY_WIDTH && py >= 0 && py < DISPLAY_HEIGHT &&
                    (bitmap[bit / 8] & (0x80 >> (bit % 8)))) {
                    frame_[(py / 8) * DISPLAY_WIDTH + px] |= 1U << (py % 8);
                }
            }
        }
        return glyph.adv_w;
    }

    void Text(int x, int y, const char32_t* text) {
        while (*text && x < DISPLAY_WIDTH)
            x += Glyph(x, y, *text++);
    }

    void Ascii(int x, int y, const char* text) {
        while (*text && x < DISPLAY_WIDTH)
            x += Glyph(x, y, static_cast<uint8_t>(*text++));
    }
};

// 动作联动函数（定义在文件末尾，InitializeTools 会调用）
extern "C" void HandleMotorActionForEmotion(const char* emotion);
extern "C" void HandleMotorActionForDanceFor(uint8_t speed, uint32_t duration_ms);
// 忙窗口：外部指令执行期间让服务端下发的「表情装饰动作」让位（C3 同款）
extern "C" void MarkMotorBusyForApp(uint32_t duration_ms);
extern "C" void StopBoardGreenFollow();
extern "C" const char* GetBoardGreenFollowState();
static void ReconcileGreenFollow();
static void RestoreMotorConfig(Motor2WD* motor);   // NVS 配置恢复（文件末尾定义，构造函数调用）
namespace {
extern std::atomic<bool> green_follow_start_pending;
extern std::atomic<bool> green_follow_start_accepted;
extern std::atomic<bool> green_follow_requested_observe;
extern std::atomic<uint32_t> green_follow_request_generation;
extern std::mutex green_follow_request_mutex;
bool GreenFollowSafetyCheck();
bool PrepareAndStartGreenFollow(uint32_t duration_ms, bool observe_only,
                                uint32_t expected_generation = 0);
}

class ManualRgbLamp {
public:
    enum Mode { Steady, Breathe, Rainbow, Candle, Rhythm };
    static constexpr const char* modes[] = {"steady", "breathe", "rainbow", "candle", "rhythm"};
    struct Command {
        Mode mode = Steady;
        int speed = 50;
        bool on = false;
        int red = 255;
        int green = 255;
        int blue = 255;
        int brightness = 20;
        uint64_t generation = 0;
    };

    struct State {
        Command desired;
        bool available = false;
        bool pending = false;
        bool low = false;
        bool asleep = false;
        int level = 0;
        const char* error = "light not initialized";
    };

    static ManualRgbLamp& Instance() {
        static ManualRgbLamp lamp;
        return lamp;
    }

    // Called once after motor setup, before web/MCP commands can arrive.
    void Initialize() {
        mutex_ = xSemaphoreCreateMutex();
        if (!mutex_) {
            FailInitialize("light mutex allocation failed", ESP_ERR_NO_MEM);
            return;
        }
        queue_ = xQueueCreate(1, sizeof(Command));
        if (!queue_) {
            FailInitialize("light queue allocation failed", ESP_ERR_NO_MEM);
            return;
        }

        // GPIO39: one hardware-verified WS2812 in GRB order.
        led_strip_config_t strip_config = {};
        strip_config.strip_gpio_num = MANUAL_RGB_LAMP_GPIO;
        strip_config.max_leds = 1;
        strip_config.led_model = LED_MODEL_WS2812;
        strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
        led_strip_rmt_config_t rmt_config = {};
        rmt_config.clk_src = RMT_CLK_SRC_DEFAULT;
        rmt_config.resolution_hz = 20 * 1000 * 1000;
        esp_err_t err = led_strip_new_rmt_device(&strip_config, &rmt_config, &strip_);
        if (err != ESP_OK) {
            FailInitialize("light RMT initialization failed", err);
            return;
        }

        Command initial = state_.desired;
        initial.generation = 1;
        xQueueOverwrite(queue_, &initial);
        state_.desired = initial;
        state_.available = true;
        state_.pending = true;
        state_.error = "";
        // The initial off frame also belongs to the worker: refresh can wait indefinitely.
        if (xTaskCreate(WorkerEntry, "manual_light", 3072, this, tskIDLE_PRIORITY + 1, nullptr) !=
            pdPASS) {
            FailInitialize("light worker allocation failed", ESP_ERR_NO_MEM);
            return;
        }
        ESP_LOGI(TAG, "manual RGB light ready on GPIO%d (one pixel, default off)",
                 MANUAL_RGB_LAMP_GPIO);
    }

    bool Set(bool on, int red, int green, int blue, int brightness, State* accepted = nullptr,
             const char* mode = nullptr, int speed = -1) {
        int index = 0;
        if (mode) {
            while (index <= Rhythm && strcmp(mode, modes[index]) != 0)
                ++index;
            if (index > Rhythm)
                return false;
        }
        if (speed < -1 || speed > 100)
            return false;
        if (red < -1 || red > 255 || green < -1 || green > 255 || blue < -1 || blue > 255 ||
            brightness < -1 || brightness > 100 || !mutex_) {
            return false;
        }
        xSemaphoreTake(mutex_, portMAX_DELAY);
        if (!state_.available || (on && state_.low)) {
            xSemaphoreGive(mutex_);
            return false;
        }
        Command next = state_.desired;
        next.on = on;
        if (mode)
            next.mode = static_cast<Mode>(index);
        if (speed >= 0)
            next.speed = speed;
        if (on) {
            state_.asleep = false;
            last_command_ms_.store(esp_timer_get_time() / 1000);
        }
        if (red != -1)
            next.red = red;
        if (green != -1)
            next.green = green;
        if (blue != -1)
            next.blue = blue;
        if (brightness != -1)
            next.brightness = brightness;
        ++next.generation;
        // Serialize overwrite with desired-state updates so concurrent callers cannot reorder them.
        xQueueOverwrite(queue_, &next);
        state_.desired = next;
        state_.pending = true;
        if (accepted)
            *accepted = state_;
        xSemaphoreGive(mutex_);
        return true;
    }

    void Playback(const std::vector<int16_t>& pcm) {
        if (!listening_.load(std::memory_order_relaxed) || pcm.empty())
            return;
        unsigned sum = 0, count = 0;
        for (size_t i = 0; i < pcm.size(); i += (pcm.size() + 127) / 128) {
            sum += std::abs(int(pcm[i]));
            ++count;
        }
        unsigned mean = sum / count;
        pcm_level_.store(mean <= 32 ? 0 : 255 * (mean - 32) / (mean + 960));
    }

    bool RecentlyUsed(int64_t now_ms) const {
        return uint32_t(now_ms) - last_command_ms_.load() < 180000;
    }

    void Suspend(bool battery, bool active) {
        if (!mutex_)
            return;
        xSemaphoreTake(mutex_, portMAX_DELAY);
        bool& flag = battery ? state_.low : state_.asleep;
        if (flag != active) {
            flag = active;
            if (active) {
                state_.desired.on = false;
                ++state_.desired.generation;
                state_.pending = true;
                xQueueOverwrite(queue_, &state_.desired);
            }
        }
        xSemaphoreGive(mutex_);
    }

    bool Dark() {
        if (!mutex_)
            return true;
        xSemaphoreTake(mutex_, portMAX_DELAY);
        bool dark = !state_.pending && !state_.desired.on && !state_.error[0];
        xSemaphoreGive(mutex_);
        return dark;
    }

    cJSON* GetState() {
        State snapshot;
        if (mutex_) {
            xSemaphoreTake(mutex_, portMAX_DELAY);
            snapshot = state_;
            xSemaphoreGive(mutex_);
        } else {
            // Initialization failure is immutable after board startup.
            snapshot = state_;
        }
        return StateJson(snapshot);
    }

    static cJSON* StateJson(const State& state) {
        cJSON* json = cJSON_CreateObject();
        if (!json)
            return nullptr;
        if (!cJSON_AddItemToObject(json, "modes", cJSON_CreateStringArray(modes, 5)) ||
            !cJSON_AddStringToObject(json, "mode", modes[state.desired.mode]) ||
            !cJSON_AddNumberToObject(json, "speed", state.desired.speed) ||
            !cJSON_AddNumberToObject(json, "level", state.level) ||
            !cJSON_AddBoolToObject(json, "low", state.low) ||
            !cJSON_AddBoolToObject(json, "asleep", state.asleep) ||
            !cJSON_AddBoolToObject(json, "available", state.available) ||
            !cJSON_AddBoolToObject(json, "on", state.desired.on) ||
            !cJSON_AddNumberToObject(json, "red", state.desired.red) ||
            !cJSON_AddNumberToObject(json, "green", state.desired.green) ||
            !cJSON_AddNumberToObject(json, "blue", state.desired.blue) ||
            !cJSON_AddNumberToObject(json, "brightness", state.desired.brightness) ||
            !cJSON_AddBoolToObject(json, "pending", state.pending) ||
            !cJSON_AddStringToObject(json, "error", state.error)) {
            cJSON_Delete(json);
            return nullptr;
        }
        return json;
    }

private:
    SemaphoreHandle_t mutex_ = nullptr;
    QueueHandle_t queue_ = nullptr;
    led_strip_handle_t strip_ = nullptr;
    State state_;
    std::atomic<bool> listening_{false};
    std::atomic<unsigned> pcm_level_{0};
    std::atomic<uint32_t> last_command_ms_{0};

    void FailInitialize(const char* reason, esp_err_t err) {
        ESP_LOGW(TAG, "manual RGB light unavailable: %s (%s)", reason, esp_err_to_name(err));
        if (strip_) {
            esp_err_t cleanup_err = led_strip_del(strip_);
            if (cleanup_err != ESP_OK) {
                ESP_LOGW(TAG, "manual RGB light cleanup failed: %s", esp_err_to_name(cleanup_err));
            }
            strip_ = nullptr;
        }
        if (queue_) {
            vQueueDelete(queue_);
            queue_ = nullptr;
        }
        if (mutex_) {
            vSemaphoreDelete(mutex_);
            mutex_ = nullptr;
        }
        state_ = State{};
        state_.error = reason;
    }

    static void WorkerEntry(void* arg) { static_cast<ManualRgbLamp*>(arg)->WorkerLoop(); }

    void WorkerLoop() {
        Command command;
        TickType_t wait = portMAX_DELAY;
        int phase = 0, level = 0, target = 0, hold = 0;
        int last = -1;
        for (;;) {
            Command next;
            if (xQueueReceive(queue_, &next, wait) == pdPASS) {
                if (!command.on || command.mode != next.mode || !next.on) {
                    phase = level = target = hold = 0;
                    pcm_level_.store(0);
                }
                command = next;
                listening_.store(command.on && command.mode == Rhythm && command.brightness > 0);
            }
            bool animate = command.on && command.brightness && command.mode != Steady;
            wait = animate ? pdMS_TO_TICKS(40) : portMAX_DELAY;
            int r = command.red, g = command.green, b = command.blue;
            if (!command.on || !command.brightness) {
                level = 0;
            } else if (command.mode == Rhythm) {
                int sample = pcm_level_.exchange(0);
                if (sample > 0) {
                    target = sample;
                    hold = 2;
                } else if (--hold <= 0) {
                    target = hold = 0;
                }
                level = target >= level ? target
                                        : level - 1 - (level - target) * (20 + command.speed) / 256;
            } else if (command.mode == Candle) {
                if (--hold <= 0) {
                    target = 115 + esp_random() % 141;
                    hold = 1 + (100 - command.speed) / 20;
                }
                level += (target - level) / 2;
                g = g * (55 + level / 4) / 255;
                b /= 16;
            } else if (command.mode == Rainbow) {
                int x = phase % 256;
                const int wheel[] = {255, 255 - x, 0, 0, x, 255};
                int sector = phase / 256;
                r = wheel[sector];
                g = wheel[(sector + 4) % 6];
                b = wheel[(sector + 2) % 6];
                level = 255;
            } else if (command.mode == Breathe) {
                level = int(127.5f - 127.5f * cosf(phase * (6.2831853f / 1536)));
            } else {
                level = 255;
            }
            phase = (phase + 5 + command.speed / 3) % 1536;
            const int scale = level * command.brightness;
            r = r * scale / 25500;
            g = g * scale / 25500;
            b = b * scale / 25500;
            int pixel = (r << 16) | (g << 8) | b;
            esp_err_t err = ESP_OK;
            if (pixel != last) {
                err = led_strip_set_pixel(strip_, 0, r, g, b);
                if (err == ESP_OK)
                    err = led_strip_refresh(strip_);
                last = err == ESP_OK ? pixel : -1;
                if (err != ESP_OK)
                    wait = pdMS_TO_TICKS(500);
            }
            xSemaphoreTake(mutex_, portMAX_DELAY);
            if (state_.desired.generation == command.generation) {
                state_.error = err == ESP_OK ? "" : esp_err_to_name(err);
                state_.level = err == ESP_OK ? scale / 255 : 0;
                state_.pending = false;
            }
            xSemaphoreGive(mutex_);
        }
    }
};

class RobotPlaybackCodec final : public Es8388AudioCodec {
public:
    using Es8388AudioCodec::Es8388AudioCodec;
    void OutputData(std::vector<int16_t>& pcm) override {
        if (output_enabled() && output_volume() > 0)
            ManualRgbLamp::Instance().Playback(pcm);
        Es8388AudioCodec::OutputData(pcm);
    }
};

extern "C" bool SetBoardLightAnimation(bool on, int red, int green, int blue, int brightness,
                                       const char* mode, int speed) {
    return ManualRgbLamp::Instance().Set(on, red, green, blue, brightness, nullptr, mode, speed);
}

extern "C" cJSON* GetBoardLightState() { return ManualRgbLamp::Instance().GetState(); }

extern "C" bool SetBoardLight(bool on, int red, int green, int blue, int brightness) {
    return ManualRgbLamp::Instance().Set(on, red, green, blue, brightness);
}

// ═══ 探索模式（C3 小车同款）：随机溜达 + 遇障/临边自动绕开 ═══════════════
//   语音："探索两分钟" → MCP self.car.explore action=start duration_s=120
//   平时以 speed_pct 持续前进 + 偶尔小幅偏向；测距进入 obstacle/fall 时
//   立刻改为原地转（跌落先短退 250ms 脱困），0.3~0.8s 换一次方向。
//   ⚠️ 前进本身仍被 DistanceGuard 的前向钩子拦（这里只是"主动绕开"，不是绕过保护）。
class ExploreRunner {
public:
    static ExploreRunner& Instance() {
        static ExploreRunner runner;
        return runner;
    }

    // true = 已在执行（含延长已有任务）；false = 任务创建失败
    bool Start(Motor2WD* motor, uint32_t duration_ms, int speed_pct) {
        if (motor == nullptr) return false;
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        motor_ = motor;
        if (speed_pct < 20) speed_pct = 20;
        if (speed_pct > 100) speed_pct = 100;
        speed_pct_ = speed_pct;
        int64_t now = esp_timer_get_time() / 1000;
        start_ms_ = now;
        end_ms_ = now + (int64_t)duration_ms;
        if (running_) {
            // Stop brakes immediately, but the worker may still be exiting.
            // Cancel its pending stop when reusing that worker for a new start.
            stop_req_ = false;
            StartMusic();
            ESP_LOGI(TAG, "explore: 已延长到 %u 秒", (unsigned)(duration_ms / 1000));
            return true;
        }
        stop_req_ = false;
        running_ = true;
        // 栈 4096：Loop 里会走 Drive → ApplyTarget → ledc_*，调用链不浅
        if (xTaskCreate(Entry, "explore", 4096, this, 5, &task_) != pdPASS) {
            running_ = false;
            ESP_LOGE(TAG, "explore: task create failed");
            return false;
        }
        StartMusic();
        ESP_LOGI(TAG, "explore: 开始 %u 秒, 速度 %d%%", (unsigned)(duration_ms / 1000), speed_pct);
        return true;
    }

    void Stop(bool update_music = true) {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (!running_ || stop_req_) return;
        stop_req_ = true;
        if (motor_ != nullptr) motor_->ApplyStop();
        if (update_music) Application::GetInstance().SetExplorationMusic({});
        ESP_LOGI(TAG, "explore: 收到停止请求");
    }

    bool running() const { return running_; }

    std::string StatusJson() const {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        char buf[160];
        int64_t now = esp_timer_get_time() / 1000;
        long left = (running_ && (int64_t)end_ms_ > now) ? (long)(((int64_t)end_ms_ - now) / 1000) : 0;
        snprintf(buf, sizeof(buf), "{\"running\":%s,\"left_s\":%ld,\"speed_percent\":%d}",
                 running_ ? "true" : "false", left, (int)speed_pct_);
        return std::string(buf);
    }

private:
    static void StartMusic() {
        Application::GetInstance().SetExplorationMusic(
            std::string_view(explore_ogg_start, explore_ogg_end - explore_ogg_start));
    }

    static void Entry(void* arg) {
        static_cast<ExploreRunner*>(arg)->Loop();
        vTaskDelete(nullptr);
    }

    void Loop() {
        auto& guard = DistanceGuard::Instance();
        int turn_dir = 0;
        int64_t turn_until = 0;
        int64_t last_random_turn = 0;
        bool was_danger = false;
        int speed_jitter = 0;
        int64_t next_jitter_ms = 0;
        int steer_current = 0;
        int64_t steer_until = 0;

        for (;;) {
            while (true) {
                std::unique_lock<std::mutex> lock(lifecycle_mutex_);
                int64_t now = esp_timer_get_time() / 1000;
                if (stop_req_ || now >= end_ms_) break;

                if (guard.danger()) {
                    if (!was_danger) {
                        was_danger = true;
                        turn_dir = (esp_random() & 1) ? 100 : -100;
                        turn_until = now + 300 + (int)(esp_random() % 500);
                        if (guard.state() == DistanceGuard::kFall) {
                            // 临边：先短退脱困（后退不受前进拦截），再原地转
                            int back = speed_pct_ * 3 / 5;
                            if (back < 50) back = 50;
                            motor_->Drive(0, -back);
                            lock.unlock();
                            vTaskDelay(pdMS_TO_TICKS(250));
                            lock.lock();
                            if (stop_req_ || esp_timer_get_time() / 1000 >= end_ms_) break;   // 这 250ms 里用户可能按了停车
                            now = esp_timer_get_time() / 1000;
                        }
                    }
                    if (stop_req_) break;
                    if (now >= turn_until) {
                        // 重新掷方向 + 时长：简单取反会在左右之间反复摆、卡角落
                        turn_dir = (esp_random() & 1) ? 100 : -100;
                        turn_until = now + 300 + (int)(esp_random() % 500);
                    }
                    // 转弯舵量保底 80：原地转要克服侧滑摩擦，占空比太低只有电流声
                    int turn_mag = speed_pct_;
                    if (turn_mag < 80) turn_mag = 80;
                    if (turn_mag > 100) turn_mag = 100;
                    int turn = (turn_dir > 0) ? turn_mag : -turn_mag;
                    motor_->Drive(turn, 0);   // 原地转：throttle=0，不受前进拦截
                } else {
                    was_danger = false;
                    // 速度抖动每 2.5~4s 换一次（每 tick 重掷会让 LEDC 每 50ms 重写）
                    if (now >= next_jitter_ms) {
                        next_jitter_ms = now + 2500 + (int)(esp_random() % 1500);
                        speed_jitter = (int)(esp_random() % 25) - 12;   // ±12%
                    }
                    int speed = speed_pct_ + speed_jitter;
                    if (speed > speed_pct_) speed = speed_pct_;
                    if (speed < 1) speed = 1;

                    // 巡航随机转向：必须保持 0.3~0.6s，否则轮子还没偏就被拉直
                    int steer = 0;
                    if (now < steer_until) {
                        steer = steer_current;
                    } else if (now - last_random_turn > 1000 && (esp_random() % 100) < 60) {
                        last_random_turn = now;
                        steer_current = (int)(esp_random() % 111) - 55;
                        steer_until = now + 300 + (int)(esp_random() % 300);
                        steer = steer_current;
                    }
                    motor_->Drive(steer, speed);   // 持续前进（靠下一条指令/停止收尾）
                }
                // 25ms = 避障反应上限，配合传感器 30Hz 已经到极限
                lock.unlock();
                vTaskDelay(pdMS_TO_TICKS(25));
            }

            // Serialize expiry with Start/Stop and their FIFO music updates. Stop has
            // already stopped the motor; do not stop a manual command that took over.
            std::lock_guard<std::mutex> lock(lifecycle_mutex_);
            int64_t now = esp_timer_get_time() / 1000;
            if (!stop_req_ && now < end_ms_) continue;
            if (!stop_req_) {
                if (motor_ != nullptr) motor_->ApplyStop();
                Application::GetInstance().SetExplorationMusic({});
            }
            task_ = nullptr;
            running_ = false;
            ESP_LOGI(TAG, "explore: 结束");
            return;
        }
    }

    mutable std::mutex lifecycle_mutex_;
    Motor2WD* motor_ = nullptr;
    TaskHandle_t task_ = nullptr;
    std::atomic<bool> running_{false};
    bool stop_req_ = false;
    // 64-bit timestamps are read and written under lifecycle_mutex_.
    int64_t start_ms_ = 0;
    int64_t end_ms_ = 0;
    int speed_pct_ = 100;   // 默认 100 = 完全交给网页速度滑条
};

// ───────────────────────────────────────────────────────────────────
//  电机控制已由 motor_controller.h 提供（C3 小车移植版）：
//  差速混控 + expo 曲线 + 软启动 ramp + 多段动作序列（异步任务）
//  GPIO 见 config.h：LF=11 LB=41 RF=40 RB=46
// ───────────────────────────────────────────────────────────────────

static std::atomic<int> decoration_speed{30};

extern "C" int GetDecorationSpeedPct() { return decoration_speed.load(); }

extern "C" bool SetDecorationSpeedPct(int pct) {
    if (pct < 30 || pct > 55 || pct % 5 != 0) return false;
    if (pct == decoration_speed.load()) return true;
    {
        Settings settings("motor", true);
        settings.SetInt("decor_speed", pct);
    }
    if (Settings("motor", false).GetInt("decor_speed", -1) != pct) return false;
    decoration_speed.store(pct);
    return true;
}

// 只有主循环推进装饰状态；持久 one-shot timer 只投递一个合并后的回调。
class SpeechMotion {
public:
    static SpeechMotion& Instance() {
        static SpeechMotion motion;
        return motion;
    }

    void Initialize(Motor2WD* motor) {
        motor_ = motor;
        const esp_timer_create_args_t args = {
            .callback = [](void* arg) { static_cast<SpeechMotion*>(arg)->RequestTick(); },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "speech_motion",
            .skip_unhandled_events = true,
        };
        esp_err_t err = esp_timer_create(&args, &timer_);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "speech motion timer create failed: %s", esp_err_to_name(err));
        }
    }

    void SetSpeaking(bool speaking) {
        if (speaking && !speaking_.load()) {
            stop_baseline_.store(motor_ ? motor_->ExplicitStopGeneration() : 0);
            session_.fetch_add(1);
        }
        speaking_.store(speaking);
        RequestTick();
    }

    void Abort() {
        speaking_.store(false);
        RequestTick();
    }

    void SetPerformance(bool active) {
        performance_.store(active);
        RequestTick();
    }

    void SetEmotion(const char* emotion) {
        if (!emotion)
            return;
        // 自动情绪只选轻摆幅度，不再调用会前进/后退的显式情感动作。
        int magnitude = 50;
        if (strcmp(emotion, "excited") == 0 || strcmp(emotion, "happy") == 0 ||
            strcmp(emotion, "surprised") == 0) {
            magnitude = 55;
        } else if (strcmp(emotion, "sad") == 0 || strcmp(emotion, "thinking") == 0 ||
                   strcmp(emotion, "sleepy") == 0) {
            magnitude = 45;
        }
        magnitude_.store(magnitude);
    }

private:
    Motor2WD* motor_ = nullptr;
    esp_timer_handle_t timer_ = nullptr;
    std::atomic<bool> queued_{false};
    std::atomic<bool> speaking_{false};
    std::atomic<bool> performance_{false};
    std::atomic<uint32_t> session_{0};
    std::atomic<uint32_t> stop_baseline_{0};
    std::atomic<int> magnitude_{50};
    uint32_t active_session_ = 0;
    uint32_t owner_ = 0;
    int64_t stop_at_us_ = 0;
    int64_t next_move_us_ = 0;
    int paired_steer_ = 0;
    uint32_t paired_ms_ = 0;
    bool return_pending_ = false;

    void RequestTick() {
        if (queued_.exchange(true))
            return;
        Application::GetInstance().Schedule([this]() {
            queued_.store(false);
            Tick();
        });
    }

    void Arm(int64_t deadline_us) {
        esp_timer_stop(timer_);
        int64_t delay = deadline_us - esp_timer_get_time();
        esp_err_t err = esp_timer_start_once(timer_, delay > 1000 ? delay : 1000);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "speech motion timer start failed: %s", esp_err_to_name(err));
            speaking_.store(false);
            // 停表失败不能留下持续转动；仍仅允许停自己的命令。
            if (owner_ && motor_->StopIfOwned(owner_))
                owner_ = 0;
            if (owner_)
                RequestTick();
        }
    }

    void Tick() {
        if (!motor_ || !timer_)
            return;
        esp_timer_stop(timer_);
        const int64_t now = esp_timer_get_time();
        const uint32_t generation = motor_->CommandGeneration();
        const uint32_t session = session_.load();
        const bool new_session = session != active_session_;
        const bool allowed = speaking_.load() && !performance_.load() &&
                             motor_->ExplicitStopGeneration() == stop_baseline_.load();
        const bool busy = GreenFollow::Instance().running() || ExploreRunner::Instance().running() || motor_->SequenceRunning() ||
                          Application::GetInstance().IsExternalMotorBusy() ||
                          DistanceGuard::Instance().danger();

        if (owner_) {
            if (!new_session && allowed && !busy && now < stop_at_us_) {
                Arm(stop_at_us_);
                return;
            }
            if (!motor_->StopIfOwned(owner_)) {
                Arm(now + 20000);
                return;
            }
            owner_ = 0;
        }
        if (new_session) {
            active_session_ = session;
            next_move_us_ = now + 250000;
            return_pending_ = false;
        }
        if (!allowed)
            return;
        if (busy || motor_->IsMoving()) {
            next_move_us_ = now + 1200000;
            Arm(next_move_us_);
            return;
        }
        if (now < next_move_us_) {
            Arm(next_move_us_);
            return;
        }

        // 每对轻摆随机选方向/幅度/时长，下一摆等幅反向，避免长期朝一侧偏转。
        int steer;
        uint32_t duration_ms;
        if (return_pending_) {
            steer = -paired_steer_;
            duration_ms = paired_ms_;
        } else {
            int magnitude = magnitude_.load() + static_cast<int>(esp_random() % 5) - 2;
            if (magnitude < 45)
                magnitude = 45;
            if (magnitude > 55)
                magnitude = 55;
            steer = (esp_random() & 1) ? magnitude : -magnitude;
            duration_ms = 140 + esp_random() % 61;
        }
        owner_ = motor_->TryDrive(steer, generation, GetDecorationSpeedPct());
        if (owner_) {
            paired_steer_ = steer;
            paired_ms_ = duration_ms;
            return_pending_ = !return_pending_;
            stop_at_us_ = now + duration_ms * 1000;
            next_move_us_ = now + (1200 + esp_random() % 1301) * 1000;
            Arm(stop_at_us_);
        } else {
            next_move_us_ = now + 1200000;
            Arm(next_move_us_);
        }
    }
};

extern "C" void OnRobotSpeechState(bool speaking) {
    SpeechMotion::Instance().SetSpeaking(speaking);
}

extern "C" void OnRobotSpeechAbort() { SpeechMotion::Instance().Abort(); }

extern "C" void OnRobotAutoEmotion(const char* emotion) {
    SpeechMotion::Instance().SetEmotion(emotion);
}

extern "C" void OnRobotPerformanceMode(bool active) {
    if (active) StopBoardGreenFollow();
    SpeechMotion::Instance().SetPerformance(active);
}

class S3RobotV2Board : public WifiBoard {
private:
    i2c_master_bus_handle_t codec_i2c_bus_  = nullptr;  // I2C0: ES8388 + GC0308 SCCB
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr; // I2C1: SSD1306
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Motor2WD* motor_ = nullptr;
    Esp32Camera* camera_ = nullptr;
    esp_timer_handle_t stop_timer_ = nullptr;
    Button* boot_button_ = nullptr;
    esp_timer_handle_t idle_power_timer_ = nullptr;
    std::atomic<bool> idle_power_check_queued_{false};
    int64_t idle_since_ms_ = -1;  // Main application task only.

    std::atomic<bool> ota_allowed_{false};
    std::atomic<bool> manifest_started_{false};
    std::atomic<bool> manifest_finished_{false};
    bool staging_release_ = false;  // Main task, including cancellation cleanup.
    std::atomic<bool> startup_disconnected_{false};
    robot_release::Candidate candidate_{};
    bool release_wait_logged_ = false;
    bool release_pending_ = false;  // Main task only; never set again after consumption.
    using ReleasePage = CarOledDisplay::ReleasePage;

    bool ReleaseSafe() {
        return WifiManager::GetInstance().IsConnected() && robot_release::BatteryReady(battery_pct_.load()) &&
               !low_battery_count_.load() && !battery_shutdown_pending_.load() &&
               !GreenFollow::Instance().running() && !ExploreRunner::Instance().running() &&
               !motor_->IsMoving() && !motor_->SequenceRunning() &&
               !Application::GetInstance().IsPerformanceMode() && Application::GetInstance().CanEnterIdlePowerSave();
    }

    void StartManifestCheck() {
#ifdef V2_LAMP_LOCAL_TEST
        manifest_finished_ = true;
        ESP_LOGI(TAG, "Local lamp test: COS disabled");
        return;
#endif
        bool latched = manifest_started_.exchange(true);
        ESP_LOGI(TAG, "COS connected latch=%d", latched);
        if (latched) return;
        auto created = xTaskCreate([](void* arg) {
            auto* self = static_cast<S3RobotV2Board*>(arg);
            robot_release::Candidate found{};
            if (CheckRobotRelease(found)) {
                Application::GetInstance().Schedule([self, found] {
                    self->candidate_ = found;
                    self->release_pending_ = true;
                    self->AdvanceRelease();
                    self->manifest_finished_ = true;
                });
            } else {
                self->manifest_finished_ = true;
            }
            vTaskDelete(nullptr);
        }, "cos_manifest", 12288, this, 2, nullptr);
        if (created != pdPASS) manifest_finished_ = true;
        ESP_LOGI(TAG, "COS manifest task created=%d", created == pdPASS);
    }

    void AdvanceRelease() {
        if (ota_allowed_ && !ReleaseSafe()) ota_allowed_ = false;
        if (!release_pending_) return;
        auto* oled = static_cast<CarOledDisplay*>(display_);
        if (startup_disconnected_) { ESP_LOGW(TAG, "COS canceled: disconnected"); release_pending_ = false; return; }
        if (!robot_release::BatteryReady(battery_pct_.load())) {
            release_pending_ = false;
            bool shown = oled && oled->SetReleasePage(ReleasePage::LowBattery);
            ESP_LOGI(TAG, "COS battery=%d low page=%d", (int)battery_pct_.load(), shown);
            return;
        }
        // Discovery runs during activation; writing waits for the normal safe idle state.
        if (!ReleaseSafe()) {
            if (!release_wait_logged_) {
                ESP_LOGI(TAG, "COS waiting: battery=%d wifi=%d low=%d shutdown=%d follow=%d explore=%d moving=%d motor_seq=%d performance=%d idle=%d", (int)battery_pct_.load(), WifiManager::GetInstance().IsConnected(), (int)low_battery_count_.load(), (int)battery_shutdown_pending_.load(), GreenFollow::Instance().running(), ExploreRunner::Instance().running(), motor_->IsMoving(), motor_->SequenceRunning(), Application::GetInstance().IsPerformanceMode(), Application::GetInstance().CanEnterIdlePowerSave());
                release_wait_logged_ = true;
            }
            return;
        }
        release_pending_ = false;
        bool shown = oled && oled->SetReleasePage(ReleasePage::Updating);
        ESP_LOGI(TAG, "COS battery=%d updating page=%d", (int)battery_pct_.load(), shown);
        if (!oled) return;
        if (shown) {
            ota_allowed_ = true;
            if (!startup_disconnected_ && xTaskCreate([](void* arg) {
                auto* self = static_cast<S3RobotV2Board*>(arg);
                auto* screen = static_cast<CarOledDisplay*>(self->display_);
                auto* part = StageRobotRelease(self->candidate_, self->ota_allowed_,
                    [screen](int percent) { screen->SetReleaseProgress(percent); });
                ESP_LOGI(TAG, "COS staging stack spare=%u", (unsigned)uxTaskGetStackHighWaterMark(nullptr));
                Application::GetInstance().Schedule([self, part] {
                    if (part && self->ota_allowed_ && self->ReleaseSafe()) {
                        auto err = esp_ota_set_boot_partition(part);
                        ESP_LOGI(TAG, "COS select slot=%s err=%s", part->label, esp_err_to_name(err));
                        if (err == ESP_OK) {
                            static_cast<CarOledDisplay*>(self->display_)->SetReleasePage(ReleasePage::Complete);
                            vTaskDelay(pdMS_TO_TICKS(500));
                            esp_restart();
                        }
                    } else ESP_LOGW(TAG, "COS select skipped staged=%d allowed=%d", part != nullptr, (int)self->ota_allowed_.load());
                    self->ota_allowed_ = false;
                    self->staging_release_ = false;
                    static_cast<CarOledDisplay*>(self->display_)->SetReleasePage(ReleasePage::None);
                });
                vTaskDelete(nullptr);
            }, "cos_release", 8192, this, 2, nullptr) == pdPASS) {
                staging_release_ = true;
                ESP_LOGI(TAG, "COS staging task created=1");
                return;
            }
            ESP_LOGW(TAG, "COS staging task created=0 disconnected=%d", (int)startup_disconnected_.load());
        }
        ota_allowed_ = false;
        oled->SetReleasePage(ReleasePage::None);
    }

    void CheckIdlePowerSave() {
        auto& app = Application::GetInstance();
        ReconcileGreenFollow();  // Expiry/takeover must also release Application's audio block.
        const bool idle = app.CanEnterIdlePowerSave() && !GreenFollow::Instance().running() &&
                          !ExploreRunner::Instance().running() && !motor_->IsMoving() && !motor_->SequenceRunning() &&
                          !battery_shutdown_pending_.load();
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (!idle)
            idle_since_ms_ = -1;
        else if (idle_since_ms_ < 0)
            idle_since_ms_ = now_ms;
        AdvanceRelease();
        smart_wifi::Tick(idle && !app.IsPerformanceMode() && !low_battery_count_.load() &&
                         manifest_finished_ && !release_pending_ && !staging_release_,
                         WifiManager::GetInstance().IsConnected());
        if (car_oled_ready_) {
            const bool save = idle && now_ms - idle_since_ms_ >= 180000 &&
                              !ManualRgbLamp::Instance().RecentlyUsed(now_ms);
            ManualRgbLamp::Instance().Suspend(false, save);
            if (!static_cast<CarOledDisplay*>(display_)->SetIdlePowerSave(save)) {
                // Critical UI or a failed panel transition must get a fresh idle interval.
                idle_since_ms_ = -1;
            }
        }
    }

    void StartIdlePowerSave() {
        esp_timer_create_args_t args = {};
        args.callback = [](void* arg) {
            auto* self = static_cast<S3RobotV2Board*>(arg);
            if (self->idle_power_check_queued_.exchange(true))
                return;
            // CanEnterSleepMode reads protocol state owned by the application task.
            Application::GetInstance().Schedule([self]() {
                self->CheckIdlePowerSave();
                self->idle_power_check_queued_.store(false);
            });
        };
        args.arg = this;
        args.name = "robot_idle_power";
        args.skip_unhandled_events = true;
        ESP_ERROR_CHECK(esp_timer_create(&args, &idle_power_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(idle_power_timer_, 1000000));
        ESP_LOGI(TAG, "idle power save: OLED off after 180s; voice, Wi-Fi and safety stay active");
    }

    // ── 电量检测（原理图：IO3=电池电压 1/2 分压，IO4=USB VBUS 1/2 分压）──
    adc_oneshot_unit_handle_t battery_adc_ = nullptr;
    adc_cali_handle_t battery_cali_ = nullptr;
    esp_timer_handle_t battery_timer_ = nullptr;
    std::atomic<int> battery_pct_{-1};  // -1 = calibrated voltage unavailable
    std::atomic<bool> battery_charging_{false};
    int battery_filtered_mv_ = 0;
    int64_t battery_log_ms_ = -30000;
    int64_t battery_fault_log_ms_ = -30000;
    std::recursive_mutex battery_sample_mutex_;  // Timer sample + policy publication are one transaction.
    std::atomic<int> usb_valid_count_{0};
    std::atomic<int> low_battery_count_{0};
    std::atomic<bool> battery_shutdown_pending_{false};
    std::atomic<bool> battery_shutdown_queued_{false};
    bool car_oled_ready_ = false;
    // UI-only VBUS debounce. The 2 s battery/protection filter is independent.
    int ui_usb_state_ = -1;  // Unknown at boot: the first stable level is a baseline.
    int ui_usb_candidate_ = -1;
    int ui_usb_count_ = 0;
    bool ui_plug_feedback_ = false;
    unsigned ui_usb_generation_ = 0;
    int64_t oled_retry_at_us_ = 0;
    esp_timer_handle_t usb_ui_timer_ = nullptr;
    std::atomic<int> oled_recovery_attempts_{0};
    std::atomic<bool> oled_recovery_queued_{false};

    struct BatterySample {
        int battery_mv;
        int usb_mv;
    };

    std::atomic<bool> conversation_key_queued_{false};

    int ReadConversationKeyMv() {
        std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
        int raw = 0, mv = 0;
        if (adc_oneshot_read(battery_adc_, CHAT_KEY_ADC_CHANNEL, &raw) != ESP_OK ||
            adc_cali_raw_to_voltage(battery_cali_, raw, &mv) != ESP_OK) return -1;
        return mv;
    }

    void QueueConversationKey(DeviceState state, bool double_click) {
        auto& app = Application::GetInstance();
        if ((state != kDeviceStateIdle && state != kDeviceStateSpeaking &&
             state != kDeviceStateConnecting && state != kDeviceStateListening) ||
            app.IsPerformanceMode() || battery_shutdown_pending_.load() ||
            conversation_key_queued_.exchange(true)) return;
        app.Schedule([this, state, double_click]() {
            auto& app = Application::GetInstance();
            if (!battery_shutdown_pending_.load() && !app.IsPerformanceMode()) {
                if (double_click) {
                    GetAudioCodec()->SetOutputVolume(60);
                } else {
                    app.HandleConversationKey(state);
                }
            }
            conversation_key_queued_.store(false);
        });
    }

    void ConversationKeyLoop() {
        ConversationKeyFilter filter(CHAT_KEY_LOW_MAX_MV, CHAT_KEY_HIGH_MIN_MV, CHAT_KEY_HIGH_MAX_MV);
        DeviceState state = kDeviceStateUnknown;
        using Event = ConversationKeyFilter::Event;
        while (true) {
            const int mv = ReadConversationKeyMv();
            const auto event = filter.Sample(mv, static_cast<uint32_t>(esp_timer_get_time() / 1000));
            if (event == Event::FirstDown) {
                auto& app = Application::GetInstance();
                state = app.IsPerformanceMode() || battery_shutdown_pending_.load()
                            ? kDeviceStateUnknown : app.GetDeviceState();
                ESP_LOGD(TAG, "GPIO9 key down: %d mV", mv);
            } else if (event == Event::Single || event == Event::Double) {
                QueueConversationKey(state, event == Event::Double);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void InitializeConversationKey() {
        if (!battery_adc_ || !battery_cali_) {
            ESP_LOGW(TAG, "GPIO9 key disabled: calibrated ADC1 unavailable");
            return;
        }
        adc_oneshot_chan_cfg_t cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        const auto err = adc_oneshot_config_channel(battery_adc_, CHAT_KEY_ADC_CHANNEL, &cfg);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "GPIO9 key setup failed: %s", esp_err_to_name(err));
            return;
        }
        if (xTaskCreatePinnedToCoreWithCaps([](void* arg) {
                static_cast<S3RobotV2Board*>(arg)->ConversationKeyLoop();
            }, "chat_key", 3072, this, 3, nullptr, tskNO_AFFINITY,
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            ESP_LOGW(TAG, "GPIO9 key task creation failed");
        }
    }

    void InitializeBatteryAdc() {
        adc_oneshot_unit_init_cfg_t init_cfg = {
            .unit_id = ADC_UNIT_1,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        if (adc_oneshot_new_unit(&init_cfg, &battery_adc_) != ESP_OK) {
            ESP_LOGW(TAG, "battery adc init failed");
            return;
        }
        adc_oneshot_chan_cfg_t ch_cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        esp_err_t err = adc_oneshot_config_channel(battery_adc_, ADC_CHANNEL_2, &ch_cfg);  // IO3
        if (err == ESP_OK)
            err = adc_oneshot_config_channel(battery_adc_, ADC_CHANNEL_3, &ch_cfg);  // IO4
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "battery ADC channel config failed: %s; startup held", esp_err_to_name(err));
            return;
        }
        // 曲线拟合校准（S3 支持）：raw → mV
        adc_cali_curve_fitting_config_t cali_cfg = {
            .unit_id = ADC_UNIT_1,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &battery_cali_) != ESP_OK) {
            battery_cali_ = nullptr;
            ESP_LOGW(TAG, "battery calibration unavailable; voltage and percentage remain unknown");
            return;
        }

    }

    void StartBatteryMonitor() {
        esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) { static_cast<S3RobotV2Board*>(arg)->ReadBattery(); },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "battery",
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &battery_timer_));
        ReadBattery();  // 开机先测一次
        ESP_ERROR_CHECK(esp_timer_start_periodic(battery_timer_, 2ULL * 1000 * 1000));
        timer_args.callback = [](void* arg) { static_cast<S3RobotV2Board*>(arg)->PollUsbUi(); };
        timer_args.name = "usb_ui";
        timer_args.skip_unhandled_events = true;
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &usb_ui_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(usb_ui_timer_, 100000));
        ESP_LOGI(TAG, "battery monitor started (IO3=bat IO4=chg)");
    }

    bool SampleBattery(BatterySample& sample) {
        std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
        esp_err_t err = battery_adc_ && battery_cali_ ? ESP_OK : ESP_ERR_INVALID_STATE;
        int sum_b = 0, sum_c = 0;
        for (int i = 0; i < 8 && err == ESP_OK; ++i) {
            int raw_b = 0, raw_c = 0, mv_b = 0, mv_c = 0;
            err = adc_oneshot_read(battery_adc_, ADC_CHANNEL_2, &raw_b);
            if (err == ESP_OK) err = adc_oneshot_read(battery_adc_, ADC_CHANNEL_3, &raw_c);
            if (err == ESP_OK) err = adc_cali_raw_to_voltage(battery_cali_, raw_b, &mv_b);
            if (err == ESP_OK) err = adc_cali_raw_to_voltage(battery_cali_, raw_c, &mv_c);
            sum_b += mv_b;
            sum_c += mv_c;
        }
        if (err != ESP_OK) {
            battery_pct_.store(-1);
            battery_charging_.store(false);
            usb_valid_count_.store(0);
            low_battery_count_.store(0);
            const int64_t now_ms = esp_timer_get_time() / 1000;
            if (now_ms - battery_fault_log_ms_ >= 30000) {
                battery_fault_log_ms_ = now_ms;
                ESP_LOGE(TAG, "battery ADC invalid: %s; voltage unknown, protection cannot be verified",
                         esp_err_to_name(err));
            }
            return false;
        }
        // Both confirmed inputs use 100K:100K dividers, calibrated ADC only.
        sample = {sum_b * 2 / 8, sum_c * 2 / 8};
        return true;
    }

    bool HoldMotorPads() {
        for (gpio_num_t pin : kMotorPins) {
            const esp_err_t err = gpio_hold_en(pin);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "motor GPIO%d hold failed: %s", pin, esp_err_to_name(err));
                ReleaseMotorPads();
                return false;
            }
        }
        return true;
    }

    void ReleaseMotorPads() {
        // InitPWM has already programmed zero duty before releasing retained pads.
        gpio_deep_sleep_hold_dis();
        for (gpio_num_t pin : kMotorPins)
            ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_hold_dis(pin));
    }

    void WaitForBatteryAdmission() {
        BatterySample sample{};
        bool valid = SampleBattery(sample);
        if (valid && sample.battery_mv < kBatteryStartMv)
            battery_recovery_latched = true;
        if (valid && !battery_recovery_latched && sample.battery_mv >= kBatteryStartMv &&
            sample.usb_mv <= 4000)
            return;

        ESP_LOGW(TAG, "low-power enter: battery=%dmV USB=%dmV valid=%d recovery=%d; "
                      "waiting for stable USB + battery >=3500mV or battery >=3700mV",
                 sample.battery_mv, sample.usb_mv, valid, battery_recovery_latched);
        // Shut down any retained OLED image; no renderer or sensor exists in this gate.
        InitializeOledDisplay(false);
        ESP_LOGI(TAG, "battery gate: OLED standby prepared");
        BatteryWaitPage page;
        int usb_stable = 0, battery_stable = 0, display_usb_stable = 0;
        int page_failures = 0;
        int64_t next_page_ms = 0;
        bool reset_page_bus = false;
        bool page_off_pending = true;  // Also retry a retained image's initial DISPLAY_OFF.
        bool usb = false;
        for (;;) {
            if (valid) {
                usb = sample.usb_mv > (usb ? 3500 : 4000);
                usb_stable = usb && sample.battery_mv >= kBatteryStartMv ? usb_stable + 1 : 0;
                battery_stable =
                    !usb && sample.battery_mv >= kBatteryRecoverMv ? battery_stable + 1 : 0;
                if (usb_stable >= 3 || battery_stable >= 3) {
                    battery_recovery_latched = false;
                    battery_charging_.store(usb);
                    ESP_LOGI(TAG,
                             "low-power recovery: battery=%dmV USB=%dmV; full OLED/startup init",
                             sample.battery_mv, sample.usb_mv);
                    return;
                }
                if (sample.battery_mv < kBatteryStartMv)
                    battery_recovery_latched = true;
            } else {
                usb_stable = battery_stable = 0;
                usb = false;
            }
            // Display eligibility is independent of the full-start battery threshold.
            // Invalid ADC data requests off instead of retaining stale readings.
            const bool show_page = valid && usb;
            if (!show_page) {
                if (display_usb_stable > 0) {
                    page_off_pending = true;
                    page_failures = 0;
                    next_page_ms = 0;  // First unplug/fault off attempt is immediate.
                }
                display_usb_stable = 0;
            } else if (display_usb_stable < 3) {
                ++display_usb_stable;
            }
            const int64_t now_ms = esp_timer_get_time() / 1000;
            if ((show_page ? display_usb_stable >= 3 : page_off_pending) &&
                now_ms >= next_page_ms) {
                if (!display_i2c_bus_)
                    InitializeOledDisplay(false);
                esp_err_t err = display_i2c_bus_ ? ESP_OK : ESP_ERR_INVALID_STATE;
                // Only this constructor owns I2C1 now. Never reset it in runtime recovery.
                if (err == ESP_OK && reset_page_bus) {
                    err = i2c_master_bus_reset(display_i2c_bus_);
                    reset_page_bus = err != ESP_OK;
                }
                if (show_page) {
                    if (err == ESP_OK && !page.Ready())
                        err = page.Initialize(display_i2c_bus_);
                    if (err == ESP_OK)
                        err = page.Draw(valid, sample.battery_mv);
                    page_off_pending = true;
                } else if (err == ESP_OK) {
                    err = page.Close(display_i2c_bus_);
                    page_off_pending = err != ESP_OK;
                }
                if (err != ESP_OK) {
                    page.Close();
                    reset_page_bus = true;
                    if (page_failures < 3)
                        ++page_failures;
                    ESP_LOGW(TAG, "battery page %s failed: %s; retry in %ds",
                             show_page ? "update" : "off", esp_err_to_name(err),
                             page_failures >= 3 ? 10 : 2);
                } else {
                    page_failures = 0;
                }
                // One bounded attempt per wake, including off retries. Retain pending-off
                // independently of the handles so a transient NACK cannot leave a lit page.
                next_page_ms = esp_timer_get_time() / 1000 + (page_failures >= 3 ? 10000 : 2000);
            }
            // Keep native USB and its console clocked while external power is present.
            // Battery-only waits hold zero-duty motor pads while LEDC's clock is stopped.
            if (valid && usb) {
                vTaskDelay(pdMS_TO_TICKS(500));
            } else if (HoldMotorPads()) {
                esp_err_t err = esp_sleep_enable_timer_wakeup(500000);
                if (err == ESP_OK) err = esp_light_sleep_start();
                ReleaseMotorPads();
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "battery wait sleep failed: %s", esp_err_to_name(err));
                    vTaskDelay(pdMS_TO_TICKS(500));
                } else {
                    vTaskDelay(1);  // Let idle/watchdog and USB tasks run between sleep cycles.
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            valid = SampleBattery(sample);
        }
    }

    void ShutdownForLowBattery() {
        std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
        BatterySample sample{};
        // A fresh calibrated sample is required: invalid/stale data never causes sleep.
        if (!SampleBattery(sample)) {
            ESP_LOGW(TAG, "low-power recheck invalid; motors remain inhibited until valid recovery");
            battery_shutdown_queued_.store(false);
            return;
        }
        if (sample.battery_mv >= kBatteryRecoverMv ||
            (battery_charging_.load() && sample.usb_mv > 3500 &&
             sample.battery_mv >= kBatteryStartMv)) {
            ESP_LOGI(TAG, "low-power shutdown cancelled by power recheck");
            motor_->SetPowerInhibited(false);
            ManualRgbLamp::Instance().Suspend(true, false);
            battery_shutdown_pending_.store(false);
            battery_shutdown_queued_.store(false);
            return;
        }
        StopBoardGreenFollow();
        ExploreRunner::Instance().Stop();
        SpeechMotion::Instance().Abort();
        motor_->SetPowerInhibited(true);
        // Retry on the next battery tick instead of waiting for RMT in the main loop.
        if (!ManualRgbLamp::Instance().Dark()) {
            battery_shutdown_queued_.store(false);
            return;
        }
        const esp_err_t err = esp_sleep_enable_timer_wakeup(5ULL * 1000 * 1000);
        if (err != ESP_OK || !HoldMotorPads()) {
            ESP_LOGE(TAG, "low-power shutdown unavailable: timer=%s", esp_err_to_name(err));
            // Sleep infrastructure failure must not restart a confirmed depleted motor load.
            battery_shutdown_queued_.store(false);
            return;
        }
        battery_recovery_latched = true;
        ESP_LOGW(TAG, "low-power deep sleep: battery=%dmV USB=%dmV; timer wake in 5s",
                 sample.battery_mv, sample.usb_mv);
        // No further application callbacks run after this main-loop callback.
        gpio_deep_sleep_hold_en();
        esp_deep_sleep_start();
    }

    void ReadBattery() {
        // Main-loop ADC faults cannot invalidate USB debounce midway through this publication.
        std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
        BatterySample sample{};
        if (!SampleBattery(sample)) {
            usb_valid_count_ = low_battery_count_ = 0;
            battery_charging_.store(false);
            return;
        }
        const int bat_mv = sample.battery_mv;
        const int usb_mv = sample.usb_mv;
        const bool was_usb = battery_charging_.load();
        const bool usb_candidate = usb_mv > (was_usb ? 3500 : 4000);
        usb_valid_count_ = usb_candidate ? usb_valid_count_ + 1 : 0;
        if (usb_valid_count_ > 3) usb_valid_count_ = 3;
        const bool usb_present = usb_candidate && (was_usb || usb_valid_count_ >= 3);
        battery_charging_.store(usb_present);
        // VBUS presence does not prove the charger can sustain the system load.
        low_battery_count_ = bat_mv <= kBatteryShutdownMv ? low_battery_count_ + 1 : 0;
        if (low_battery_count_ > 3) low_battery_count_ = 3;
        if (low_battery_count_ >= 3 && !battery_shutdown_pending_.exchange(true)) {
            ManualRgbLamp::Instance().Suspend(true, true);
            // Revoke autonomous motion before inhibiting power; never resume this lease after recovery.
            StopBoardGreenFollow();
            motor_->SetPowerInhibited(true);
        }
        if (battery_shutdown_pending_.load() && !battery_shutdown_queued_.exchange(true)) {
            Application::GetInstance().Schedule([this]() { ShutdownForLowBattery(); });
        }
        battery_filtered_mv_ = battery_filtered_mv_ == 0 || usb_present != was_usb
                                   ? bat_mv
                                   : (battery_filtered_mv_ * 3 + bat_mv) / 4;

        const int pct = EstimateBatteryPercent(battery_filtered_mv_);
        const int old_pct = battery_pct_.exchange(pct);
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - battery_log_ms_ >= 30000 || was_usb != usb_present) {
            battery_log_ms_ = now_ms;
            ESP_LOGI(TAG, "battery: measured=%dmV filtered=%dmV usb=%dmV estimate=%d%% (%s)",
                     bat_mv, battery_filtered_mv_, usb_mv, pct,
                     usb_present ? "USB power; charge completion unknown" : "battery power");
        }
        if (display_ && (old_pct != pct || was_usb != usb_present)) {
            display_->SetBatteryInfo(pct, ui_usb_state_ < 0 ? usb_present : ui_usb_state_ == 1);
        }
    }

    void PollUsbUi() {
        std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
        int raw, mv;
        if (!battery_adc_ || !battery_cali_ ||
            adc_oneshot_read(battery_adc_, ADC_CHANNEL_3, &raw) != ESP_OK ||
            adc_cali_raw_to_voltage(battery_cali_, raw, &mv) != ESP_OK) {
            ui_usb_count_ = 0;  // An invalid sample is not an unplug.
            return;
        }
        const int level = mv * 2 > (ui_usb_state_ == 1 ? 3500 : 4000);
        if (level != ui_usb_candidate_) ui_usb_count_ = 0;
        ui_usb_candidate_ = level;
        if (ui_usb_count_ < 3) ++ui_usb_count_;
        if (ui_usb_count_ < 3) return;
        if (level != ui_usb_state_) {
            ui_plug_feedback_ = ui_usb_state_ == 0 && level == 1;
            ui_usb_state_ = level;
            ++ui_usb_generation_;
            oled_retry_at_us_ = 0;
            if (!level) oled_recovery_attempts_.store(0);
            if (ui_plug_feedback_) oled_recovery_attempts_.store(3);
            if (display_) display_->SetBatteryInfo(battery_pct_.load(), level);
        }
        const int64_t now = esp_timer_get_time();
        if (!level || oled_recovery_attempts_.load() <= 0 || now < oled_retry_at_us_ ||
            oled_recovery_queued_.exchange(true)) return;
        oled_retry_at_us_ = now + 2000000;
        Application::GetInstance().Schedule([this, generation = ui_usb_generation_, feedback = ui_plug_feedback_]() {
            BatterySample latest{};
            {
                std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
                if (generation != ui_usb_generation_ || !SampleBattery(latest) ||
                    latest.usb_mv <= 3500 || latest.battery_mv < kBatteryStartMv ||
                    battery_shutdown_pending_.load() || !display_) {
                    oled_recovery_queued_.store(false);
                    return;
                }
                oled_recovery_attempts_.fetch_sub(1);
            }
            if (!panel_) InitializeOledDisplay();
            auto* oled = static_cast<CarOledDisplay*>(display_);
            if (panel_ && car_oled_ready_ && (!oled->NeedsPanelRepair() || oled->ReinitializePanel())) {
                bool play = false;
                {
                    std::lock_guard<std::recursive_mutex> lock(battery_sample_mutex_);
                    if (generation == ui_usb_generation_) {
                        oled_recovery_attempts_.store(0);
                        play = feedback;
                    }
                }
                if (play && oled->ShowPowerConnected()) {
                    idle_since_ms_ = -1;
                    Application::GetInstance().PlayIdleSound(std::string_view(
                        reinterpret_cast<const char*>(power_link_start), power_link_end - power_link_start));
                }
            }
            oled_recovery_queued_.store(false);
        });
    }

    void InitializeI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = AUDIO_CODEC_I2C_PORT,
            .sda_io_num = AUDIO_CODEC_I2C_SDA,
            .scl_io_num = AUDIO_CODEC_I2C_SCL,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &codec_i2c_bus_));
    }

    void InitializeOledDisplay(bool start_renderer = true) {
        // Only unattached candidates can be released; the shared bus survives recovery failures.
        esp_lcd_panel_io_handle_t candidate_io = nullptr;
        esp_lcd_panel_handle_t candidate_panel = nullptr;
        auto fallback = [this, start_renderer, &candidate_io, &candidate_panel](
                            const char* stage, esp_err_t err) {
            ESP_LOGW(TAG, "OLED %s failed: %s; retaining display state for USB recovery", stage,
                     esp_err_to_name(err));
            if (candidate_panel) ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_del(candidate_panel));
            if (candidate_io) ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_del(candidate_io));
            if (start_renderer && !display_) {
                display_ = new CarOledDisplay(nullptr, nullptr, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                              DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
                car_oled_ready_ = true;
                oled_recovery_attempts_.store(3);  // USB may already be present after the startup gate.
            }
        };
        i2c_master_bus_config_t bus_config = {
            .i2c_port = I2C_NUM_1,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        esp_err_t err = ESP_OK;
        if (!display_i2c_bus_) err = i2c_new_master_bus(&bus_config, &display_i2c_bus_);
        if (err != ESP_OK) {
            fallback("I2C1 bus creation", err);
            return;
        }
        esp_lcd_panel_io_i2c_config_t io_config = {};
        io_config.dev_addr = 0x3C;
        io_config.scl_speed_hz = kOledI2cSpeedHz;
        io_config.control_phase_bytes = 1;
        io_config.dc_bit_offset = 6;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        err = esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &candidate_io);
        if (err != ESP_OK) {
            fallback("panel IO creation", err);
            return;
        }
        if (!start_renderer) {
            // SSD1306 DISPLAY_OFF; no panel renderer exists and DistanceGuard has not started.
            err = esp_lcd_panel_io_tx_param(candidate_io, 0xAE, nullptr, 0);
            if (err != ESP_OK)
                ESP_LOGW(TAG, "battery wait OLED off failed: %s", esp_err_to_name(err));
            ESP_ERROR_CHECK_WITHOUT_ABORT(esp_lcd_panel_io_del(candidate_io));
            return;
        }
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        panel_config.vendor_config = &ssd1306_config;
        err = esp_lcd_new_panel_ssd1306(candidate_io, &panel_config, &candidate_panel);
        if (err != ESP_OK) {
            fallback("SSD1306 creation", err);
            return;
        }
        // SSD1306 init does not reset contrast; restore the normal reset value after the gate.
        const uint8_t contrast = 0x7F;
        err = esp_lcd_panel_io_tx_param(candidate_io, 0x81, &contrast, 1);
        if (err != ESP_OK) {
            fallback("SSD1306 contrast", err);
            return;
        }
        if (display_) {
            if (!static_cast<CarOledDisplay*>(display_)->AttachPanel(candidate_io, candidate_panel)) {
                fallback("SSD1306 attach", ESP_FAIL);
                return;
            }
        } else {
            err = esp_lcd_panel_reset(candidate_panel);
            if (err == ESP_OK) err = esp_lcd_panel_init(candidate_panel);
            if (err == ESP_OK) err = esp_lcd_panel_invert_color(candidate_panel, false);
            if (err == ESP_OK)
                err = esp_lcd_panel_mirror(candidate_panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
            if (err == ESP_OK) err = esp_lcd_panel_disp_on_off(candidate_panel, true);
            if (err != ESP_OK) {
                fallback("SSD1306 initialization", err);
                return;
            }
            display_ = new CarOledDisplay(candidate_io, candidate_panel, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                          DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        }
        // Publish only handles now borrowed by the stable display object.
        panel_io_ = candidate_io;
        panel_ = candidate_panel;
        car_oled_ready_ = true;
        ESP_LOGI(TAG, "SSD1306 ready: I2C1 SDA=%d SCL=%d addr=0x3C %dx%d %luHz",
                 (int)DISPLAY_SDA_PIN, (int)DISPLAY_SCL_PIN, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                 (unsigned long)kOledI2cSpeedHz);
    }

public:
    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback([this, callback](NetworkEvent event, const std::string& data) {
            if (event == NetworkEvent::Connected) StartManifestCheck();
            if (event == NetworkEvent::Disconnected && manifest_started_) {
                startup_disconnected_ = true;
                ota_allowed_ = false;
            }
            if (callback) callback(event, data);
        });
    }

    // ⚠️ 2026-11-09：网页/图传/对讲全靠 TCP，而 WIFI_PS_MAX_MODEM（LOW_POWER）
    //   会让射频长时间休眠 —— ping（ICMP 由 WiFi 硬件快速应答）看着正常，
    //   但 TCP SYN 大量丢失，表现为"网页打不开、串口一切正常，像固件挂了"。
    //   这台车常供电，直接固定 PERFORMANCE（WIFI_PS_NONE），不再随对话状态切省电。
    void SetPowerSaveLevel(PowerSaveLevel level) override {
        (void)level;
        WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    }

    // 上报给小智状态 JSON（wifi_board GetDeviceStatus 调用）
    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        level = battery_pct_.load();
        if (level < 0)
            return false;
        charging = battery_charging_.load();
        discharging = !charging;
        return true;
    }

    S3RobotV2Board() {
        // ⚠️ 电机必须最先初始化：LEDC 接管前 4 个 IN 脚是高阻悬空，
        //   MX1508 悬空判高 → 开机阶段（屏幕初始化 ~5s）轮子一直转。
        motor_ = new Motor2WD(MOTOR_LF_GPIO, MOTOR_LB_GPIO, MOTOR_RF_GPIO, MOTOR_RB_GPIO);
        if (!motor_->InitPWM()) {
            ESP_LOGE(TAG, "Motor PWM init failed");
        }
        ReleaseMotorPads();  // Release deep-sleep holds only after zero-duty PWM is configured.
        const esp_reset_reason_t reset = esp_reset_reason();
        ESP_LOGI(TAG, "boot reset_reason=%d%s", (int)reset,
                 reset == ESP_RST_BROWNOUT ? " (brownout; battery recovery gate latched)" : "");
        if (reset == ESP_RST_BROWNOUT) battery_recovery_latched = true;
        InitializeBatteryAdc();
        ManualRgbLamp::Instance().Initialize();
        WaitForBatteryAdmission();
        RestoreMotorConfig(motor_);   // 恢复 NVS 里的接线修正/速度上限
        ESP_LOGI(TAG, "V2_PINMAP_4748_MOTOR_1141: OLED SDA=%d SCL=%d addr=0x3C; "
                      "motor LF=%d LB=%d RF=%d RB=%d; RGB=%d (GRB)",
                 (int)DISPLAY_SDA_PIN, (int)DISPLAY_SCL_PIN, (int)MOTOR_LF_GPIO,
                 (int)MOTOR_LB_GPIO, (int)MOTOR_RF_GPIO, (int)MOTOR_RB_GPIO,
                 (int)MANUAL_RGB_LAMP_GPIO);
        InitializeI2c();
        InitializeOledDisplay();
        if (kStartDistanceGuard) {
            DistanceGuard::Instance().Start(motor_, display_i2c_bus_);
        } else {
            DistanceGuard::Instance().SetEnabled(false);
            ESP_LOGW(TAG, "DistanceGuard not started: sensor presence and corrected bus unverified; "
                          "no ranging/probes, obstacle/fall protection disabled");
        }
        // Camera recovery can replace the shared bus before the codec is materialized.
        InitializeCamera();
#if CONFIG_SPIRAM_USE_MALLOC && CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL > 128
        // Reserve internal memory for DMA and task stacks during camera and voice startup.
        heap_caps_malloc_extmem_enable(128);
#endif
        InitializeTools();
        SpeechMotion::Instance().Initialize(motor_);
        boot_button_ = new Button(BOOT_BUTTON_GPIO);
        boot_button_->OnPressDown([this]() {
            StopBoardGreenFollow();
            ExploreRunner::Instance().Stop();
            SpeechMotion::Instance().Abort();
            motor_->Stop();  // Also cancels sequences, before gesture recognition.
        });
        InitializeConversationKey();
        StartBatteryMonitor();  // Constructor gate owns ADC sampling until all board objects exist.
        StartIdlePowerSave();
    }

    // 语音控制电机的 MCP 工具：AI 听到"往前走/左转/停"后调用
    void InitializeTools() {
        // ⚠️ 距离保护接线（2026-11-09 修复）：这两个调用以前根本不存在 ——
        //   forward_block_hook_ 一直是 nullptr，SafetyTick 也没启动，
        //   于是 VL53L0X 只在网页/MCP 上报状态，车照撞、悬空照走。
        //   注册后：Drive() 发起时被拒 + RampTick/SafetyTick(50ms) 跑动途中拦停。
        Motor2WD::SetForwardBlockHook(DistanceGuardBlocksForward);
        motor_->StartSafetyTimer();
        GreenFollow::Instance().SetSafetyCheck(GreenFollowSafetyCheck);
        // 行驶中（不是发起时）被拦：工具结果早就返回了，来不及纠正模型 ——
        //   C3 实测三条反馈路径都不通（服务端 notification 被忽略 / MCP 返回太晚 /
        //   本地提示音用户不要），所以这里只留证据日志，不假装能播报。
        Motor2WD::SetForwardBlockedCallback([]() {
            ESP_LOGW(TAG, "SAFE: 行驶中被距离保护拦停（车已停）");
        });
        ESP_LOGI(TAG, "distance guard wired to motor (forward block + 50ms safety tick)");

        esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) {
                static_cast<S3RobotV2Board*>(arg)->motor_->Stop();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "motor_stop",
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &stop_timer_));

        auto& mcp_server = McpServer::GetInstance();

        mcp_server.AddTool(
            "self.light.set",
            "手动控制单颗RGB灯：on为开关；red/green/blue为0..255，"
            "红255,0,0，绿0,255,0，蓝0,0,255，白255,255,255；brightness为0..100%。"
            "on必填；仅改颜色或亮度且要保持开关时，先用self.light.get查询on。"
            "RGB/亮度未提供或为-1时保留原值。返回期望状态，pending=true仅表示已排队。",
            PropertyList({
                Property("on", kPropertyTypeBoolean),
                Property("red", kPropertyTypeInteger, -1, -1, 255),
                Property("green", kPropertyTypeInteger, -1, -1, 255),
                Property("blue", kPropertyTypeInteger, -1, -1, 255),
                Property("brightness", kPropertyTypeInteger, -1, -1, 100),
            }),
            [](const PropertyList& properties) -> ReturnValue {
                ManualRgbLamp::State accepted;
                if (!ManualRgbLamp::Instance().Set(
                        properties["on"].value<bool>(), properties["red"].value<int>(),
                        properties["green"].value<int>(), properties["blue"].value<int>(),
                        properties["brightness"].value<int>(), &accepted)) {
                    throw std::runtime_error("灯光指令未接收：灯不可用或参数无效");
                }
                cJSON* state = ManualRgbLamp::StateJson(accepted);
                if (!state)
                    throw std::runtime_error("灯光指令已排队，但状态分配失败");
                return state;
            });
        mcp_server.AddTool("self.light.get",
                           "查询RGB灯期望开关、原始颜色及亮度；pending表示仍在排队或刷新。"
                           "pending=false且error为空表示最近刷新成功，不代表已验证实物灯色。",
                           PropertyList(), [](const PropertyList&) -> ReturnValue {
                               cJSON* state = GetBoardLightState();
                               if (!state)
                                   throw std::runtime_error("灯光状态分配失败");
                               return state;
                           });

        mcp_server.AddTool("self.music.play",
            "点歌或播放音乐。query 是歌名，可带歌手。返回成功表示已接受，设备将异步查找并播放。",
            PropertyList({Property("query", kPropertyTypeString)}),
            [](const PropertyList& properties) -> ReturnValue {
                return Application::GetInstance().StartWyMusic(properties["query"].value<std::string>());
            });
        mcp_server.AddTool("self.music.stop", "停止当前点歌或取消正在进行的歌曲查找。",
            PropertyList(), [](const PropertyList&) -> ReturnValue {
                return Application::GetInstance().StopWyMusic();
            });

        mcp_server.AddTool("self.music.info",
                           "上报音乐信息：开始播放或换歌时传 title（歌名，可带歌手）；"
                           "播完、暂停或停止时传 playing=false。lyric 可选，只传真实的当前歌词；"
                           "没有歌词时留空，不要编造歌词。",
                           PropertyList({
                               Property("title", kPropertyTypeString, std::string("")),
                               Property("playing", kPropertyTypeBoolean, true),
                               Property("lyric", kPropertyTypeString, std::string("")),
                           }),
                           [](const PropertyList& properties) -> ReturnValue {
                               Application::GetInstance().UpdateMusicInfo(
                                   properties["title"].value<std::string>(),
                                   properties["playing"].value<bool>(),
                                   properties["lyric"].value<std::string>());
                               return true;
                           });

        mcp_server.AddTool("self.robot.move",
            "Drive the two-wheel robot in a straight line or a wide arc. direction: "
            "forward/backward = straight; left/right = WIDE ARC while still moving forward "
            "(NOT a spin in place — for spinning use self.car.act with turn_left/turn_right/spin_around). "
            "speed: 20~100 (default 50). duration: seconds, REQUIRED, 1~10 (default 2). "
            "There is no 'keep moving forever' mode — every move stops by itself. "
            "The robot has no encoders, so keep durations <= 5s. "
            "PREFER self.car.act for preset moves and self.motor.sequence for multi-step moves.",
            PropertyList({
                Property("direction", kPropertyTypeString),
                Property("speed", kPropertyTypeInteger, 50, 20, 100),
                Property("duration", kPropertyTypeInteger, 2, 1, 10),
            }), [this](const PropertyList& properties) -> ReturnValue {
                StopBoardGreenFollow();
                ExploreRunner::Instance().Stop();   // 手动动作优先，先停探索（否则 25ms 后被拉起来）
                std::string dir = properties["direction"].value<std::string>();
                int speed = properties["speed"].value<int>();
                int duration = properties["duration"].value<int>();
                int steer = 0, drive = 0;
                if (dir == "forward")       { drive = speed; }
                else if (dir == "backward") { drive = -speed; }
                else if (dir == "left")     { steer = -speed; drive = speed / 2; }
                else if (dir == "right")    { steer = speed;  drive = speed / 2; }
                else { ESP_LOGW(TAG, "robot.move unknown direction: %s", dir.c_str()); return false; }

                // ⚠️ 发起前就问安全层（对齐 C3）：被拦时必须**把话说回去**，
                //   否则工具返回 true，大模型照样回"好的我走了"，用户看到轮子不动
                //   → "明明拦截了它还说走了"。返回中文 + 明确"只锁前进"，
                //   不然模型会连后退/转向都不敢做。
                auto& guard = DistanceGuard::Instance();
                if (drive > 0 && guard.BlocksForward()) {
                    ESP_LOGW(TAG, "robot.move %s REFUSED: %s", dir.c_str(), guard.StatusCStr());
                    return std::string("已拒绝前进：前方距离触发安全阈值（只锁前进，后退和原地"
                                       "转向仍可执行）。请用中文简短告诉用户被挡住了，不要声称"
                                       "已经走了。当前状态: ") + guard.StatusCStr();
                }

                // ⚠️ 统一用电机内部的 auto-stop 定时器（Drive 带时长重载）：
                //   板级 stop_timer_ 只被 self.robot.stop / web 用，若同时存在两个
                //   定时器，旧的会在新动作跑到一半时把电机掐停（表现＝时间不受控）。
                esp_timer_stop(stop_timer_);
                if (duration < 1) duration = 1;      // 没有"一直走"模式，兜底 1 秒
                uint32_t ms = (uint32_t)duration * 1000u;
                motor_->Drive(steer, drive, ms);
                MarkMotorBusyForApp(ms);
                ESP_LOGI(TAG, "move: %s speed=%d %ums (busy window armed)", dir.c_str(), speed,
                         (unsigned)ms);
                return true;
            });

        mcp_server.AddTool("self.car.follow",
            "Follow bright green using the camera. action=start|stop|status; duration_s defaults to 60, "
            "valid 5..120 seconds. observe_only defaults true and must remain true for the initial test; "
            "when false, movement additionally requires fresh clear DistanceGuard data and no performance mode. "
            "A start reply may be pending; query status until running is confirmed.",
            PropertyList({Property("action", kPropertyTypeString),
                          Property("duration_s", kPropertyTypeInteger, 60, 5, 120),
                          Property("observe_only", kPropertyTypeBoolean, true)}),
            [this](const PropertyList& p) -> ReturnValue {
                const std::string action = p["action"].value<std::string>();
                auto& follow = GreenFollow::Instance();
                if (action == "status") return follow.StatusJson();
                if (action == "stop") {
                    StopBoardGreenFollow();
                    return follow.StatusJson();
                }
                if (action != "start") return "rejected: action must be start, stop, or status";
                const int sec = p["duration_s"].value<int>();
                const bool observe = p["observe_only"].value<bool>();
                if (sec < 5 || sec > 120) return "rejected: duration_s must be 5..120";
                ExploreRunner::Instance().Stop();
                esp_timer_stop(stop_timer_);
                motor_->Stop();
                uint32_t generation;
                {
                    std::lock_guard<std::mutex> lock(green_follow_request_mutex);
                    generation = green_follow_request_generation.fetch_add(1) + 1;
                    green_follow_start_pending.store(false);
                    green_follow_start_accepted.store(false);
                }
                if (!PrepareAndStartGreenFollow(static_cast<uint32_t>(sec) * 1000u, observe,
                                                generation))
                    return std::string("rejected: ") + GetBoardGreenFollowState();
                {
                    std::lock_guard<std::mutex> lock(green_follow_request_mutex);
                    if (generation != green_follow_request_generation.load())
                        return std::string("rejected: follow was stopped during startup");
                    green_follow_requested_observe.store(observe);
                    green_follow_start_accepted.store(true);
                }
                return follow.StatusJson();
            });

        // ── 探索模式（C3 同款）：语音"探索两分钟" ──
        mcp_server.AddTool("self.car.explore",
            "Random-walk exploration with automatic obstacle/edge avoidance. "
            "action=start (duration_s 5-600, default 60; speed_percent 20-100, default 100 "
            "= follow the web speed slider) | stop | status. "
            "'explore for two minutes' -> duration_s=120.",
            PropertyList({
                Property("action", kPropertyTypeString),
                Property("duration_s", kPropertyTypeInteger, 60, 5, 600),
                Property("speed_percent", kPropertyTypeInteger, 100, 20, 100)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                std::string a = p["action"].value<std::string>();
                auto& ex = ExploreRunner::Instance();
                if (a == "stop") {
                    StopBoardGreenFollow();
                    ex.Stop();
                    esp_timer_stop(stop_timer_);
                    motor_->Stop();   // 顺带中止序列，别让跳舞在"停"之后继续
                    // ⚠️ 不要在这里等探索任务退出：这里跑在 Application 主循环，
                    //   等几十毫秒会把音频采集/唤醒词/屏幕全冻住。探索任务每次
                    //   Drive 前都会复查 stop_req_，不会再"复活"电机。
                    return ex.StatusJson();
                }
                if (a == "start") {
                    StopBoardGreenFollow();
                    int sec = p["duration_s"].value<int>();
                    int spd = p["speed_percent"].value<int>();
                    if (sec < 5) sec = 5;
                    // 只有真的跑起来才标记 busy，否则任务创建失败会把装饰动作
                    //   压住整整 sec 秒
                    if (ex.Start(motor_, (uint32_t)sec * 1000u, spd)) {
                        MarkMotorBusyForApp((uint32_t)sec * 1000u);
                    }
                }
                return ex.StatusJson();
            });

        mcp_server.AddTool("self.robot.stop",
            "Stop the robot immediately (also stops exploration mode).",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                StopBoardGreenFollow();
                ExploreRunner::Instance().Stop();   // 否则它 25ms 后又把电机拉起来
                esp_timer_stop(stop_timer_);
                motor_->Stop();
                return true;
            });

        // 动作状态查询：让大模型能回答"你还在走吗 / 还有几秒"，
        // 而不是凭下发时的时长瞎猜（机器人没有编码器，只有固件知道定时器状态）
        mcp_server.AddTool("self.robot.status",
            "Query the robot's current motion: {\"moving\":bool,\"sequence\":bool,"
            "\"remaining_ms\":int}. remaining_ms is 0 when idle or when the motion has no "
            "auto-stop (continuous). Call this before answering questions like 'are you still "
            "moving' or 'how much longer'.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                bool moving = motor_->IsMoving();
                bool seq = motor_->SequenceRunning();
                uint32_t rem = motor_->RemainingMs();
                char buf[96];
                snprintf(buf, sizeof(buf), "{\"moving\":%s,\"sequence\":%s,\"remaining_ms\":%u}",
                         moving ? "true" : "false", seq ? "true" : "false", (unsigned)rem);
                return std::string(buf);
            });

        // ── C3 小车移植：VL53L0X 激光测距查询（语音"你前面有多远"）──
        mcp_server.AddTool("self.sensor.distance",
            "Read the VL53L0X laser distance sensor (mounted facing down/front). Returns JSON: "
            "{\"mm\":..,\"state\":\"clear|obstacle|fall|unknown|no_sensor\",\"blocked_forward\":bool,"
            "\"age_ms\":..,\"obstacle_mm\":..,\"fall_mm\":..}. Check blocked_forward before planning "
            "to go forward, and quote the distance when the user asks 'how far is it'.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                auto& g = DistanceGuard::Instance();
                if (!g.sensor_ready()) {
                    return std::string("{\"state\":\"no_sensor\",\"blocked_forward\":false,"
                                       "\"note\":\"VL53L0X not detected on I2C 0x29\"}");
                }
                return std::string(g.StatusCStr());
            });

        // ── C3 小车移植：多段动作序列（一次下发，固件内连续执行，无段间空隙）──
        mcp_server.AddTool("self.motor.sequence",
            "Run a multi-step move in ONE call (no gaps). steps=\"steer,throttle,ms;...\" "
            "steer -100..100 (+=right, +/-100=spin), throttle -100..100, ms 100..5000, "
            "<=24 steps, total <=15000ms. Returns immediately; self.robot.stop aborts. "
            "IMPORTANT: use throttle=100 (or -100) in every step — mid values make the car crawl. "
            "Ex: \"0,100,800;70,100,900;0,100,800;-70,100,900\".",
            PropertyList({
                Property("steps", kPropertyTypeString)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                StopBoardGreenFollow();
                ExploreRunner::Instance().Stop();   // 手动序列优先
                std::string steps = p["steps"].value<std::string>();
                // 首段是前进就按安全层判（0,100,800 这种）；被拦同样把话返回给模型
                {
                    int s0 = 0, t0 = 0, m0 = 0;
                    auto& guard = DistanceGuard::Instance();
                    if (sscanf(steps.c_str(), "%d,%d,%d", &s0, &t0, &m0) == 3 && t0 > 0 &&
                        guard.BlocksForward()) {
                        ESP_LOGW(TAG, "sequence REFUSED (first step forward): %s", guard.StatusCStr());
                        return std::string("已拒绝前进：前方距离触发安全阈值（只锁前进，后退和"
                                           "原地转向仍可执行）。请用中文简短告诉用户被挡住了，"
                                           "不要声称已经走了。当前状态: ") + guard.StatusCStr();
                    }
                }
                esp_timer_stop(stop_timer_);   // 清掉遗留的板级定时器，别半路掐断序列
                uint32_t total = motor_->PlaySequence(steps.c_str(), 100);
                if (total == 0) {
                    return "rejected: bad format, over limit, or a sequence is already running";
                }
                MarkMotorBusyForApp(total);
                ESP_LOGI(TAG, "sequence: %ums (busy window armed)", (unsigned)total);
                return "sequence started (" + std::to_string(total) + " ms)";
            });

        // ── C3 小车移植：预设动作积木盒（运动 + 情感联动 + 舞蹈）──
        //   描述里带上标定值：大模型只有"秒"这一个旋钮，给它 cm/s、°/s
        //   才能把"往前走一米"换算成 duration_ms，而不是瞎猜。
        std::string act_desc =
            "Run a preset action: forward, backward, spin_around, turn_left, turn_right, "
            "quick_forward, quick_backward, wiggle, dance, stop, wake_up, happy, sad, thinking, "
            "listening, speaking, excited, loving, angry, surprised, confused. "
            "Pass duration_ms for 'dance 5 seconds' (built-in defaults are short: forward 1.5s, dance 1.1s). "
            "Rough physics at 100% speed on a full battery (no encoders, ±30%): straight ~" +
            std::to_string(CAL_FORWARD_CM_PER_S) + "cm/s, spin ~" + std::to_string(CAL_SPIN_DEG_PER_S) +
            "deg/s. So forward=1500ms covers ~" + std::to_string(CAL_FORWARD_CM_PER_S * 3 / 2) +
            "cm; spin_around=1500ms covers ~" + std::to_string(CAL_SPIN_DEG_PER_S * 3 / 2) + "deg. "
            "USE THESE NUMBERS to convert a requested distance/angle into duration_ms.";
        mcp_server.AddTool("self.car.act", act_desc,
            PropertyList({
                Property("action", kPropertyTypeString),
                Property("duration_ms", kPropertyTypeInteger, 0, 0, 15000)
            }),
            [this](const PropertyList& p) -> ReturnValue {
                StopBoardGreenFollow();
                ExploreRunner::Instance().Stop();   // 任何预设动作都优先于探索
                std::string a = p["action"].value<std::string>();
                int want_ms = p["duration_ms"].value<int>();
                auto display = Board::GetInstance().GetDisplay();

                // go()：清板级定时器 → 电机内部定时器自动停 → 开忙窗口
                auto go = [&](MotorDir dir, int pct, int ms) {
                    uint32_t d = (want_ms > 0) ? (uint32_t)want_ms : (uint32_t)ms;
                    esp_timer_stop(stop_timer_);
                    motor_->Execute(dir, (uint8_t)pct, d);
                    MarkMotorBusyForApp(d);
                    return d;
                };
                // 前进类动作先问安全层（C3 同款）：被拦就把原因返回给大模型，
                //   否则它照样说"好的，前进"。只锁前进，后退/原地转照常。
                if ((a == "forward" || a == "quick_forward")) {
                    auto& guard = DistanceGuard::Instance();
                    if (guard.BlocksForward()) {
                        ESP_LOGW(TAG, "car.act %s REFUSED: %s", a.c_str(), guard.StatusCStr());
                        return std::string("已拒绝前进：前方距离触发安全阈值（只锁前进，后退和"
                                           "原地转向仍可执行）。请用中文简短告诉用户被挡住了，"
                                           "不要声称已经走了。当前状态: ") + guard.StatusCStr();
                    }
                }

                // 情感/表情动作只是 200~250ms 的小抖，忙窗口给 500ms 足够
                auto emo = [&](const char* name) {
                    display->SetEmotion(name);
                    esp_timer_stop(stop_timer_);
                    MarkMotorBusyForApp(500);
                    HandleMotorActionForEmotion(name);
                };

                if (a == "forward")        { go(MOTOR_FORWARD,    100, 1500); return "forward"; }
                if (a == "backward")       { go(MOTOR_BACKWARD,   100, 1500); return "backward"; }
                if (a == "turn_left")      { go(MOTOR_TURN_LEFT,  100,  500); return "left"; }
                if (a == "turn_right")     { go(MOTOR_TURN_RIGHT, 100,  500); return "right"; }
                // spin_around 复用原地转（左轮退+右轮进），给足 1500ms 才转得成圈
                if (a == "spin_around")    { go(MOTOR_TURN_LEFT,  100, 1500); return "spin"; }
                if (a == "quick_forward")  { go(MOTOR_FORWARD,    100,  300); return "q_forward"; }
                if (a == "quick_backward") { go(MOTOR_BACKWARD,   100,  300); return "q_backward"; }
                if (a == "stop")           { esp_timer_stop(stop_timer_); motor_->Stop(); return "stopped"; }

                // 情感动作：电机 + 表情联动
                if (a == "wake_up")        { emo("wake");      return "wake_up"; }
                if (a == "happy")          { emo("happy");     return "happy"; }
                if (a == "sad")            { emo("sad");       return "sad"; }
                if (a == "thinking")       { emo("thinking");  return "thinking"; }
                if (a == "listening")      { emo("listening"); return "listening"; }
                if (a == "speaking")       { emo("speaking");  return "speaking"; }
                if (a == "excited")        { emo("excited");   return "excited"; }
                if (a == "loving")         { emo("loving");    return "loving"; }
                if (a == "angry")          { emo("angry");     return "angry"; }
                if (a == "surprised")      { emo("surprised"); return "surprised"; }
                if (a == "confused")       { emo("confused");  return "confused"; }

                // 复合动作：wiggle 皱眉、dance 循环拼段
                if (a == "wiggle")         { emo("confused");  return "wiggle"; }
                if (a == "dance")          {
                    uint32_t d = (uint32_t)(want_ms > 0 ? want_ms : 1100);
                    display->SetEmotion("excited");
                    esp_timer_stop(stop_timer_);
                    MarkMotorBusyForApp(d);
                    HandleMotorActionForDanceFor((uint8_t)100, (want_ms > 0 ? (uint32_t)want_ms : 0));
                    return "dance";
                }

                return std::string("unknown action: ") + a;
            });
    }

    // 给 web_server / MCP 路径用的异步停车（复用 stop_timer_，单位毫秒）
    void ScheduleStop(uint32_t duration_ms) {
        esp_timer_stop(stop_timer_);
        if (duration_ms > 0) {
            esp_timer_start_once(stop_timer_, (uint64_t)duration_ms * 1000ULL);
        }
    }

    // GC0308，SCCB 复用音频 I2C0 总线（pin_sccb_sda=-1 + sccb_i2c_port=0，
    // sccb-ng 驱动走 i2c_master，与 ES8388 共存，地址 0x10/0x21 互不干扰）
    void InitializeCamera() {
        camera_config_t config = {};
        // Motor PWM owns LEDC channels 0..3 on timer 1.
        config.ledc_timer = LEDC_TIMER_0;
        config.ledc_channel = LEDC_CHANNEL_4;
        config.pin_d0 = CAMERA_PIN_D0;
        config.pin_d1 = CAMERA_PIN_D1;
        config.pin_d2 = CAMERA_PIN_D2;
        config.pin_d3 = CAMERA_PIN_D3;
        config.pin_d4 = CAMERA_PIN_D4;
        config.pin_d5 = CAMERA_PIN_D5;
        config.pin_d6 = CAMERA_PIN_D6;
        config.pin_d7 = CAMERA_PIN_D7;
        config.pin_xclk = CAMERA_PIN_XCLK;
        config.pin_pclk = CAMERA_PIN_PCLK;
        config.pin_vsync = CAMERA_PIN_VSYNC;
        config.pin_href = CAMERA_PIN_HREF;
        config.pin_sccb_sda = -1;              // 使用已初始化的 I2C 总线
        config.pin_sccb_scl = -1;
        config.sccb_i2c_port = (int)AUDIO_CODEC_I2C_PORT;   // 音频那条（IO1/IO2）
        config.pin_pwdn = CAMERA_PIN_PWDN;
        config.pin_reset = CAMERA_PIN_RESET;
        config.xclk_freq_hz = CAMERA_XCLK_FREQ;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_QVGA;
        config.jpeg_quality = 12;
        config.fb_count = 3;   // 3 帧流水线：编码时另两帧可继续 DMA，减少 fb_get 阻塞
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

        ESP_LOGI(TAG,
                 "camera init: XCLK=%dHz GPIO%d LEDC timer=%d channel=%d; "
                 "SCCB I2C%d SDA=%d SCL=%d; RGB565 QVGA buffers=%d",
                 config.xclk_freq_hz, config.pin_xclk, (int)config.ledc_timer,
                 (int)config.ledc_channel, config.sccb_i2c_port, AUDIO_CODEC_I2C_SDA,
                 AUDIO_CODEC_I2C_SCL, (int)config.fb_count);
        const int64_t init_start_us = esp_timer_get_time();
        camera_ = new Esp32Camera(config);
        ESP_LOGI(TAG, "camera init completed in %lums",
                 (unsigned long)((esp_timer_get_time() - init_start_us) / 1000));

        sensor_t* s = esp_camera_sensor_get();
        if (s && s->id.PID == 0x9b) {
            ESP_LOGI(TAG, "GC0308 confirmed (PID=0x9b)");
            // 恢复摄像头方向（图传页旋转按钮设置，断电保持）
            Settings cs("camera", true);
            if (cs.GetInt("rotated", 0)) {
                camera_->SetHMirror(true);
                camera_->SetVFlip(true);
            }
        } else {
            // sccb-ng does not own this shared bus. Keep audio usable when
            // camera probing fails, and expose the camera as unavailable.
            ESP_LOGW(TAG, "GC0308 unavailable; checking shared I2C bus for audio");
            delete camera_;
            camera_ = nullptr;
            i2c_master_bus_config_t bus_config = {
                .i2c_port = AUDIO_CODEC_I2C_PORT,
                .sda_io_num = AUDIO_CODEC_I2C_SDA,
                .scl_io_num = AUDIO_CODEC_I2C_SCL,
                .clk_source = I2C_CLK_SRC_DEFAULT,
                .glitch_ignore_cnt = 7,
                .intr_priority = 0,
                .trans_queue_depth = 0,
                .flags = {
                    .enable_internal_pullup = 1,
                },
            };
            // ⚠️ 2026-11-28 修：摄像头没插时 esp32-camera 的 SCCB_Deinit 并不会真正
            //   释放 I2C0（日志："I2C bus id(0) has already been acquired"），
            //   再 new 返回 ESP_ERR_INVALID_STATE。原来这里是 ESP_ERROR_CHECK →
            //   abort() → 无限重启（backtrace 落在本行）。
            //   改为：先复用已存在的总线句柄；拿不到再新建；都失败也只告警，绝不 abort。
            esp_err_t berr = i2c_master_get_bus_handle(AUDIO_CODEC_I2C_PORT, &codec_i2c_bus_);
            if (berr == ESP_OK && codec_i2c_bus_ != nullptr) {
                ESP_LOGI(TAG, "reuse existing I2C%d bus for audio", (int)AUDIO_CODEC_I2C_PORT);
            } else {
                berr = i2c_new_master_bus(&bus_config, &codec_i2c_bus_);
                if (berr != ESP_OK) {
                    ESP_LOGE(TAG, "recreate audio I2C bus failed: %s (audio may be dead)",
                             esp_err_to_name(berr));
                    codec_i2c_bus_ = nullptr;
                }
            }
        }
    }

    virtual AudioCodec* GetAudioCodec() override {
        static RobotPlaybackCodec audio_codec(codec_i2c_bus_, AUDIO_CODEC_I2C_PORT,
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8388_ADDR);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Camera* GetCamera() override {
        return camera_;
    }

    Motor2WD& motor() { return *motor_; }
};

extern "C" void StopBoardGreenFollow();

static S3RobotV2Board& Robot() {
    return static_cast<S3RobotV2Board&>(Board::GetInstance());
}

namespace {
std::atomic<bool> green_follow_start_pending{false};
std::atomic<bool> green_follow_start_accepted{false};
std::atomic<bool> green_follow_requested_observe{true};
std::atomic<uint32_t> green_follow_request_generation{0};
std::mutex green_follow_request_mutex;

bool GreenFollowSafetyCheck() {
    return DistanceGuard::Instance().ReadyForFollowing();
}

bool PrepareAndStartGreenFollow(uint32_t duration_ms, bool observe_only,
                                uint32_t expected_generation) {
    auto& app = Application::GetInstance();
    auto& board = Robot();
    if (expected_generation != 0 &&
        expected_generation != green_follow_request_generation.load()) return false;
    if (app.IsPerformanceMode() || !board.GetCamera() ||
        (!observe_only && !GreenFollowSafetyCheck())) {
        if (expected_generation == 0 ||
            expected_generation == green_follow_request_generation.load())
            app.SetGreenFollowActive(false);
        return false;
    }
    ExploreRunner::Instance().Stop();
    GreenFollow::Instance().Stop();
    board.motor().Stop();
    if (!app.BeginGreenFollow() || !app.GreenFollowReady()) {
        if (expected_generation == 0 ||
            expected_generation == green_follow_request_generation.load())
            app.SetGreenFollowActive(false);
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(green_follow_request_mutex);
        if (expected_generation != 0 &&
            expected_generation != green_follow_request_generation.load()) return false;
        if (!GreenFollow::Instance().Start(&board.motor(), duration_ms, observe_only)) {
            app.SetGreenFollowActive(false);
            return false;
        }
    }
    MarkMotorBusyForApp(duration_ms);
    return true;
}
}  // namespace

extern "C" bool StartBoardGreenFollow(int duration_s, bool observe_only) {
    auto& app = Application::GetInstance();
    auto& board = Robot();
    if (duration_s < 30 || duration_s > 120 || app.IsPerformanceMode() ||
        !board.GetCamera() ||
        (!observe_only && !GreenFollowSafetyCheck())) return false;
    std::lock_guard<std::mutex> lock(green_follow_request_mutex);
    if (green_follow_start_pending.exchange(true)) return false;
    const uint32_t generation = green_follow_request_generation.fetch_add(1) + 1;
    green_follow_requested_observe.store(observe_only);
    green_follow_start_accepted.store(true);
    app.Schedule([duration_s, observe_only, generation]() {
        if (generation != green_follow_request_generation.load()) return;
        const bool started = PrepareAndStartGreenFollow(
            static_cast<uint32_t>(duration_s) * 1000u, observe_only, generation);
        if (generation == green_follow_request_generation.load()) {
            green_follow_start_accepted.store(started);
            green_follow_start_pending.store(false);
        }
    });
    return true;  // accepted for main-task preparation; poll state for final result
}

extern "C" void StopBoardGreenFollow() {
    bool had_follow = false;
    {
        std::lock_guard<std::mutex> lock(green_follow_request_mutex);
        had_follow = green_follow_start_pending.load() ||
                     green_follow_start_accepted.load() ||
                     GreenFollow::Instance().running();
        if (!had_follow) return;
        green_follow_request_generation.fetch_add(1);
        GreenFollow::Instance().Stop();  // revoke motor ownership immediately
        green_follow_start_pending.store(false);
        green_follow_start_accepted.store(false);
    }
    Application::GetInstance().SetGreenFollowActive(false);
}

static void ReconcileGreenFollow() {
    if (green_follow_start_accepted.load() && !green_follow_start_pending.load() &&
        !GreenFollow::Instance().running()) {
        StopBoardGreenFollow();
    }
}

extern "C" void HandleBoardToggleChat() {
    StopBoardGreenFollow();
    // Queue the toggle after SetGreenFollowActive's queued cleanup so the event
    // cannot be rejected by IsVoiceInputBlocked before the cleanup is applied.
    auto& app = Application::GetInstance();
    app.Schedule([&app]() { app.ToggleChatState(); });
}

extern "C" const char* GetBoardGreenFollowState() {
    thread_local std::string json;
    if (green_follow_start_pending.load()) {
        json = "{\"running\":true,\"observe_only\":";
        json += green_follow_requested_observe.load() ? "true" : "false";
        json += ",\"state\":\"starting\",\"remaining_ms\":0,\"frame_age_ms\":-1,"
                "\"frames\":0,\"found\":false,\"acquired\":false,\"near\":false,"
                "\"cx\":0,\"cy\":0,\"area\":0,\"bbox\":{\"x\":0,\"y\":0,\"w\":0,\"h\":0},"
                "\"steer\":0,\"throttle\":0,\"grid_w\":80,\"grid_h\":60,"
                "\"available\":true,\"pending\":true,\"accepted\":true}";
        return json.c_str();
    }
    const std::string status = GreenFollow::Instance().StatusJson();
    const size_t end = status.rfind('}');
    json.assign(status, 0, end == std::string::npos ? status.size() : end);
    json += ",\"available\":true,\"pending\":false,\"accepted\":";
    json += green_follow_start_accepted.load() ? "true}" : "false}";
    return json.c_str();
}

extern "C" void OnRobotExplorationWakeWord() {
    StopBoardGreenFollow();
    // Stop shares the worker's motor lock, including its post-retreat recheck.
    // Application stops music synchronously before starting the new voice session.
    ExploreRunner::Instance().Stop(false);
    SpeechMotion::Instance().Abort();
    Robot().motor().Stop();
}

// 网页遥控的差速控制弱符号实现（web_server.cc InvokeSteer 无回调时走这里）
extern "C" void HandleBoardSteerControl(int steer, int throttle) {
    StopBoardGreenFollow();
    ExploreRunner::Instance().Stop();
    // 遥控可达 40Hz，忙窗口每 600ms 续一次，避免逐帧日志影响语音。
    static std::atomic<TickType_t> last_busy_tick{0};
    const TickType_t tick = xTaskGetTickCount();
    TickType_t last = last_busy_tick.load();
    if ((last == 0 || tick - last >= pdMS_TO_TICKS(600)) &&
        last_busy_tick.compare_exchange_strong(last, tick)) {
        MarkMotorBusyForApp(1200);
    }
    Robot().motor().Drive(steer, throttle);
    // ── 看门狗兜底：1200ms 内没有下一条摇杆指令就自动停车 ─────────────
    //   治"摇杆松开不停"：无论前端 touchend 丢失、WS 断线还是消息被堵，
    //   持续按住时 keepAlive(200ms) 会不停续期；一断流 1200ms → 车必停。
    //   ⚠️ 从 800ms 放宽到 1200ms：图传软编码占核 1，keepAlive 消息偶发
    //   延迟几百 ms，800ms 会误触发（"拖住突然停"）。1200ms 仍远小于
    //   "松手滑行"的危险值，但容错翻倍。
    if (steer != 0 || throttle != 0) {
        Robot().motor().ArmAutoStop(1200);
    }
    // 诊断：joy 指令间隔 >400ms 视为断流（WS 被堵/前端卡顿），日志量化延迟。
    //   ⚠️ 不能用 %lld：本板 nano printf 不支持，会参数错位（s/th 打印成栈垃圾，
    //   曾被误判成"解析乱码"）。用 %d + (int) 截断即可。
    static int64_t last_joy_ms = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (last_joy_ms != 0 && now_ms - last_joy_ms > 400) {
        ESP_LOGW(TAG, "joy gap %dms (s=%d th=%d)",
                 (int)(now_ms - last_joy_ms), steer, throttle);
    }
    last_joy_ms = now_ms;
}

// 图传画面 180° 旋转切换（纠正摄像头颠倒），状态存 NVS 断电保持。
//   网页 {t:"cam_rotate"} 触发；gc0308 的 hmirror/vflip 是 sensor 硬件翻转，
//   运行时写寄存器立即生效（下一帧），零 CPU 开销。
extern "C" void HandleCameraRotate() {
    StopBoardGreenFollow();
    Camera* cam = Robot().GetCamera();
    if (!cam) return;
    Settings s("camera", true);          // NVS_READWRITE：一次打开可读可写
    int rotated = s.GetInt("rotated", 0);
    rotated = !rotated;
    s.SetInt("rotated", rotated);
    cam->SetHMirror(rotated);
    cam->SetVFlip(rotated);
    ESP_LOGI(TAG, "camera rotate -> %s", rotated ? "180" : "0");
}

// web_server 依赖的 C 符号（全局速度滑条 + 单参数舞蹈）
extern "C" int GetGlobalMaxSpeedPct() {
    return Motor2WD::GetSpeedLimitPct();
}
extern "C" void SetGlobalMaxSpeedPct(int pct) {
    Motor2WD::SetSpeedLimitPct(pct);
    // ⚠️ 必须 true：false 时 SetInt 静默丢弃 → 网页调速断电就回 100%
    Settings s("motor", true);   // 断电保持
    s.SetInt("speed", Motor2WD::GetSpeedLimitPct());
}
extern "C" void HandleMotorActionForDance(uint8_t speed_percent) {
    HandleMotorActionForDanceFor(speed_percent, 0);
}

// ── 网页"接线修正"弱符号实现（之前一直没实现 → 勾选反接毫无反应）──────
//   网页勾选 → WS {t:"set_motor_calib"} → Set* 立即应用 → OnMotorCalibChanged 存 NVS
extern "C" bool GetMotorSwapLr()      { return Robot().motor().GetSwapLr(); }
extern "C" bool GetMotorInvertLeft()  { return Robot().motor().GetInvertLeft(); }
extern "C" bool GetMotorInvertRight() { return Robot().motor().GetInvertRight(); }
extern "C" void SetMotorSwapLr(bool v)      { StopBoardGreenFollow(); Robot().motor().SetSwapLr(v); }
extern "C" void SetMotorInvertLeft(bool v)  { StopBoardGreenFollow(); Robot().motor().SetInvertLeft(v); }
extern "C" void SetMotorInvertRight(bool v) { StopBoardGreenFollow(); Robot().motor().SetInvertRight(v); }
extern "C" void OnMotorCalibChanged(bool swap_lr, bool inv_l, bool inv_r) {
    StopBoardGreenFollow();
    // ⚠️ 必须是 true（读写）：false 时 SetInt 只打 warning、不落盘 ——
    //   之前勾选左右对调/反接，当场生效、一断电就回到默认，就是这个坑。
    Settings s("motor", true);   // 断电保持（RestoreMotorConfig 开机恢复）
    s.SetInt("swap_lr", swap_lr ? 1 : 0);
    s.SetInt("inv_l", inv_l ? 1 : 0);
    s.SetInt("inv_r", inv_r ? 1 : 0);
    ESP_LOGI(TAG, "motor calib saved: swap=%d invL=%d invR=%d",
             (int)swap_lr, (int)inv_l, (int)inv_r);
}

// ── 网页配置桥接（C3 同款）：接线修正/动作时长 存 NVS + 即时应用 ──────
extern "C" void RobotGetMotorConfig(WebServer::MotorActionConfig* out) {
    Settings s("motor", true);
    out->swap_lr = s.GetInt("swap_lr", 0) != 0;
    out->invert_left = s.GetInt("inv_l", 0) != 0;
    out->invert_right = s.GetInt("inv_r", 0) != 0;
    out->default_speed_percent = s.GetInt("speed", 100);
    out->forward_duration_ms = s.GetInt("fwd_ms", 5000);
    out->backward_duration_ms = s.GetInt("bwd_ms", 5000);
    out->left_turn_duration_ms = s.GetInt("lt_ms", 600);
    out->right_turn_duration_ms = s.GetInt("rt_ms", 600);
    out->spin_duration_ms = s.GetInt("spin_ms", 2500);
    out->wiggle_duration_ms = s.GetInt("wig_ms", 600);
    out->dance_duration_ms = s.GetInt("dan_ms", 1500);
    out->quick_forward_duration_ms = s.GetInt("qf_ms", 5000);
    out->quick_backward_duration_ms = s.GetInt("qb_ms", 5000);
}

extern "C" void RobotSetMotorConfig(const WebServer::MotorActionConfig* c) {
    StopBoardGreenFollow();
    {
        // ⚠️ true = 可写；false 时下面所有 SetInt 都会被静默丢弃（断电全丢）
        Settings s("motor", true);
        s.SetInt("swap_lr", c->swap_lr ? 1 : 0);
        s.SetInt("inv_l", c->invert_left ? 1 : 0);
        s.SetInt("inv_r", c->invert_right ? 1 : 0);
        s.SetInt("speed", c->default_speed_percent);
        s.SetInt("fwd_ms", c->forward_duration_ms);
        s.SetInt("bwd_ms", c->backward_duration_ms);
        s.SetInt("lt_ms", c->left_turn_duration_ms);
        s.SetInt("rt_ms", c->right_turn_duration_ms);
        s.SetInt("spin_ms", c->spin_duration_ms);
        s.SetInt("wig_ms", c->wiggle_duration_ms);
        s.SetInt("dan_ms", c->dance_duration_ms);
        s.SetInt("qf_ms", c->quick_forward_duration_ms);
        s.SetInt("qb_ms", c->quick_backward_duration_ms);
    }
    auto& motor = Robot().motor();
    motor.SetSwapLr(c->swap_lr);
    motor.SetInvertLeft(c->invert_left);
    motor.SetInvertRight(c->invert_right);
    Motor2WD::SetSpeedLimitPct(c->default_speed_percent);
    ESP_LOGI(TAG, "motor config applied: swap=%d invL=%d invR=%d speed=%d",
             (int)c->swap_lr, (int)c->invert_left, (int)c->invert_right, c->default_speed_percent);
}

// 开机恢复 NVS 里的接线修正/速度（否则网页改了断电就丢）
// ⚠️ 必须是成员方法：构造期间调 Robot() → GetInstance() 会重入 magic static 死锁
static void RestoreMotorConfig(Motor2WD* motor) {
    WebServer::MotorActionConfig c;
    RobotGetMotorConfig(&c);
    motor->SetSwapLr(c.swap_lr);
    motor->SetInvertLeft(c.invert_left);
    motor->SetInvertRight(c.invert_right);
    Motor2WD::SetSpeedLimitPct(c.default_speed_percent);
    const int pct = Settings("motor", false).GetInt("decor_speed", 30);
    decoration_speed.store(pct >= 30 && pct <= 55 && pct % 5 == 0 ? pct : 30);
    if (c.swap_lr || c.invert_left || c.invert_right || c.default_speed_percent != 100) {
        ESP_LOGI(TAG, "motor config restored: swap=%d invL=%d invR=%d speed=%d",
                 (int)c.swap_lr, (int)c.invert_left, (int)c.invert_right, c.default_speed_percent);
    }
    // 距离阈值不在这里恢复：DistanceGuard::Start() 会从 NVS 的 dist_guard
    // 命名空间读 obstacle_mm_v3 / fall_mm_v3（网页"保存阈值"写的就是那里）。
    // 原来这里读的是 "motor"/dist_obs —— 那对键从来没被真正写入过（read_write=false），
    // 所以阈值一直没能断电保存。
}

// 距离保护网页面板（web_server.cc 弱符号的强实现：保存阈值 + 实时状态 JSON）
extern "C" void OnDistanceGuardConfig(int obstacle_mm, int fall_mm) {
    // SetThresholds 内部已经以只读+写方式存到 NVS 的 dist_guard 命名空间
    // （obstacle_mm_v3 / fall_mm_v3，DistanceGuard::Start() 开机读回）。
    // 原来这里又往 "motor" 命名空间写 dist_obs/dist_fall —— 而且 read_write=false
    // 根本没写进去，纯属误导，删掉。
    DistanceGuard::Instance().SetThresholds(obstacle_mm, fall_mm);
    auto c = DistanceGuard::Instance().config();
    ESP_LOGI(TAG, "distance thresholds saved: obs<=%d fall>=%d",
             c.obstacle_mm, c.fall_mm);
}
extern "C" const char* GetDistanceGuardStatusJson() {
    return DistanceGuard::Instance().StatusCStr();
}

// ───────────────────────────────────────────────────────────────────
//  网页/语音动作的 C 接口（与应用层解耦，先提供最基本的驱动作实现）
//  direction 沿用编码：0=停 1=右转 2=后退 3=左转 4=前进
// ───────────────────────────────────────────────────────────────────
extern "C" void HandleMotorActionForApplication(int direction, int speed, int duration_ms, int priority) {
    StopBoardGreenFollow();
    ExploreRunner::Instance().Stop();   // 网页摇杆接管 → 先停探索
    auto& motor = Robot().motor();
    int steer = 0, throttle = 0;
    switch (direction) {
        case 1: steer = -100; throttle =  speed; break;
        case 2:               throttle = -speed; break;
        case 3: steer =  100; throttle =  speed; break;
        case 4:               throttle =  speed; break;
        default: motor.Stop(); return;
    }
    // 统一走电机内部自动停（板级 stop_timer_ 会和新动作抢，见 robot.move 注释）
    motor.Drive(steer, throttle, duration_ms > 0 ? (uint32_t)duration_ms : 0u);
    MarkMotorBusyForApp(duration_ms > 0 ? (uint32_t)duration_ms : 60000u);
}

// web 方向按钮（act 消息：move_forward/move_backward/turn_left/turn_right）
//   ⚠️ 之前一直是 weak 空符号（无实现）→ 按钮点了电机完全不动。
//   motor_action 语义（对齐 web_server.cc 调用）：1=前进 2=后退 3=左转 4=右转。
extern "C" void HandleMotorExecuteByEnum(int motor_action, int speed, int duration_ms) {
    StopBoardGreenFollow();
    ExploreRunner::Instance().Stop();   // 网页方向键接管 → 先停探索
    auto& motor = Robot().motor();
    int steer = 0, throttle = 0;
    switch (motor_action) {
        case 1:              throttle =  speed; break;   // move_forward 前进
        case 2:              throttle = -speed; break;   // move_backward 后退
        case 3: steer = -speed;                 break;   // turn_left 原地左转
        case 4: steer =  speed;                 break;   // turn_right 原地右转
        default: motor.Stop(); return;
    }
    motor.Drive(steer, throttle, duration_ms > 0 ? (uint32_t)duration_ms : 0u);
    MarkMotorBusyForApp(duration_ms > 0 ? (uint32_t)duration_ms : 60000u);
}

// 显式情感动作保留原用户动作；LLM 自动情绪只走 OnRobotAutoEmotion 的原地轻摆。
extern "C" void HandleMotorActionForEmotion(const char* emotion) {
    StopBoardGreenFollow();
    auto& motor = Robot().motor();
    if (!emotion) return;
    ExploreRunner::Instance().Stop();
    std::string e(emotion);
    const uint8_t fwd = 70, back = 50;
    if (e == "happy" || e == "loving" || e == "wake" || e == "wakeup") {
        motor.Execute(MOTOR_FORWARD, fwd, 200);
    } else if (e == "sad" || e == "crying") {
        motor.Execute(MOTOR_BACKWARD, back, 200);
    } else if (e == "angry" || e == "surprised" || e == "shocked") {
        // 两步序列（异步）：后撤 100ms → 前冲 150ms
        motor.PlaySequence("0,-80,100;0,80,150", 100);
    } else {
        motor.Stop();
    }
}

// C3 小车移植：舞蹈 = 四步一轮（前 300 / 原地左 250 / 原地右 250 / 后 300 = 1100ms）
//   duration_ms=0 → 一轮；否则循环拼段直到凑满（上限 15s，64 段）
extern "C" void HandleMotorActionForDanceFor(uint8_t speed, uint32_t duration_ms) {
    StopBoardGreenFollow();
    ExploreRunner::Instance().Stop();
    auto& motor = Robot().motor();
    int s = (int)speed;
    if (s < 1) s = 1;

    uint32_t target = (duration_ms == 0) ? 1100u : duration_ms;
    if (target > 15000u) target = 15000u;

    static const int kSegSteer[4]   = {   0, -100,  100,    0 };
    static const int kSegThrSign[4] = {   1,    0,    0,   -1 };
    static const int kSegMs[4]      = { 300,  250,  250,  300 };

    char steps[1100];
    int off = 0;
    uint32_t acc = 0;
    int idx = 0;
    while (acc < target && idx < 64) {
        uint32_t remain = target - acc;
        uint32_t ms = (uint32_t)kSegMs[idx & 3];
        if (ms > remain) ms = remain;
        if (ms < 100) break;   // 剩余不足一段 → 收工，避免尾段抖动

        int n = snprintf(steps + off, sizeof(steps) - (size_t)off, "%s%d,%d,%u",
                         (idx == 0) ? "" : ";",
                         kSegSteer[idx & 3],
                         kSegThrSign[idx & 3] * s,
                         (unsigned)ms);
        if (n <= 0 || off + n >= (int)sizeof(steps)) break;
        off += n;
        acc += ms;
        ++idx;
    }
    if (idx == 0) return;
    motor.PlaySequence(steps, 100);
}

DECLARE_BOARD(S3RobotV2Board);
