// C3 精简版 CarOledDisplay 实现 —— 不依赖 LVGL
// Framebuffer: 128*64 / 8 = 1024 字节
// 每个字节 8 个像素垂直方向（bit 0 = top, bit 7 = bottom）
// SSD1306 页面模式按页写，这里按列组织 1bpp 像素

#include "car_oled_display.h"
// 2026-11-10：换成 WorkBuddy 交付的 36 帧开机动画（脚本 scripts/gen_oled_assets.py 转换）
//   ⚠️ 已经转成**本工程 framebuffer 原生页格式**（byte=(y/8)*128+x, bit=y%8），
//      可以直接 memcpy 进 fb_；旧文件是行优先 MSB，需要逐像素，8fps 下太慢。
#include "boot_frames.h"
#include "clock_bitmaps.h"      // 待机时钟位图（行优先 MSB，用 DrawBitmap 画）


#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_netif.h>
#include <ctime>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <algorithm>

// 直接读取 14px / 1bpp 字库，使用 framebuffer 绘制中文。
#include "../managed_components/lvgl__lvgl/src/font/fmt_txt/lv_font_fmt_txt.h"  // 直接读字库数据表
#include "lvgl.h"

#define TAG "CarOledDisplay"

// 6x8 ASCII 字体（0x20~0x7E 完整可打印字符）
// 每个字符 6 字节，bit 1=亮
// 简化版：内嵌 96 字符表（参考 Roboto 6x8 公共域字体）
// 实际使用时，文件太大；这里用一个 6x8 工具子集（数字/字母/标点）
// 为了减少体积，我们用 5x7 字体 + 留 1px 间距的 6x8 网格

namespace {

void CopyMusicText(char* dest, size_t capacity, const char* source, bool multiline);

// 6x8 基础 ASCII 字体子集（数字 0-9 + 大写 A-Z + 部分符号 + 小写 a-z）
// 数据按行排列：8 行 × 1 字节 = 8 字节/字符；这里为了紧凑用 6 字节/字符
// 标准 6x8 字体（5x7 + 1px 间距）
// 仅含我们用得到的字符
constexpr uint8_t kFont5x7[][5] = {
    // '0' (0x30)
    {0x3E, 0x51, 0x49, 0x45, 0x3E},
    // '1' (0x31)
    {0x00, 0x42, 0x7F, 0x40, 0x00},
    // '2' (0x32)
    {0x42, 0x61, 0x51, 0x49, 0x46},
    // '3' (0x33)
    {0x21, 0x41, 0x45, 0x4B, 0x31},
    // '4' (0x34)
    {0x18, 0x14, 0x12, 0x7F, 0x10},
    // '5' (0x35)
    {0x27, 0x45, 0x45, 0x45, 0x39},
    // '6' (0x36)
    {0x3C, 0x4A, 0x49, 0x49, 0x30},
    // '7' (0x37)
    {0x01, 0x71, 0x09, 0x05, 0x03},
    // '8' (0x38)
    {0x36, 0x49, 0x49, 0x49, 0x36},
    // '9' (0x39)
    {0x06, 0x49, 0x49, 0x29, 0x1E},
    // ':' (0x3A)
    {0x00, 0x36, 0x36, 0x00, 0x00},
    // '-' (0x2D)
    {0x08, 0x08, 0x08, 0x08, 0x08},
    // '.' (0x2E)
    {0x00, 0x00, 0x60, 0x60, 0x00},
    // ' ' (0x20)
    {0x00, 0x00, 0x00, 0x00, 0x00},
    // 'A' (0x41)
    {0x7E, 0x11, 0x11, 0x11, 0x7E},
    // 'B' (0x42)
    {0x7F, 0x49, 0x49, 0x49, 0x36},
    // 'C' (0x43)
    {0x3E, 0x41, 0x41, 0x41, 0x22},
    // 'D' (0x44)
    {0x7F, 0x41, 0x41, 0x22, 0x1C},
    // 'E' (0x45)
    {0x7F, 0x49, 0x49, 0x49, 0x41},
    // 'F' (0x46)
    {0x7F, 0x09, 0x09, 0x09, 0x01},
    // 'G' (0x47)
    {0x3E, 0x41, 0x49, 0x49, 0x7A},
    // 'H' (0x48)
    {0x7F, 0x08, 0x08, 0x08, 0x7F},
    // 'I' (0x49)
    {0x00, 0x41, 0x7F, 0x41, 0x00},
    // 'J' (0x4A)
    {0x20, 0x40, 0x41, 0x3F, 0x01},
    // 'K' (0x4B)
    {0x7F, 0x08, 0x14, 0x22, 0x41},
    // 'L' (0x4C)
    {0x7F, 0x40, 0x40, 0x40, 0x40},
    // 'M' (0x4D)
    {0x7F, 0x02, 0x04, 0x02, 0x7F},
    // 'N' (0x4E)
    {0x7F, 0x04, 0x08, 0x10, 0x7F},
    // 'O' (0x4F)
    {0x3E, 0x41, 0x41, 0x41, 0x3E},
    // 'P' (0x50)
    {0x7F, 0x09, 0x09, 0x09, 0x06},
    // 'Q' (0x51)
    {0x3E, 0x41, 0x51, 0x21, 0x5E},
    // 'R' (0x52)
    {0x7F, 0x09, 0x19, 0x29, 0x46},
    // 'S' (0x53)
    {0x46, 0x49, 0x49, 0x49, 0x31},
    // 'T' (0x54)
    {0x01, 0x01, 0x7F, 0x01, 0x01},
    // 'U' (0x55)
    {0x3F, 0x40, 0x40, 0x40, 0x3F},
    // 'V' (0x56)
    {0x1F, 0x20, 0x40, 0x20, 0x1F},
    // 'W' (0x57)
    {0x3F, 0x40, 0x38, 0x40, 0x3F},
    // 'X' (0x58)
    {0x63, 0x14, 0x08, 0x14, 0x63},
    // 'Y' (0x59)
    {0x07, 0x08, 0x70, 0x08, 0x07},
    // 'Z' (0x5A)
    {0x61, 0x51, 0x49, 0x45, 0x43},
    // 'a' (0x61)
    {0x20, 0x54, 0x54, 0x54, 0x78},
    // 'b' (0x62)
    {0x7F, 0x48, 0x44, 0x44, 0x38},
    // 'c' (0x63)
    {0x38, 0x44, 0x44, 0x44, 0x20},
    // 'd' (0x64)
    {0x38, 0x44, 0x44, 0x48, 0x7F},
    // 'e' (0x65)
    {0x38, 0x54, 0x54, 0x54, 0x18},
    // 'f' (0x66)
    {0x08, 0x7E, 0x09, 0x01, 0x02},
    // 'g' (0x67)
    {0x0C, 0x52, 0x52, 0x52, 0x3E},
    // 'h' (0x68)
    {0x7F, 0x08, 0x04, 0x04, 0x78},
    // 'i' (0x69)
    {0x00, 0x44, 0x7D, 0x40, 0x00},
    // 'j' (0x6A)
    {0x20, 0x40, 0x44, 0x3D, 0x00},
    // 'k' (0x6B)
    {0x7F, 0x10, 0x28, 0x44, 0x00},
    // 'l' (0x6C)
    {0x00, 0x41, 0x7F, 0x40, 0x00},
    // 'm' (0x6D)
    {0x7C, 0x04, 0x18, 0x04, 0x78},
    // 'n' (0x6E)
    {0x7C, 0x08, 0x04, 0x04, 0x78},
    // 'o' (0x6F)
    {0x38, 0x44, 0x44, 0x44, 0x38},
    // 'p' (0x70)
    {0x7C, 0x14, 0x14, 0x14, 0x08},
    // 'q' (0x71)
    {0x08, 0x14, 0x14, 0x18, 0x7C},
    // 'r' (0x72)
    {0x7C, 0x08, 0x04, 0x04, 0x08},
    // 's' (0x73)
    {0x48, 0x54, 0x54, 0x54, 0x20},
    // 't' (0x74)
    {0x04, 0x3F, 0x44, 0x40, 0x20},
    // 'u' (0x75)
    {0x3C, 0x40, 0x40, 0x20, 0x7C},
    // 'v' (0x76)
    {0x1C, 0x20, 0x40, 0x20, 0x1C},
    // 'w' (0x77)
    {0x3C, 0x40, 0x30, 0x40, 0x3C},
    // 'x' (0x78)
    {0x44, 0x28, 0x10, 0x28, 0x44},
    // 'y' (0x79)
    {0x0C, 0x50, 0x50, 0x50, 0x3C},
    // 'z' (0x7A)
    {0x44, 0x64, 0x54, 0x4C, 0x44},
};

// 字符 → 字体索引
constexpr int kFontIdxSpace = 13;
constexpr int kFontIdxDash  = 11;
constexpr int kFontIdxDot   = 12;
constexpr int kFontIdxColon = 10;

int FontIdxForChar(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'Z') return 14 + (c - 'A');
    if (c >= 'a' && c <= 'z') return 40 + (c - 'a');
    if (c == ':') return kFontIdxColon;
    if (c == '-') return kFontIdxDash;
    if (c == '.') return kFontIdxDot;
    return kFontIdxSpace;
}

} // namespace

// ----------------------- 基础画图 -----------------------

void CarOledDisplay::Clear() {
    memset(fb_, 0, kFbSize);
    dirty_ = true;
}

void CarOledDisplay::SetPixel(int x, int y, bool on) {
    if (x < 0 || x >= kWidth || y < 0 || y >= kHeight) return;
    int byte = (y / 8) * kWidth + x;
    int bit  = y % 8;
    if (on) fb_[byte] |= (1 << bit);
    else    fb_[byte] &= ~(1 << bit);
}

void CarOledDisplay::DrawHLine(int x, int y, int w, bool on) {
    for (int i = 0; i < w; i++) SetPixel(x + i, y, on);
}

void CarOledDisplay::DrawRect(int x, int y, int w, int h, bool on) {
    DrawHLine(x, y, w, on);
    DrawHLine(x, y + h - 1, w, on);
    for (int i = 1; i < h - 1; i++) {
        SetPixel(x, y + i, on);
        SetPixel(x + w - 1, y + i, on);
    }
}

void CarOledDisplay::DrawFillRect(int x, int y, int w, int h, bool on) {
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
            SetPixel(x + i, y + j, on);
}

void CarOledDisplay::DrawLine(int x0, int y0, int x1, int y1, bool on) {
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        SetPixel(x0, y0, on);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void CarOledDisplay::DrawBitmap(int x, int y, int w, int h, const uint8_t* data) {
    // 数据格式：行优先，每行 (w/8) 字节，每像素 1 bit，**MSB-first**（bit7 = 每字节最左像素）
    // ⚠️ 关键 bug 修复：原代码用 (data[byte] >> bit) & 1（LSB-first）读，
    //    而 kEye* 位图是 MSB-first 编码的 —— 每位字节内左右翻转，圆形被打散成
    //    "鱼/蝴蝶结"碎片。用 Python 解码验证：MSB-first 下 kEyeNeutral 是标准圆形，
    //    LSB-first 下就是屏幕上看到的碎片图案。
    // ⚠️ 2026-11-10：w/8 改成 (w+7)/8。时钟位图宽度是 22/14/9/24，不是 8 的倍数，
    //    整数除法算成 2 字节会让每一行少读一字节 → 字形整体歪斜。
    const int bytes_per_row = (w + 7) / 8;
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            int byte = j * bytes_per_row + (i / 8);
            int bit  = 7 - (i % 8);
            bool on = (data[byte] >> bit) & 1;
            SetPixel(x + i, y + j, on);
        }
    }
}

void CarOledDisplay::DrawChar6x8(int x, int y, char c, bool on) {
    int idx = FontIdxForChar(c);
    const uint8_t* glyph = kFont5x7[idx];
    // 5x7 字体画在 (x, y) 处，底部对齐 y+7
    for (int col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < 7; row++) {
            if ((bits >> row) & 1) SetPixel(x + col, y + row, on);
        }
    }
}

int CarOledDisplay::DrawString6x8(int x, int y, const char* s, bool on) {
    int cx = x;
    while (*s) {
        DrawChar6x8(cx, y, *s, on);
        cx += 6;  // 5px 宽 + 1px 间距
        s++;
    }
    return cx - x;
}

// 缩放版 5x7 字体（每个像素 = scale x scale 块）
// scale=2 → 10x14 字，cell 12x16；scale=3 → 15x21 字，cell 18x24
// 用于待机时钟的大时间显示
void CarOledDisplay::DrawCharScaled(int x, int y, char c, int scale, bool on) {
    int idx = FontIdxForChar(c);
    const uint8_t* glyph = kFont5x7[idx];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < 7; row++) {
            if ((bits >> row) & 1) {
                for (int dy = 0; dy < scale; dy++) {
                    for (int dx = 0; dx < scale; dx++) {
                        SetPixel(x + col * scale + dx, y + row * scale + dy, on);
                    }
                }
            }
        }
    }
}

int CarOledDisplay::DrawStringScaled(int x, int y, const char* s, int scale, bool on) {
    int cx = x;
    while (*s) {
        DrawCharScaled(cx, y, *s, scale, on);
        cx += 6 * scale;  // 5px 字 + 1px 间距，整体缩放
        s++;
    }
    return cx - x;
}

// 3x5 数字小字体（紧凑型，仅数字和冒号）
namespace {
const uint8_t kFont3x5_digits[10][3] = {
    {0x7, 0x5, 0x7},  // 0
    {0x2, 0x7, 0x2},  // 1
    {0x5, 0x7, 0x5},  // 2 (实际 0x5, 0x5, 0x5 = 全亮不好)
    {0x5, 0x7, 0x5},  // 3
    {0x7, 0x2, 0x7},  // 4
    {0x7, 0x5, 0x5},  // 5
    {0x7, 0x5, 0x5},  // 6
    {0x1, 0x1, 0x7},  // 7
    {0x7, 0x5, 0x7},  // 8
    {0x7, 0x5, 0x7},  // 9
};
const uint8_t kColon[3] = {0x0, 0x2, 0x0};
} // namespace

void CarOledDisplay::DrawChar3x5(int x, int y, char c, bool on) {
    const uint8_t* g = nullptr;
    if (c >= '0' && c <= '9') g = kFont3x5_digits[c - '0'];
    else if (c == ':')        g = kColon;
    if (!g) return;
    for (int col = 0; col < 3; col++) {
        uint8_t bits = g[col];
        for (int row = 0; row < 3; row++) {  // 5 行但只用前 3 行
            if ((bits >> row) & 1) SetPixel(x + col, y + row, on);
        }
    }
}

int CarOledDisplay::DrawString3x5(int x, int y, const char* s, bool on) {
    int cx = x;
    while (*s) { DrawChar3x5(cx, y, *s, on); cx += 4; s++; }
    return cx - x;
}

// ----------------------- 推送 framebuffer -----------------------

void CarOledDisplay::PushFrame() {
    if (!panel_ || idle_power_save_)
        return;
    // SSD1306 1bpp 模式：esp_lcd_panel_draw_bitmap 每字节 8 个垂直像素
    // ⚠️ 2026-10-19 关键修复：原来不管返回值都 `dirty_ = false`。
    //   实测 I2C 偶发 NACK（"SSD1306_CMD_SET_COLUMN_RANGE failed"），
    //   失败那一帧被标成"已推送"，而时钟界面只在**分钟变化**时重绘 →
    //   屏幕就永远停在最后一张成功的画面上（用户看到"卡在 WiFi..."）。
    //   现在失败重试 3 次，仍失败就保留 dirty_，下个 tick 再试。
    // ── 脏矩形：只推变化的 page（SSD1306 1bpp，8 行 = 1 page = kWidth 字节）──
    constexpr int kPages = kHeight / 8;
    int pmin = -1, pmax = -1;
    if (need_full_push_) {
        // 整屏推，把屏幕上的随机残留一次性覆盖掉（见 .h 里 need_full_push_ 说明）
        pmin = 0;
        pmax = kPages - 1;
    } else {
        for (int p = 0; p < kPages; ++p) {
            if (memcmp(&fb_[p * kWidth], &fb_prev_[p * kWidth], kWidth) != 0) {
                if (pmin < 0) pmin = p;
                pmax = p;
            }
        }
        if (pmin < 0) {          // 画面没变化，一个字节都不用推
            dirty_ = false;
            return;
        }
    }

    const int y0 = pmin * 8;
    const int y1 = (pmax + 1) * 8;
    const int nbytes = (pmax - pmin + 1) * kWidth;
    memcpy(push_buf_, &fb_[pmin * kWidth], nbytes);

    for (int attempt = 0; attempt < 3; ++attempt) {
        esp_err_t err = esp_lcd_panel_draw_bitmap(panel_, 0, y0, kWidth, y1, push_buf_);
        if (err == ESP_OK) {
            // 只有确认推上去了，才把这一块记为"已同步"
            if (need_full_push_) {
                memcpy(fb_prev_, fb_, kFbSize);
                need_full_push_ = false;
            } else {
                memcpy(&fb_prev_[pmin * kWidth], &fb_[pmin * kWidth], nbytes);
            }
            push_bytes_acc_ += (uint32_t)nbytes;
            push_frames_acc_++;
            dirty_ = false;
            push_fail_streak_ = 0;
            return;
        }
        ESP_LOGW(TAG, "PushFrame failed (%s), retry %d/3", esp_err_to_name(err), attempt + 1);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    dirty_ = true;   // 没推上去，下个 tick 继续推
    push_fail_streak_++;   // 连续失败 → 板级 recovery 会重建 panel（花屏/掉线自愈）
}

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
bool CarOledDisplay::SetReleasePage(ReleasePage page) {
    if (!Lock()) return false;
    release_page_ = page;
    release_percent_.store(page == ReleasePage::Complete ? 100 : 0);
    release_until_ms_ = esp_timer_get_time() / 1000 + 10000;
    InvalidatePanelFrame();
    RenderTick();
    const bool shown = panel_ && !idle_power_save_ && !need_full_push_;
    Unlock();
    return shown;
}
#endif

bool CarOledDisplay::HasCriticalUi() const {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    if (release_page_ != ReleasePage::None) return true;
#endif
    return boot_anim_.load() || cfg_info_visible_ || act_code_visible_ || music_mode_.load() ||
           speaking_.load() || animated_mode_.load() || power_connected_active_ ||
           notice_until_ms_ > esp_timer_get_time() / 1000 ||
           (chat_text_mode_ && (chat_playing_ || chat_pending_));
}

bool CarOledDisplay::ApplyIdlePowerSave(bool enabled) {
    if (!panel_ || !refresh_timer_ || !refresh_task_)
        return false;
    if (idle_power_save_ != enabled) {
        const esp_err_t err = esp_lcd_panel_disp_on_off(panel_, !enabled);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "idle display %s failed: %s", enabled ? "off" : "on",
                     esp_err_to_name(err));
            return false;
        }
        // Record the actual panel state even if changing the timer fails below.
        idle_power_save_ = enabled;
        if (!enabled)
            InvalidatePanelFrame();
        ESP_LOGI(TAG, "idle display power save %s", enabled ? "enabled" : "disabled");
    }
    const uint64_t period_us = enabled ? 1000 * 1000 : 60 * 1000;
    if (refresh_period_us_ != period_us || !esp_timer_is_active(refresh_timer_)) {
        esp_err_t err = esp_timer_is_active(refresh_timer_)
                            ? esp_timer_restart(refresh_timer_, period_us)
                            : esp_timer_start_periodic(refresh_timer_, period_us);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "idle display timer failed: %s", esp_err_to_name(err));
            return false;
        }
        refresh_period_us_ = period_us;
    }
    return true;
}

bool CarOledDisplay::SetIdlePowerSave(bool enabled) {
    if (!lock_ || !Lock(100))
        return false;
    const bool critical = HasCriticalUi();
    const bool applied = ApplyIdlePowerSave(enabled && !critical);
    Unlock();
    if (applied && (!enabled || critical))
        RefreshTimerCb(this);
    // Wake first even when busy, then tell the board to restart its idle interval.
    return applied && !critical;
}

bool CarOledDisplay::InitializePanel(esp_lcd_panel_handle_t panel) {
    auto checked = [](esp_err_t err, const char* step) {
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "panel setup %s failed: %s", step, esp_err_to_name(err));
            return false;
        }
        return true;
    };
    // With no reset GPIO, reset() does not hardware-reset or power-cycle the panel.
    return checked(esp_lcd_panel_reset(panel), "reset") &&
           checked(esp_lcd_panel_init(panel), "init") &&
           checked(esp_lcd_panel_invert_color(panel, false), "invert") &&
           checked(esp_lcd_panel_mirror(panel, mirror_x_, mirror_y_), "mirror") &&
           checked(esp_lcd_panel_disp_on_off(panel, !idle_power_save_), "display power");
}

void CarOledDisplay::InvalidatePanelFrame() {
    need_full_push_ = true;
    dirty_ = true;
    last_clock_minute_ = -1;
    special_drawn_ = false;
    text_idle_state_ = -1;
    notice_drawn_ = false;
    chat_force_redraw_ = true;
    music_last_frame_ms_ = -1;
    power_connected_last_frame_ms_ = -1;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    boot_frame_pending_ = true;
#endif
    push_fail_streak_ = 0;
}

bool CarOledDisplay::ReinitializePanel() {
    if (!lock_ || !Lock(200)) {
        ESP_LOGW(TAG, "panel reinitialize skipped: display lock unavailable");
        return false;
    }
    if (!panel_) {
        ESP_LOGW(TAG, "panel reinitialize skipped: no existing panel");
        Unlock();
        return false;
    }

    // Even a partially completed init can invalidate the previous panel contents.
    need_full_push_ = true;
    dirty_ = true;
    const bool ok = InitializePanel(panel_);
    if (ok) {
        InvalidatePanelFrame();
    }
    Unlock();
    if (ok) {
        ESP_LOGI(TAG, "panel reinitialized in place, full frame queued");
    }
    return ok;
}

void CarOledDisplay::DetachPanel() {
    if (!Lock(200)) return;
    panel_ = nullptr;
    panel_io_ = nullptr;
    Unlock();
}

bool CarOledDisplay::NeedsPanelRepair() const {
    return panel_ == nullptr || push_fail_streak_.load() > 20;
}

// Publish borrowed candidate handles only after setup succeeds under the display lock.
bool CarOledDisplay::AttachPanel(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel) {
    if (!panel_io || !panel) {
        ESP_LOGW(TAG, "panel attach skipped: missing candidate handles");
        return false;
    }
    if (!lock_ || !Lock(200)) {
        ESP_LOGW(TAG, "panel attach skipped: display lock unavailable");
        return false;
    }
    if (panel_ || panel_io_) {
        ESP_LOGW(TAG, "panel attach skipped: display already has panel handles");
        Unlock();
        return false;
    }
    const bool ok = InitializePanel(panel);
    if (ok) {
        panel_io_ = panel_io;
        panel_ = panel;
        InvalidatePanelFrame();
    }
    Unlock();
    if (ok) {
        ESP_LOGI(TAG, "panel attached at runtime, full frame queued");
    }
    return ok;
}

bool CarOledDisplay::Lock(int timeout_ms) {
    if (!lock_) return true;
    return xSemaphoreTakeRecursive(lock_, timeout_ms == 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void CarOledDisplay::Unlock() {
    if (lock_) xSemaphoreGiveRecursive(lock_);
}

bool CarOledDisplay::ShowPowerConnected() {
    if (!Lock(100)) return false;
    if (boot_anim_.load() || cfg_info_visible_ || act_code_visible_ || !ApplyIdlePowerSave(false)) {
        Unlock();
        return false;
    }
    need_full_push_ = true;
    power_connected_start_ms_ = esp_timer_get_time() / 1000;
    power_connected_last_frame_ms_ = -1;
    power_connected_active_ = true;
    dirty_ = true;
    RefreshTimerCb(this);
    Unlock();
    return true;
}

void CarOledDisplay::EndPowerConnected() {
    power_connected_active_ = false;
    power_connected_last_frame_ms_ = -1;
    last_clock_minute_ = -1;
    text_idle_state_ = -1;
    music_last_frame_ms_ = -1;
    special_drawn_ = false;
    notice_drawn_ = false;
    chat_force_redraw_ = true;
    dirty_ = true;
}

void CarOledDisplay::RenderPowerConnected(int64_t elapsed_ms) {
    Clear();
    const int t = static_cast<int>(elapsed_ms);
    // Integer smoothstep gives the armor a mechanical settle, then retracts it.
    auto travel = [](int ms, int duration, int distance) {
        const int u = std::clamp(ms * 256 / duration, 0, 256);
        return distance * u * u * (768 - 2 * u) / (256 * 256 * 256);
    };
    const int retract = travel(t - 2500, 500, 42);
    const int panel_shift = 42 - travel(t, 500, 42) + retract;
    const int core_size =
        std::max(0, travel(t - 250, 450, 17) - travel(t - 2650, 350, 17));

    if (t < 2800) {
        DrawString6x8(34, 2, "POWER LINK");
        DrawHLine(3, 5, 23, true);
        DrawHLine(102, 5, 23, true);
        DrawFillRect(28, 4, 2, 3, true);
        DrawFillRect(98, 4, 2, 3, true);
    }

    // Mirrored chamfered plates, inset seams, fasteners and three vent slots.
    for (int side = 0; side < 2; ++side) {
        auto x = [side, panel_shift](int px) {
            return side == 0 ? px - panel_shift : 127 - px + panel_shift;
        };
        auto line = [&](int x0, int y0, int x1, int y1) {
            DrawLine(x(x0), y0, x(x1), y1, true);
        };
        line(6, 21, 11, 16);
        line(11, 16, 25, 16);
        line(25, 16, 30, 21);
        line(30, 21, 30, 44);
        line(30, 44, 25, 49);
        line(25, 49, 11, 49);
        line(11, 49, 6, 44);
        line(6, 44, 6, 21);
        line(9, 23, 13, 19);
        line(13, 19, 23, 19);
        line(9, 23, 9, 42);
        line(9, 42, 13, 46);
        line(13, 46, 23, 46);
        for (int y = 26; y <= 38; y += 6) {
            line(14, y, 23, y);
            line(14, y + 1, 20, y + 1);
        }
        SetPixel(x(26), 23, true);
        SetPixel(x(26), 42, true);
        line(12, 53, 27, 53);
        line(27, 53, 31, 49);
    }

    // Paired segmented conduits chase inward; they are not a charge gauge.
    if (t >= 500 && t < 2750) {
        const int phase = (t - 500) / 100;
        for (int i = 0; i < 4; ++i) {
            const int left = 32 + i * 4;
            const int right = 93 - i * 4;
            for (int y : {26, 38}) {
                DrawHLine(left, y, 3, true);
                DrawHLine(right, y, 3, true);
                if (i == phase % 4 || (phase > 0 && i == (phase - 1) % 4)) {
                    DrawHLine(left, y + 1, 3, true);
                    DrawHLine(right, y + 1, 3, true);
                    DrawHLine(left, y + 2, 3, true);
                    DrawHLine(right, y + 2, 3, true);
                }
            }
        }
    }

    if (core_size > 0) {
        const int r = core_size;
        const int c = r * 7 / 17;
        const int vx[8] = {64 - c, 64 + c, 64 + r, 64 + r,
                           64 + c, 64 - c, 64 - r, 64 - r};
        const int vy[8] = {32 - r, 32 - r, 32 - c, 32 + c,
                           32 + r, 32 + r, 32 + c, 32 - c};
        const int phase = std::max(0, t - 700) / 100;
        for (int i = 0; i < 8; ++i) {
            const int next = (i + 1) % 8;
            DrawLine(vx[i], vy[i], vx[next], vy[next], true);
            if (r == 17 && (i == phase % 8 || i == (phase + 4) % 8)) {
                DrawLine(vx[i] + (64 - vx[i]) / 6, vy[i] + (32 - vy[i]) / 6,
                         vx[next] + (64 - vx[next]) / 6,
                         vy[next] + (32 - vy[next]) / 6, true);
            }
        }
        if (r >= 13) {
            const int pulse = 9 + (phase % 4 == 0 ? 1 : 0);
            DrawLine(64, 32 - pulse, 64 + pulse, 32, true);
            DrawLine(64 + pulse, 32, 64, 32 + pulse, true);
            DrawLine(64, 32 + pulse, 64 - pulse, 32, true);
            DrawLine(64 - pulse, 32, 64, 32 - pulse, true);
            DrawTriangleFill(65, 26, 60, 33, 65, 33, true);
            DrawTriangleFill(63, 31, 68, 31, 63, 38, true);
        }
    }

    const int baseline = std::max(0, 43 - retract);
    DrawHLine(64 - baseline, 58, baseline * 2, true);
    for (int i = -2; i <= 2; ++i) {
        const int x = 64 + i * 16;
        if (std::abs(x - 64) < baseline) DrawLine(x, 57, x, 59, true);
    }
}

// 统一的渲染入口：20Hz timer 和主循环(UpdateAnimatedEmotion)都必须走这里。
// ⚠️ 之前有两条渲染路径且逻辑不一致：主循环那条漏了 music_mode_ 分支，
//    直接用 animated_mode_ 判断 → 放音乐时主循环每 tick 把表情画回去，
//    和 timer 画的音符交替出现，看起来就是"隐约能看到表情"。
void CarOledDisplay::RenderTick() {
    // Both callers hold lock_. Even main-loop ticks must not draw while asleep.
    // Keep a 1s notification timer so critical pages can wake without board polling.
    if (idle_power_save_) {
        if (!HasCriticalUi() || !ApplyIdlePowerSave(false))
            return;
    } else if (refresh_period_us_ != 60 * 1000) {
        // Retry a failed timer transition after the panel has already woken.
        if (!ApplyIdlePowerSave(false))
            return;
    }
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    if (release_page_ != ReleasePage::None) {
        const bool updating = release_page_ != ReleasePage::LowBattery;
        if (updating || esp_timer_get_time() / 1000 < release_until_ms_) {
            const int percent = release_percent_.load();
            if (dirty_ || need_full_push_ || percent != rendered_release_percent_) {
                rendered_release_percent_ = percent;
                Clear();
                auto line = [this](int y, const char* text) {
                    DrawUtf8String((kWidth - MeasureUtf8String(text)) / 2, y, text);
                };
                if (updating) {
                    char title[32];
                    snprintf(title, sizeof(title), "正在更新 %d%%", percent);
                    line(3, title);
                    DrawRect(12, 25, 104, 14, true);
                    DrawFillRect(14, 27, percent, 10, true);
                    line(45, "请勿关机");
                } else {
                    line(3, "发现新版本");
                    line(24, "电量不足50%");
                    line(45, "下次开机再更新");
                }
                PushFrame();
            }
            return;
        }
        release_page_ = ReleasePage::None;
        InvalidatePanelFrame();
    }
#endif
    const int battery = battery_info_.load();
    if (battery != battery_rendered_info_) {
        battery_rendered_info_ = battery;
        battery_pct_ = (battery & 0xff) - 1;
        battery_charging_ = (battery & 0x100) != 0;
        last_clock_minute_ = -1;
        text_idle_state_ = -1;
    }
    // Critical pages cancel rather than suspend the power-link overlay.
    if (power_connected_active_) {
        const int64_t now_ms = esp_timer_get_time() / 1000;
        const int64_t elapsed_ms = now_ms - power_connected_start_ms_;
        if (boot_anim_.load() || cfg_info_visible_ || act_code_visible_ ||
            elapsed_ms >= kPowerConnectedDurationMs) {
            EndPowerConnected();
        } else {
            if (power_connected_last_frame_ms_ < 0 ||
                now_ms - power_connected_last_frame_ms_ >= 100) {
                power_connected_last_frame_ms_ = now_ms;
                RenderPowerConnected(elapsed_ms);
            }
            if (dirty_) PushFrame();
            return;
        }
    }
    // ── 临时提示覆盖层（ShowNotice）──────────────────────────────
    //   优先级：低于验证码/配网引导（那两个必须停屏等用户抄/连），
    //   高于音乐/文字/表情/时钟 —— 提示就是要让人一眼看见。
    //   只在进入时画一次（notice_drawn_），不随 20Hz tick 反复推整屏。
    if (!act_code_visible_ && !cfg_info_visible_ && notice_until_ms_ != 0) {
        const int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms < notice_until_ms_) {
            if (!notice_drawn_) {
                notice_drawn_ = true;
                Clear();
                DrawHLine(0, 12, kWidth, true);
                int w = MeasureUtf8String(notice_text_);
                int x = (kWidth - w) / 2;
                if (x < 0) x = 0;
                DrawUtf8String(x, 26, notice_text_);
            }
            if (dirty_) PushFrame();
            return;    // 提示期间不画其他内容
        }
        notice_until_ms_ = 0;
        notice_drawn_ = false;
        dirty_ = true; // 提示结束 → 下一帧恢复常规界面
    }

    // 整屏信息页优先级最高：配网引导必须能看见（否则"按住 BOOT 重新配网"后
    //   屏上只有 WiFi...，用户不知道连哪个热点）；验证码更是必须停在屏上等抄。
    if (act_code_visible_ || cfg_info_visible_) {
        const bool config_scroll =
            !act_code_visible_ && (MeasureUtf8String(cfg_url_) > kWidth || cfg_lines_.size() > 3);
        if (!special_drawn_ || config_scroll) {
            special_drawn_ = true;
            if (act_code_visible_) {
                RenderActivationCode();
            } else {
                RenderWifiConfigInfo();
            }
        }
    } else if (boot_anim_.load()) {
        // Boot stays below config/activation pages. V2 throttles its procedural
        // face; application callbacks own stages and idle exits immediately.
        RenderBootAnim();
    } else if (music_mode_) {
        // 音乐：歌名、真实频谱、收到的歌词（音乐结束自动恢复）
        RenderMusic();
    } else if (chat_text_mode_) {
        // 💬 文字模式（双击 BOOT 或网页切换）：
        //   ⚠️ 整个模式**独占屏幕，任何情况下都不画表情**。
        //      原来的分支是 `chat_text_mode_ && chat_playing_` —— 没有对话在播
        //      时就掉到下面的 animated_mode_ 去画眼睛，于是"文字模式里还有表情"。
        //      现在没对话时画占位界面（聆听中.../说话中...）。
        CheckPendingChat();          // 排队的消息到点了就顶上来
        if (chat_playing_) {
            const bool advanced = AdvanceChatScroll();
            if (advanced || chat_force_redraw_) {
                RenderChatPlaying();
                chat_force_redraw_ = false;
            }
        } else if (animated_mode_) {
            // 活跃（listening / speaking）但还没有文字内容 → 显示状态提示。
            //   animated_mode_ 就是"活跃"标志：Application::HandleStateChangedEvent
            //   里按 `is_active = (listening || speaking)` 置位。
            //   只在"聆听/说话"切换时重绘一次 —— 20Hz 推整屏会挤占音频和测距的 I2C。
            const int st = speaking_.load() ? 1 : 0;
            if (st != text_idle_state_) {
                text_idle_state_ = st;
                RenderTextIdle();
            }
        } else {
            // 待机（idle）：显示时钟，同样**不画表情**。
            text_idle_state_ = -1;
            time_t now = time(nullptr);
            struct tm tm;
            localtime_r(&now, &tm);
            int min = tm.tm_hour * 60 + tm.tm_min;
            if (min != last_clock_minute_) {
                last_clock_minute_ = min;
                RenderClock();
            }
        }
    } else if (animated_mode_) {
        // 表情模式：保持 20Hz（眨眼动画需要 4 帧@50ms = 200ms 过渡）
        RenderFace();
    } else {
        special_drawn_ = false;   // 离开信息页 → 下次进来必须重画
        // 时钟模式：分钟变化才重绘（~1次/分钟）
        // 大幅省掉 fb 重绘 + I2C 1024 字节传输，腾出 CPU 给音频/网络
        // NTP 还没同步时 time=0 → min=0，跟 last_clock_minute_=-1 比起来仍触发
        // 一次渲染（显示 NTP...），之后保持不刷直到 NTP 同步
        time_t now = time(nullptr);
        struct tm tm;
        localtime_r(&now, &tm);
        int min = tm.tm_hour * 60 + tm.tm_min;
        if (min != last_clock_minute_) {
            last_clock_minute_ = min;
            RenderClock();
        }
    }
    if (dirty_) PushFrame();
}

// 到点了就把排队的消息顶上来（每 tick 查一次，见 RenderTick 的 chat 分支）
void CarOledDisplay::CheckPendingChat() {
    if (!chat_pending_) return;
    const int64_t now = esp_timer_get_time() / 1000;
    if (now < chat_lock_until_ms_) return;

    chat_pending_ = false;
    strncpy(chat_role_, chat_pending_role_, sizeof(chat_role_) - 1);
    chat_role_[sizeof(chat_role_) - 1] = 0;
    strncpy(chat_text_, chat_pending_text_, sizeof(chat_text_) - 1);
    chat_text_[sizeof(chat_text_) - 1] = 0;
    LayoutChatLines();
    chat_scroll_px_ = 0;
    chat_last_step_ms_ = now;
    chat_hold_until_ms_ = 0;
    chat_lock_until_ms_ = now + kChatMinShowMs;
    chat_playing_ = true;
    dirty_ = true;
    ESP_LOGI(TAG, "chat show queued role=%s lines=%d", chat_role_, chat_line_count_);
}

// esp_timer 回调（优先级 22）只置通知，绝不做 I2C —— 见 RefreshTaskEntry 注释
void CarOledDisplay::RefreshTimerCb(void* arg) {
    auto* self = static_cast<CarOledDisplay*>(arg);
    if (self->refresh_task_) xTaskNotifyGive(self->refresh_task_);
}

// 刷屏任务（优先级 3，低于音频/唤醒词）：
//   RenderTick 里 dirty_ 时会 PushFrame → I2C 写 1024B ≈ 23ms 阻塞。
//   原来这段阻塞跑在 esp_timer 任务里（优先级 22），每帧把 audio_input(8) 和
//   唤醒词按停 23ms，占用率 23%~46%，体感就是"唤醒慢、语音断续"。
//   挪到低优先级任务后，音频随时可以抢占这 23ms，波形不会再被切碎。
void CarOledDisplay::RefreshTaskEntry(void* arg) {
    auto* self = static_cast<CarOledDisplay*>(arg);
    // 优先级写 1：音频链路 input(8)/output(7)/codec(6) 都要能立刻抢占刷屏。
    //   日志里原来是写死的 "prio 3"，跟实际值对不上，排查时会误导。
    ESP_LOGI(TAG, "refresh task started (60ms tick, prio 1, dirty-rect push)");
    int frames = 0;
    int64_t last_report = esp_timer_get_time() / 1000;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (self->Lock(100)) {
            // Only this low-priority task computes FFT. Main-loop rendering can
            // read the resulting bars under the OLED lock, but never analyzes PCM.
            if (self->music_mode_.load()) {
                self->music_spectrum_.Update(esp_timer_get_time() / 1000);
            }
            self->RenderTick();
            self->Unlock();
            frames++;
        }
        // 每 30s 报一次刷屏帧数：<10 说明任务被饿死/卡住（屏幕会停住不动）
        int64_t now = esp_timer_get_time() / 1000;
        if (now - last_report >= 30000) {
            // panel=0x0 表示屏没初始化成功（PushFrame 直接 return，画面永远不变）
            // avg bytes/frame 用来验证脏矩形有没有真的生效：
            //   ~1024 = 每帧都在推整屏（等于没优化，表情多半每帧全屏重绘）
            //   ~256  以下 = 局部刷新正常，刷新率可以放心往上提
            int avg = 0;
            if (self->push_frames_acc_ > 0) {
                avg = (int)(self->push_bytes_acc_ / self->push_frames_acc_);
            }
            ESP_LOGI(TAG, "refresh alive: %d frames / 30s, avg %d B/frame, panel=%p",
                     frames, avg, self->panel_);
            frames = 0;
            self->push_bytes_acc_ = 0;
            self->push_frames_acc_ = 0;
            last_report = now;
        }
    }
}

// ----------------------- 待机时钟 -----------------------

// ── 顶部状态栏：左边日期，右边屏幕模式 ──
//   ⚠️ 原来这里是 "2026-10-22 THU" 居中，星期没有任何实际用途；
//      腾出来的位置改成显示当前模式（文字/表情），配合双击 BOOT 切换，
//      一眼就能看出现在是哪种。
//   时钟界面和文字模式的占位界面共用这一行，保证视觉一致。
void CarOledDisplay::RenderStatusBar() {
    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);

    char buf[32];
    if (clock_synced_) {
        snprintf(buf, sizeof(buf), "%02d-%02d", tm.tm_mon + 1, tm.tm_mday);
        DrawString6x8(2, 2, buf, true);
    }

    DrawBattery(110, 1);

    // 右侧模式指示用中文（font_noto_sans_basic_14_1 含汉字）。
    //   y 取 0 而不是 2：14px 字高比 6x8 的 ASCII 更占纵向空间，
    //   从 y=0 起画才能让字形墨迹落在分隔线(y=12)之上。
    const char* mode_txt = chat_text_mode_ ? "文字" : "表情";
    DrawUtf8String(62, 0, mode_txt);   // 电池挪到最右后，模式指示移到中间（互换）
}

// ── 文字模式下的占位界面（当前没有对话内容在播）──
//   ⚠️ 这个函数存在的意义就是"**绝不画表情**"：
//      原来 RenderTick 的文字分支只在 chat_playing_ 为真时才占屏，
//      没有对话时就掉进 animated_mode_ 去画眼睛 —— 用户反馈
//      "文字模式下还是能看到表情"。现在文字模式独占整块屏。
void CarOledDisplay::RenderTextIdle() {
    Clear();
    RenderStatusBar();
    DrawHLine(0, 12, kWidth, true);

    // 中间一行状态提示
    const char* msg = speaking_.load() ? "说话中..." : "聆听中...";
    const int w = MeasureUtf8String(msg);
    int x = (kWidth - w) / 2;
    if (x < 0) x = 0;
    DrawUtf8String(x, 26, msg);
}

void CarOledDisplay::RenderClock() {
    Clear();

    DrawBitmap(3, 1, WIFI_W, WIFI_H,
               wifi_connected_ ? &icon_wifi_full[0][0] : &icon_wifi_off[0][0]);
    DrawBattery(110, 1);
    if (!clock_synced_) {
        const char* text = wifi_connected_ ? "同步时间" : "连接网络";
        DrawUtf8String((kWidth - MeasureUtf8String(text)) / 2, 24, text);
        if (wifi_connected_)
            DrawStationIp(52);
        return;
    }

    time_t now = time(nullptr);
    struct tm tm;
    localtime_r(&now, &tm);

    char buf[32];

    // 日期（短格式 + 英文星期）：6x8 字体没有汉字，中文星期要用 14px 会撑破 12px 状态栏
    static const char* kWday[7] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
    snprintf(buf, sizeof(buf), "%02d-%02d %s", tm.tm_mon + 1, tm.tm_mday, kWday[tm.tm_wday % 7]);
    int dw = (int)strlen(buf) * 6;
    DrawString6x8((kWidth - dw) / 2, 2, buf, true);

    // 分隔虚线 — y=12
    for (int x = 0; x < kWidth; x += 2) SetPixel(x, 12, true);

    // ── 大时间 HH:MM：22x34 数字，y=14..47 ──
    //   x：8 / 34 / 冒号 61 / 72 / 98（左右各留 8px 对称）
    //   ⚠️ digit_*_0_9 是 [340][3]：每个字形 34 行 × 3 字节连续存放，
    //      第 d 个字形要从 &arr[d * DIGIT_H][0] 取，不能直接 arr[d]。
    const int dstep = DIGIT_H * 3;
    const uint8_t* dg = &digit_round_0_9[0][0];
    auto digit = [&](int d) -> const uint8_t* { return dg + d * dstep; };
    DrawBitmap(8,  14, DIGIT_W, DIGIT_H, digit(tm.tm_hour / 10));
    DrawBitmap(34, 14, DIGIT_W, DIGIT_H, digit(tm.tm_hour % 10));
    DrawBitmap(72, 14, DIGIT_W, DIGIT_H, digit(tm.tm_min / 10));
    DrawBitmap(98, 14, DIGIT_W, DIGIT_H, digit(tm.tm_min % 10));
    // 冒号：常亮（时钟只在分钟变化时重绘，做 1Hz 闪就得整屏每秒刷一次，不值）
    DrawFillRect(61, 22, 6, 6, true);
    DrawFillRect(61, 32, 6, 6, true);

    DrawStationIp(52);
}

void CarOledDisplay::DrawStationIp(int y) {
    char buf[32];
    esp_netif_ip_info_t ip = {};
    auto netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (wifi_connected_ && netif && esp_netif_get_ip_info(netif, &ip) == ESP_OK &&
        ip.ip.addr != 0) {
        snprintf(buf, sizeof(buf), IPSTR, IP2STR(&ip.ip));
    } else {
        snprintf(buf, sizeof(buf), "---");
    }
    int w = (int)strlen(buf) * 6;
    DrawString6x8((kWidth - w) / 2, y, buf, true);
}

// ── 开机动画：扫描WiFi → 连接WiFi(SSID) → 检查更新 → 同步时间 ──
//   V2 uses a procedural mechanical face throughout the real boot stages.
//   Other boards retain the pre-generated sequence (boot_frames.h):
//     0..9   机器人苏醒（播一次 ≈1.2s）
//     10..17 扫描 WiFi ｜ 18..25 连接 WiFi ｜ 26..33 检查更新/对时（各 8 帧循环）
//   帧已经是本工程 framebuffer 的页格式，直接 memcpy，不用逐像素画。
void CarOledDisplay::RenderBootAnim() {
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    const int64_t now_ms = esp_timer_get_time() / 1000;
    if (!boot_frame_pending_ && boot_last_frame_ms_ >= 0 &&
        now_ms - boot_last_frame_ms_ < 120)
        return;
    if (boot_stage_start_ms_ < 0)
        boot_stage_start_ms_ = now_ms;
    boot_last_frame_ms_ = now_ms;
    boot_frame_pending_ = false;
    Clear();
    RenderMechanicalBootFace(std::clamp(boot_stage_.load(), 0, 3),
                             now_ms - boot_stage_start_ms_);
    DrawMusicText(boot_title_, MeasureUtf8String(boot_title_), 34, now_ms - boot_text_start_ms_);
    // Keep received glyphs inside dedicated title and detail lanes.
    DrawFillRect(0, 48, kWidth, 16, false);
    DrawMusicText(boot_detail_, MeasureUtf8String(boot_detail_), 50, now_ms - boot_text_start_ms_);
    dirty_ = true;
#else
    Clear();

    static int64_t epoch_ms = 0;  // 首次调用时刻（近似的开机时刻）
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (epoch_ms == 0)
        epoch_ms = now_ms;
    int64_t t = now_ms - epoch_ms;

    constexpr int kFrameMs = 120;                // 8.3fps（说明里给的间隔）
    constexpr int64_t kIntroMs = 10 * kFrameMs;  // 0..9 播一次 ≈1.2s
    int fi;
    if (t < kIntroMs) {
        fi = (int)(t / kFrameMs);  // 0..9 机器人苏醒
    } else {
        int base;
        switch (boot_stage_.load()) {
            case 0:
                base = 10;
                break;  // 扫描 WiFi
            case 1:
                base = 18;
                break;  // 连接 WiFi
            default:
                base = 26;
                break;  // 检查更新 / 对时（复用下载动画）
        }
        fi = base + (int)(((t - kIntroMs) / kFrameMs) % 8);
    }
    if (fi < 0)
        fi = 0;
    if (fi >= BOOT_FRAME_COUNT)
        fi = BOOT_FRAME_COUNT - 1;
    // 帧已经是本工程页格式，整屏直接搬（1024B）
    memcpy(fb_, kBootFrames[fi], BOOT_FRAME_BYTES);
    // Keep the animated upper half; replace baked captions with live progress.
    DrawFillRect(0, 30, kWidth, 34, false);
    const int stage = std::clamp(boot_stage_.load(), 0, 3);
    for (int i = 0; i <= stage; ++i)
        DrawHLine(2 + i * 32, 30, 28, true);
    DrawUtf8String(std::max(0, (kWidth - MeasureUtf8String(boot_title_)) / 2), 32, boot_title_);
    if (stage == 3 && wifi_connected_) {
        DrawStationIp(52);
    } else {
        DrawMusicText(boot_detail_, MeasureUtf8String(boot_detail_), 48, t);
    }
    dirty_ = true;
#endif
}

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
void CarOledDisplay::RenderMechanicalBootFace(int stage, int64_t elapsed_ms) {
    const int phase = static_cast<int>((elapsed_ms / 120) % 24);
    const int gaze = stage == 0 ? (phase < 6 ? -4 : phase < 12 ? 0 : phase < 18 ? 4 : 0) : 0;
    // Mirrored brow blades lean inward over narrow, stepped optical apertures.
    for (int side = 0; side < 2; ++side) {
        auto line = [&](int x0, int y0, int x1, int y1, bool on = true) {
            DrawLine(side ? 127 - x0 : x0, y0, side ? 127 - x1 : x1, y1, on);
        };
        for (int row = 0; row < 4; ++row)
            line(15 + row, 5 + row, 57, 14 + row);
        line(12, 10, 17, 18);
        line(17, 24, 23, 29);
        line(23, 29, 49, 29);
        line(49, 29, 57, 23);
        line(23, 31, 36, 31);
        // The inner corner stays low: an angry visor rather than rounded eyes.
        for (int x = 21; x <= 54; ++x) {
            const int top = 14 + (x - 21) / 6;
            const int bottom = 24 - (x - 21) / 12;
            for (int y = top; y <= bottom; ++y)
                SetPixel(side ? 127 - x : x, y, true);
        }
        const int pupil = 37 + (side ? -gaze : gaze);
        line(pupil, 16, pupil, 23, false);
        line(pupil + 1, 16, pupil + 1, 23, false);
        line(25, 27, 33, 27);
        if (stage == 1) {
            const int inset = phase % 8 < 4 ? 0 : 1;
            line(8 + inset, 14, 8 + inset, 24);
            line(8 + inset, 14, 11 + inset, 14);
            line(8 + inset, 24, 11 + inset, 24);
        } else if (stage == 2) {
            const int sweep = 24 + (phase % 12) * 2;
            line(sweep, 16, sweep, 24, false);
            line(sweep - 1, 2, sweep + 1, 2);
        } else if (stage == 3) {
            const int tick = phase % 8;
            for (int i = 0; i < 3; ++i)
                line(40 + i * 5, 2, 40 + i * 5, i == tick % 3 ? 4 : 2);
        }
    }
    DrawLine(61, 21, 63, 23, true);
    DrawLine(66, 21, 64, 23, true);
}
#endif

void CarOledDisplay::SetBootStage(int stage, const char* title, const char* detail) {
    if (!Lock())
        return;
#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
    const int64_t now_ms = esp_timer_get_time() / 1000;
    bool changed = false;
    if (stage >= 0 && stage != boot_stage_.load()) {
        boot_stage_start_ms_ = now_ms;
        changed = true;
    }
    char next_title[sizeof(boot_title_)];
    char next_detail[sizeof(boot_detail_)];
    CopyMusicText(next_title, sizeof(next_title), title ? title : boot_title_, false);
    CopyMusicText(next_detail, sizeof(next_detail), detail, false);
    if (strcmp(next_title, boot_title_) != 0 || strcmp(next_detail, boot_detail_) != 0) {
        memcpy(boot_title_, next_title, strlen(next_title) + 1);
        memcpy(boot_detail_, next_detail, strlen(next_detail) + 1);
        boot_text_start_ms_ = now_ms;
        changed = true;
    }
    boot_frame_pending_ = boot_frame_pending_ || changed;
    if (stage >= 0)
        boot_stage_ = stage;
#else
    if (stage >= 0)
        boot_stage_ = stage;
    if (title) {
        strncpy(boot_title_, title, sizeof(boot_title_) - 1);
        boot_title_[sizeof(boot_title_) - 1] = 0;
    }
    if (detail) {
        strncpy(boot_detail_, detail, sizeof(boot_detail_) - 1);
        boot_detail_[sizeof(boot_detail_) - 1] = 0;
    } else
        boot_detail_[0] = 0;
#endif
    dirty_ = true;
    Unlock();
}

void CarOledDisplay::ExitBootAnim() {
    if (!Lock())
        return;
    boot_anim_ = false;
    last_clock_minute_ = -1;
    dirty_ = true;
    Unlock();
}

// ----------------------- 整屏信息页 -----------------------

// 配网引导：热点名 + 配网页地址（进入 AP 模式时由板级 SetWifiConfigInfo 显示）
void CarOledDisplay::RenderWifiConfigInfo() {
    Clear();

    const char* l1 = "请连接热点";
    DrawUtf8String((kWidth - MeasureUtf8String(l1)) / 2, 2, l1);

    const int64_t elapsed = esp_timer_get_time() / 1000 - cfg_start_ms_;
    DrawWrappedPage(cfg_ssid_, cfg_lines_, 16, 2, elapsed);
    DrawMusicText(cfg_url_, MeasureUtf8String(cfg_url_), 48, elapsed);
}

// 激活验证码：6 位用 3x 放大（108px 宽），更长的自动降到 2x
void CarOledDisplay::RenderActivationCode() {
    Clear();

    const char* title = "验证码";
    DrawUtf8String((kWidth - MeasureUtf8String(title)) / 2, 2, title);

    int n = (int)strlen(act_code_);
    int scale = (n * 6 * 3 <= kWidth) ? 3 : 2;
    int w = n * 6 * scale;
    int x = (kWidth - w) / 2;
    DrawStringScaled(x < 0 ? 0 : x, 22, act_code_, scale, true);

    // ⚠️ 提示语用纯中文：14px 普惠字库的 ASCII 覆盖不可靠，混排可能出空白
    const char* hint = "输入到控制台";
    DrawUtf8String((kWidth - MeasureUtf8String(hint)) / 2, 46, hint);
}

// ----------------------- 表情 -----------------------

// ══════════════════════════════════════════════════════════════════════════════
//  RoboEyes 适配层 —— 眼睛直接复用 yyxc 那套 FluxGarage RoboEyes
//
//  那个库全程只用到 4 个绘图方法 + millis()/random() 两个 Arduino 运行时函数，
//  所以补齐这两样和一个极简后端，就能原封不动用它的眼睛：
//  大小(28x28) / 形状(圆角矩形) / 情绪(mood + position + 各种动画) 跟 yyxc 完全一致。
//
//  ⚠️ 这两个宏必须留到本文件末尾：RoboEyes 是模板，成员函数在被调用处才实例化，
//     提前 #undef 会编译失败。esp_random() 不受影响（标识符不同）。
//  ⚠️ random(n) 里必须判 0：库里会对可能为 0 的变化量取模，%0 在 ESP32 上直接异常
//
//  头文件用项目自带的 vendored 版 third_party/roboeyes/ —— display/roboeyes_adapter.cc
//  （给 LVGL 用的）用的就是这一份，还比 Arduino 库那版新（多了 LOVING/SURPRISED/SLEEPY）。
//  ⚠️ FluxGarage RoboEyes 是 GPL-3.0。
//  ⚠️ 它的成员初始化顺序有问题（spaceBetweenDefault 声明在使用它的 eyeLxDefault 之后）
//     → 构造时是 UB，所以 main/CMakeLists.txt 里对 oled_display.cc 也加了
//     -Wno-maybe-uninitialized -Wno-reorder，跟官方对 adapter 的处理一致。
//     UB 造成的"默认坐标算错"由 InitRoboEyes() 手动重设坐标覆盖掉。
// ══════════════════════════════════════════════════════════════════════════════
typedef uint8_t byte;
#define millis()   ((unsigned long)(esp_timer_get_time() / 1000ULL))
#define random(n)  ((unsigned long)((n) ? (esp_random() % (unsigned long)(n)) : 0UL))
#include "third_party/roboeyes/src/FluxGarage_RoboEyes.h"

// RoboEyes 的图形后端。清屏/推屏由 RenderTick 统一管（本项目只有一条渲染入口），
// 所以 clearDisplay / display 故意留空
class OledGfx {
public:
    OledGfx(CarOledDisplay* d) : disp_(d) {}
    void clearDisplay() {}
    void display()      {}
    void fillRoundRect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color) {
        disp_->DrawRoundRectFill(x, y, w, h, r, color != 0);
    }
    void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color) {
        disp_->DrawTriangleFill(x0, y0, x1, y1, x2, y2, color != 0);
    }
private:
    CarOledDisplay* disp_;
};

void CarOledDisplay::InitRoboEyes() {
    delete eyes_;  eyes_ = nullptr;
    delete gfx_;   gfx_  = nullptr;
    gfx_  = new OledGfx(this);
    eyes_ = new RoboEyes<OledGfx>(*gfx_);
    // 128x40 + 50fps。⚠️ 高度故意传 40 而不是 64：
    //   RoboEyes 的 screenHeight 只用来算 idle 随机张望的范围
    //   （getScreenConstraint_Y = screenHeight - 眼睛高），传 64 会让眼睛跑到
    //   y=28 直接压到嘴上；传 40 就把它的活动范围锁死在上半屏。
    eyes_->begin(128, 40, 50);
    eyes_->setWidth(28, 28);
    // ⚠️ begin() 和 setWidth() 都**不重算**默认坐标：那些默认值在构造函数里
    //    已经按初始的 36x36 算死了。不手动摆位置会出两个问题：
    //      ① 变 28 宽后整体偏左 8px   ② 垂直按 64 行居中(y=14)，会盖住嘴
    //    所以这里显式摆正：宽 28 + 间距 10 → 居中起点 x=31；顶部 y=4
    eyes_->eyeLxDefault = eyes_->eyeLx = eyes_->eyeLxNext = 31;
    eyes_->eyeLyDefault = eyes_->eyeLy = eyes_->eyeLyNext = 4;
    eyes_->eyeRxDefault = eyes_->eyeRx = eyes_->eyeRxNext = 69;   // 31 + 28 + 10
    eyes_->eyeRyDefault = eyes_->eyeRy = eyes_->eyeRyNext = 4;
    eyes_->setAutoblinker(ON);
    eyes_->setMood(DEFAULT);
    ApplyRoboEmotion(emotion_idx_.load());
}

// emotion idx → RoboEyes 的 mood / 视线 / 动画
// ⚠️ 每个分支都全量重设所有开关（照 yyxc 的 drawFace 写法）：
//    否则上一个情绪的 flicker / curiosity / sweat 会残留到下一个情绪上
void CarOledDisplay::ApplyRoboEmotion(int idx) {
    if (!eyes_) return;
    RoboEyes<OledGfx>* e = eyes_;
    e->setWidth(28, 28);
    e->setSweat(false);
    e->setCuriosity(false);
    e->setHFlicker(false, 0);
    e->setVFlicker(false, 0);
    // ⚠️ idle 默认一律关闭：idle 会每隔几秒把眼睛目标位置设成
    //    random(getScreenConstraint_X()) = random(0..62)，也就是眼睛自己跑到屏幕
    //    左边或右边"乱瞟"——用户反馈"默认眼睛向右看"就是它干的。
    //    用户要的默认状态是「在中间、看着你」，所以这里统一关掉。
    //    以后想要"发呆乱看"的效果，再单独对某个情绪 setIdleMode(true, ...)。
    e->setIdleMode(false);
    switch (idx) {
        case 1:  // happy：笑眼 + 笑动画
            e->setMood(HAPPY);    e->setPosition(DEFAULT); e->setIdleMode(false);
            e->anim_laugh();      break;
        case 2:  // sad：眼皮下垂 + 往下看
            e->setMood(TIRED);    e->setPosition(S);       e->setIdleMode(false); break;
        case 3:  // thinking：往上看 + 好奇（外侧那只眼睛放大）
            e->setMood(DEFAULT);  e->setPosition(N);       e->setCuriosity(true); e->setIdleMode(false); break;
        case 4:  // listening：正视中间 + 外侧眼睛微微放大（专注听你说话，而不是看别处）
            e->setMood(DEFAULT);  e->setPosition(DEFAULT); e->setCuriosity(true); e->setIdleMode(false); break;
        case 5:  // speaking：轻微垂直抖动（像在讲话）
            e->setMood(DEFAULT);  e->setPosition(DEFAULT); e->setVFlicker(true, 3); e->setIdleMode(false); break;
        case 6:  // surprised：眼睛放大到 34 + 好奇
            e->setMood(DEFAULT);  e->setPosition(DEFAULT); e->setCuriosity(true);
            e->setWidth(34, 34);
            e->eyeLxNext = 25;    // 变宽后要重算居中：setPosition() 是按"当前"宽度算的，
                                  // 此时宽度还是 28 → 不加这行会偏右 6px
            break;
        case 7:  // angry：怒眉 + 横向抖动
            e->setMood(ANGRY);    e->setPosition(DEFAULT); e->setHFlicker(true, 2); e->setIdleMode(false); break;
        default: // neutral：默认圆眼，正视中间（不开 idle，见上方说明）
            e->setMood(DEFAULT);  e->setPosition(DEFAULT); e->setIdleMode(false); break;
    }
}

void CarOledDisplay::RenderFace() {
    Clear();

    int idx = emotion_idx_.load();
    if (idx < 0 || idx >= 8) idx = 0;      // 情绪从 6 种扩展到 8 种（新增 惊讶 / 生气）

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (boot_ms_ == 0) boot_ms_ = now_ms;
    uint32_t rel = now_ms - boot_ms_;

    // ── 眼睛：整套复用 C3 车同款 FluxGarage RoboEyes ──
    //   眨眼 / idle 随机张望 / 情绪动画全部在库里自己跑（InitRoboEyes 配置
    //   与 C3 车逐字一致：begin(128,40,50)、setWidth(28,28)、y=4）。
    if (!eyes_) InitRoboEyes();
    if (eyes_) eyes_->update();

    // ── 嘴：方形圆角块（C3 原版），说话时开合 ──
    //   speaking_ 由 Application 状态机 SetSpeaking 驱动（2026-11-08 接通）。
    DrawMouth(kWidth / 2, 47, idx, rel, speaking_.load());

    // ⚠️ 表情模式不放 status_text_（6x8 字体无中文字形，会画成实心方块）。
    (void)status_text_;
}

// ── 表情渲染（原版风格，用户拍板保留）──────────────────────────────────
// 眼睛：统一形状（饱满的圆角方块——指数 0.42 让它介于椭圆和矩形之间，更有神）
//   ⚠️ 故意没有 bend 弯曲参数：弯成线条会让眼睛形状跳变，看着不像同一张脸。
//   情绪和眨眼全部靠"这颗方块缩放到多高"来表达（高度由 EmotionFace 算好传入）。
void CarOledDisplay::DrawEyeShape(int cx, int cy, int w, int h) {
    if (w < 2 || h < 1) return;
    const int half = w / 2;
    const float hh = h / 2.0f;
    for (int dx = -half; dx <= half; dx++) {
        float t = (float)dx / half;           // -1 .. 1
        float k = 1.0f - t * t;               // 中间 1，两端 0
        if (k < 0) k = 0;
        int col_h = (int)(hh * 2.0f * powf(k, 0.42f));
        if (col_h < 1) col_h = 1;
        DrawFillRect(cx + dx, cy - col_h / 2, 1, col_h, true);
    }
}

// 嘴：所有情绪共用同一个「实心圆角矩形」—— 用户拍板恢复（方形，不是一条线）。
//   只有说话时做轻微开合（否则说话时整张脸是静止的），形状本身不变。
void CarOledDisplay::DrawMouth(int cx, int y, int idx, uint32_t rel_ms, bool talking) {
    (void)idx;
    (void)rel_ms;   // 开合相位已由 EmotionFace 的 t_ms 驱动（沿用 330ms 周期）
    int mw = 11;                      // 嘴宽：接近正方形的比例
    int mh = 9;                       // 嘴高
    if (talking) {
        static const int kH[3] = {6, 9, 11};
        static const int kW[3] = {13, 11, 10};
        int t = (int)((esp_timer_get_time() / 1000 / 110) % 3);
        mh = kH[t];
        mw = kW[t];
    }
    DrawRoundRectFill(cx - mw / 2, y - mh / 2, mw, mh, 3);
}

// 实心圆角矩形（眼睛/嘴都用；角半径 r，自动收敛到合法范围）
void CarOledDisplay::DrawRoundRectFill(int x, int y, int w, int h, int r, bool on) {
    if (w <= 0 || h <= 0) return;
    if (r < 1) { DrawFillRect(x, y, w, h, on); return; }
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    DrawFillRect(x, y + r, w, h - 2 * r, on);             // 中间主体
    for (int j = 0; j < r; j++) {                          // 上下各 r 行圆角
        int dy = r - 1 - j;
        int dx = (int)(r - sqrtf((float)(r * r - dy * dy)) + 0.5f);
        if (dx < 0) dx = 0;
        if (2 * dx >= w) continue;
        DrawHLine(x + dx, y + j, w - 2 * dx, on);
        DrawHLine(x + dx, y + h - 1 - j, w - 2 * dx, on);
    }
}

// 实心三角形（扫描线填充）。RoboEyes 用它画上下眼睑——
// ⚠️ 传 BGCOLOR(0) 时是"把眼睛切掉一块"，所以必须支持 on=false，不能只会画白
void CarOledDisplay::DrawTriangleFill(int x0, int y0, int x1, int y1, int x2, int y2, bool on) {
    const int vx[3] = {x0, x1, x2};
    const int vy[3] = {y0, y1, y2};
    int minY = vy[0], maxY = vy[0];
    for (int k = 1; k < 3; k++) {
        if (vy[k] < minY) minY = vy[k];
        if (vy[k] > maxY) maxY = vy[k];
    }
    for (int y = minY; y <= maxY; y++) {
        int lo = 100000, hi = -100000;
        for (int k = 0; k < 3; k++) {
            int ay = vy[k], by = vy[(k + 1) % 3];
            int ax = vx[k], bx = vx[(k + 1) % 3];
            if (ay == by) continue;                        // 水平边：与该行无交点
            if (y < (ay < by ? ay : by) || y > (ay > by ? ay : by)) continue;
            int xi = ax + (y - ay) * (bx - ax) / (by - ay);
            if (xi < lo) lo = xi;
            if (xi > hi) hi = xi;
        }
        if (lo <= hi) DrawHLine(lo, y, hi - lo + 1, on);
    }
}

// 实心椭圆（逐行扫描填充）
void CarOledDisplay::DrawEllipseFill(int cx, int cy, int a, int b) {
    if (a <= 0 || b <= 0) return;
    for (int dy = -b; dy <= b; dy++) {
        float t = 1.0f - (float)(dy * dy) / (float)(b * b);
        if (t < 0) t = 0;
        int w = (int)(a * sqrtf(t));
        DrawHLine(cx - w, cy + dy, 2 * w + 1, true);
    }
}

#if CONFIG_BOARD_TYPE_S3_ROBOT_V2
#include "cbin_font.h"
extern const uint8_t common_font_start[] asm("_binary_font_noto_sans_common_14_1_bin_start");

static const lv_font_t* OledTextFont() {
    // The basic font covers static UI strings only; lyrics need the common charset.
    // CBIN keeps bitmaps in flash and allocates descriptors once for the device lifetime.
    static const lv_font_t* font = []() {
        lv_font_t* loaded = cbin_font_create(const_cast<uint8_t*>(common_font_start));
        ESP_ERROR_CHECK(loaded ? ESP_OK : ESP_ERR_NO_MEM);
        const auto* fd = static_cast<const lv_font_fmt_txt_dsc_t*>(loaded->dsc);
        ESP_ERROR_CHECK(fd->bpp == 1 && fd->bitmap_format == 0 && fd->stride == 0
                            ? ESP_OK
                            : ESP_ERR_NOT_SUPPORTED);
        ESP_LOGI(TAG, "OLED common Chinese font ready (14px, 1bpp)");
        return loaded;
    }();
    return font;
}
#else
extern const lv_font_t font_noto_sans_basic_14_1;
static const lv_font_t* OledTextFont() { return &font_noto_sans_basic_14_1; }
#endif

// ⚠️ 绝不能调 lvgl 的 lv_font_get_glyph_bitmap()：它在 lv_font.c:55 会把
//    req_raw_bitmap 强制清 0 走 A8 转换，需要一个 draw_buf，而 C3 上 lvgl
//    根本没初始化（本文件是非 LVGL 的纯 framebuffer 实现）→ 传 NULL 直接崩。
//    所以绘制时只读字库数据表，不调用 LVGL 的位图转换或绘制接口。
// unicode → glyph id（照 lvgl 的 get_glyph_dsc_id，覆盖字库实际用到的格式）
static uint32_t LookupGlyphId(const lv_font_fmt_txt_dsc_t* fd, uint32_t uni) {
    for (uint16_t i = 0; i < fd->cmap_num; i++) {
        const lv_font_fmt_txt_cmap_t* cm = &fd->cmaps[i];
        if (uni < cm->range_start) continue;
        uint32_t rcp = uni - cm->range_start;                  // 相对码点
        if (rcp >= cm->range_length) continue;

        if (cm->type == LV_FONT_FMT_TXT_CMAP_FORMAT0_TINY) {
            return cm->glyph_id_start + rcp;
        }
        if (cm->type == LV_FONT_FMT_TXT_CMAP_FORMAT0_FULL) {
            // ⚠️ FORMAT0 系列的 glyph_id_ofs_list 是 uint8_t*（SPARSE 系列才是 uint16_t*），
            //    弄错会把字形查串（见 lv_font_fmt_txt.h:99-102 的规范）
            const uint8_t* ol = (const uint8_t*)cm->glyph_id_ofs_list;
            // 偏移为 0 且不是区间首字符 → 这个字在字库里是缺的（lvgl 的判定方式）
            if (ol[rcp] == 0 && uni != cm->range_start) continue;
            return cm->glyph_id_start + ol[rcp];
        }
        if (cm->type == LV_FONT_FMT_TXT_CMAP_SPARSE_TINY ||
            cm->type == LV_FONT_FMT_TXT_CMAP_SPARSE_FULL) {
            // ⚠️ SPARSE 必须二分：中文那张 cmap 有 8000+ 项，
            //    线性扫一遍每次要几千次比较，20Hz 重绘歌名会明显吃 CPU
            //    （lvgl 自己也是用 bsearch）
            const uint16_t* ul = cm->unicode_list;
            int lo = 0, hi = (int)cm->list_length - 1, idx = -1;
            while (lo <= hi) {
                int mid = (lo + hi) >> 1;
                uint16_t v = ul[mid];
                if (v == rcp) { idx = mid; break; }
                if (v < rcp) lo = mid + 1; else hi = mid - 1;
            }
            if (idx < 0) continue;
            if (cm->type == LV_FONT_FMT_TXT_CMAP_SPARSE_TINY) {
                return cm->glyph_id_start + idx;
            }
            const uint16_t* ol = (const uint16_t*)cm->glyph_id_ofs_list;
            return cm->glyph_id_start + ol[idx];
        }
    }
    return 0;      // 0 = 没这个字（字库保留项，无墨迹）
}

// 字形的纵向相对偏移。只取相对量，就不用纠结 lvgl 各版本 ofs_y 的语义差异
static inline int GlyphTop(const lv_font_fmt_txt_glyph_dsc_t* gd) {
    return -(int)gd->box_h - (int)gd->ofs_y;
}

// 画一个字符：top = 字形顶部（由 DrawUtf8String 对齐后传进来）
int CarOledDisplay::DrawUtf8Char(int x, int top, uint32_t uni) {
    const lv_font_t* f = OledTextFont();
    const lv_font_fmt_txt_dsc_t* fd = (const lv_font_fmt_txt_dsc_t*)f->dsc;
    uint32_t gid = LookupGlyphId(fd, uni);
    if (!gid) return 0;
    const lv_font_fmt_txt_glyph_dsc_t* gd = &fd->glyph_dsc[gid];
    if (gd->box_w == 0 || gd->box_h == 0) return gd->adv_w >> 4;   // 空格等
    if (gd->box_w > 32 || gd->box_h > 32) return gd->adv_w >> 4;   // 异常数据兜底，防读越界

    const uint8_t* bmp = &fd->glyph_bitmap[gd->bitmap_index];
    // ⚠️ lv_font_conv 生成的 1bpp 位图是**连续位流**：像素 (i,j) 在 bit = j*box_w + i，
    //    行与行之间还会共用同一个字节（**不是**每行按字节对齐！）。
    //    证据：'!' 是 2x10 = 20 bit = 3 字节，而不是按行对齐的 10 字节。
    //    按"每行字节跨度"去解会得到一片随机点（字形彻底不可辨）。
    for (int j = 0; j < gd->box_h; j++) {
        for (int i = 0; i < gd->box_w; i++) {
            uint32_t bit = (uint32_t)j * gd->box_w + i;
            if ((bmp[bit >> 3] >> (7 - (bit & 7))) & 1) {
                SetPixel(x + gd->ofs_x + i, top + j, true);
            }
        }
    }
    return gd->adv_w >> 4;                            // adv_w 是 28.4 定点
}

// 量一行 UTF-8（中文/ASCII 混合）的像素宽度。
//   DrawUtf8String 是"边画边得到宽度"，要先把整行居中就必须能单独量。
int CarOledDisplay::MeasureUtf8String(const char* s) {
    if (!s) return 0;
    const lv_font_t* f = OledTextFont();
    const lv_font_fmt_txt_dsc_t* fd = (const lv_font_fmt_txt_dsc_t*)f->dsc;
    if (fd->bpp != 1) return (int)strlen(s) * 7;

    int w = 0;
    const uint8_t* p = (const uint8_t*)s;
    while (*p) {
        uint32_t uni = 0;
        int len = 1;
        if      ((*p & 0x80) == 0)    { uni = *p; len = 1; }
        else if ((*p & 0xE0) == 0xC0) { uni = ((uint32_t)(p[0] & 0x1F) <<  6) | (p[1] & 0x3F); len = 2; }
        else if ((*p & 0xF0) == 0xE0) { uni = ((uint32_t)(p[0] & 0x0F) << 12) | ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F); len = 3; }
        else if ((*p & 0xF8) == 0xF0) { uni = ((uint32_t)(p[0] & 0x07) << 18) | ((uint32_t)(p[1] & 0x3F) << 12) | ((uint32_t)(p[2] & 0x3F) << 6) | (p[3] & 0x3F); len = 4; }
        else { p++; continue; }

        uint32_t gid = LookupGlyphId(fd, uni);
        if (gid) {
            const lv_font_fmt_txt_glyph_dsc_t* gd = &fd->glyph_dsc[gid];
            w += gd->adv_w >> 4;              // adv_w 是 28.4 定点
        } else {
            w += 7;                            // 缺字：按半角估，别把行挤歪
        }
        p += len;
    }
    return w;
}

// UTF-8 字符串（中文/ASCII 混合），返回实际占用宽度
int CarOledDisplay::DrawUtf8String(int x, int y, const char* s) {
    if (!s) return 0;
    const lv_font_t* f = OledTextFont();
    const lv_font_fmt_txt_dsc_t* fd = (const lv_font_fmt_txt_dsc_t*)f->dsc;
    if (fd->bpp != 1) return 0;            // 只处理 1bpp（本字库就是 1bpp）

    // 1) 解码 UTF-8（一次最多 32 字，够一行 128px 了）
    uint32_t unis[32];
    int n = 0;
    const uint8_t* p = (const uint8_t*)s;
    while (*p && n < 32) {
        uint32_t uni = 0;
        int len = 1;
        if      ((*p & 0x80) == 0) { uni = *p; len = 1; }
        else if ((*p & 0xE0) == 0xC0) { uni = ((uint32_t)(p[0] & 0x1F) <<  6) | (p[1] & 0x3F); len = 2; }
        else if ((*p & 0xF0) == 0xE0) { uni = ((uint32_t)(p[0] & 0x0F) << 12) | ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F); len = 3; }
        else if ((*p & 0xF8) == 0xF0) { uni = ((uint32_t)(p[0] & 0x07) << 18) | ((uint32_t)(p[1] & 0x3F) << 12) | ((uint32_t)(p[2] & 0x3F) << 6) | (p[3] & 0x3F); len = 4; }
        else { p++; continue; }                       // 非法字节，跳过
        unis[n++] = uni;
        p += len;
    }

    // 2) 取所有字顶部偏移的最小值，画的时候减掉 → 整行紧贴 y（不受 ofs_y 语义影响）
    int min_top = 0;
    bool have = false;
    for (int k = 0; k < n; k++) {
        uint32_t gid = LookupGlyphId(fd, unis[k]);
        if (!gid) continue;
        const lv_font_fmt_txt_glyph_dsc_t* gd = &fd->glyph_dsc[gid];
        if (gd->box_h == 0) continue;
        int t = GlyphTop(gd);
        if (!have || t < min_top) { min_top = t; have = true; }
    }

    // 3) 逐个画
    int pen = x;
    for (int k = 0; k < n; k++) {
        uint32_t gid = LookupGlyphId(fd, unis[k]);
        if (!gid) { pen += 7; continue; }             // 缺字：补个空格宽度
        const lv_font_fmt_txt_glyph_dsc_t* gd = &fd->glyph_dsc[gid];
        int top = (gd->box_h == 0) ? 0 : (GlyphTop(gd) - min_top);
        pen += DrawUtf8Char(pen, y + top, unis[k]);
    }
    return pen - x;
}

// ----------------------- 接口 -----------------------

CarOledDisplay::CarOledDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                         int width, int height, bool mirror_x, bool mirror_y) {
    panel_io_ = panel_io;
    panel_ = panel;
    width_ = width;
    height_ = height;
    mirror_x_ = mirror_x;
    mirror_y_ = mirror_y;

    lock_ = xSemaphoreCreateRecursiveMutex();

    // 启动 10Hz 刷新定时器（100ms）
    //   ⚠️ 原为 20Hz / 50ms，改慢的原因（2026-10-17）：
    //      RefreshTimerCb 里会 RenderTick() → dirty_ 时 PushFrame()，
    //      而 PushFrame 走 I2C 400kHz 写 1024 字节 framebuffer，
    //      耗时 1024×9bit / 400000 ≈ 23ms，且是阻塞传输。
    //      这个回调跑在 esp_timer 任务里（优先级 22），远高于
    //      audio_input 任务（优先级 8）—— 于是每 50ms 就有约 23ms
    //      让唤醒词检测和音频采集完全停摆，I2C 占用率高达 46%。
    //      体感就是"唤醒反应慢"（唤醒瞬间若正在刷表情动画尤其明显）。
    //      改成 100ms 后占用率降到约 23%，唤醒最多快 23ms；
    //      表情动画仍有 10fps，肉眼可接受。
    //   ⚠️ 遗留：ESP-IDF 不建议在 esp_timer 回调里做长时间阻塞操作。
    //      这里只是降频缓解；彻底解法是把 I2C 传输挪到独立的低优先级任务，
    //      由 timer 只置标志位，任务侧再真正刷屏。
    // 真正的刷屏在低优先级任务里做（见 RefreshTaskEntry）。
    //   周期 150ms（约 6.7fps）：眨眼/表情肉眼依然连贯，I2C 占用从 23% 降到约 15%。
    //   如果想更省，可以继续加到 200ms；代价是眨眼起始会有一点顿。
    // ⚠️⚠️ 栈大小单位踩坑史（2026-10-19）：ESP-IDF 的 `xTaskCreateStatic` 的
    //   ulStackDepth 是**字节数**（不是 FreeRTOS 原版的那个"字数"）。
    //   我按字数传了 896 → 实际只有 896 字节栈 → RenderFace（字体解码 + RoboEyes
    //   + snprintf）直接栈溢出：开机停在 "WiFi..." 不再刷新，一唤醒进表情模式
    //   就重启。现象是"屏幕卡住 + 唤醒像重启"，非常像业务 bug，其实是栈。
    //   现在改回动态 xTaskCreate（单位明确是字节），给 3584 字节，和 IDF
    //   定时器任务默认栈一样；堆这边已经把 tools/list 的多余拷贝砍掉了，够用。
    // ⚠️ 优先级 3 → 1（2026-10-22）：屏幕是全系统实时性要求**最低**的东西。
    //   原来这里 3，比 opus_codec(2) 还高 —— 解码被刷屏抢 CPU 正是"吞音"根因之一。
    //   音频侧提到 6/7 之后，这里顺势压到 1：任何时候音频有活都能立刻抢占刷屏。
    //   代价是刷屏可能被推迟几帧，但本任务已是脏矩形推送（~400B/帧、6.7fps），
    //   延迟几十毫秒肉眼看不出来。
    if (xTaskCreate(RefreshTaskEntry, "oled_refresh", 3584, this, 1, &refresh_task_) != pdPASS) {
        ESP_LOGE(TAG, "refresh task create failed, fallback to timer-only");
        refresh_task_ = nullptr;
    }
    esp_timer_create_args_t tcfg = {};
    tcfg.callback = &CarOledDisplay::RefreshTimerCb;
    tcfg.arg = this;
    tcfg.name = "oled_tick";
    ESP_ERROR_CHECK(esp_timer_create(&tcfg, &refresh_timer_));
    // ⚠️ 2026-10-20：250ms(4fps) → 150ms(6.7fps)。
    //   脏矩形实测 avg ≈ 400 B/frame（原 1024，省 ~60%），单帧推送 92ms → ~36ms。
    //   ⚠️ 试过 100ms(10fps)，实测会翻车：日志出现
    //     "i2c.master: clear bus failed" + "SSD1306_CMD_SET_COLUMN_RANGE failed"
    //     → PushFrame 报 ESP_ERR_INVALID_STATE。原因不是占用率（24% vs 原来 37%
    //     反而更低），而是**事务次数**从 4 次/秒涨到 10 次/秒，和测距事务撞车
    //     概率显著变高 —— 同一根总线上还有 VL53L0X。
    //   150ms 是个平衡点：比原来 4fps 快 67%，事务 6.7 次/秒，占用降到 ~24%。
    //   2026-11-08 S3 板（双核 240MHz，性能远超 C3）：150ms → 60ms（约 16fps），
    //   动画明显更细腻；脏矩形刷新下单帧 I2C 事务短，实测不挤占音频。
    // Start notifications only after orientation and the initial frame are ready.

    // ⚠️ 关键 bug 修复：原代码完全忽略了 mirror_x/mirror_y 参数，config.h 里的
    //    DISPLAY_MIRROR_X/Y 是死代码。手动调 esp_lcd_panel_mirror() 让方向设置生效。
    //    注意：必须在 RenderFace/PushFrame 之前调，否则第一帧会按错误方向画。
    if (panel_) {
        esp_err_t mret = esp_lcd_panel_mirror(panel_, mirror_x, mirror_y);
        if (mret != ESP_OK) {
            ESP_LOGW(TAG, "esp_lcd_panel_mirror returned %s", esp_err_to_name(mret));
        } else {
            ESP_LOGI(TAG, "OLED mirror set: x=%d y=%d", mirror_x ? 1 : 0, mirror_y ? 1 : 0);
        }
    }

    // Publish the same boot page as the refresh task, under its display lock.
    Lock();
    RenderBootAnim();
    PushFrame();
    Unlock();

    // 建好 RoboEyes（眼睛复用 yyxc 那套）。放在这里是因为构造函数结束时它的
    // 定义已经可见；RenderFace 里也有一道兜底判空
    InitRoboEyes();

    ESP_ERROR_CHECK(esp_timer_start_periodic(refresh_timer_, 60 * 1000));
    ESP_LOGI(TAG, "CarOledDisplay ready (128x64, 1bpp, no LVGL) - boot animation");
}

CarOledDisplay::~CarOledDisplay() {
    if (refresh_timer_) {
        esp_timer_stop(refresh_timer_);
        esp_timer_delete(refresh_timer_);
        refresh_timer_ = nullptr;
    }
    if (refresh_task_) {
        refresh_task_ = nullptr;   // 通知句柄失效后任务收到 notify 会失败并继续等待，不崩
    }
    delete eyes_;  eyes_ = nullptr;      // RoboEyes（含内部的 OledGfx 后端）
    delete gfx_;   gfx_  = nullptr;
    if (lock_) vSemaphoreDelete(lock_);
}

void CarOledDisplay::SetStatus(const char* status) {
    Lock(100);
    if (status) {
        strncpy(status_text_, status, sizeof(status_text_) - 1);
        status_text_[sizeof(status_text_) - 1] = 0;
    } else {
        status_text_[0] = 0;
    }
    dirty_ = true;
    Unlock();
}

// 临时提示：置覆盖层状态，真正的绘制在 RenderTick 顶部做。
//   ⚠️ 不用 status_text_ 那套：它在表情模式下不渲染（中文 6x8 会画成实心块）。
void CarOledDisplay::ShowNotice(const char* text, int duration_ms) {
    if (!Lock(100))
        return;
    if (text != nullptr) {
        strncpy(notice_text_, text, sizeof(notice_text_) - 1);
        notice_text_[sizeof(notice_text_) - 1] = 0;
    } else {
        notice_text_[0] = 0;
    }
    notice_until_ms_ = (duration_ms > 0) ? (esp_timer_get_time() / 1000 + duration_ms) : 0;
    notice_drawn_ = false;  // 强制下一帧重绘
    dirty_ = true;
    RefreshTimerCb(this);
    Unlock();
}

void CarOledDisplay::ShowNotification(const char* notification, int duration_ms) {
    SetStatus(notification);
}

void CarOledDisplay::ShowNotification(const std::string& notification, int duration_ms) {
    SetStatus(notification.c_str());
}

void CarOledDisplay::SetChatMessage(const char* role, const char* content) {
    if (!Lock(100)) return;
    if (content && *content) {
        const int64_t now = esp_timer_get_time() / 1000;
        if (chat_playing_ && now < chat_lock_until_ms_) {
            // 上一条还没显示够 → 排队（只留最新一条），到期自动顶上来。
            //   "可打断"仍然成立，只是不再是毫秒级的闪一下。
            strncpy(chat_pending_role_, role ? role : "", sizeof(chat_pending_role_) - 1);
            chat_pending_role_[sizeof(chat_pending_role_) - 1] = 0;
            strncpy(chat_pending_text_, content, sizeof(chat_pending_text_) - 1);
            chat_pending_text_[sizeof(chat_pending_text_) - 1] = 0;
            chat_pending_ = true;
            ESP_LOGI(TAG, "chat queued role=%s (wait %dms)", role,
                     (int)(chat_lock_until_ms_ - now));
            Unlock();
            return;
        }
        strncpy(chat_role_, role ? role : "", sizeof(chat_role_) - 1);
        chat_role_[sizeof(chat_role_) - 1] = 0;
        strncpy(chat_text_, content, sizeof(chat_text_) - 1);
        chat_text_[sizeof(chat_text_) - 1] = 0;
        LayoutChatLines();
        // ⚠️ 新消息直接打断上一次播放（用户要求的"下一个任务可以打断"）：
        //   不排队、不拼接，从头开始滚。SetChatMessage 本来就是"一条新消息"的语义，
        //   Application 里 ASR 实时字幕也会高频调用，这里必须是最新的赢。
        chat_scroll_px_ = 0;
        chat_last_step_ms_ = esp_timer_get_time() / 1000;
        chat_hold_until_ms_ = 0;
        chat_playing_ = true;
        chat_lock_until_ms_ = now + kChatMinShowMs;   // 保底显示时间
        chat_pending_ = false;
        dirty_ = true;
        ESP_LOGI(TAG, "chat msg role=%s len=%u lines=%d content_h=%d mode=%d",
                 chat_role_, (unsigned)strlen(chat_text_), chat_line_count_,
                 chat_content_h_, (int)chat_text_mode_);
    } else {
        // 空串 = 清屏。这正是"退出唤醒"的信号（Application 在 kDeviceStateIdle /
        //   音频通道关闭 / 状态复位都会调），所以这里收掉播放 → RenderTick 下一帧
        //   就会掉到 clock 分支，屏幕回到待机时钟。
        const bool was_playing = chat_playing_;
        chat_playing_ = false;
        chat_text_[0] = 0;
        chat_role_[0] = 0;
        chat_line_count_ = 0;
        chat_hold_until_ms_ = 0;
        chat_pending_ = false;        // 退出唤醒时把排队的也丢掉，免得回到时钟后又冒出来
        chat_lock_until_ms_ = 0;
        SetStatus("");
        dirty_ = true;
        if (was_playing) last_clock_minute_ = -1;   // 强制重绘时钟（否则屏上残留最后一句）
    }
    Unlock();
}

// 屏幕显示模式（网页「🖥 屏幕」切换）
void CarOledDisplay::SetChatTextMode(bool text_mode) {
    Lock(100);
    if (chat_text_mode_ != text_mode) {
        chat_text_mode_ = text_mode;
        ESP_LOGI(TAG, "display mode -> %s (wants text=%d)",
                 text_mode ? "chat text" : "emotion/clock", (int)WantsChatText());
        last_clock_minute_ = -1;      // 换模式必须重画（否则屏上还留着上一模式的内容）
        text_idle_state_ = -1;        // 占位界面同理：重置后下一帧必定重绘
        dirty_ = true;
    }
    Unlock();
}

// 单个 UTF-8 字符的像素宽度；out_len 回写该字符占用字节数（1~4）
int CarOledDisplay::MeasureUtf8Char(const char* s, int* out_len) {
    const lv_font_t* f = OledTextFont();
    const lv_font_fmt_txt_dsc_t* fd = (const lv_font_fmt_txt_dsc_t*)f->dsc;
    if (fd->bpp != 1) { *out_len = 1; return 7; }

    const uint8_t* p = (const uint8_t*)s;
    uint32_t uni = 0;
    int len = 1;
    if      ((*p & 0x80) == 0)    { uni = *p; len = 1; }
    else if ((*p & 0xE0) == 0xC0) { if (!p[1]) { *out_len = 1; return 3; }
                                    uni = ((uint32_t)(p[0] & 0x1F) << 6) | (p[1] & 0x3F); len = 2; }
    else if ((*p & 0xF0) == 0xE0) { if (!p[1] || !p[2]) { *out_len = 1; return 3; }
                                    uni = ((uint32_t)(p[0] & 0x0F) << 12) | ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F); len = 3; }
    else if ((*p & 0xF8) == 0xF0) { if (!p[1] || !p[2] || !p[3]) { *out_len = 1; return 3; }
                                    uni = ((uint32_t)(p[0] & 0x07) << 18) | ((uint32_t)(p[1] & 0x3F) << 12) | ((uint32_t)(p[2] & 0x3F) << 6) | (p[3] & 0x3F); len = 4; }
    else { *out_len = 1; return 3; }

    *out_len = len;
    uint32_t gid = LookupGlyphId(fd, uni);
    if (!gid) return 7;                       // 缺字：按半角估，别把行挤歪
    return fd->glyph_dsc[gid].adv_w >> 4;     // adv_w 是 28.4 定点
}

// 自动换行：UTF-8 感知（中文 14px / ASCII 7px 混排），按字节偏移记录每行。
//   ⚠️ 只在收到新消息时跑一次，滚动渲染是"取子串直接描点"，不再重新排版。
void CarOledDisplay::LayoutChatLines() {
    chat_line_count_ = 0;
    const int max_w = kWidth - 4;                 // 左右各留 2px
    const int len = (int)strlen(chat_text_);
    int i = 0, line_start = 0, w = 0;
    while (i < len && chat_line_count_ < 32) {
        if (chat_text_[i] == '\n') {              // 消息里的硬换行
            chat_line_off_[chat_line_count_] = line_start;
            chat_line_len_[chat_line_count_] = i - line_start;
            chat_line_count_++;
            line_start = i + 1;
            w = 0;
            i++;
            continue;
        }
        int clen = 0;
        int cw = MeasureUtf8Char(chat_text_ + i, &clen);
        if (clen <= 0 || i + clen > len) break;
        if (w + cw > max_w && i > line_start) {
            chat_line_off_[chat_line_count_] = line_start;
            chat_line_len_[chat_line_count_] = i - line_start;
            chat_line_count_++;
            line_start = i;
            w = 0;
        }
        w += cw;
        i += clen;
    }
    if (i > line_start && chat_line_count_ < 32) {
        chat_line_off_[chat_line_count_] = line_start;
        chat_line_len_[chat_line_count_] = i - line_start;
        chat_line_count_++;
    }
    chat_content_h_ = chat_line_count_ * kChatLineH;
}

// 画当前滚动窗口（每行按字节偏移临时取子串）
void CarOledDisplay::RenderChatPlaying() {
    Clear();
    const int first = chat_scroll_px_ / kChatLineH;
    const int off   = chat_scroll_px_ % kChatLineH;
    for (int i = 0; i < kHeight / kChatLineH + 2; ++i) {
        const int li = first + i;
        if (li >= chat_line_count_) break;
        int n = chat_line_len_[li];
        if (n <= 0) continue;
        if (n > 80) n = 80;                       // 单行上限（约 11 个汉字）
        char line[88];
        memcpy(line, chat_text_ + chat_line_off_[li], (size_t)n);
        line[n] = 0;
        DrawUtf8String(2, i * kChatLineH - off + 1, line);
    }
    dirty_ = true;    // 滚动中：下一帧继续推
}

// 按时间推进滚动。返回 true = 需要重绘
bool CarOledDisplay::AdvanceChatScroll() {
    const int64_t now = esp_timer_get_time() / 1000;
    const int64_t dt  = now - chat_last_step_ms_;
    if (dt < 100) return false;                   // 至少 100ms 一步，别跟 92ms 的 I2C 互相追尾
    chat_last_step_ms_ = now;

    const int max_scroll = chat_content_h_ > kHeight ? chat_content_h_ - kHeight : 0;
    if (chat_scroll_px_ < max_scroll) {
        // ~32px/s：每 250ms 的 tick 推进 8px，一行看 0.5s，读得清
        chat_scroll_px_ += (int)(32 * dt / 1000);
        if (chat_scroll_px_ > max_scroll) chat_scroll_px_ = max_scroll;
        return true;
    }
    // 已到底：停留 2.5s 让人读完最后一行，然后自动收尾
    if (chat_hold_until_ms_ == 0) { chat_hold_until_ms_ = now + 2500; return true; }
    if (now >= chat_hold_until_ms_) {
        chat_playing_ = false;
        last_clock_minute_ = -1;      // 播完 → 立刻把时钟画回来（等分钟变化太慢了）
        return true;
    }
    return false;    // 停留期间不重绘：屏自然停住，I2C 0 占用
}

// 配网热点信息：ssid 传空 = 退出配网界面（连上网 / 退出配网模式时由 WifiBoard 调）
void CarOledDisplay::SetWifiConfigInfo(const char* ssid, const char* url) {
    if (!Lock())
        return;
    cfg_start_ms_ = esp_timer_get_time() / 1000;
    last_clock_minute_ = -1;
    text_idle_state_ = -1;
    const bool visible = (ssid && *ssid);
    if (visible) {
        strncpy(cfg_ssid_, ssid, sizeof(cfg_ssid_) - 1);
        cfg_ssid_[sizeof(cfg_ssid_) - 1] = 0;
        strncpy(cfg_url_, url ? url : "", sizeof(cfg_url_) - 1);
        cfg_url_[sizeof(cfg_url_) - 1] = 0;
    } else {
        cfg_ssid_[0] = 0;
        cfg_url_[0] = 0;
    }
    LayoutWrappedLines(cfg_ssid_, cfg_lines_);
    cfg_info_visible_ = visible;
    if (visible)
        RefreshTimerCb(this);
    if (visible && power_connected_active_) EndPowerConnected();
    special_drawn_ = false;  // 内容变了 → 下一帧重画
    dirty_ = true;
    Unlock();
}

// 激活验证码：非空 = 整屏显示（用户抄到 APP/控制台）；传空 = 清除
void CarOledDisplay::SetActivationCode(const char* code) {
    if (!Lock())
        return;
    text_idle_state_ = -1;
    const bool visible = (code && *code);
    if (visible) {
        strncpy(act_code_, code, sizeof(act_code_) - 1);
        act_code_[sizeof(act_code_) - 1] = 0;
    } else {
        act_code_[0] = 0;
    }
    act_code_visible_ = visible;
    if (visible)
        RefreshTimerCb(this);
    if (visible && power_connected_active_) EndPowerConnected();
    special_drawn_ = false;
    dirty_ = true;
    if (!visible) last_clock_minute_ = -1;   // 清掉后立刻恢复时钟/表情
    Unlock();
}

void CarOledDisplay::SetEmotion(const char* emotion) {
    // C3 原版 8-idx 映射（逐字照抄 _c3_car_ref oled_display.cc）——
    //   用户确认 C3 车上这套效果正常。RoboEyes 渲染 + ApplyRoboEmotion。
    if (!Lock(100)) return;
    int idx = 0;  // default = neutral
    if (emotion) {
        std::string e(emotion);
        if      (e == "neutral" || e == "\xF0\x9F\x98\xB6" || e == "sleepy" || e == "\xF0\x9F\x98\xB4") {
            idx = 0;   // 平静 / 困
        }
        else if (e == "happy"  || e == "smile" ||
                 e == "loving" || e == "kissy" ||
                 e == "cool"   || e == "relaxed" ||
                 e == "confident" || e == "delicious" ||
                 e == "wink"   || e == "winking") {
            idx = 1;   // 开心 / 喜欢 / 得意
        }
        else if (e == "sad"    || e == "crying" ||
                 e == "cry"    || e == "embarrassed") {
            idx = 2;   // 难过 / 哭 / 害羞
        }
        else if (e == "angry"  || e == "mad" ||
                 e == "annoyed") {
            idx = 7;   // 生气（横椭圆眼 + 视线下压 + 眨得勤）
        }
        else if (e == "thinking" || e == "confused" ||
                 e == "silly"    || e == "thinking_face") {
            idx = 3;   // 思考 / 困惑（视线往右）
        }
        else if (e == "listening" || e == "curious") {
            idx = 4;   // 聆听（视线往左、睁大）
        }
        else if (e == "surprised" || e == "shocked") {
            idx = 6;   // 惊讶（眼睛放到最大最圆，且很少眨眼 = 盯着看）
        }
        else if (e == "speaking" || e == "talking" || e == "wake" ||
                 e == "laughing" || e == "funny" || e == "laugh") {
            idx = 5;   // 说话 / 大笑（嘴会动）
        }
        // 其余未知情绪 → 保持 0 neutral
    }
    emotion_idx_ = idx;
    ApplyRoboEmotion(idx);      // 让 RoboEyes 立刻切到这套 mood / 视线 / 动画
    dirty_ = true;
    Unlock();
}

void CarOledDisplay::SetAnimatedEmotionMode(bool enable) {
    if (!Lock(100))
        return;
    animated_mode_ = enable;
    // 进入时钟模式时把 last_clock_minute_ 设为 -1，让下一帧立即渲染
    if (!enable) {
        last_clock_minute_ = -1;
    }
    dirty_ = true;
    if (enable)
        RefreshTimerCb(this);
    Unlock();
}

void CarOledDisplay::SetMusicMode(bool on) {
    if (!Lock(0)) return;
    if (music_mode_.load() != on || !on) {
        music_mode_ = false;
        ++lyrics_generation_;
        const int64_t now = esp_timer_get_time() / 1000;
        music_spectrum_.SetEnabled(on, now);
        music_last_frame_ms_ = -1;
        song_scroll_start_ms_ = on ? now : 0;
        lyrics_scroll_start_ms_ = on ? now : 0;
        if (!on) {
            song_name_[0] = music_lyrics_[0] = 0;
            song_w_ = 0;
            lyrics_lines_.clear();
        }
        last_clock_minute_ = -1;
        text_idle_state_ = -1;
        chat_last_step_ms_ = on ? now : now - 100; // Redraw resumed chat on the next tick.
        music_mode_ = on;
        dirty_ = true;
        if (on)
            RefreshTimerCb(this);
    }
    Unlock();
}

void CarOledDisplay::FeedPlaybackPcm(const int16_t* pcm, size_t count, int sample_rate) {
    // Runs in audio_output: only the analyzer's bounded try-lock/copy path.
    if (!music_mode_.load()) return;
    music_spectrum_.Feed(pcm, count, sample_rate, esp_timer_get_time() / 1000);
}

void CarOledDisplay::RenderMusic() {
    const int64_t now = esp_timer_get_time() / 1000;
    if (music_last_frame_ms_ >= 0 && now - music_last_frame_ms_ < 50) return;
    music_last_frame_ms_ = now;
    ApplyTimedLyrics();
    Clear();
    DrawMusicText(song_name_, song_w_, 0, now - song_scroll_start_ms_);
    // 16 equal bars, 6 pixels wide with 2-pixel gaps. Zero always means no bar.
    const auto& levels = music_spectrum_.levels();
    for (size_t i = 0; i < MusicSpectrum::kBands; ++i) {
        const int h = static_cast<int>(std::lround(levels[i] * 12.0f));
        if (h > 0)
            DrawFillRect(static_cast<int>(i) * 8 + 1, 29 - h, 6, h, true);
    }
    if (music_lyrics_[0]) {
        DrawWrappedPage(music_lyrics_, lyrics_lines_, 32, 2, now - lyrics_scroll_start_ms_);
    } else {
        const char* hint = "暂无歌词";
        DrawUtf8String((kWidth - MeasureUtf8String(hint)) / 2, 32, hint);
    }
    dirty_ = true;
}

void CarOledDisplay::UpdateAnimatedEmotion() {
    // 主循环每 tick 也会调这里 → 必须走 RenderTick()，不能自己判断
    // （否则会和 timer 路径逻辑不一致，见 RenderTick 的注释）
    if (Lock(100)) {
        RenderTick();
        Unlock();
    }
}

void CarOledDisplay::SetSpeaking(bool on) {
    if (speaking_.load() == on)
        return;
    speaking_ = on;
    dirty_ = true;
    if (on)
        RefreshTimerCb(this);
}

// Nonblocking publication from the battery timer, including USB-only changes.
void CarOledDisplay::SetBatteryInfo(int pct, bool charging) {
    const int level = pct < 0 ? 0 : std::min(pct, 100) + 1;
    battery_info_.store(level | (charging ? 0x100 : 0));
}

void CarOledDisplay::DrawBattery(int x, int y) {
    DrawRect(x, y, 14, 9, true);
    DrawFillRect(x + 14, y + 3, 2, 3, true);
    if (battery_pct_ >= 0) {
        const int fill = (battery_pct_ * 10 + 50) / 100;
        if (fill)
            DrawFillRect(x + 2, y + 2, fill, 5, true);
    } else {
        // Unknown is neither an empty nor a full battery: use a central dash.
        DrawHLine(x + 5, y + 4, 4, true);
    }
    if (battery_charging_) {
        // Plug outside the battery stays distinct even at 100%; USB presence
        // alone cannot tell whether the cell is charging or already full.
        DrawLine(x - 7, y, x - 7, y + 2, true);
        DrawLine(x - 4, y, x - 4, y + 2, true);
        DrawFillRect(x - 8, y + 3, 6, 3, true);
        DrawLine(x - 5, y + 6, x - 5, y + 8, true);
    }
}

namespace {
// Strict decoding for received music text: reject overlong encodings, surrogate
// code points and incomplete sequences without reading beyond the terminator.
int MusicUtf8Codepoint(const char* text, uint32_t& cp) {
    const auto* p = reinterpret_cast<const uint8_t*>(text);
    if (p[0] < 0x80) {
        cp = p[0];
        return p[0] ? 1 : 0;
    }
    const int n = p[0] >= 0xc2 && p[0] <= 0xdf   ? 2
                  : p[0] >= 0xe0 && p[0] <= 0xef ? 3
                  : p[0] >= 0xf0 && p[0] <= 0xf4 ? 4
                                                 : 0;
    if (!n)
        return 0;
    cp = p[0] & (0x7f >> n);
    for (int i = 1; i < n; ++i) {
        if (!p[i] || (p[i] & 0xc0) != 0x80)
            return 0;
        cp = (cp << 6) | (p[i] & 0x3f);
    }
    if ((n == 3 && cp < 0x800) || (n == 4 && cp < 0x10000) || (cp >= 0xd800 && cp <= 0xdfff) ||
        cp > 0x10ffff)
        return 0;
    return n;
}

void CopyMusicText(char* dest, size_t capacity, const char* source, bool multiline = false) {
    size_t out = 0;
    if (source) {
        while (*source) {
            uint32_t cp = 0;
            const int n = MusicUtf8Codepoint(source, cp);
            if (!n) {
                ++source;
                continue;
            }
            if (out + n >= capacity)
                break;
            if (multiline && (cp == '\r' || cp == '\n')) {
                dest[out++] = '\n';
                if (cp == '\r' && source[n] == '\n')
                    ++source;
            } else if (cp < 0x20 || cp == 0x7f) {
                dest[out++] = ' ';
            } else {
                memcpy(dest + out, source, n);
                out += n;
            }
            source += n;
        }
    }
    dest[out] = 0;
}
}  // namespace

void CarOledDisplay::LayoutWrappedLines(const char* text, std::vector<uint16_t>& offsets) {
    offsets.clear();
    if (!text || !*text)
        return;
    offsets.push_back(0);
    int width = 0;
    size_t i = 0;
    while (text[i]) {
        if (text[i] == '\n') {
            offsets.push_back(++i);
            width = 0;
            continue;
        }
        uint32_t cp = 0;
        int n = MusicUtf8Codepoint(text + i, cp);
        if (!n) {
            ++i;
            continue;
        }
        int measured_n = 0;
        const int w = MeasureUtf8Char(text + i, &measured_n);
        // Also bound bytes/codepoints to the renderer's small line buffer.
        if (i > offsets.back() &&
            (width + w > kWidth - 4 || i - offsets.back() + n > 120 || i - offsets.back() >= 32)) {
            offsets.push_back(i);
            width = 0;
        }
        width += w;
        i += n;
    }
    if (offsets.back() != i)
        offsets.push_back(i);
}

void CarOledDisplay::DrawWrappedPage(const char* text, const std::vector<uint16_t>& offsets, int y,
                                     int lines_per_page, int64_t elapsed_ms) {
    if (offsets.size() < 2)
        return;
    const int count = static_cast<int>(offsets.size()) - 1;
    const int pages = (count + lines_per_page - 1) / lines_per_page;
    const int first =
        static_cast<int>(std::max<int64_t>(0, elapsed_ms) / 4000 % pages) * lines_per_page;
    for (int row = 0; row < lines_per_page && first + row < count; ++row) {
        const int index = first + row;
        size_t len = offsets[index + 1] - offsets[index];
        while (len && text[offsets[index] + len - 1] == '\n')
            --len;
        char line[128];
        memcpy(line, text + offsets[index], len);
        line[len] = 0;
        DrawUtf8String(2, y + row * 16, line);
    }
}

void CarOledDisplay::DrawMusicText(const char* text, int width, int y, int64_t elapsed_ms) {
    if (!text || !*text) return;
    const auto* fd = static_cast<const lv_font_fmt_txt_dsc_t*>(OledTextFont()->dsc);
    if (fd->bpp != 1) return;
    int x = (kWidth - width) / 2;
    if (width > kWidth) {
        // One-second initial hold, 24px/s continuous horizontal scroll. Decode
        // the complete line, unlike DrawUtf8String's 32-codepoint stack buffer.
        const int cycle = width + 28;
        const int64_t scrolling_ms = std::max<int64_t>(0, elapsed_ms - 1000);
        x = -static_cast<int>((scrolling_ms * 24 / 1000) % cycle);
    }
    int min_top = 0;
    bool have_top = false;
    for (const char* p = text; *p;) {
        uint32_t cp = 0;
        const int n = MusicUtf8Codepoint(p, cp);
        if (!n) { ++p; continue; }
        const uint32_t gid = LookupGlyphId(fd, cp);
        if (gid && fd->glyph_dsc[gid].box_h) {
            const int top = GlyphTop(&fd->glyph_dsc[gid]);
            if (!have_top || top < min_top) min_top = top;
            have_top = true;
        }
        p += n;
    }
    const int copies = width > kWidth ? 2 : 1;
    for (int copy = 0; copy < copies; ++copy) {
        int pen = x + copy * (width + 28);
        for (const char* p = text; *p && pen < kWidth;) {
            uint32_t cp = 0;
            const int n = MusicUtf8Codepoint(p, cp);
            if (!n) { ++p; continue; }
            const uint32_t gid = LookupGlyphId(fd, cp);
            if (gid) {
                const auto* gd = &fd->glyph_dsc[gid];
                if (pen + gd->ofs_x + gd->box_w >= 0) {
                    DrawUtf8Char(pen, y + GlyphTop(gd) - min_top, cp);
                }
                pen += gd->adv_w >> 4;
            } else {
                pen += 7;
            }
            p += n;
        }
    }
}

void CarOledDisplay::SetSongName(const char* name) {
    if (!Lock(0)) return;
    char next[sizeof(song_name_)];
    CopyMusicText(next, sizeof(next), name);
    if (strcmp(song_name_, next) != 0) {
        ++lyrics_generation_;
        memcpy(song_name_, next, strlen(next) + 1);
        song_w_ = MeasureUtf8String(song_name_);
        song_scroll_start_ms_ = esp_timer_get_time() / 1000;
        if (music_mode_.load()) {
            music_spectrum_.SetEnabled(true, song_scroll_start_ms_);
        }
        // A new title in an active session must not retain the previous song's words.
        music_lyrics_[0] = 0;
        lyrics_lines_.clear();
        lyrics_scroll_start_ms_ = song_scroll_start_ms_;
        music_last_frame_ms_ = -1;
        dirty_ = true;
    }
    Unlock();
}

bool CarOledDisplay::SetTimedLyrics(const char* current, const char* preview) {
    const auto generation = lyrics_generation_.load();
    if (!music_mode_.load()) return true;
    std::unique_lock<std::mutex> lock(timed_lyrics_mutex_, std::try_to_lock);
    if (!lock) return false;  // Playback retries on the next PCM frame.
    if (generation != lyrics_generation_.load()) return true;

    auto copy = [](auto& dest, const char* source) {
        const size_t len = source ? strnlen(source, sizeof(dest) - 1) : 0;
        if (len) memcpy(dest, source, len);
        dest[len] = '\0';
    };
    timed_lyrics_.generation = generation;
    copy(timed_lyrics_.current, current);
    copy(timed_lyrics_.preview, preview);
    timed_lyrics_pending_ = true;
    return true;
}

void CarOledDisplay::ApplyTimedLyrics() {
    TimedLyrics cue;
    {
        std::unique_lock<std::mutex> lock(timed_lyrics_mutex_, std::try_to_lock);
        if (!lock || !timed_lyrics_pending_) return;
        timed_lyrics_pending_ = false;
        if (timed_lyrics_.generation != lyrics_generation_.load()) return;
        cue = timed_lyrics_;
    }
    // Sanitize UTF-8 (including truncated code points) and wrap only on the render task.
    CopyMusicText(music_lyrics_, sizeof(cue.current), cue.current);
    LayoutWrappedLines(music_lyrics_, lyrics_lines_);
    if (lyrics_lines_.size() == 2 && cue.preview[0]) {
        size_t len = strlen(music_lyrics_);
        music_lyrics_[len++] = '\n';
        CopyMusicText(music_lyrics_ + len, sizeof(cue.preview), cue.preview);
        LayoutWrappedLines(music_lyrics_, lyrics_lines_);
    }
    // Keep only the current two rows so the cloud lyrics page timer cannot advance them.
    if (lyrics_lines_.size() > 3) lyrics_lines_.resize(3);
}

void CarOledDisplay::SetMusicLyrics(const char* lyrics) {
    if (!Lock(0))
        return;
    ++lyrics_generation_;  // An explicit replacement or clear supersedes queued timed lyrics.
    // Allocate only on received updates, never on the refresh/audio paths.
    std::string next(sizeof(music_lyrics_), '\0');
    CopyMusicText(next.data(), next.size(), lyrics, true);
    if (lyrics && strlen(lyrics) >= sizeof(music_lyrics_)) {
        ESP_LOGW(TAG, "Received lyrics exceed %u-byte OLED limit",
                 (unsigned)sizeof(music_lyrics_) - 1);
    }
    if (strcmp(music_lyrics_, next.c_str()) != 0) {
        memcpy(music_lyrics_, next.c_str(), strlen(next.c_str()) + 1);
        LayoutWrappedLines(music_lyrics_, lyrics_lines_);
        lyrics_scroll_start_ms_ = esp_timer_get_time() / 1000;
        music_last_frame_ms_ = -1;
        dirty_ = true;
    }
    Unlock();
}
