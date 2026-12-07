#ifndef DISPLAY_H
#define DISPLAY_H

#include "emoji_collection.h"
#include "text_glyph.h"

#ifndef CONFIG_USE_EMOTE_MESSAGE_STYLE
#define HAVE_LVGL 1
#include <lvgl.h>
#endif

#include <esp_log.h>
#include <esp_pm.h>
#include <esp_timer.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

class Theme {
public:
    Theme(const std::string& name) : name_(name) {}
    virtual ~Theme() = default;

    inline std::string name() const { return name_; }

private:
    std::string name_;
};

class Display {
public:
    Display();
    virtual ~Display();

    virtual void SetStatus(const char* status);
    virtual void ShowNotification(const char* notification, int duration_ms = 3000);
    virtual void ShowNotification(const std::string& notification, int duration_ms = 3000);
    virtual void SetEmotion(const char* emotion);
    virtual void SetChatMessage(const char* role, const char* content);
    virtual void ClearChatMessages();
    virtual void SetTheme(Theme* theme);
    virtual Theme* GetTheme() { return current_theme_; }
    virtual void UpdateStatusBar(bool update_all = false);
    virtual void SetPowerSaveMode(bool on);
    virtual bool AddTextGlyphs(const std::vector<TextGlyph>& glyphs, uint8_t bpp) { return false; }
    virtual void ClearTextGlyphs() {}
    virtual void SetEmojiCollection(std::shared_ptr<EmojiCollection>) {}
    virtual void SetupUI() { setup_ui_called_ = true; }

    // ── C3 小车扩展接口（默认空实现，CarOledDisplay 覆写）────────────
    virtual void SetAnimatedEmotionMode(bool enable) { (void)enable; }
    virtual bool IsAnimatedEmotionMode() const { return false; }
    virtual void SetEmotionDirection(int direction) { (void)direction; }
    virtual void UpdateAnimatedEmotion() {}
    virtual void ShowClock(bool show) { (void)show; }
    // 开机动画（CarOledDisplay 实现；其它屏空实现）
    virtual void SetBootStage(int stage, const char* title, const char* detail) { (void)stage; (void)title; (void)detail; }
    virtual void ExitBootAnim() {}
    virtual void UpdateClockText() {}
    virtual void OnWifiState(bool connected) { (void)connected; }
    virtual void OnClockSynced(bool synced) { (void)synced; }
    virtual void SetWifiConfigInfo(const char* ssid, const char* url) { (void)ssid; (void)url; }
    virtual void SetActivationCode(const char* code) { (void)code; }
    virtual void SetChatTextMode(bool text_mode) { (void)text_mode; }
    virtual bool WantsChatText() const { return false; }
    virtual void SetMusicMode(bool on) { (void)on; }
    virtual void SetSongName(const char* name) { (void)name; }
    virtual void SetMusicLyrics(const char* text) { (void)text; }
    // Called by audio output: implementations must not block or retain the PCM pointer.
    virtual void FeedPlaybackPcm(const int16_t* pcm, size_t count, int sample_rate) {
        (void)pcm;
        (void)count;
        (void)sample_rate;
    }
    virtual void SetSpeaking(bool speaking) { (void)speaking; }
    // 电量显示（pct < 0 = 未测到；CarOledDisplay 在状态栏画）
    virtual void SetBatteryInfo(int pct, bool charging) { (void)pct; (void)charging; }
    virtual bool ShowPowerConnected() { return false; }

    inline int width() const { return width_; }
    inline int height() const { return height_; }
    inline bool IsSetupUICalled() const { return setup_ui_called_; }

protected:
    int width_ = 0;
    int height_ = 0;
    bool setup_ui_called_ = false;  // Track if SetupUI() has been called

    Theme* current_theme_ = nullptr;

    friend class DisplayLockGuard;
    virtual bool Lock(int timeout_ms = 0) = 0;
    virtual void Unlock() = 0;
};

class DisplayLockGuard {
public:
    DisplayLockGuard(Display* display) : display_(display) {
        if (!display_->Lock(30000)) {
            ESP_LOGE("Display", "Failed to lock display");
        }
    }
    ~DisplayLockGuard() { display_->Unlock(); }

private:
    Display* display_;
};

class NoDisplay : public Display {
private:
    virtual bool Lock(int timeout_ms = 0) override { return true; }
    virtual void Unlock() override {}
};

#endif
