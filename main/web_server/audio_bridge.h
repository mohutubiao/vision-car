#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

// ── 图传页双向音频桥（2026-11-09）────────────────────────────────────
//   下行（车 → 手机）：AudioService 的 monitor sink 每 20ms 送来一帧
//       16kHz 单声道 PCM，这里原样转给 WebServer 广播成二进制 WS 帧。
//   上行（手机 → 车）：浏览器采集 16k PCM 二进制帧 → PushUplink → 队列 →
//       独立任务写 codec 输出（喇叭）。队列只保留 ~500ms，宁丢延迟不堆积。
namespace AudioBridge {

// Disabled for the current camera-only test. Video and motor control stay enabled.
inline constexpr bool kCameraAudioEnabled = false;

// 下行发送回调（由 WebServer 注册，内部广播二进制帧给已订阅客户端）
void SetSender(std::function<void(const int16_t*, size_t)> fn);

// 客户端订阅/取消订阅下行音频（{t:"audio_on"/"audio_off"}）
void SetDownlinkEnabled(bool on);
bool IsDownlinkEnabled();

// AudioService 的麦克风帧入口（跑在 audio_input 任务里，必须尽快返回）
void OnMicFrame(std::vector<int16_t>&& pcm);

// 上行 PCM 入队（WS 二进制帧直接调）
void PushUplink(const int16_t* pcm, size_t samples);

// 创建上行播放任务（幂等）
void Start();

// 退出控制模式时清空积压
void Flush();

}  // namespace AudioBridge
