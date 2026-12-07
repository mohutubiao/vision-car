#pragma once

#include <esp_http_server.h>

// 图传遥控端点注册（实现见 cam_stream.cc）：
//   /cam      观看 + 遥控页面
//   /stream   MJPEG 实时视频流
//   /cam_mode 进入/退出图传模式（= WebServer 控制模式，禁小智对话）
// V2: secure registers async /frame; plain /cam redirects to HTTPS.
void RegisterCameraHandlers(httpd_handle_t server, void* webserver_ptr, bool secure = false);

// Disable HTTPS frame admission and join the outstanding request before ssl_stop.
// The permanent worker/queue are retained for subsequent server starts.
void StopSecureCameraFrames();

// 主动停止当前 MJPEG 流（由 WebServer::EndControlMode 调用）。
// 原因：浏览器退出图传页时对 multipart 流连接不发 FIN/RST，recv 探测无效，
// stream_handler 会一直推流不退出 → socket 泄漏 → 语音 UDP 通道都建不起来。
void RequestStreamStop();
