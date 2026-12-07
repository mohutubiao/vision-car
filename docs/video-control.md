# 视觉小车（s3-robot-v2）图传 + 遥控方案

> 本文保留 **2026-11-11 的历史实现记录**，其中屏幕型号、引脚、时序和代码行号不代表当前版本。
> 当前板型仍为 `s3-robot-v2`：ESP32-S3 N16R8 + GC0308 + ES8388 + SSD1306 OLED + MX1508 双电机。接线以 [当前接线说明](s3-robot-v2-wiring.md) 和板级配置为准。

---

## 0. 一张图看懂

```
                  ┌──────────────────────────── ESP32-S3 ────────────────────────────┐
                  │                                                                  │
 手机/电脑浏览器  │   httpd #1 (:80, 明文, 控制面)          httpd #2 (:81, 明文, 流面) │
 ┌────────────┐   │   ├ GET  /            主控页            ├ GET /stream  MJPEG 流      │
 │ 主页 /     │───┼──▶├ GET  /cam         图传遥控页  ──────▶├ GET /frame   单帧 JPEG     │
 │  控制模式  │   │   ├ GET  /cam_mode   进/出图传(旧入口)   │                            │
 │ 图传页 /cam│───┼──▶├ WS   /ws          控制 + 对讲        │   JPEG 编码任务 prio=3     │
 └────────────┘   │   └ GET  /api/*       配置/电机/表情    │   core=1                   │
        │         │                                        └───────────┬────────────────┘
        │ WS      │                                                    │ esp_camera_fb_get
        │ 文本/二进制                                                 ▼
        │         │   WebServer ◀── AudioBridge ◀── AudioService    GC0308 QVGA RGB565
        └────────▶│   (joy/act/stop/servo/audio/control_*)          fb_count=3, PSRAM
                  │        │                                            │
                  │        ▼                                            ▼
                  │   HandleBoardSteerControl → Motor2WD::Drive     RGB565→字节交换→JPEG Q62
                  │        │  + ArmAutoStop(1200ms)
                  │        ▼
                  │   L298N（LF/LB/RF/RB）
                  └──────────────────────────────────────────────────────────────────┘
```

---

## 1. 相机与图像参数

| 项 | 值 | 位置 |
| --- | --- | --- |
| 传感器 | GC0308（PID 0x9b），DVP 直连 | `main/boards/s3-robot-v2/s3_robot_v2_board.cc:1007` |
| 分辨率 | `FRAMESIZE_QVGA` = 320×240 | 同上 `:1028` |
| 采集格式 | `PIXFORMAT_RGB565` | 同上 `:1027` |
| 帧缓冲 | `fb_count = 3`，放 PSRAM，`CAMERA_GRAB_WHEN_EMPTY` | 同上 `:1030-1032` |
| SCCB | 复用音频 I2C0（IO1/IO2），`pin_sccb_sda=-1` + `sccb_i2c_port=0` | 同上 `:1023` |
| 图传 JPEG 质量 | `62`（1..100） | `main/web_server/cam_stream.cc:48` |
| 帧间隔 | `40ms` + 编码 30~40ms ≈ **12fps** | `cam_stream.cc:321` |
| 单帧大小 | 约 11.3~18KB → 带宽约 150~200KB/s | `cam_stream.cc:44-47` |

⚠️ 相机输出 RGB565 是**大端**，JPEG 编码器要小端，必须先 32 位批量字节交换，否则满屏色块花屏（`cam_stream.cc:84-93`、`:268-286`）。AI 拍照路径有同样处理，所以拍照正常不等于图传正常。

---

## 2. 图传链路

### 2.1 端点

| 端点 | 端口 | 协议 | 作用 |
| --- | --- | --- | --- |
| `/cam` | 80 | HTTP | 图传 + 遥控页面（HTML 内嵌在固件里） |
| `/cam_mode?on=1\|0` | 80 | HTTP | 进入/退出图传模式（= 控制模式），旧入口，页面现在用 WS |
| `/ws` | 80 | WebSocket | 控制消息 + 对讲上下行 |
| `/stream` | 81 | HTTP | `multipart/x-mixed-replace; boundary=camframe` MJPEG |
| `/frame` | 81 | HTTP | 单帧 JPEG（Safari 兼容路径） |

### 2.2 为什么是两个 httpd

MJPEG 是**死循环**，如果把流放在 80 端口的 httpd 工作任务里，JPEG 编码会把这个任务独占，同一个 httpd 上的 WS 摇杆消息全部排队 → 网页遥控延迟数百毫秒。

现在：

- `:80` 主 httpd：页面、WS、API，`stack_size=12288`，`core_id=1`
- `:81` 流 httpd：只挂 `/stream`、`/frame`，`ctrl_port=32769`（与主 httpd 32768 错开）、`max_open_sockets=2`、`stack_size=16384`、`task_priority=3`、`core_id=1`、`send_wait_timeout=1s`、`keep_alive=on`

细节见 `cam_stream.cc:25-39`（设计说明）、`:515-552`（流服务器配置）。

流任务优先级**低于**主 httpd（3 vs 5），摇杆消息一到就抢占编码。

### 2.3 一帧怎么走

1. `esp_camera_fb_get()` 连取 2 次，丢旧留新（保实时）
2. RGB565 → 字节交换缓冲 `swap_buf_`（PSRAM，320×240×2 = 150KB）
3. `image_to_jpeg_cb()` 软编码，质量 62
4. 按 multipart 分段写出：`--camframe\r\nContent-Type: image/jpeg\r\n\r\n<JPEG>\r\n`
5. `vTaskDelay(40ms)`

已是 JPEG 的传感器（`PIXFORMAT_JPEG`）则直接发，不重编码。

### 2.4 关键坑（均已修，勿回退）

| 坑 | 现象 | 处理 | 位置 |
| --- | --- | --- | --- |
| Nagle | TLS/大帧下画面"卡住"，几十~几百 ms 一帧 | `TCP_NODELAY` | `cam_stream.cc:52-56`、`:523` |
| socket 泄漏 | 关页面后流不退出 → `accept` 返回 ENFILE(23) → 二次进图传黑屏 | 每帧 `recv(MSG_DONTWAIT)` 探测 FIN/RST + `RequestStreamStop()` 主动 `shutdown` | `cam_stream.cc:214-236`、`:72-78` |
| 半开连接 | 浏览器关页不发 FIN，`send()` 不报错 | 记录 `g_stream_sockfd`，退出控制模式时主动 shutdown | 同上 |
| 双 free | fb 在两条路径各 return 一次 | 统一在循环尾归还 | `cam_stream.cc:263-265` |
| 流残留停止标志 | 新流第一帧就被误停 | 进循环前清 `g_stream_stop_requested` | `cam_stream.cc:204` |
| TLS 太慢 | HTTPS 下 12KB/帧只能 3fps | 主站与流都回退明文 HTTP | `web_server.cc:262-268`、`cam_stream.cc:541` |
| Safari multipart | 只渲染第一帧，画面定死 | 保留 `/frame` 单帧接口（`<img>` 每帧换 src） | `cam_stream.cc:122-126` |
| iOS 混合内容 | https 页面加载 http:81 会被拦 | 当前整体走 http，无此问题 | — |

### 2.5 图传对系统的影响

- 流客户端 `0→1`：调 `OnVideoStreamActive(true)` → `Application::NotifyVideoStream(true)`
- 最后一个客户端断开：`OnVideoStreamActive(false)`
- 与「控制模式」是**两个独立输入**，任一为真就进入性能模式（见 §4.3）

---

## 3. 遥控链路

### 3.1 两个入口，同一套后端

| 页面 | 进入方式 | 页面内容 |
| --- | --- | --- |
| 主控页 `/` | 主页 →「🎮 进入控制页面」 | 虚拟摇杆 / 方向键 / 动作按钮，无视频 |
| 图传页 `/cam` | 主页 →「📷 图传遥控」（`web_server.cc:1174`） | 视频 + 虚拟摇杆 + 对讲 + 旋转 + 退出 |

两个页面都发 `{t:"control_enter"}` 进控制模式，摇杆都发 `{t:"joy",s,th}`。

### 3.2 WS 协议全表（`web_server.cc:3144` 起，分支 `:3273-3430`）

| 消息 | 方向 | 作用 |
| --- | --- | --- |
| `{"t":"joy","s":-100..100,"th":-100..100}` | 前端→车 | 差速遥控（25Hz） |
| `{"t":"act","a":"move_forward\|move_backward\|turn_left\|turn_right"}` | 前端→车 | 定长动作（800/600ms） |
| `{"t":"stop"}` | 前端→车 | 立即停（steer=0, throttle=0） |
| `{"t":"servo","p":pan,"ti":tilt}` | 前端→车 | 舵机（本板无舵机，回调为空） |
| `{"t":"emotion","e":"happy"}` | 前端→车 | 屏幕表情 |
| `{"t":"interrupt"}` | 前端→车 | 切换对话（同 BOOT 键语义） |
| `{"t":"cam_rotate"}` | 前端→车 | 画面 180° 翻转（sensor 硬件翻转，存 NVS） |
| `{"t":"audio_on"/"audio_off"}` | 前端→车 | 订阅/退订下行对讲音频 |
| `{"t":"control_enter"/"control_exit"}` | 前端→车 | 进/出控制模式（5 分钟窗口） |
| `{"t":"set_motor_calib","swap_lr":0/1,"inv_l":0/1,"inv_r":0/1}` | 前端→车 | 接线修正（立即生效 + NVS） |
| `{"t":"dist_get"/"dist_cfg"}` | 前端→车 | 距离保护状态/阈值（VL53L0X） |
| `{"t":"ping"}` | 前端→车 | 心跳，服务端不回（省带宽） |
| `{"t":"state",...}` | 车→前端 | 状态广播（含 `ctrl` / `ctrl_end` 倒计时） |
| 二进制帧 | 双向 | 对讲 PCM（见 §5） |

**会话闸门**（`web_server.cc:3277-3292`）：不在 5 分钟会话、也不在控制模式时，只放行 `ping / control_enter / control_exit / set_motor_calib / emotion / interrupt / dist_* / audio_*`，其余直接丢弃。

**帧长限制**（`web_server.cc:3223-3231`）：文本帧 512 字节、二进制帧 16KB。超限断开客户端（断开同时触发停车）。文本限制不能统一放宽，否则一条畸形帧能写越界把设备打重启。

### 3.3 前端摇杆（图传页 `cam_stream.cc:469-501`）

- 指针位置 → `s = dx/max*100`、`th = -dy/max*100`
- **40ms 节流**（25Hz），带尾沿：最后一次移动一定补发
- **200ms keepAlive**：按住不动也重复发当前值（续后端看门狗）
- **松手立刻发 0**：先清节流尾沿、`jLastAt=0` 绕过闸门
- `visibilitychange` 隐藏时也调 `stopJoy()`
- `expoJs()`（`a³*0.4 + a*0.6`）只用于**界面左右轮速度条**的预估显示；发给后端的是原始 `s/th`，真正的电机曲线在后端 `Motor2WD::Expo()` 里做（只做一次，别重复加）

### 3.4 后端执行

```
ws {t:"joy"} → WebServer::InvokeSteer(steer, throttle)
            → 板级弱符号 HandleBoardSteerControl(steer, throttle)
                 → Motor2WD::Drive(steer, throttle)          # motor_controller.h:701
                 → 非零则 ArmAutoStop(1200)                  # motor_controller.h:673
```

- `Drive(steer,throttle)` 自己做左右轮混合：`s = Expo(steer)`、`vl = throttle + s`、`vr = throttle - s`，超 ±100 时双轮**等比缩放**（保差速比，不硬砍单边）
- 死区：`|throttle|<3`、`|steer|<5` 归零；两者都为 0 直接 `Stop()`
- 测距安全层在**这个汇流点**拦截：`throttle>0` 且防碰撞/防跌落判定危险 → `Stop()` 并打日志（所以 MCP、网页、表情动作都绕不过去）
- 有分级 ramp（冷启动慢、换向中等、同向立即到位）与最高占空比限制
- **1200ms 看门狗**：1.2 秒没收到新指令就自动停车，治"松手后车还在跑"（前端 keepAlive 200ms 会持续续期；图传编码占核 1 时消息可能延迟几百 ms，所以从 800ms 放宽到 1200ms）
- 诊断：joy 间隔 >400ms 会打日志量化断流（`s3_robot_v2_board.cc:1104`）

### 3.5 电机动作按钮

`{t:"act"}` 走 `HandleMotorExecuteByEnum()`，和 MCP 语音工具同一条路径（用 MOTOR 枚举），**不**经过 4 象限 `InvokeSteer`。原因：后者会应用 `swap_lr/invert` 配置，方向会和摇杆/语音命令不一致（`web_server.cc:3364-3368`）。

动作时长：前进/后退 800ms、转向 600ms（`web_server.cc:3370-3373`）。
板级实现 `s3_robot_v2_board.cc:1266`：先 `ExploreRunner::Stop()` 让方向键接管，再 `motor.Drive(steer, throttle, duration_ms)`（三参版本会自动 `ArmAutoStop`），最后 `MarkMotorBusyForApp(duration_ms)` 防止语音指令插队。

---

## 4. 控制模式（图传/遥控时彻底关小智）

### 4.1 生命周期

| 事件 | 处理 |
| --- | --- |
| `{t:"control_enter"}` 或 `/cam_mode?on=1` | `StartControlMode()`：开 5 分钟窗口、通知应用层、推一条带 `ctrl:true` 的 state |
| 任意有效控制消息 | `TouchControlMode()` 续期到"现在 + 5 分钟" |
| 5 分钟无消息 | `control_mode_timer_task` 每秒检查 → `EndControlMode()` |
| `{t:"control_exit"}` / 退出按钮 / `pagehide` | `EndControlMode()` |

常量：`kSessionDurationMs = 5*60*1000`（`web_server.h:128`）。

### 4.2 EndControlMode 的清理顺序（`web_server.cc:2827-2876`）

1. 持锁只改状态位 → **先放锁**
2. 取消定时器（若是定时器任务自己走进来，不能 `vTaskDelete` 自己）
3. **立刻停车**：`InvokeSteer(0,0)` + `InvokeMotorControl(0,0)`
4. `RequestStreamStop()`：主动断 MJPEG，防 socket 泄漏
5. 清所有客户端 `audio_on`、关下行、`AudioBridge::Flush()`、`EnableAudioMonitor(false)`
6. 回调应用层 `SetControlModeEnabled(false)`
7. 推 `ctrl:false` 的 state，让页面立刻显示锁屏

⚠️ 第 5 步的"复位所有客户端订阅标记"必须做：同一个 WS 连接（页面没刷新）下次进控制模式时前端以为还订阅着、不再发 `audio_on`，结果永久静音。

另外：**最后一个 WS 客户端断开**也执行"停车 + `RequestStreamStop()`"（`web_server.cc:2987-2993`），因为页面直接 `location.href='/'` 时 `control_exit` 常来不及送达。

### 4.3 性能模式（`application.cc:1165-1220`）

```
perf_control_ (控制模式)  ┐
                          ├─ UpdatePerformanceMode() → want = OR
perf_stream_ (图传客户端) ┘
```

进入 `want=true`：

- `AudioService::EnableVoiceProcessing(false)`
- `AudioService::EnableWakeWordDetection(false)`
- 主循环 `Schedule`：若不在 idle → `AbortSpeaking` + `CloseAudioChannel` + `SetDeviceState(idle)`
- idle 后再 `display->SetAnimatedEmotionMode(true)`（屏幕切表情）

退出 `want=false`：恢复唤醒词、`SetAnimatedEmotionMode(false)`（回时钟）。

⚠️ 两个开关必须一起关：唤醒词和语音处理同时开会抢麦克风、共用重采样器。
⚠️ 切表情必须放在 `SetDeviceState(idle)` **之后**，否则被 idle 的状态监听器覆盖回时钟。

---

## 5. 双向对讲（图传页）

### 5.1 下行：车 → 手机（听车）

```
AudioService monitor sink（16k/16bit/单声道，20ms 一帧）
   → Application::SetAudioMonitorSink
   → AudioBridge::OnMicFrame
   → WebServer::SendBinaryToWsClients   （只发 audio_on==true 的 fd）
   → 浏览器 WS 二进制帧 → playPcm() → AudioBufferSource 排队播放
```

- 只有订阅客户端才发，没人订阅一个字节都不发（`web_server.cc:3053`）
- 所有 WS 写共用 `ws_send_mutex_`，否则状态帧/音频帧在同一条 TCP 流里交错 → 客户端解析失败 → 整站打不开
- 订阅时要 `EnableAudioMonitor(any_on)`：`AS_EVENT_AUDIO_MONITOR_RUNNING` 既控制麦克风采不采，也控制 sink 会不会被调用。不置位 = "订阅成功但一点声音没有"（`web_server.cc:3091-3095`）

### 5.2 上行：手机 → 车（说给车听）

```
浏览器 getUserMedia → AudioContext(16k)
   → ScriptProcessor(1024) → 重采样到 16k
   → 每 320 samples 打包 Int16 → ws.send(ArrayBuffer)
   → ws_handler 判 HTTPD_WS_TYPE_BINARY
   → AudioBridge::PushUplink（队列 25 块 ≈500ms，超了丢最旧）
   → audio_uplink 任务写 I2S → 喇叭
```

- 前端必须 `ws.binaryType='arraybuffer'`
- iOS 要求 `actx.resume()` 在用户手势调用栈里
- ScriptProcessor 缓冲从 4096 降到 1024：4096 在 16k 上下文 = 256ms 才发第一批，就是"反应慢半拍"的主因（`cam_stream.cc:412-415`）
- 麦克风采集输出必须显式写 0 再连 destination（不写会啸叫）
- **HTTP 页面拿不到麦克风**：`getUserMedia` 只在安全上下文（https/localhost）可用。当前主站是 http，所以 iPhone/多数手机只能听不能讲；电脑可用 `chrome://flags` 把内网地址列为安全来源。这是当前方案唯一的硬限制。

---

## 6. 进入 / 退出时序

```
进入图传页：
  GET /cam
    → HTML 加载，<img src="http://<ip>:81/stream">
    → WS 连上 ws://<ip>/ws
    → 发 control_enter
        → StartControlMode()（5 min）
        → OnControlModeChange(true)
            → NotifyControlMode(true) → 关唤醒词/语音 → 回 idle → 屏幕表情
    → :81 stream_handler 启动
        → g_stream_clients 0→1
        → OnVideoStreamActive(true) → NotifyVideoStream(true)（同上，已激活则无变化）

退出（按钮 / pagehide / 5 分钟超时 / WS 断开）：
  stop + control_exit
    → EndControlMode()
        → 停车 → RequestStreamStop() → 清音频订阅 → OnControlModeChange(false)
        → NotifyVideoStream(false)（流退出时）
        → 恢复唤醒词 → 屏幕回时钟
```

---

## 7. 文件索引（相对仓库根目录）

### 7.1 图传 / 控制核心

| 文件 | 内容 |
| --- | --- |
| `main/web_server/cam_stream.cc` | MJPEG 流、单帧、图传页 HTML/JS、:81 独立服务器、对讲前端 |
| `main/web_server/cam_stream.h` | 端点声明、`RequestStreamStop()` |
| `main/web_server/web_server.cc` | :80 主 httpd、WS 协议、控制模式、主控页 HTML、音频注册 |
| `main/web_server/web_server.h` | 会话/控制模式/WsClient/回调接口 |
| `main/web_server/audio_bridge.cc` / `.h` | 对讲上下行桥（PCM 队列 + I2S 播放任务） |
| `main/application.cc` | `NotifyControlMode` / `NotifyVideoStream` / `UpdatePerformanceMode`（:1165-1220） |
| `main/boards/s3-robot-v2/s3_robot_v2_board.cc` | 相机初始化（:1007）、差速回调（:1093）、画面旋转（:1119） |
| `main/boards/s3-robot-v2/motor_controller.h` | `Motor2WD::Drive`（:701 / :828）、`ArmAutoStop`（:673） |
| `main/boards/s3-robot-v2/config.h` | 相机/电机/OLED 引脚 |

### 7.2 相关但非图传

| 文件 | 内容 |
| --- | --- |
| `main/display/car_oled_display.cc` | 控制模式下的表情/时钟切换 |
| `main/boards/s3-robot-v2/distance_guard.h/.cc` | 距离保护（`dist_*` 消息） |
| `main/assets/...`、`main/jpg/image_to_jpeg.h` | JPEG 软编码器 |

---

## 8. 已知限制 / 后续可做

| 限制 | 影响 | 可行解法 |
| --- | --- | --- |
| 主站 http 明文 | 手机浏览器不给麦克风 → 只能听不能讲 | 图传走 http、对讲单独 https 页（双服务器，证书代码仍保留） |
| MJPEG 软编码吃 CPU | 12fps 上限；编码时摇杆靠优先级让路 | 换支持硬件 JPEG 的传感器，或降分辨率 / 降帧率 |
| 单帧 11~18KB | 弱网丢帧/卡顿 | 动态质量（按 RTT/丢包调整） |
| `/frame` 接口保留但前端未用 | Safari 极端兼容性 | 检测 UA 自动切逐帧轮询 |
| 5 分钟硬超时 | 长时间遥控需不断有消息（摇杆 25Hz 天然续期） | 已够用 |
| 无鉴权 | 同一局域网任何人可打开 | 加简单 token / 仅 AP 模式 |
