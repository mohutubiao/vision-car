# OLED 表情实现与素材溯源

> 结论先说：本项目屏幕上的那张「机器人脸」**不是图片素材**，是开源库 **FluxGarage RoboEyes** 实时算出来的几何图形（圆角矩形眼睛 + 三角形眼皮）。
> 眼睛来自库，**嘴是我们自己画的**（库里没有嘴）。

---

## 1. 原仓库哪一块

| 项 | 内容 |
| --- | --- |
| 上游仓库 | `https://github.com/FluxGarage/RoboEyes` |
| 作者 / 版权 | Dennis Hoelscher（Copyright (C) 2024-2025） |
| 版本 | 头文件标注 **V 1.1.1**；Arduino 库元数据 `library.properties` 为 `1.1.2` |
| 许可证 | **GPL-3.0**（头文件顶部声明完整保留） |
| 具体是哪一块 | 原仓库**只有一个源文件**：`src/FluxGarage_RoboEyes.h`，里面只有一个类 `template<typename AdafruitDisplay> class RoboEyes` |

真正画出这张脸的三个函数（行号按本项目 vendored 副本）：

| 函数 | 行 | 作用 |
| --- | --- | --- |
| `RoboEyes::update()` | 366 | 帧计时 + 眨眼/张望/动画状态机，每帧调用一次 |
| `RoboEyes::drawEyes()` | 692–968 | **真正的绘制**：眼睛圆角矩形、上下眼睑三角、汗滴、爱心眼 |
| `RoboEyes::setMood()` | 419 | 情绪 → 眼睛比例/眼睑/下垂度 |

也就是说，如果只想看「表情长什么样」的源头，看 `drawEyes()` 一个函数就够了。

本项目里的副本：`main/third_party/roboeyes/src/FluxGarage_RoboEyes.h`（974 行）

---

## 2. 这份代码的三跳来历

```
FluxGarage/RoboEyes 官方 1.1.1（Arduino + Adafruit_GFX，721 行）
        │  社区改成 ESP-IDF 可编译版
        ▼
qebabe「小智桌面机器人」项目  main/third_party/roboeyes/（974 行，+4 种情绪）
        │  逐字节复制，只改 2 行
        ▼
本项目 xiaozhi-s3-robot  main/third_party/roboeyes/src/FluxGarage_RoboEyes.h
```

### 2.1 中间那层（qebabe 项目）

本项目保留的移植源码位于 `main/third_party/roboeyes/src/FluxGarage_RoboEyes.h`。中间参考包曾包含 `qebabe-xiaoche`、`n16r8-1227-xiaoche` 板型，README 为「小智桌面机器人项目」。尚未核实该参考包的公开仓库和提交号，下述差异是历史本地对比记录，不代表已独立复核完整来源链。

相对官方 1.1.1 的改造：

1. **去掉 Arduino/Adafruit 依赖**：`#include <cstdint>` + `typedef uint8_t byte`；`BGCOLOR`/`MAINCOLOR` 从定义改为 `extern`（定义挪到 `roboeyes_adapter.cc`）。
2. **构造函数改为显式初始化全部成员**：官方版靠类内初始化算默认坐标，这里先把坐标置 0，再由 `begin()` 现算（规避成员初始化顺序问题）。
3. **新增 4 种 mood**：`SURPRISED`(4) / `SLEEPY`(5) / `EVIL`(6) / `LOVING`(7)，官方只有 `DEFAULT/TIRED/ANGRY/HAPPY`。
4. 附带 `examples/`、`LICENSE.txt`、`library.properties`、`README_副本.md`（官方 README）。

同源校验（SHA256 前 12 位一致 = 同一份文件）：

```
3BE23597FFEF  qebabe 包 / ZHINENG-xiaoche-C3MINI / xiaozhi-car / _c3_car_ref / xiaozhi-wha103
47AD0DF3D4EE  本项目（= 上一行 + 2 行 extern 改动）
```

### 2.2 本项目这层的改动（只有 2 行）

```diff
-uint8_t BGCOLOR = 0;      // background and overlays
-uint8_t MAINCOLOR = 1;    // drawings
+extern uint8_t BGCOLOR;
+extern uint8_t MAINCOLOR;
```

原因：本项目 `main/display/roboeyes_adapter.cc`（给 LVGL 用的官方适配层）也 include 这个头，两处都定义会多重定义。**库的绘制逻辑一行未改。**

---

## 3. 本项目里的接入点（全部在 `main/display/car_oled_display.cc`）

| 位置 | 名称 | 作用 |
| --- | --- | --- |
| 868–871 | 宏垫片 | `typedef uint8_t byte`；把 Arduino 的 `millis()` / `random(n)` 换成 `esp_timer_get_time()` / `esp_random()` |
| 875–888 | `class OledGfx` | 图形后端：只实现库需要的 4 个原语 `clearDisplay` / `display` / `fillRoundRect` / `fillTriangle`（前两个故意留空，清屏推屏由 `RenderTick()` 统一管） |
| 890–912 | `InitRoboEyes()` | `begin(128, 40, 50)` + `setWidth(28,28)` + 手动摆位（左眼 31,4 / 右眼 69,4）+ `setAutoblinker(ON)` |
| 917–954 | `ApplyRoboEmotion(int idx)` | 8 组情绪 → 调库的 `setMood/setPosition/setCuriosity/setHFlicker/setVFlicker/anim_laugh` |
| 956–978 | `RenderFace()` | 每帧 `eyes_->update()`，然后调 `DrawMouth()` 画嘴 |
| 1000–1013 | `DrawMouth()` | **嘴是自己画的**（11x9 圆角实心块），说话时 110ms 周期开合 |
| 1591–1636 | `SetEmotion()` | 服务端情绪字符串 → 8 组 idx 的归并表 |

`main/display/car_oled_display.h:20` 有 `RoboEyes` 的前向声明（避免头文件依赖 GPL 库）。

### 用到的上游 API 清单

| API | vendored 行 | 本项目调用处 |
| --- | --- | --- |
| `begin(w,h,fps)` | 356 | `InitRoboEyes()` |
| `update()` | 366 | `RenderFace()` |
| `setWidth(l,r)` | 390 | `InitRoboEyes()` / `ApplyRoboEmotion()` |
| `setMood(mood)` | 419 | `ApplyRoboEmotion()` |
| `setPosition(pos)` | 499 | `ApplyRoboEmotion()` |
| `setAutoblinker(on)` | 552 | `InitRoboEyes()` |
| `setIdleMode(on)` | 562 | `ApplyRoboEmotion()`（**一律关闭**，否则眼睛会自己乱瞟） |
| `setCuriosity(on)` | 572 | `ApplyRoboEmotion()`（thinking / listening / surprised） |
| `setHFlicker(on,n)` | 582 | `ApplyRoboEmotion()`（angry） |
| `setVFlicker(on,n)` | 591 | `ApplyRoboEmotion()`（speaking） |
| `setSweat(on)` | 599 | 仅每帧复位为关 |
| `anim_laugh()` | 684 | `ApplyRoboEmotion()`（happy） |

### 8 组情绪映射

| idx | 触发字符串（部分） | 库调用 | 屏幕效果 |
| --- | --- | --- | --- |
| 0 | neutral / sleepy | `setMood(DEFAULT)` | 默认圆眼，正视 |
| 1 | happy / loving / cool / winking | `setMood(HAPPY)` + `anim_laugh()` | 笑眼 |
| 2 | sad / crying / embarrassed | `setMood(TIRED)` + `setPosition(S)` | 眼皮下垂、往下看 |
| 3 | thinking / confused / silly | `setMood(DEFAULT)` + `setPosition(N)` + curiosity | 往上看、外侧眼放大 |
| 4 | listening / curious | `setMood(DEFAULT)` + curiosity | 正视、专注 |
| 5 | speaking / laughing | `setMood(DEFAULT)` + `setVFlicker(true,3)` | 轻微上下抖（嘴另行动） |
| 6 | surprised / shocked | `setMood(DEFAULT)` + curiosity + `setWidth(34,34)` | 眼睛放到最大 |
| 7 | angry / mad | `setMood(ANGRY)` + `setHFlicker(true,2)` | 怒眉 + 横向抖 |

> 注意：idx=6 变宽后必须手动 `eyeLxNext = 25`，因为 `setPosition(DEFAULT)` 是按「当前」宽度居中的，不加会偏右 6px。

---

## 4. 许可证 / 开源整理注意

- 库是 **GPL-3.0**。版权头在 `main/third_party/roboeyes/src/FluxGarage_RoboEyes.h` 第 1–23 行，**完整保留，不要删**。
- ⚠️ **本项目 vendored 目录目前只有那一个 `.h`**，缺 `LICENSE.txt`、`library.properties`、`README`、`examples/`（qebabe 包里有全套）。对外发布源码前应把 `LICENSE.txt` 补回 `main/third_party/roboeyes/`，并在该目录 README 里写明「来源 FluxGarage/RoboEyes V1.1.1 + 本仓库改动」。
- GPL-3.0 静态链接进固件后，分发固件需同时提供完整对应源码。

---

## 5. 附：仓库里还有一套没在用的表情

`main/display/emotion_face.h` —— 21 种 emoji 风格表情（`neutral/happy/laughing/.../confused`），移植自 C3 项目的 `main/display/lvgl_display/emotion_eyes.cc`。

**当前没有任何文件 include 它**（全仓库 `#include "emotion_face.h"` 命中 0 次），是不参与编译的死代码。以后若要换成 21 表情的 emoji 风格，从这里接即可。

另外 `main/display/emote_display.cc` + `expression_emote.h` 是 LVGL 屏（esp-box 等板型）用的 GIF 表情引擎，与本 OLED 板无关。

---

## 6. 自行核对命令

```powershell
# 1) 与 qebabe 参考版对比（应只差 BGCOLOR/MAINCOLOR 两行）
python -c "import io,difflib;a=io.open(r'main/third_party/roboeyes/src/FluxGarage_RoboEyes.h',encoding='utf-8',errors='replace').read().split('\n');b=io.open(r'<reference-checkout>/main/third_party/roboeyes/src/FluxGarage_RoboEyes.h',encoding='utf-8',errors='replace').read().split('\n');print('\n'.join(difflib.unified_diff(b,a,'ref','ours',n=1,lineterm='')))"

# 2) 哈希
Get-FileHash main\third_party\roboeyes\src\FluxGarage_RoboEyes.h -Algorithm SHA256
```

预期：diff 只有 `BGCOLOR`/`MAINCOLOR` 两行；本项目哈希前 12 位 `47AD0DF3D4EE`，参考版 `3BE23597FFEF`。
