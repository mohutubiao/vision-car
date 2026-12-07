# 视觉小车

基于 XiaoZhi ESP32 的 ESP32-S3 视觉语音小车，原开发名称为“二驴子 V2”，开源仓库名称为 `vision-car`。支持 GC0308 摄像头、ES8388 音频、SSD1306 OLED 表情，以及浏览器图传和双电机遥控。

本项目的小车使用 ESP-IDF **5.5.4**；下方保留的上游多板型说明不代表小车已经迁移到 IDF 6。硬件接线与限制见 [视觉小车接线说明](docs/s3-robot-v2-wiring.md)。兼容性标识仍为 `s3-robot-v2`，不要因项目改名而更改 OTA 板型。

## 开源说明

- 基于 [XiaoZhi ESP32](https://github.com/78/xiaozhi-esp32)，保留原 [MIT 许可证](LICENSE) 和版权声明。
- 小车表情使用 FluxGarage RoboEyes，Copyright (C) 2024-2025 Dennis Hoelscher，采用 [GPL-3.0-or-later](main/third_party/roboeyes/LICENSE)。包含该库的组合固件不能仅按 MIT 发布；分发时须遵守 GPL，并提供对应源码和构建所需文件。其他组件继续遵守各自许可证。
- 这是软件项目，不是经认证的整车安全控制系统。测距传感器缺失或未就绪时可能放行运动，不应依赖其实现防撞或防跌落；电机测试前应架空车轮。
- 不要公开 Wi-Fi 密码、设备令牌、NVS 镜像、串口日志或本机缓存。当前文档和许可证整理不等于已完成全部素材来源审查。

## 本地 HTTPS 与开发准备

安装 ESP-IDF 5.5.4 和 OpenSSL，在仓库根目录运行：

```sh
python scripts/generate_web_cert.py
python _gen_gzip.py
```

可使用 `--ip <设备局域网IP>` 为新证书加入 IP 地址；生成器保留已有证书，不自动替换。设备 IP 改变或证书过期后，如需重新生成，请先自行备份并移走旧证书对。证书和私钥仅保存在本地，不纳入 Git。

浏览器不会自动信任自签证书，访问 HTTPS 前须自行核验并信任证书；生成证书不代表手机麦克风权限已经验证。网页控制仅用于可信局域网，不要做公网端口映射。

当前 HTTPS 私钥会嵌入固件，持有固件即可提取，不能将其视为每设备独立的安全凭据。不要公开含个人证书的二进制；后续如提供通用固件，需要另行解决每设备证书生成或配置。

公开源码应包含小车板级代码、依赖的公共模块、构建输入及第三方许可证；不能仅上传板目录。不要整目录压缩上传，本地交接笔记、调试脚本和日志不属于发布内容。当前仓库仍保留上游多板型结构，不代表其他板型均已验证。

## 小车源码构建

使用 ESP-IDF **5.5.4** 的已激活终端，在源码根目录执行：

```sh
python scripts/generate_web_cert.py
python _gen_gzip.py
python scripts/build.py s3-robot-v2 --name s3-robot-v2
```

Windows 使用 ESP-IDF 官方终端，并将源码放在较短的纯英文路径（例如 `C:/vc`）；过深的目录可能使编译命令超出 Windows 长度限制。Linux/macOS 先加载该版本的 `export.sh`。不需要本机专用的 `_idf_env.ps1`。不要添加 `--wake-word nihaoxiaozhi`，该选项会切换到另一种唤醒引擎；小车默认使用 MultiNet7 自定义唤醒词方案。

V2 的目标、SDK 约束、OLED 兼容选项、PSRAM 预留和唤醒参数集中在 `main/boards/s3-robot-v2/config.json`。硬件屏幕由板级 SSD1306 驱动初始化；保留的 `OLED_SH1106_128X64` 配置项用于既有 128×64 构建路径，不代表应改接 SH1106。发布配置沿用已验证的 32768 字节内部内存预留，不使用其他板型的 98304 字节默认值。

源码包包含已生成的开机动画、时钟位图、拼音表和网页压缩头文件，正常构建无需仓库外素材。重新生成 OLED 素材时，运行 `python scripts/gen_oled_assets.py --boot <frames_data.h> --clock <clock_bitmaps.h>`；重新生成拼音表另需安装 `pypinyin`。固定版本的 `dependencies.lock` 应随源码一起分发，不要以更新依赖来解决环境问题。

构建产物位于 `build/`，项目内部名称仍为 `xiaozhi`。构建不等于允许自动烧录；分区和整片写入命令必须按实际设备另行核对。本项目此次发布范围仅为源码，不含个人证书固件、玩具板级实现或旧版小车板级实现。公共模块为避免回归仍保留其他板型的条件编译分支，这不代表提供对应板型的完整项目。OLED 诊断源码作为可选开发工具保留，正常构建的 `S3_ROBOT_V2_OLED_STRESS` 默认关闭，不运行诊断固件。

## 源码发布准备

在本 Git 工作目录运行以下命令可导出新目录及 ZIP，不会提交或上传：

```sh
python scripts/prepare_vision_car_release.py --output releases/vision-car-source
```

输出目录必须不存在。导出保留必要公共代码、上游板型结构和许可证，排除本地证书、日志、构建产物、Git 历史及原上游 GitHub 工作流；ZIP 中附有 `SOURCE_MANIFEST.sha256`。公开发布前须对导出的快照构建验证，并复核素材与第三方许可。不要对当前工作目录执行无差别 `git add .`。

## 上游项目说明

(English | [中文](README_zh.md) | [日本語](README_ja.md))

## Introduction

👉 [Human: Give AI a camera vs AI: Instantly finds out the owner hasn't washed hair for three days【bilibili】](https://www.bilibili.com/video/BV1bpjgzKEhd/)

👉 [Handcraft your AI girlfriend, beginner's guide【bilibili】](https://www.bilibili.com/video/BV1XnmFYLEJN/)

As a voice interaction entry, the XiaoZhi AI chatbot leverages the AI capabilities of large models like Qwen / DeepSeek, and achieves multi-terminal control via the MCP protocol.

<img src="docs/mcp-based-graph.jpg" alt="Control everything via MCP" width="320">

## Recent Updates

- The mainline now targets ESP-IDF v6.0 or later, with v6.0.2 as the preferred stable SDK. The previous 157-variant baseline was validated on ESP-IDF v6.0.1; the current matrix contains 171 variants, of which 170 support IDF 6.0.x and the ESP32-S31 variant requires IDF 6.1 or later.
- MQTT and BluFi cryptographic code has migrated to PSA Crypto. IDF 6 component splits and third-party dependency compatibility have also been addressed.
- Audio pipeline concurrency, MQTT/UDP packet validation, and release-matrix selection have been hardened.
- ESP-IDF v5.5 is retained only for documented legacy boards. ESP32-P4 Rev1 and Rev3 are both supported on IDF 6 with ESP-SR 2.4.7; see the [ESP-IDF 6.0 Migration Guide](docs/esp-idf-6-migration.md) for full compatibility and board-validation details.

### Features Implemented

- Wi-Fi, wired Ethernet, USB RNDIS, and ML307/EC801E or NT26 Cat.1 4G networking; supported boards can switch between Wi-Fi and 4G
- Offline voice wake-up with [ESP-SR](https://github.com/espressif/esp-sr), including customizable wake words
- Two communication transports: [WebSocket](docs/websocket.md) and [MQTT + UDP](docs/mqtt-udp.md)
- Opus audio streaming with conventional streaming ASR + LLM + TTS pipelines and Realtime end-to-end voice models; AEC-capable hardware supports realtime full-duplex interaction
- Speaker recognition, identifies the current speaker [3D Speaker](https://github.com/modelscope/3D-Speaker)
- OLED / LCD displays with emoji and rich expression support, plus camera vision input on supported boards
- Battery display and power management
- 38 interface languages, with localized voice prompts where available and English fallback
- ESP32, ESP32-C3, ESP32-C5, ESP32-C6, ESP32-S3, and ESP32-P4 chip platforms
- Wi-Fi provisioning through hotspot or BluFi
- Device-side MCP for device control (Speaker, LED, Servo, GPIO, etc.)
- Cloud-side MCP to extend large model capabilities (smart home control, PC desktop operation, knowledge search, email, etc.)
- Customizable wake words, fonts, emojis, and chat backgrounds with online web-based editing ([Custom Assets Generator](https://github.com/78/xiaozhi-assets-generator))

## Hardware

### Breadboard DIY Practice

See the Feishu document tutorial:

👉 ["XiaoZhi AI Chatbot Encyclopedia"](https://ccnphfhqs21z.feishu.cn/wiki/F5krwD16viZoF0kKkvDcrZNYnhb?from=from_copylink)

Breadboard demo:

![Breadboard Demo](docs/v1/wiring2.jpg)

### Supports 138 Board Directories and 171 Release Variants (Partial List)

- <a href="https://oshwhub.com/li-chuang-kai-fa-ban/li-chuang-shi-zhan-pai-esp32-s3-kai-fa-ban" target="_blank" title="LiChuang ESP32-S3 Development Board">LiChuang ESP32-S3 Development Board</a>
- <a href="https://github.com/espressif/esp-box" target="_blank" title="Espressif ESP32-S3-BOX-3">Espressif ESP32-S3-BOX-3</a>
- <a href="https://docs.m5stack.com/zh_CN/core/CoreS3" target="_blank" title="M5Stack CoreS3">M5Stack CoreS3</a>
- <a href="https://docs.m5stack.com/en/atom/Atomic%20Echo%20Base" target="_blank" title="AtomS3R + Echo Base">M5Stack AtomS3R + Echo Base</a>
- <a href="https://gf.bilibili.com/item/detail/1108782064" target="_blank" title="Magic Button 2.4">Magic Button 2.4</a>
- <a href="https://www.waveshare.net/shop/ESP32-S3-Touch-AMOLED-1.8.htm" target="_blank" title="Waveshare ESP32-S3-Touch-AMOLED-1.8">Waveshare ESP32-S3-Touch-AMOLED-1.8</a>
- <a href="https://github.com/Xinyuan-LilyGO/T-Circle-S3" target="_blank" title="LILYGO T-Circle-S3">LILYGO T-Circle-S3</a>
- <a href="https://oshwhub.com/tenclass01/xmini_c3" target="_blank" title="XiaGe Mini C3">XiaGe Mini C3</a>
- <a href="https://oshwhub.com/movecall/cuican-ai-pendant-lights-up-y" target="_blank" title="Movecall CuiCan ESP32S3">CuiCan AI Pendant</a>
- <a href="https://github.com/WMnologo/xingzhi-ai" target="_blank" title="WMnologo-Xingzhi-1.54">WMnologo-Xingzhi-1.54TFT</a>
- <a href="https://www.seeedstudio.com/SenseCAP-Watcher-W1-A-p-5979.html" target="_blank" title="SenseCAP Watcher">SenseCAP Watcher</a>
- <a href="https://www.bilibili.com/video/BV1BHJtz6E2S/" target="_blank" title="ESP-HI Low Cost Robot Dog">ESP-HI Low Cost Robot Dog</a>

<div style="display: flex; justify-content: space-between;">
  <a href="docs/v1/lichuang-s3.jpg" target="_blank" title="LiChuang ESP32-S3 Development Board">
    <img src="docs/v1/lichuang-s3.jpg" width="240" />
  </a>
  <a href="docs/v1/espbox3.jpg" target="_blank" title="Espressif ESP32-S3-BOX3">
    <img src="docs/v1/espbox3.jpg" width="240" />
  </a>
  <a href="docs/v1/m5cores3.jpg" target="_blank" title="M5Stack CoreS3">
    <img src="docs/v1/m5cores3.jpg" width="240" />
  </a>
  <a href="docs/v1/atoms3r.jpg" target="_blank" title="AtomS3R + Echo Base">
    <img src="docs/v1/atoms3r.jpg" width="240" />
  </a>
  <a href="docs/v1/magiclick.jpg" target="_blank" title="Magic Button 2.4">
    <img src="docs/v1/magiclick.jpg" width="240" />
  </a>
  <a href="docs/v1/waveshare.jpg" target="_blank" title="Waveshare ESP32-S3-Touch-AMOLED-1.8">
    <img src="docs/v1/waveshare.jpg" width="240" />
  </a>
  <a href="docs/v1/lilygo-t-circle-s3.jpg" target="_blank" title="LILYGO T-Circle-S3">
    <img src="docs/v1/lilygo-t-circle-s3.jpg" width="240" />
  </a>
  <a href="docs/v1/xmini-c3.jpg" target="_blank" title="XiaGe Mini C3">
    <img src="docs/v1/xmini-c3.jpg" width="240" />
  </a>
  <a href="docs/v1/movecall-cuican-esp32s3.jpg" target="_blank" title="CuiCan">
    <img src="docs/v1/movecall-cuican-esp32s3.jpg" width="240" />
  </a>
  <a href="docs/v1/wmnologo_xingzhi_1.54.jpg" target="_blank" title="WMnologo-Xingzhi-1.54">
    <img src="docs/v1/wmnologo_xingzhi_1.54.jpg" width="240" />
  </a>
  <a href="docs/v1/sensecap_watcher.jpg" target="_blank" title="SenseCAP Watcher">
    <img src="docs/v1/sensecap_watcher.jpg" width="240" />
  </a>
  <a href="docs/v1/esp-hi.jpg" target="_blank" title="ESP-HI Low Cost Robot Dog">
    <img src="docs/v1/esp-hi.jpg" width="240" />
  </a>
</div>

## Software

### Firmware Flashing

For beginners, it is recommended to use the firmware that can be flashed without setting up a development environment.

The firmware connects to the official [xiaozhi.me](https://xiaozhi.me) server by default. Personal users can register an account to use the Qwen real-time model for free.

👉 [Beginner's Firmware Flashing Guide](https://ccnphfhqs21z.feishu.cn/wiki/Zpz4wXBtdimBrLk25WdcXzxcnNS)

### Development Environment

- Cursor or VSCode
- Install the ESP-IDF plugin. [ESP-IDF v6.0.2](https://github.com/espressif/esp-idf/releases/tag/v6.0.2) is preferred; use a stable v6.0 or later release. ESP-IDF v5.5.2 is retained only for legacy board compatibility
- Linux is better than Windows for faster compilation and fewer driver issues
- This project uses Google C++ code style, please ensure compliance when submitting code

### Developer Documentation

- [ESP-IDF 6.0 Migration Guide](docs/esp-idf-6-migration.md) - SDK compatibility, component changes, legacy hardware support, and board validation status
- [Custom Board Guide](docs/custom-board.md) - Learn how to create custom boards for XiaoZhi AI
- [MCP Protocol IoT Control Usage](docs/mcp-usage.md) - Learn how to control IoT devices via MCP protocol
- [MCP Protocol Interaction Flow](docs/mcp-protocol.md) - Device-side MCP protocol implementation
- [MQTT + UDP Hybrid Communication Protocol Document](docs/mqtt-udp.md)
- [A detailed WebSocket communication protocol document](docs/websocket.md)

## Large Model Configuration

If you already have a XiaoZhi AI chatbot device and have connected to the official server, you can log in to the [xiaozhi.me](https://xiaozhi.me) console for configuration.

👉 [Backend Operation Video Tutorial (Old Interface)](https://www.bilibili.com/video/BV1jUCUY2EKM/)

## Related Open Source Projects

For server deployment on personal computers, refer to the following open-source projects:

- [xinnan-tech/xiaozhi-esp32-server](https://github.com/xinnan-tech/xiaozhi-esp32-server) Python server
- [joey-zhou/xiaozhi-esp32-server-java](https://github.com/joey-zhou/xiaozhi-esp32-server-java) Java server
- [AnimeAIChat/xiaozhi-server-go](https://github.com/AnimeAIChat/xiaozhi-server-go) Golang server
- [hackers365/xiaozhi-esp32-server-golang](https://github.com/hackers365/xiaozhi-esp32-server-golang) Golang server

Other client projects using the XiaoZhi communication protocol:

- [huangjunsen0406/py-xiaozhi](https://github.com/huangjunsen0406/py-xiaozhi) Python client
- [TOM88812/xiaozhi-android-client](https://github.com/TOM88812/xiaozhi-android-client) Android client
- [100askTeam/xiaozhi-linux](http://github.com/100askTeam/xiaozhi-linux) Linux client by 100ask
- [78/xiaozhi-sf32](https://github.com/78/xiaozhi-sf32) Bluetooth chip firmware by Sichuan
- [QuecPython/solution-xiaozhiAI](https://github.com/QuecPython/solution-xiaozhiAI) QuecPython firmware by Quectel

Custom Assets Tools:

- [78/xiaozhi-assets-generator](https://github.com/78/xiaozhi-assets-generator) Custom Assets Generator (Wake words, fonts, emojis, backgrounds)

## About the Project

The upstream XiaoZhi ESP32 code is released under the MIT license. This vision-car derivative also links GPL-3.0-or-later RoboEyes code; see the licensing notes at the top of this page. The combined firmware is not MIT-only.

We hope this project helps everyone understand AI hardware development and apply rapidly evolving large language models to real hardware devices.

If you have any ideas or suggestions, please feel free to raise Issues or join our [Discord](https://discord.gg/C759fGMBcZ) or QQ group: 1095994019

## Star History

<a href="https://star-history.com/#78/xiaozhi-esp32&Date">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/svg?repos=78/xiaozhi-esp32&type=Date&theme=dark" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/svg?repos=78/xiaozhi-esp32&type=Date" />
   <img alt="Star History Chart" src="https://api.star-history.com/svg?repos=78/xiaozhi-esp32&type=Date" />
 </picture>
</a>
