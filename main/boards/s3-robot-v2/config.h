#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// ===================================================================
//  视觉小车：S3 N16R8 成品板（兼容板型 s3-robot-v2）
//  板载：ES8388 音频 / GC0308 摄像头 / 外接 SSD1306 0.96" OLED / MX1508 电机
//
//  ⚠️ ES8388 是单 I2S 端口双工 codec，Es8388AudioCodec 构造里
//     assert(input_rate == output_rate) —— 必须同采样率，
//     与应用层的重采样（16k -> 24k）机制配合，不要改回 16k/24k。
// ===================================================================
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 16000

// ─────────────────────────────────────────────────
//  音频 ES8388
//  I2C:  SDA=IO1  SCL=IO2（8bit 写地址 0x20；esp_codec_dev 内部 >>1 成 7bit 0x10）
//  I2S:  BCLK=IO14  WS=IO13  DOUT=IO45  DIN=IO12
//  MCLK=IO38 —— zhengchen minicam 系列惯例脚位，
//  已由同系板型代码（zhengchen/cam-ml307）确认，38 空闲
// ─────────────────────────────────────────────────
#define AUDIO_CODEC_I2C_PORT    I2C_NUM_0
#define AUDIO_CODEC_I2C_SDA     GPIO_NUM_1
#define AUDIO_CODEC_I2C_SCL     GPIO_NUM_2
#define AUDIO_CODEC_ES8388_ADDR 0x20   // 8bit 写地址（=7bit 0x10<<1），esp_codec_dev 要求 8bit

#define AUDIO_I2S_GPIO_MCLK  GPIO_NUM_38
#define AUDIO_I2S_GPIO_BCLK  GPIO_NUM_14
#define AUDIO_I2S_GPIO_WS    GPIO_NUM_13
#define AUDIO_I2S_GPIO_DOUT  GPIO_NUM_45
#define AUDIO_I2S_GPIO_DIN   GPIO_NUM_12
#define AUDIO_CODEC_PA_PIN   GPIO_NUM_NC   // 文档未列功放使能脚

// ─────────────────────────────────────────────────
//  屏幕：SSD1306 0.96 寸 128x64，I2C 地址 0x3C
//  2026-12-02：SDA47/SCL48 已通过独立固件扫描和实际显示验证。
//  GPIO39 接单颗 WS2812，GPIO11/41 改作电机方向输入，不再用于屏幕。
// ─────────────────────────────────────────────────
#define DISPLAY_SDA_PIN GPIO_NUM_47
#define DISPLAY_SCL_PIN GPIO_NUM_48
#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  64
#define SSD1306
// ⚠️ 2026-11-28 换 SSD1306 后画面整体 180° 颠倒（上下翻转 + 左右镜像），
//    两个轴一起翻。SSD1306 里 x = SEG remap(0xA0/0xA1)、y = COM 扫描方向(0xC0/0xC8)，
//    两个都开 = 180° 旋转。
//    如果实际只是上下颠倒、左右正常，把 DISPLAY_MIRROR_X 改回 false 就行。
#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y true

// ─────────────────────────────────────────────────
//  电机：MX1508，每轮 2 根 PWM（双 PWM 调速）
//  左轮 = IO11(IN1) / IO41(IN2)，已验证正反向点动；方向修正保留 NVS 设置。
//  右轮 = IO40(前) / IO46(后)。GPIO46 支持输出，但也是 strapping 脚。
//  初始化前输入电平由外部电路决定，软件无法保证复位阶段不抖动。
// ─────────────────────────────────────────────────
#define MOTOR_LF_GPIO GPIO_NUM_11
#define MOTOR_LB_GPIO GPIO_NUM_41
#define MOTOR_RF_GPIO GPIO_NUM_40
#define MOTOR_RB_GPIO GPIO_NUM_46
#define MOTOR_TIMER      LEDC_TIMER_1
#define MOTOR_FREQ_HZ    5000
#define MOTOR_TIMER_BITS LEDC_TIMER_10_BIT
#define MOTOR_LF_CHANNEL LEDC_CHANNEL_0
#define MOTOR_LB_CHANNEL LEDC_CHANNEL_1
#define MOTOR_RF_CHANNEL LEDC_CHANNEL_2
#define MOTOR_RB_CHANNEL LEDC_CHANNEL_3

// ─────────────────────────────────────────────────
//  摄像头：GC0308 DVP（24P 下接座）
//  引脚来自板子原理图 + 出厂固件日志验证：
//    "Detected GC0308 camera" / "Detected camera at address=0x21"
//
//  SCCB：实锤与 ES8388 共用 IO1/IO2 总线（出厂固件同总线扫到
//  0x10 和 0x21；esp32-camera 新驱动 sccb-ng 走 i2c_master，
//  pin_sccb_sda=-1 + sccb_i2c_port=0 直接复用音频总线，见 board .cc）
// ─────────────────────────────────────────────────
#define CAMERA_PIN_D0    GPIO_NUM_7
#define CAMERA_PIN_D1    GPIO_NUM_43
#define CAMERA_PIN_D2    GPIO_NUM_5
#define CAMERA_PIN_D3    GPIO_NUM_6
#define CAMERA_PIN_D4    GPIO_NUM_8
#define CAMERA_PIN_D5    GPIO_NUM_44
#define CAMERA_PIN_D6    GPIO_NUM_10
#define CAMERA_PIN_D7    GPIO_NUM_15
#define CAMERA_PIN_XCLK  GPIO_NUM_17
#define CAMERA_PIN_PCLK  GPIO_NUM_16
#define CAMERA_PIN_VSYNC GPIO_NUM_21
#define CAMERA_PIN_HREF  GPIO_NUM_18   // 与 zhengchen 同系排线一致（原误配 PCLK 复用 → 行同步缺失 → 花屏条纹）
#define CAMERA_PIN_PWDN  GPIO_NUM_NC   // zhengchen 同系板 PWDN=-1 摄像头常开；IO18 让给 HREF
#define CAMERA_PIN_RESET GPIO_NUM_NC   // 原理图独立网络未连 S3，软复位
#define CAMERA_XCLK_FREQ 20000000

// ─────────────────────────────────────────────────
//  按键 / 电池
//  GPIO0 按下即停车；单击对话，双击切表情包并设 60% 音量。下载绑带脚，复位时不要按住。
//  GPIO9 两个分压键共用唤醒 / 打断功能，电压范围沿用 MiniCam 参考接线。
#define BOOT_BUTTON_GPIO GPIO_NUM_0
#define CHAT_KEY_ADC_CHANNEL ADC_CHANNEL_8  // ESP32-S3 ADC1, GPIO9
#define CHAT_KEY_LOW_MAX_MV 700
#define CHAT_KEY_HIGH_MIN_MV 900
#define CHAT_KEY_HIGH_MAX_MV 3000
#define BATTERY_ADC_GPIO GPIO_NUM_3    // 电量监测
#define CHARGE_DETECT_GPIO GPIO_NUM_4  // 充电监测

// WS2812 GRB: GPIO11 belongs exclusively to motor IN1.
#define MANUAL_RGB_LAMP_GPIO GPIO_NUM_39

// ─────────────────────────────────────────────────
//  运动标定（⚠️ 无编码器，只能按实测估计）
//  条件：100% 速度、满电、瓷砖/木地板。电量低、地毯上会明显变慢。
//  用途：把"秒"翻译成"跑多远/转多少度"写进 MCP 工具描述，
//        让大模型有物理锚点，不用凭空猜时间。
//  实测有偏差就只改这两个数，别动电机控制逻辑。
//  标定方法：act("forward") 走 1.5s，量实际距离 → cm/s = 距离 / 1.5
// ─────────────────────────────────────────────────
#define CAL_FORWARD_CM_PER_S 30
#define CAL_SPIN_DEG_PER_S   200

#endif // _BOARD_CONFIG_H_
