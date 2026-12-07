#ifndef WAKE_WORD_MODELS_H
#define WAKE_WORD_MODELS_H

#include <string>
#include <vector>

/* 自定义唤醒词配置（2026-11-10 移植自 xiaozhi-s3-board）
   ------------------------------------------------
   模型本身来自 assets 分区的 srmodels.bin，**不在固件里**；
   引擎（AFE/MultiNet）起来后不能再换模型，所以这里的选择是
   「存 NVS + 重启生效」。

   唤醒词分两部分：
     · command：**拼音**，如 "ni hao xiao zhi"，喂给 esp_mn_commands_add
     · display：中文，如 "你好小智"，仅用于显示 / 发给服务端
   ⚠️ esp_mn_commands_add() 传中文会在 phrase_init_from_phoneme_cn 里
      空指针 → 开机无限重启（实测过），所以中文一律拦在门外。
*/
namespace wakeword {

/* 引擎初始化时登记「这次镜像里有哪些 Multinet 模型」，供网页展示 */
void RegisterAvailable(bool has_multinet);
bool HasMultinet();

/* 自定义唤醒词（拼音）。空 = 没设置过，沿用 sdkconfig 的编译期默认值 */
std::string GetCustomText();
void SetCustomText(const std::string& text);
std::string GetCustomDisplay();
void SetCustomDisplay(const std::string& display);

/* 灵敏度 1-99，越小越敏感（esp-sr 的 det_threshold = 值/100） */
int GetThreshold();
void SetThreshold(int value);

/* 命令词合法性：只能是拼音（字母/空格/数字/单引号） */
bool IsValidCommand(const std::string& text);

/* 中文 → 无调拼音（空格分隔）。设备端离线查表（pinyin_table.h，6763 个字），
   因为 esp_mn_commands_add() 只吃拼音、传中文会空指针崩溃。
   例："你好小车" → "ni hao xiao che"。无法转写的字符（标点/英文）直接丢弃。 */
std::string ToPinyin(const std::string& utf8);

}  // namespace wakeword

#endif  // WAKE_WORD_MODELS_H
