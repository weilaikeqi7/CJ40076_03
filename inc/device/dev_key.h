/**
 * @file dev_key.h
 * @brief 面板按键设备驱动（PA4 模式键、PA5 电源键，封装硬件配置与 30ms 滤波消抖）
 *
 * 职责边界：
 *   - 负责两路轻触按键的 GPIO 上拉输入初始化与瞬时电平采样；
 *   - 消抖与单击/长按/多击/双键判定由应用层 app_key 状态机统一完成。
 */
#ifndef DEV_KEY_H
#define DEV_KEY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 初始化面板按键引脚（PA4、PA5 上拉输入）
 */
void dev_key_init(void);

/**
 * @brief 读取模式键瞬时物理电平（未消抖）
 * @return true 按下（低电平），false 未按（高电平）
 */
bool dev_key_raw_mode_pressed(void);

/**
 * @brief 读取电源键瞬时物理电平（未消抖）
 * @return true 按下（低电平），false 未按（高电平）
 */
bool dev_key_raw_power_pressed(void);

#ifdef __cplusplus
}
#endif

#endif /* DEV_KEY_H */
