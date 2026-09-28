#ifndef TEST_APP_BSP_ADC_H
#define TEST_APP_BSP_ADC_H
#include <stdint.h>

/* 最小 ADC 桩：只提供 app_power.c 实际用到的接口。
 * 完整定义见 inc/bsp/bsp_adc.h，主机端不引入厂商 SDK。 */

uint32_t bsp_battery_mv(void);
void     bsp_adc_init(void);

/** 单次原始转换（不滤波）。app_power.c 的带载跌落保护用它捕捉瞬态凹陷，
 *  因此它的失败标记与换算式常量也必须在此声明。 */
uint16_t bsp_adc_read_raw(uint8_t channel);

#define BSP_ADC_INVALID UINT16_MAX

/* 电池分压换算所需常量（与生产头保持一致） */
#define BSP_VBAT_ADC_CH       1U
#define BSP_ADC_VREF_MV       3300U
#define BSP_ADC_FULL          4096U
#define BSP_VBAT_DIVIDER_NUM  30U
#define BSP_VBAT_DIVIDER_DEN  20U

#endif
