/**
 * @file dev_key.c
 * @brief 面板按键设备驱动实现
 */
#include "dev_key.h"

#include "n32g4fr.h"

#define DEV_KEY_PORT       GPIOA
#define DEV_KEY_MODE_PIN   GPIO_PIN_4
#define DEV_KEY_POWER_PIN  GPIO_PIN_5

/* 消抖与单击/长按/多击判定统一由应用层 app_key 状态机完成，
 * 本层只提供去抖前的瞬时电平，避免两处各做一份滤波。 */
void dev_key_init(void)
{
    GPIO_InitType init;

    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOA, ENABLE);

    GPIO_InitStruct(&init);
    init.Pin        = DEV_KEY_MODE_PIN | DEV_KEY_POWER_PIN;
    init.GPIO_Mode  = GPIO_Mode_IPU; /* 内部上拉输入，低有效 */
    init.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitPeripheral(DEV_KEY_PORT, &init);
}

bool dev_key_raw_mode_pressed(void)
{
    return (DEV_KEY_PORT->PID & DEV_KEY_MODE_PIN) == 0U;
}

bool dev_key_raw_power_pressed(void)
{
    return (DEV_KEY_PORT->PID & DEV_KEY_POWER_PIN) == 0U;
}
