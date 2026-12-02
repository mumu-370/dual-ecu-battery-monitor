#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "main.h"   /* 走 HAL 的 CMSIS 设备头，避免 SPL 的 stm32f10x.h 与 HAL 撞车 */

#define KEY_START        0U   /* 启动按键编号：PB6，按下为低电平 */
#define KEY_FAULT_RESET  1U   /* 故障复位按键编号：PA2，按下为低电平 */

void LED_Init(void);            /* PC13 推挽输出，上电默认熄灭 */
void LED_On(void);              /* 低电平点亮 */
void LED_Off(void);             /* 高电平熄灭 */
void LED_Toggle(void);          /* 翻转一次 */

void KEY_Init(void);            /* PB6 / PA2 上拉输入 */
void KEY_InitReset(void);       /* 只配 PA2：B 板 PB6/PB7 让给 OLED 时用 */
uint8_t KEY_Read(uint8_t key_id); /* 返回 1 = 按下，0 = 松开 */

#endif
