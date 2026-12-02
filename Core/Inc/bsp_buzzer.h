#ifndef __BSP_BUZZER_H
#define __BSP_BUZZER_H

#include "main.h"   /* 统一走 HAL 引入的 CMSIS 设备头 */

#define BUZZER_PSC       71U    /* 72MHz/(71+1) = 1MHz 计数时钟 */
#define BUZZER_ARR       499U   /* 1MHz/500 = 2kHz 方波，与作者一致 */
#define BUZZER_ON_DUTY   125U   /* 125/500 = 25% 占空比，出声 */
#define BUZZER_OFF_LEVEL 500U   /* 500 > ARR，PWM1 恒输出高电平 = 静音（本板驱动级低电平通电） */

void BUZZER_Init(void);     /* PA8 复用推挽 + TIM1_CH1 PWM，默认恒高静音 */
void BUZZER_On(void);       /* 25% 方波，发声 */
void BUZZER_Off(void);      /* 恒高电平，静音 */

#endif
