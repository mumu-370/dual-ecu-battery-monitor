#include "bsp_buzzer.h"

void BUZZER_Init(void)
{
    RCC->APB2ENR |= (1U << 2);          /* 开 GPIOA 时钟，PA8 用 */
    RCC->APB2ENR |= (1U << 11);         /* 开 TIM1 时钟 */

    GPIOA->CRH &= ~(0xFU << 0);         /* PA8 在 CRH 的 3:0 位 */
    GPIOA->CRH |=  (0xAU << 0);         /* MODE=10 2MHz，CNF=10 复用推挽 */

    TIM1->CR1 &= ~(1U << 0);            /* 配置期间先停计数器，避免出杂波 */
    TIM1->PSC  = BUZZER_PSC;            /* 71 -> 1MHz */
    TIM1->ARR  = BUZZER_ARR;            /* 499 -> 周期 500us，即 2kHz */
    TIM1->CCR1 = BUZZER_OFF_LEVEL;      /* 500 = 恒高电平，上电默认静音 */

    TIM1->CCMR1 &= ~(0xFFU << 0);       /* 清通道1模式位 */
    TIM1->CCMR1 |=  (0x6U << 4);        /* OC1M=110 PWM 模式 1 */
    TIM1->CCMR1 |=  (1U << 3);          /* OC1PE=1 打开 CCR1 预装载 */

    TIM1->CCER |= (1U << 0);            /* CC1E=1 通道1输出使能 */
    TIM1->CR1  |= (1U << 7);            /* ARPE=1 ARR 预装载 */
    TIM1->BDTR |= (1U << 15);           /* MOE=1 高级定时器主输出使能 */

    TIM1->EGR   = (1U << 0);            /* UG=1 让 PSC/ARR/CCR1 立刻生效 */
    TIM1->CR1  |= (1U << 0);            /* CEN=1 计数器常开，之后只改 CCR1 */
}

void BUZZER_On(void)
{
    TIM1->CCR1 = BUZZER_ON_DUTY;        /* 125/500 = 25% 方波，驱动级被拉低时发声 */
}

void BUZZER_Off(void)
{
    TIM1->CCR1 = BUZZER_OFF_LEVEL;      /* 500 > ARR，PWM1 恒为高电平 = 静音 */
                                        /* 关键：这块板的驱动级是“低电平通电”，
                                           Off 必须给恒高，给 0 反而会一直响 */
}
