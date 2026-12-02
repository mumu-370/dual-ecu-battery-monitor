#include "bsp_gpio.h"

void LED_Init(void)
{
    RCC->APB2ENR |= (1U << 4);          /* 开 GPIOC 时钟 */

    GPIOC->BSRR = (1U << 13);           /* 先把输出锁存器置高，切到输出态时不会闪亮 */

    GPIOC->CRH &= ~(0xFU << 20);        /* PC13 位于 CRH 的 23:20 位 */
    GPIOC->CRH |=  (0x2U << 20);        /* MODE=10 输出 2MHz，CNF=00 通用推挽 */
}

void LED_On(void)
{
    GPIOC->BRR = (1U << 13);            /* 低电平点亮 */
}

void LED_Off(void)
{
    GPIOC->BSRR = (1U << 13);           /* 高电平熄灭 */
}

void LED_Toggle(void)
{
    GPIOC->ODR ^= (1U << 13);           /* 读回当前电平再取反 */
}

void KEY_Init(void)
{
    RCC->APB2ENR |= (1U << 3);          /* 开 GPIOB 时钟，PB6 用 */
    RCC->APB2ENR |= (1U << 2);          /* 开 GPIOA 时钟，PA2 用 */

    GPIOB->CRL &= ~(0xFU << 24);        /* 先清 PB6 原有配置 */
    GPIOB->CRL |=  (0x8U << 24);        /* MODE=00 输入，CNF=10 上拉/下拉 */
    GPIOB->ODR |=  (1U << 6);           /* ODR 置 1 = 选内部上拉，松开读高 */

    GPIOA->CRL &= ~(0xFU << 8);         /* 先清 PA2 原有配置 */
    GPIOA->CRL |=  (0x8U << 8);         /* MODE=00 输入，CNF=10 上拉/下拉 */
    GPIOA->ODR |=  (1U << 2);           /* ODR 置 1 = 选内部上拉，松开读高 */
}

void KEY_InitReset(void)
{
    RCC->APB2ENR |= (1U << 2);          /* 只开 GPIOA 时钟，PA2 用 */

    GPIOA->CRL &= ~(0xFU << 8);         /* 清 PA2 原有配置 */
    GPIOA->CRL |=  (0x8U << 8);         /* MODE=00 输入，CNF=10 上拉/下拉 */
    GPIOA->ODR |=  (1U << 2);           /* ODR 置 1 = 内部上拉，松开读高 */
}

uint8_t KEY_Read(uint8_t key_id)
{
    if (key_id == KEY_START)            /* 启动键 PB6 */
    {
        if ((GPIOB->IDR & (1U << 6)) == 0U)
        {
            return 1U;                  /* 被按键拉到低电平 = 按下 */
        }
        return 0U;
    }

    if (key_id == KEY_FAULT_RESET)      /* 故障复位键 PA2 */
    {
        if ((GPIOA->IDR & (1U << 2)) == 0U)
        {
            return 1U;
        }
        return 0U;
    }

    return 0U;                          /* 非法编号一律按未按下处理 */
}
