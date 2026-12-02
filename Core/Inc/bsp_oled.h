#ifndef __BSP_OLED_H
#define __BSP_OLED_H

#include "main.h"

/* 软件 I2C 引脚：与作者 ECU-B 板一致（PB6=SCL、PB7=SDA）。
   若你的板子是 PA4=SCL、PA3=SDA，只改下面四行即可，驱动逻辑不用动。 */
#define OLED_I2C_PORT   GPIOB
#define OLED_SCL_PIN    6U
#define OLED_SDA_PIN    7U

extern uint8_t OLED_Buffer[128 * 8];   /* 1024 字节显存，按页存放 */

void OLED_Init(void);                  /* 初始化 SSD1306 并清屏 */
void OLED_Clear(void);                 /* 只清显存，不刷新屏幕 */
void OLED_Refresh(void);               /* 把显存整帧刷到屏幕（约 30~40ms） */
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color);
void OLED_ShowChar(uint8_t x, uint8_t y, char ch);          /* 6x8 字模，y 是像素行 */
void OLED_ShowString(uint8_t x, uint8_t row, const char *str); /* row 是 0~7 的字符行 */

#endif
