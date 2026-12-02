/* bsp_oled.c —— SSD1306 128x64 单色屏驱动（软件 I2C），移植自作者 ECU-B 的 bsp_oled.c + bsp_i2c.c。
   显存 Oled_Buffer 与屏幕一一对应：1 字节 = 竖排 8 个像素，共 8 页 × 128 列。
   刷新整帧只发一次 I2C 事务，不逐字节 START/STOP。 */
#include "bsp_oled.h"

#define OLED_ADDR       0x3CU          /* SSD1306 常见 7 位地址 */
#define OLED_CTRL_CMD   0x00U          /* 控制字节：后面是命令 */
#define OLED_CTRL_DATA  0x40U          /* 控制字节：后面是显存数据 */

uint8_t OLED_Buffer[128 * 8];          /* 1024 字节显存 */

/* ---------------- 软件 I2C 底层（引脚见 bsp_oled.h） ---------------- */

static void I2C_Delay(void)
{
    volatile uint32_t i;

    for (i = 0U; i < 30U; i++)         /* 30 个空转，约几微秒，够 OLED 采样 */
    {
        __NOP();
    }
}

static void I2C_Pin_OpenDrain(uint8_t pin)
{
    if (pin < 8U)                       /* CRL 管 0~7 脚，CRH 管 8~15 脚 */
    {
        OLED_I2C_PORT->CRL &= ~(0xFU << (pin * 4U));
        OLED_I2C_PORT->CRL |=  (0x7U << (pin * 4U));   /* MODE=11 50MHz，CNF=01 通用开漏 */
    }
    else
    {
        OLED_I2C_PORT->CRH &= ~(0xFU << ((pin - 8U) * 4U));
        OLED_I2C_PORT->CRH |=  (0x7U << ((pin - 8U) * 4U));
    }
}

static void I2C_SCL_High(void) { OLED_I2C_PORT->BSRR = (1U << OLED_SCL_PIN); }
static void I2C_SCL_Low(void)  { OLED_I2C_PORT->BRR  = (1U << OLED_SCL_PIN); }
static void I2C_SDA_High(void) { OLED_I2C_PORT->BSRR = (1U << OLED_SDA_PIN); }
static void I2C_SDA_Low(void)  { OLED_I2C_PORT->BRR  = (1U << OLED_SDA_PIN); }

/*
 * 总线解锁：I2C 规范里的“9 个时钟”恢复法。
 * 当从机在上一次传输中被中途打断（比如这时按了复位键），它会拉着 SDA 不放，
 * 之后的 START 就发不出去，屏幕就停在最后一帧不动。
 * 做法是 SDA 先释放，然后手工打 9 个 SCL 脉冲，把从机内部的状态机走完，最后补一个 STOP。
 */
static void I2C_BusRecover(void)
{
    uint8_t i;

    I2C_SDA_High();                       /* 释放 SDA，交给从机 */
    for (i = 0U; i < 9U; i++)             /* 9 个脉冲足够走完一个字节 + ACK 位 */
    {
        I2C_SCL_Low();
        I2C_Delay();
        I2C_SCL_High();
        I2C_Delay();
    }

    I2C_SDA_Low();                        /* 补一个 STOP：SCL 高时 SDA 由低变高 */
    I2C_Delay();
    I2C_SCL_High();
    I2C_Delay();
    I2C_SDA_High();
    I2C_Delay();
}

static uint8_t I2C_ReadSDA(void)
{
    return ((OLED_I2C_PORT->IDR & (1U << OLED_SDA_PIN)) != 0U) ? 1U : 0U;
}

static void I2C_Init(void)
{
    if (OLED_I2C_PORT == GPIOB)        /* 开对应端口时钟 */
    {
        RCC->APB2ENR |= (1U << 3);
    }
    else if (OLED_I2C_PORT == GPIOA)
    {
        RCC->APB2ENR |= (1U << 2);
    }
    else
    {
        RCC->APB2ENR |= (1U << 4);     /* GPIOC，仅备用 */
    }

    I2C_Pin_OpenDrain(OLED_SCL_PIN);
    I2C_Pin_OpenDrain(OLED_SDA_PIN);

    I2C_BusRecover();                  /* 上电/复位后先把可能被从机拉住的 SDA 解开 */

    I2C_SCL_High();                    /* 空闲：两根线都释放为高 */
    I2C_SDA_High();
    I2C_Delay();
}

static void I2C_Start(void)
{
    I2C_SDA_High();
    I2C_SCL_High();
    I2C_Delay();
    I2C_SDA_Low();                     /* SCL 高时 SDA 下降 = START */
    I2C_Delay();
    I2C_SCL_Low();
    I2C_Delay();
}

static void I2C_Stop(void)
{
    I2C_SDA_Low();
    I2C_Delay();
    I2C_SCL_High();
    I2C_Delay();
    I2C_SDA_High();                    /* SCL 高时 SDA 上升 = STOP */
    I2C_Delay();
}

static void I2C_SendByte(uint8_t data)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)          /* 高位先发 */
    {
        if ((data & 0x80U) != 0U) { I2C_SDA_High(); }
        else                      { I2C_SDA_Low();  }
        I2C_Delay();
        I2C_SCL_High();                /* 从机在 SCL 高电平期间采样 */
        I2C_Delay();
        I2C_SCL_Low();
        I2C_Delay();
        data = (uint8_t)(data << 1U);
    }

    I2C_SDA_High();                    /* 释放 SDA，准备读 ACK */
}

static uint8_t I2C_WaitAck(void)
{
    uint8_t ack;

    I2C_SDA_High();
    I2C_Delay();
    I2C_SCL_High();
    I2C_Delay();
    ack = I2C_ReadSDA();               /* 0 = 从机拉低 = 应答 */
    I2C_SCL_Low();
    I2C_Delay();

    return (ack == 0U) ? 0U : 1U;
}

static uint8_t I2C_StartWriteAddr(uint8_t addr7)
{
    I2C_Start();
    I2C_SendByte((uint8_t)(addr7 << 1U));   /* 最低位 0 = 写 */
    return I2C_WaitAck();                   /* 0 = 从机应答，1 = 无应答（总线异常） */
}

/* ---------------- SSD1306 命令与显存 ---------------- */

/* 发一条命令：地址没应答就解锁总线重来，两次都不行就放弃这条，不让它拖住任务 */
static void OLED_WriteCmd(uint8_t cmd)
{
    uint8_t attempt;

    for (attempt = 0U; attempt < 2U; attempt++)
    {
        if (I2C_StartWriteAddr(OLED_ADDR) == 0U)
        {
            I2C_SendByte(OLED_CTRL_CMD);
            (void)I2C_WaitAck();
            I2C_SendByte(cmd);
            (void)I2C_WaitAck();
            I2C_Stop();
            return;
        }

        I2C_Stop();                    /* 收尾，避免总线停在中间态 */
        I2C_BusRecover();              /* 解锁后重试一次 */
    }
}

void OLED_Init(void)
{
    I2C_Init();

    OLED_WriteCmd(0xAE);   /* 关显示 */
    OLED_WriteCmd(0xD5); OLED_WriteCmd(0x80);   /* 时钟分频 */
    OLED_WriteCmd(0xA8); OLED_WriteCmd(0x3F);   /* 复用率 1/64 */
    OLED_WriteCmd(0xD3); OLED_WriteCmd(0x00);   /* 显示偏移 0 */
    OLED_WriteCmd(0x40);                        /* 起始行 0 */
    OLED_WriteCmd(0x8D); OLED_WriteCmd(0x14);   /* 电荷泵开 */
    OLED_WriteCmd(0x20); OLED_WriteCmd(0x00);   /* 水平寻址模式 */
    OLED_WriteCmd(0xA1);                        /* 段重映射 */
    OLED_WriteCmd(0xC8);                        /* COM 反向扫描 */
    OLED_WriteCmd(0xDA); OLED_WriteCmd(0x12);   /* COM 引脚配置 */
    OLED_WriteCmd(0x81); OLED_WriteCmd(0x7F);   /* 对比度 */
    OLED_WriteCmd(0xD9); OLED_WriteCmd(0xF1);   /* 预充电 */
    OLED_WriteCmd(0xDB); OLED_WriteCmd(0x40);   /* VCOMH */
    OLED_WriteCmd(0xA4);                        /* 跟随显存 */
    OLED_WriteCmd(0xA6);                        /* 正常显示（非反色） */
    OLED_WriteCmd(0x2E);                        /* 关滚动 */
    OLED_WriteCmd(0xAF);                        /* 开显示 */

    OLED_Clear();
    OLED_Refresh();
}

void OLED_Clear(void)
{
    uint16_t i;

    for (i = 0U; i < (uint16_t)sizeof(OLED_Buffer); i++)
    {
        OLED_Buffer[i] = 0x00U;
    }
}

void OLED_Refresh(void)
{
    uint16_t i;

    OLED_WriteCmd(0x21); OLED_WriteCmd(0x00); OLED_WriteCmd(0x7F);   /* 列 0~127 */
    OLED_WriteCmd(0x22); OLED_WriteCmd(0x00); OLED_WriteCmd(0x07);   /* 页 0~7 */

    if (I2C_StartWriteAddr(OLED_ADDR) != 0U)        /* 地址没应答：解锁总线再来一次 */
    {
        I2C_Stop();
        I2C_BusRecover();

        if (I2C_StartWriteAddr(OLED_ADDR) != 0U)
        {
            I2C_Stop();                             /* 两次都不行就跳过这一帧，下个周期再试 */
            return;
        }
    }

    I2C_SendByte(OLED_CTRL_DATA);
    (void)I2C_WaitAck();

    for (i = 0U; i < (uint16_t)sizeof(OLED_Buffer); i++)
    {
        I2C_SendByte(OLED_Buffer[i]);
        (void)I2C_WaitAck();
    }

    I2C_Stop();
}

void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color)
{
    if ((x >= 128U) || (y >= 64U))
    {
        return;
    }

    if (color != 0U)
    {
        OLED_Buffer[x + (y / 8U) * 128U] |=  (uint8_t)(1U << (y % 8U));
    }
    else
    {
        OLED_Buffer[x + (y / 8U) * 128U] &= (uint8_t)~(1U << (y % 8U));
    }
}

/* 6x8 ASCII 字模，覆盖 空格~z 共 95 个字符，每字符 6 字节、每字节一列 */
static const uint8_t g_font_6x8[][6] = {
    {0x00,0x00,0x00,0x00,0x00,0x00}, /*   */
    {0x00,0x00,0x5F,0x00,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14,0x00}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12,0x00}, /* $ */
    {0x23,0x13,0x08,0x64,0x62,0x00}, /* % */
    {0x36,0x49,0x55,0x22,0x50,0x00}, /* & */
    {0x00,0x05,0x03,0x00,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00,0x00}, /* ) */
    {0x08,0x2A,0x1C,0x2A,0x08,0x00}, /* * */
    {0x08,0x08,0x3E,0x08,0x08,0x00}, /* + */
    {0x00,0x50,0x30,0x00,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08,0x00}, /* - */
    {0x00,0x60,0x60,0x00,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02,0x00}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E,0x00}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46,0x00}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31,0x00}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10,0x00}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39,0x00}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30,0x00}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03,0x00}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36,0x00}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E,0x00}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00,0x00}, /* ; */
    {0x00,0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14,0x00}, /* = */
    {0x41,0x22,0x14,0x08,0x00,0x00}, /* > */
    {0x02,0x01,0x51,0x09,0x06,0x00}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E,0x00}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E,0x00}, /* A */
    {0x7F,0x49,0x49,0x49,0x36,0x00}, /* B */
    {0x3E,0x41,0x41,0x41,0x22,0x00}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C,0x00}, /* D */
    {0x7F,0x49,0x49,0x49,0x41,0x00}, /* E */
    {0x7F,0x09,0x09,0x01,0x01,0x00}, /* F */
    {0x3E,0x41,0x41,0x51,0x32,0x00}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F,0x00}, /* H */
    {0x00,0x41,0x7F,0x41,0x00,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01,0x00}, /* J */
    {0x7F,0x08,0x14,0x22,0x41,0x00}, /* K */
    {0x7F,0x40,0x40,0x40,0x40,0x00}, /* L */
    {0x7F,0x02,0x04,0x02,0x7F,0x00}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F,0x00}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E,0x00}, /* O */
    {0x7F,0x09,0x09,0x09,0x06,0x00}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E,0x00}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46,0x00}, /* R */
    {0x46,0x49,0x49,0x49,0x31,0x00}, /* S */
    {0x01,0x01,0x7F,0x01,0x01,0x00}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F,0x00}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F,0x00}, /* V */
    {0x7F,0x20,0x18,0x20,0x7F,0x00}, /* W */
    {0x63,0x14,0x08,0x14,0x63,0x00}, /* X */
    {0x03,0x04,0x78,0x04,0x03,0x00}, /* Y */
    {0x61,0x51,0x49,0x45,0x43,0x00}, /* Z */
    {0x00,0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20,0x00}, /* \ */
    {0x41,0x41,0x7F,0x00,0x00,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04,0x00}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40,0x00}, /* _ */
    {0x00,0x01,0x02,0x04,0x00,0x00}, /* ` */
    {0x20,0x54,0x54,0x54,0x78,0x00}, /* a */
    {0x7F,0x48,0x44,0x44,0x38,0x00}, /* b */
    {0x38,0x44,0x44,0x44,0x20,0x00}, /* c */
    {0x38,0x44,0x44,0x48,0x7F,0x00}, /* d */
    {0x38,0x54,0x54,0x54,0x18,0x00}, /* e */
    {0x08,0x7E,0x09,0x01,0x02,0x00}, /* f */
    {0x08,0x14,0x54,0x54,0x3C,0x00}, /* g */
    {0x7F,0x08,0x04,0x04,0x78,0x00}, /* h */
    {0x00,0x44,0x7D,0x40,0x00,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00,0x00}, /* j */
    {0x00,0x7F,0x10,0x28,0x44,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78,0x00}, /* m */
    {0x7C,0x08,0x04,0x04,0x78,0x00}, /* n */
    {0x38,0x44,0x44,0x44,0x38,0x00}, /* o */
    {0x7C,0x14,0x14,0x14,0x08,0x00}, /* p */
    {0x08,0x14,0x14,0x18,0x7C,0x00}, /* q */
    {0x7C,0x08,0x04,0x04,0x08,0x00}, /* r */
    {0x48,0x54,0x54,0x54,0x20,0x00}, /* s */
    {0x04,0x3F,0x44,0x40,0x20,0x00}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C,0x00}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C,0x00}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C,0x00}, /* w */
    {0x44,0x28,0x10,0x28,0x44,0x00}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C,0x00}, /* y */
    {0x44,0x64,0x54,0x4C,0x44,0x00}, /* z */
};

void OLED_ShowChar(uint8_t x, uint8_t y, char ch)
{
    uint8_t i;
    uint8_t j;
    uint8_t idx;
    uint8_t line;

    if (((uint8_t)ch < 32U) || ((uint8_t)ch > 127U))
    {
        ch = 32;                                  /* 不认识的字符一律画空格 */
    }

    idx = (uint8_t)(ch - 32);

    for (i = 0U; i < 6U; i++)
    {
        line = g_font_6x8[idx][i];                /* 一列 8 个像素，低位在上 */
        for (j = 0U; j < 8U; j++)
        {
            OLED_DrawPixel((uint8_t)(x + i), (uint8_t)(y + j),
                           ((line & (uint8_t)(1U << j)) != 0U) ? 1U : 0U);
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t row, const char *str)
{
    while (*str != '\0')
    {
        OLED_ShowChar(x, (uint8_t)(row * 8U), *str);

        str++;
        x = (uint8_t)(x + 6U);

        if (x > 122U)                             /* 一行写满 128 像素就换行 */
        {
            x = 0U;
            row++;
            if (row >= 8U)
            {
                break;
            }
        }
    }
}
