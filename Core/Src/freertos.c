/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "queue.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ntc_table.h"          /* ADC 码转摄氏度的查表 */
#include <stdio.h>              /* sprintf 拼日志缓冲，不需要 fputc 重定向 */
#include "usart.h"              /* huart1，日志从这里出去 */
#include "bsp_gpio.h"           /* LED(PC13) 与按键(PB6/PA2) 的板级驱动 */
#include "bsp_buzzer.h"         /* 蜂鸣器 PA8 + TIM1_CH1 PWM */
#include "bsp_oled.h"           /* OLED 128x64，软件 I2C 在 PB6/PB7（只给 B 板用） */
  /* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint16_t           mask;        /* 这个故障对应 g_fault_flags 的哪一位 */
  volatile uint32_t *count;       /* 指向“一共发生几次”的计数器地址 */
  uint32_t           pending_ms;  /* 当前已经连续异常了多少毫秒 */
  uint32_t           recovery_ms; /* 当前已经连续正常了多少毫秒（下一步才用） */
} FaultItem_t;

  /* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MY_ID    0x302   /* 本机 CAN 报文 ID，改板号只改这一处 */
#if (MY_ID == 0x301)
#define PEER_ID  0x302   /* A 板对端是 B */n
#else
#define PEER_ID  0x301   /* B 板对端是 A */
#endif

#define FAULT_OV   0x0001U        /* bit0 过压：vbat>4200 置位，<4100 清除 */
#define FAULT_UV   0x0002U        /* bit1 欠压：vbat<3000 置位，>3100 清除 */
#define FAULT_NTC_OPEN   0x0008U  /* bit3 NTC 开路：ntc_avg>=3900（PA1 被上拉到 3.3V） */
#define FAULT_NTC_SHORT  0x0010U  /* bit4 NTC 短路：ntc_avg<=60（PA1 被拉到 0V） */
#define FAULT_OT   0x0004U        /* bit2 过温：ntc_avg<=815 置位，>=941 清除 */
#define FAULT_CAN_DEGRADED 0x0020U /* bit5 CAN 干扰/被动错误（EWGF 或 EPVF 置位）：只进故障字，不参与数值复算 */
#define FAULT_CAN_BUSOFF   0x0040U /* bit6 CAN 已进入总线关闭（BOFF） */
#define CAN_FAULT_CONFIRM_TICKS 3U  /* 连续 3 拍（300ms）才确认总线故障，躲开 ABOM 自愈的瞬时抖动 */
#define CAN_FAULT_RECOVER_TICKS 10U /* 连续 10 拍（1000ms）正常才清除 */
#define NTC_OT_TRIP   815U        /* 60℃ 对应的 ADC 码 */
#define NTC_OT_CLEAR  941U        /* 55℃ 对应的 ADC 码 */
#define FAULT_CONFIRM_MS   500U   /* 连续异常满 500ms 才确认置位 */
#define FAULT_RECOVER_MS   1000U  /* 连续正常满 1000ms 才清除故障位 */
#define FAULT_PERIOD_MS    100U   /* 本任务周期，每轮计时累加这么多（与 vTaskDelay 一致） */

#define HEALTH_PERIOD_MS       1000U   /* Health 任务检查周期 */
#define HEALTH_ADC_TIMEOUT_MS   300U   /* Adc 周期 100ms，3 倍容忍 */
#define HEALTH_TX_TIMEOUT_MS    300U   /* 发送任务 100ms，3 倍容忍 */
#define HEALTH_RX_TIMEOUT_MS    500U   /* 接收任务 200ms 超时轮转，2.5 倍容忍 */
#define BUSOFF_REINIT_MS        3000U  /* bus-off 持续这么久还没自愈，就软件重启一次 */


#define FAULT_IDX_OV      0U      /* 配置表下标，顺序不能乱 */
#define FAULT_IDX_UV      1U
#define FAULT_IDX_OT      2U
#define FAULT_IDX_OPEN    3U
#define FAULT_IDX_SHORT   4U


#define FAULT_FRAME_ID   0x303U   /* 故障帧 ID：只在 0x301 板（A 侧）发送，B 侧只接收 */
#define VOLTAGE_FRAME_ID 0x301U   /* 电压帧固定 ID，不再借用节点号 */
#define TEMP_FRAME_ID    0x302U   /* 温度帧 ID，作者协议里的温度帧 */
#if (MY_ID == 0x301)
#define FAULT_TX_ENABLE  1        /* 本块板是 A 侧，要发 0x303 */
#else
#define FAULT_TX_ENABLE  0        /* 本块板是 B 侧，只收不发 */
#endif

  /* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

  /* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern CAN_HandleTypeDef hcan1;   /* CAN1 外设句柄 */

uint32_t g_can_tx_count;    /* 发送计数：每成功交给寄存器一次 +1（不代表对端收到） */
uint32_t g_can_rx_count;    /* 接收任务从队列取出并处理的报文数 */
uint32_t g_can_last_id;     /* 最后收到的那条报文的 StdId */

uint8_t  g_can_data[8];     /* 最后一条 ID 匹配帧的 8 字节数据副本 */
uint32_t g_can_ok;          /* 有效帧数：ID 匹配 且 Alive 序号连续 */
QueueHandle_t xCanRxQ;      /* 中断→任务的数据队列，8 格，每格一个 CanMsg_t */
uint32_t      g_can_irq_count; /* 接收中断次数：CAN1_RX0 中断进来多少次 */

volatile uint8_t  g_alive_tx;   /* 本机 Alive 计数，0~15 循环，塞在 0x301 帧 Byte4 低 4 位 */
volatile uint32_t g_alive_err;  /* 对端 Alive 断号次数，0 = 一直连续正常 */
volatile uint8_t g_alive_last = 0xFFU; /* 上一个收到的 Alive 值，0xFF = 还没收到过首帧 */
volatile uint8_t  g_peer303_alive_last = 0xFFU; /* 上一次收到的 0x303 Alive，0xFF = 还没收到过 */
volatile uint32_t g_peer303_alive_err;          /* 0x303 序号不连续次数，0 = 一帧没丢 */
volatile TickType_t g_peer303_tick;             /* 最后一次收到可信 0x303 的时刻 */
volatile uint8_t  g_peer_stale;                 /* 1 = 超过 500ms 没收到可信 0x303，对端结论不可信 */
volatile uint32_t g_rx_task_enter;     /* 接收任务进过死循环的标记，证明任务被调度过 */
volatile int32_t  g_rx_create_ret;     /* xTaskCreate 返回值，1 = 创建成功 */
volatile uint16_t g_my_id;             /* 本机 ID 的运行期副本，方便 Watch 核对烧的是哪块 */

extern volatile uint16_t g_adc_raw[16]; /* DMA 环形缓冲：偶数位=PA0 电池，奇数位=PA1 NTC */
volatile uint16_t g_adc_avg;  /* PA0 的 8 点平均，0~4095，转电位器应跟着变 */
volatile uint16_t g_ntc_avg;  /* PA1 的 8 点平均，2084≈25℃，4091≈开路，0≈短路 */
volatile uint32_t g_vbat_mv;  /* 电池电压，单位毫伏，满量程 4950（=3300×1.5 分压比） */
volatile uint8_t  g_ntc_temp_c; /* NTC 换算出的温度，单位摄氏度，0~60 饱和 */
volatile TickType_t g_sample_tick; /* 最近一次 ADC 求平均完成的时刻 */
volatile uint8_t    g_data_valid;  /* 1 = 采样在 100ms 内，数据可信 */
volatile uint8_t    g_vbat_valid;  /* 1 = 电压可以对外发布（只看新鲜度） */
volatile uint8_t    g_temp_valid;  /* 1 = 温度可以对外发布（新鲜 且 NTC 没有开路/短路） */
volatile uint8_t    g_ntc_state;   /* NTC 分类：0 正常 / 1 开路（码>=3900）/ 2 短路（码<=60） */
volatile TickType_t g_hb_adc;        /* 采集任务最后一次心跳的时刻 */
volatile TickType_t g_hb_tx;         /* 发送任务最后一次心跳的时刻 */
volatile TickType_t g_hb_rx;         /* 接收任务最后一次心跳的时刻 */
volatile uint32_t   g_health_flags;  /* bit0=Adc 掉线 bit1=发送任务掉线 bit2=接收任务掉线 */
volatile uint32_t   g_health_check_count; /* Health 任务查过几轮，每秒 +1 */
volatile uint32_t g_can_busoff_cnt;      /* 进 bus-off 的累计次数，每次掉线 +1 */
volatile uint32_t g_can_reinit_cnt;      /* 软件强制重启 CAN 的次数 */
volatile uint32_t g_can_deg_cnt;         /* 判为“CAN 降级”的累计次数（EWGF/EPVF 连续 300ms） */
volatile uint8_t  g_can_fault_state;     /* 0 正常 / 1 降级 / 2 bus-off，看这个最快 */
volatile uint8_t  g_log_enable = 1U;     /* 1 = 每秒往串口打一行状态，0 = 静音 */

volatile uint32_t g_fault_flags; /* 故障位掩码：bit0 OV / bit1 UV / bit3 NTC开路 / bit4 NTC短路 */
volatile uint32_t g_ov_cnt;      /* 过压触发累计次数，只在“从无到有”那一次 +1 */
volatile uint32_t g_uv_cnt;      /* 欠压触发累计次数，只在“从无到有”那一次 +1 */
volatile uint32_t g_ot_cnt;      /* 过温触发累计次数，只在“从无到有”那一次 +1 */
volatile uint32_t g_open_cnt;    /* NTC 开路确认次数，只在“从无到有”那一次 +1 */
volatile uint32_t g_short_cnt;   /* NTC 短路确认次数，只在“从无到有”那一次 +1 */

volatile uint32_t g_newly_confirmed;  /* 自上次被读走以来，新置位的故障位 */
volatile uint32_t g_newly_cleared;    /* 自上次被读走以来，新清除的故障位 */
volatile uint32_t g_fault_inject_mask; /* 故障注入开关：置1的位表示“假装异常”，只在调试时改 */


FaultItem_t g_fault_items[5] = {
  { FAULT_OV,        &g_ov_cnt,    0U, 0U },
  { FAULT_UV,        &g_uv_cnt,    0U, 0U },
  { FAULT_OT,        &g_ot_cnt,    0U, 0U },
  { FAULT_NTC_OPEN,  &g_open_cnt,  0U, 0U },
  { FAULT_NTC_SHORT, &g_short_cnt, 0U, 0U },
};



volatile uint8_t g_crc_selftest;     /* 自检结果：标准向量应得 0x4B，不是就说明函数写错 */
void Fault_Update(uint8_t idx, uint8_t trip_cond, uint8_t rec_cond);

#if (FAULT_TX_ENABLE == 1)
volatile uint32_t g_can_tx303_count; /* 0x303 故障帧发送成功次数，每秒应 +10（B 版不编此变量） */
volatile uint32_t g_fault_evt_count; /* 发送任务一共取走了几次故障变化事件（A 版专有） */
volatile uint8_t  g_alive303;        /* 0x303 自己的 Alive 计数，0~15 循环，不和 0x301 共用 */
volatile uint8_t  g_alive302;        /* 0x302 独立 Alive，0~15 循环 */
volatile uint32_t g_can_tx302_count; /* 0x302 发送成功次数，每秒应 +2 */
#endif
volatile uint16_t g_peer_fault;      /* 从对端 0x303 收到的故障字，对端没发时恒 0 */

volatile uint8_t  g_peer_crc_recv;   /* 收到的 0x303 帧 Byte7（对端算的） */
volatile uint8_t  g_peer_crc_calc;   /* 本机按 Byte0~Byte6 自算的，应与上面相等 */
volatile uint32_t g_peer_crc_ok;     /* 校验通过并采纳的帧数，每秒应 +10 */
volatile uint32_t g_peer_crc_err;    /* 校验失败被丢弃的帧数，正常恒 0 */
volatile uint8_t  g_peer301_crc_recv;   /* 收到的电压帧 Byte7（对端算的） */
volatile uint8_t  g_peer301_crc_calc;   /* 本机按 Byte0~6 自算的 */
volatile uint32_t g_peer301_crc_err;    /* 电压帧校验失败次数，正常恒 0 */
volatile uint8_t  g_peer_temp_c;        /* 对端温度，单位摄氏度，取自 0x302 Byte0 */
volatile uint8_t  g_peer302_alive_last = 0xFFU; /* 上一帧 0x302 的 Alive，0xFF=还没收到 */
volatile uint32_t g_peer302_alive_err;  /* 温度帧序号断号次数，正常恒 0 */
volatile uint8_t  g_peer302_crc_recv;   /* 收到的温度帧 Byte7（对端算的） */
volatile uint8_t  g_peer302_crc_calc;   /* 本机按 Byte0~6 自算的 */
volatile uint32_t g_peer302_crc_ok;     /* 校验通过并采纳的温度帧数，每秒应 +2 */
volatile uint32_t g_peer302_crc_err;    /* 温度帧校验失败次数，正常恒 0 */
volatile TickType_t g_peer302_tick;     /* 最后一次收到可信温度帧的时刻 */
volatile uint8_t  g_peer302_stale;      /* 1 = 超过 5 秒没收到可信温度帧 */
volatile uint16_t g_peer_vbat_mv;       /* 对端电压，单位毫伏；只有 valid=1 时才可信 */
volatile uint8_t  g_peer_vbat_valid;    /* 1 = 对端在 0x301 里声明数据有效 */
volatile uint8_t  g_peer_temp_valid;    /* 1 = 对端在 0x302 里声明温度有效 */
volatile uint32_t g_peer_xcheck_ok;     /* 故障字与数值自洽的帧数 */
volatile uint32_t g_peer_xcheck_err;    /* 自洽性冲突的帧数，正常恒 0 */

/* ---------------- BMS 工作状态机 ---------------- */
#define BMS_ST_INIT       0U   /* 上电第一拍，什么执行器都还没配 */
#define BMS_ST_SELF_CHECK 1U   /* 等 ADC 出第一份数据，再查 CAN 是否可用 */
#define BMS_ST_STANDBY    2U   /* 自检过了但还没得到人许可：照常采集，但不宣称“监测中” */
#define BMS_ST_MONITOR    3U   /* 已按 START，正式值班，允许带载 */
#define BMS_ST_FAULT      4U   /* 有故障位：切负载、报警、Byte3 发 0 */

/* 板子角色：A 板的 PB6 是启动键，B 板的 PB6/PB7 给了 OLED（软件 I2C），这组引脚只有一份 */
#if (MY_ID == 0x301)
#define BMS_AUTO_START     0U     /* A 板：有 PB6 启动键，必须人手按才进 MONITOR */
#else
#define BMS_AUTO_START     1U     /* B 板：没有启动键，自检通过直接进 MONITOR */
#endif
#define KEY_DEBOUNCE_TICKS 3U     /* 连续 3 拍（100ms×3 = 300ms）才算真按下 */
#define KEY_LOCKED         0xFFU  /* 消抖计数锁死标记：按住不放只触发一次 */
#define SELF_CHECK_MS      200U   /* 上电 200ms 后再自检，给 ADC 两个周期出平均值 */
#define SELF_CHECK_TIMEOUT_MS 2000U /* 2s 还没等到 ADC 数据就判自检失败，不能无限等 */
#define LED_STANDBY_MS     500U   /* 待机慢闪：500ms 翻一次 */
#define LED_FAULT_MS       200U   /* 故障快闪：200ms 翻一次 */
#define BEEP_ON_MS         500U   /* 故障时蜂鸣器响 500ms */
#define BEEP_OFF_MS        500U   /* 再停 500ms，形成间歇报警 */

volatile uint8_t   g_bms_state = BMS_ST_INIT; /* 当前状态，Watch 里看这个 */
volatile TickType_t g_state_tick;    /* 进入当前状态的时刻，用来算状态内经过多久 */
volatile TickType_t g_led_tick;      /* 上一次翻转 LED 的时刻 */
volatile TickType_t g_beep_tick;     /* 上一次改蜂鸣器开关的时刻 */
volatile uint8_t   g_key_press_cnt;  /* PB6 连续读低的次数，0=松开，0xFF=已触发等松开 */
volatile uint8_t   g_key_reset_cnt;  /* PA2 同上 */
volatile uint8_t   g_beep_on;        /* 1 = 蜂鸣器此刻在响 */
volatile uint8_t   g_selfcheck_ret;  /* 自检结果：bit0 ADC有数据 bit1 ABOM已置位 bit2 不在BOFF，0x07 才是全过 */


/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void vCanRxTask(void *argument);
void vAdcTask(void *argument);
void vHealthTask(void *argument);
static uint8_t Crc8SaeJ1850(const uint8_t *p_data, uint8_t len);
static void Log_Status(void);
#if (MY_ID == 0x301)
static void    Can_FaultUpdate(void);   /* CAN 降级 / bus-off 进故障字，只属于 A 板 */
#endif
#if (MY_ID == 0x301)                  /* 状态机只属于 A 板（会开负载、会报警的那一端） */
static void    BMS_SetState(uint8_t new_state);
static void    BMS_StateMachine(void);
static uint8_t BMS_SelfCheck(void);
static uint8_t Key_Scan(uint8_t pressed, volatile uint8_t *cnt);
static void    LoadSwitch_Enable(void);
static void    LoadSwitch_Disable(void);
#endif
#if (MY_ID != 0x301)
static void    OLED_Update(void);   /* 只有 B 板有屏 */
#endif

  /* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

	LED_Init();                 /* PC13 先配好，上电默认熄灭 */
	BUZZER_Init();              /* PA8 复用推挽 + TIM1_CH1，CCR1=500 恒高 → 上电静音 */
#if (MY_ID == 0x301)
	KEY_Init();                 /* A 板：PB6 启动键 + PA2 复位键，都设上拉输入 */
#else
	KEY_InitReset();            /* B 板：PB6/PB7 归 OLED，只把 PA2 配成复位键 */
	OLED_Init();                /* B 板：PB6=SCL / PB7=SDA 软件 I2C，初始化后先清屏 */
#endif

	{
  static const uint8_t crc_vec[9] = {0x31U, 0x32U, 0x33U, 0x34U, 0x35U,
                                     0x36U, 0x37U, 0x38U, 0x39U};   /* ASCII "123456789" */
  g_crc_selftest = Crc8SaeJ1850(crc_vec, 9U);
}

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */

  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */

  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */

  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  xCanRxQ = xQueueCreate(8, sizeof(CanMsg_t));

  /* 必须等队列建好之后再打开接收中断：
     否则复位后 CAN 还在总线上的那几十毫秒里会来帧，中断往 NULL 队列发数据就死机 */
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  g_rx_create_ret = xTaskCreate(vCanRxTask, "CanRx", 256, NULL, 20, NULL);
xTaskCreate(vAdcTask, "Adc", 128, NULL, 25, NULL);
xTaskCreate(vHealthTask, "Health", 384, NULL, 5, NULL);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */

  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
#if (FAULT_TX_ENABLE == 1)      /* 只有 A 侧发周期帧，B 侧不用这两个缓冲 */
  CAN_TxHeaderTypeDef txh;
  uint8_t txdata[8] = {0U};     /* 8 字节发送缓冲，循环里每轮重填 */
  uint32_t mbx;                 /* 发送邮箱编号 */
#endif
  TickType_t next_periodic;     /* 绝对时间轴锚点：下一帧应该在哪个 tick 发 */
#if (FAULT_TX_ENABLE == 1)
  CAN_TxHeaderTypeDef fth;      /* 0x303 专用的 header，不复用 txh，避免偶发发送把 StdId 残留成 0x303 */
  uint8_t fdata[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
  uint32_t newly_set;           /* 本轮取走的新置位事件 */
  uint32_t newly_clr;           /* 本轮取走的新清除事件 */
  CAN_TxHeaderTypeDef tth;      /* 0x302 专用 header */
  uint8_t tdata[8] = {0U};      /* 温度帧缓冲 */
  uint8_t temp_cycle;           /* 每 5 个 100ms 周期发一次温度 */
#endif
g_my_id = MY_ID;


  (void)argument;

#if (FAULT_TX_ENABLE == 1)
  txh.StdId = VOLTAGE_FRAME_ID;
  txh.ExtId = 0;
  txh.IDE   = CAN_ID_STD;
  txh.RTR   = CAN_RTR_DATA;
  txh.DLC   = 8;
  txh.TransmitGlobalTime = DISABLE;
#endif

#if (FAULT_TX_ENABLE == 1)
  fth.StdId = FAULT_FRAME_ID;
  fth.ExtId = 0;
  fth.IDE   = CAN_ID_STD;
  fth.RTR   = CAN_RTR_DATA;
  fth.DLC   = 8;
  fth.TransmitGlobalTime = DISABLE;

  temp_cycle = 0U;
  tth.StdId  = TEMP_FRAME_ID;
  tth.ExtId  = 0;
  tth.IDE    = CAN_ID_STD;
  tth.RTR    = CAN_RTR_DATA;
  tth.DLC    = 8;
  tth.TransmitGlobalTime = DISABLE;
#endif

  next_periodic = xTaskGetTickCount();   /* 锚点从当前时刻起算 */

    for (;;)
  {
    g_hb_tx = xTaskGetTickCount();   /* 心跳：本任务还在转 */
#if (MY_ID == 0x301)
    Can_FaultUpdate();               /* 先更新 CAN 降级/bus-off 两位，状态机再判断要不要进 FAULT */
    BMS_StateMachine();              /* A 板：每 100ms 一拍，管按键/灯/蜂鸣器/状态迁移 */
#endif
#if (FAULT_TX_ENABLE == 1)
    {
      TickType_t age = (TickType_t)(xTaskGetTickCount() - g_sample_tick);

      g_data_valid = (age <= pdMS_TO_TICKS(100U)) ? 1U : 0U;  /* 超过一个周期就判不可信 */

      g_vbat_valid = g_data_valid;                            /* 电压：只看新鲜度 */
      g_temp_valid = (uint8_t)(((g_data_valid != 0U) && (g_ntc_state == 0U)) ? 1U : 0U);
                                                              /* 温度：新鲜 且 NTC 没开路/短路 */
    }

	txdata[0] = (g_vbat_valid != 0U) ? (uint8_t)((g_vbat_mv >> 8U) & 0xFFU) : 0xFFU;  /* Byte0 = 电压高8位，无效时 0xFF */
	txdata[1] = (g_vbat_valid != 0U) ? (uint8_t)(g_vbat_mv & 0xFFU) : 0xFFU;          /* Byte1 = 电压低8位，无效时 0xFF */
	txdata[2] = (g_vbat_valid != 0U) ? 0xFFU : 0x00U;     /* Byte2 = SOH，0x00 表示数据无效 */
	txdata[3] = (g_bms_state == BMS_ST_MONITOR) ? 3U : 0U; /* Byte3 = 状态：3 监测中 / 0 未监测或故障停机 */
	txdata[4] = (uint8_t)(g_alive_tx & 0x0FU);            /* Byte4 = Alive低4位 */
	txdata[5] = 0U;                                       /* Byte5 = 保留 */
	txdata[6] = 0U;                                       /* Byte6 = 保留 */
	txdata[7] = Crc8SaeJ1850(txdata, 7U);                 /* Byte7 = Byte0~6 的 CRC8 */


    if (HAL_CAN_AddTxMessage(&hcan1, &txh, txdata, &mbx) == HAL_OK)
    {
      g_can_tx_count++;
      g_alive_tx = (uint8_t)((g_alive_tx + 1U) & 0x0FU);
    }
#endif   /* 电压帧只由 A 侧发送，B 侧跳过整段 */

#if (FAULT_TX_ENABLE == 1)
    /* 原子地取走边沿事件：读和清零不能被 Adc 任务或中断插进来 */
    taskENTER_CRITICAL();
    newly_set = g_newly_confirmed;
    g_newly_confirmed = 0U;
    newly_clr = g_newly_cleared;
    g_newly_cleared = 0U;
    taskEXIT_CRITICAL();

    if ((newly_set | newly_clr) != 0U)
    {
      g_fault_evt_count++;   /* 本轮确实有故障变化 */
    }

    /* Byte0=故障高8位，Byte1=低8位，Byte4=Alive低4位，Byte7=CRC8(Byte0~Byte6) */
    fdata[0] = (uint8_t)((g_fault_flags >> 8U) & 0xFFU);
    fdata[1] = (uint8_t)(g_fault_flags & 0xFFU);
    fdata[4] = (uint8_t)(g_alive303 & 0x0FU);
	 fdata[7] = Crc8SaeJ1850(fdata, 7U);   /* 只算 Byte0~Byte6，结果写 Byte7 */

    if (HAL_CAN_AddTxMessage(&hcan1, &fth, fdata, &mbx) == HAL_OK)
    {
      g_can_tx303_count++;
      g_alive303 = (uint8_t)((g_alive303 + 1U) & 0x0FU);
    }

    temp_cycle++;                         /* 每个 100ms 周期加 1 */
    if (temp_cycle >= 5U)                 /* 满 5 个周期 = 500ms */
    {
      temp_cycle = 0U;

      tdata[0] = (g_temp_valid != 0U) ? g_ntc_temp_c : 0xFFU;  /* Byte0 = 温度，NTC 异常或数据过期时 0xFF */
      tdata[1] = 0U;                      /* Byte1~3 = 保留 */
      tdata[2] = 0U;
      tdata[3] = 0U;
      tdata[4] = (uint8_t)(g_alive302 & 0x0FU);  /* Byte4 = 自己的 Alive */
      tdata[5] = 0U;
      tdata[6] = 0U;
      tdata[7] = Crc8SaeJ1850(tdata, 7U); /* Byte7 = CRC8 */

      if (HAL_CAN_AddTxMessage(&hcan1, &tth, tdata, &mbx) == HAL_OK)
      {
        g_can_tx302_count++;
        g_alive302 = (uint8_t)((g_alive302 + 1U) & 0x0FU);
      }
    }
#endif

    /* 锚点前进 100ms，然后睡到锚点：发送耗时不会累积成漂移；
       被 Adc 任务通知（有故障变化）时可提前醒，下一轮立刻补发 */
    next_periodic += pdMS_TO_TICKS(100U);
    {
      TickType_t now  = xTaskGetTickCount();
      TickType_t rest = (TickType_t)(next_periodic - now);
      TickType_t wait = ((int32_t)rest > 0) ? rest : 1U;

      (void)ulTaskNotifyTake(pdTRUE, wait);
    }
  }

  /* USER CODE END StartDefaultTask */
}




/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static uint8_t Crc8SaeJ1850(const uint8_t *p_data, uint8_t len)
{
  uint8_t crc = 0xFFU;   /* init = 0xFF，不能给 0 */
  uint8_t i;             /* 第几个字节 */
  uint8_t b;             /* 当前字节的第几位 */

  for (i = 0U; i < len; i++)
  {
    crc ^= p_data[i];                  /* 数据字节先灌进 crc */
    for (b = 0U; b < 8U; b++)
    {
      if ((crc & 0x80U) != 0U)         /* 看最高位，不是最低位 */
      {
        crc = (uint8_t)((crc << 1U) ^ 0x1DU);   /* 最高位为1：左移后异或 poly */
      }
      else
      {
        crc = (uint8_t)(crc << 1U);    /* 最高位为0：只左移 */
      }
    }
  }

  return (uint8_t)(crc ^ 0xFFU);       /* xorout = 0xFF，返回前必须异或 */
}

void Fault_Update(uint8_t idx, uint8_t trip_cond, uint8_t rec_cond)
{
  FaultItem_t *it = &g_fault_items[idx];   /* 按行号取出这一项 */

  if ((g_fault_inject_mask & (uint32_t)it->mask) != 0U)
  {
    trip_cond = 1U;   /* 假装“这一项正在异常”，后面照样走 500ms 确认 */
    rec_cond  = 0U;   /* 注入期间不允许恢复 */
  }

  if (trip_cond != 0U)
  {
    if ((g_fault_flags & (uint32_t)it->mask) == 0U)   /* 这一位还没置 */
    {
      it->pending_ms += FAULT_PERIOD_MS;              /* 又异常了一个周期 */
      if (it->pending_ms >= FAULT_CONFIRM_MS)
      {
        it->pending_ms = 0U;
        g_fault_flags |= (uint32_t)it->mask;  		  /* 攒够 500ms，置位 */
        g_newly_confirmed |= (uint32_t)it->mask;      /* 记录“刚置位”这个事件 */

		  if ((*(it->count)) < 0xFFFFU)
        {
          (*(it->count))++;                           /* 次数 +1，封顶 0xFFFF */
        }
      }
    }
  }
   else
  {
    it->pending_ms = 0U;                              /* 异常断了，确认计时重来 */
    if ((g_fault_flags & (uint32_t)it->mask) != 0U)   /* 位还挂着 = 正在恢复过程 */
    {
      if (rec_cond != 0U)
      {
        it->recovery_ms += FAULT_PERIOD_MS;           /* 又正常了一个周期 */
        if (it->recovery_ms >= FAULT_RECOVER_MS)
        {
          it->recovery_ms = 0U;
          g_fault_flags &= ~((uint32_t)it->mask);     /* 连续正常够久，才清位 */
          g_newly_cleared |= (uint32_t)it->mask;      /* 记录“刚清除”这个事件 */

		}
      }
      else
      {
        it->recovery_ms = 0U;                         /* 又掉回异常区，恢复计时重来 */
      }
    }
    else
    {
      it->recovery_ms = 0U;                           /* 本来就没故障，清零 */
    }
  }

}


void vCanRxTask(void *argument)
{g_rx_task_enter++;
  CanMsg_t msg;
  uint8_t  received;                 /* 本轮 xQueueReceive 有没有拿到帧 */

  (void)argument;

  for (;;)
  {
    /* bus-off 监测：AutoBusOff 已开，硬件通常几 ms 就自己爬回来；
       这里记录掉线边沿，并做兜底：连续 3 秒还没恢复就软件重启一次 */
    {
      static uint8_t    bo_prev  = 0U;   /* 上一轮是否处于 bus-off */
      static TickType_t bo_since = 0U;   /* 第一次发现 bus-off 的时刻 */

      if ((CAN1->ESR & CAN_ESR_BOFF) != 0U)
      {
        if (bo_prev == 0U)
        {
          bo_prev  = 1U;
          bo_since = xTaskGetTickCount();
          g_can_busoff_cnt++;            /* 新的一次掉线，只记边沿 */
        }
        else if ((TickType_t)(xTaskGetTickCount() - bo_since) > pdMS_TO_TICKS(BUSOFF_REINIT_MS))
        {
          bo_since = xTaskGetTickCount();  /* 重置计时，避免每轮都重启 */
          HAL_CAN_Stop(&hcan1);
          if (HAL_CAN_Start(&hcan1) == HAL_OK)
          {
            (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
            g_can_reinit_cnt++;
          }
        }
      }
      else
      {
        bo_prev = 0U;
      }
    }

    /* 200ms 超时轮转：没帧也要转回来打心跳，否则 Health 任务会误判接收任务死了 */
    received = (xQueueReceive(xCanRxQ, &msg, pdMS_TO_TICKS(200U)) == pdPASS) ? 1U : 0U;
    g_hb_rx = xTaskGetTickCount();   /* 任务转了一圈就记一次，和收到没收到无关 */

    if (received != 0U)
    {
      g_can_rx_count++;
      g_can_last_id = msg.id;

            if (msg.id == FAULT_FRAME_ID)
      {
        /* 先校验 CRC8(Byte0~Byte6) 与 Byte7，通过才采纳；失败保留上一次可信故障字 */
        g_peer_crc_recv = msg.data[7];
        g_peer_crc_calc = Crc8SaeJ1850(msg.data, 7U);
        if (g_peer_crc_recv == g_peer_crc_calc)
        {
          g_peer_fault = (uint16_t)(((uint16_t)msg.data[0] << 8U) |
                                    ((uint16_t)msg.data[1]));
          g_peer_crc_ok++;

          /* CRC 通过才比序号：坏帧的数据不可信，拿它比会假报警 */
          {
            uint8_t a303 = (uint8_t)(msg.data[4] & 0x0FU);
            if ((g_peer303_alive_last != 0xFFU) &&
                (a303 != (uint8_t)((g_peer303_alive_last + 1U) & 0x0FU)))
            {
              g_peer303_alive_err++;
            }
            g_peer303_alive_last = a303;
          }

          g_peer303_tick = xTaskGetTickCount();   /* 收到可信帧才刷新“最后见到它的时刻” */

          /* 拿对端报的电压/温度复算一遍，看故障字站不站得住脚。
             只比 OV/UV/OT 三位：开路/短路是对端 NTC 电平判出来的，B 手上没有那个 ADC 码 */
          {
            uint16_t calc = 0U;

            if (g_peer_vbat_valid != 0U)
            {
              if (g_peer_vbat_mv > 4200U)
              {
                calc |= FAULT_OV;               /* 数值支持过压 */
              }
              if (g_peer_vbat_mv < 3000U)
              {
                calc |= FAULT_UV;               /* 数值支持欠压 */
              }
            }

            if ((g_peer_temp_valid != 0U) && (g_peer_temp_c >= 56U))
            {
              calc |= FAULT_OT;                   /* 阈值留 4℃ 余量，抵掉对端 500ms 去抖 */
            }

            if (((g_peer_fault ^ calc) & (FAULT_OV | FAULT_UV | FAULT_OT)) != 0U)
            {
              g_peer_xcheck_err++;              /* 对端结论与数值矛盾，记一次 */
            }
            else
            {
              g_peer_xcheck_ok++;
            }
          }
        }
        else
        {
          g_peer_crc_err++;
        }
        continue;
      }

            if (msg.id == TEMP_FRAME_ID)
      {
        /* 温度帧同样先验 CRC，再采纳温度、比独立 Alive、刷新时间戳 */
        g_peer302_crc_recv = msg.data[7];
        g_peer302_crc_calc = Crc8SaeJ1850(msg.data, 7U);
        if (g_peer302_crc_recv == g_peer302_crc_calc)
        {
          if (msg.data[0] == 0xFFU)
          {
            g_peer_temp_valid = 0U;   /* 对端声明温度无效，不当真值 */
          }
          else
          {
            g_peer_temp_c = msg.data[0];
            g_peer_temp_valid = 1U;
          }
          g_peer302_crc_ok++;

          {
            uint8_t a302 = (uint8_t)(msg.data[4] & 0x0FU);
            if ((g_peer302_alive_last != 0xFFU) &&
                (a302 != (uint8_t)((g_peer302_alive_last + 1U) & 0x0FU)))
            {
              g_peer302_alive_err++;
            }
            g_peer302_alive_last = a302;
          }

          g_peer302_tick = xTaskGetTickCount();
        }
        else
        {
          g_peer302_crc_err++;
        }
        continue;
      }

            /* 电压帧只由 B 侧解析：作者架构里 B 只收不发，A 收不到 0x301（那是它自己发的），
               之前 A 侧把 PEER_ID 定义成 0x302 又和 TEMP_FRAME_ID 重复，这段是死代码，整段关掉 */
#if (FAULT_TX_ENABLE == 0)
            if (msg.id != PEER_ID)
      {
        continue;
      }
    {
      uint32_t k;

	g_peer301_crc_recv = msg.data[7];                    /* 对端填的校验值 */
	g_peer301_crc_calc = Crc8SaeJ1850(msg.data, 7U);     /* 本机重算 Byte0~6 */
	if (g_peer301_crc_recv != g_peer301_crc_calc)
	{
	g_peer301_crc_err++;                               /* 坏帧计一次 */
	continue;                                          /* 不拷贝、不计数、不比序号 */
	}

for (k = 0; k < 8; k++)
{
  g_can_data[k] = msg.data[k];                      /* 拷一份给 Watch 看 */
}

      /* 对端声明数据无效（电压两字节都是 0xFF）时，不要把 0xFFFF 当真值 */
      if ((msg.data[0] == 0xFFU) && (msg.data[1] == 0xFFU))
      {
        g_peer_vbat_valid = 0U;
      }
      else
      {
        g_peer_vbat_mv = (uint16_t)(((uint16_t)msg.data[0] << 8U) |
                                    ((uint16_t)msg.data[1]));
        g_peer_vbat_valid = 1U;
      }

      {
        uint8_t alive;

        alive = (uint8_t)(msg.data[4] & 0x0FU);
        if ((g_alive_last != 0xFFU) &&
            (alive != (uint8_t)((g_alive_last + 1U) & 0x0FU)))
        {
          g_alive_err++;
        }
        g_alive_last = alive;
      }

      g_can_ok++;                                       /* 能走到这里：CRC 与序号都过了 */
    }
#endif
    }
  }
}

void vAdcTask(void *argument)
{
  uint32_t sum;
  uint32_t nsum;
  uint32_t i;

  (void)argument;

  for (;;)
  {
    g_hb_adc = xTaskGetTickCount();   /* 心跳：本任务还在转 */
    sum = 0U;
    nsum = 0U;
    for (i = 0U; i < 8U; i++)
    {
      sum  += g_adc_raw[i * 2U];
      nsum += g_adc_raw[i * 2U + 1U];
    }
    g_adc_avg = (uint16_t)(sum / 8U);
    g_ntc_avg = (uint16_t)(nsum / 8U);
    g_vbat_mv = ((uint32_t)g_adc_avg * 4950U) / 4095U;
    g_ntc_temp_c = Ntc_AdcToTemp(g_ntc_avg);   /* 查表把 ADC 码换成摄氏度 */
    g_sample_tick = xTaskGetTickCount();       /* 这一批采样已就绪，记时间戳 */

    /* 先分类再换算：两个极端码不是“很冷/很热”，而是线断了或短路了。
       分类结果同时决定温度能不能对外发布（开路/短路时温度无效） */
    if (g_ntc_avg >= 3900U)
    {
      g_ntc_state = 1U;                        /* 开路：PA1 被上拉到 3.3V 附近 */
    }
    else if (g_ntc_avg <= 60U)
    {
      g_ntc_state = 2U;                        /* 短路：PA1 被拉到 0V */
    }
    else
    {
      g_ntc_state = 0U;                        /* 正常，温度可信 */
    }
        /* 过压：>4200 连续 500ms 才置位；<4100 立刻清除（恢复计时下一步再做） */
    Fault_Update(FAULT_IDX_OV,
                 (g_vbat_mv > 4200U) ? 1U : 0U,
                 (g_vbat_mv < 4100U) ? 1U : 0U);


    /* 欠压：<3000 触发 / >3100 恢复，叠加 500ms 确认 */
    Fault_Update(FAULT_IDX_UV,
                 (g_vbat_mv < 3000U) ? 1U : 0U,
                 (g_vbat_mv > 3100U) ? 1U : 0U);

    /* NTC 开路：>=3900 触发 / <=3850 恢复 */
    Fault_Update(FAULT_IDX_OPEN,
                 (g_ntc_avg >= 3900U) ? 1U : 0U,
                 (g_ntc_avg <= 3850U) ? 1U : 0U);

    /* NTC 短路：<=60 触发 / >=120 恢复 */
    Fault_Update(FAULT_IDX_SHORT,
                 (g_ntc_avg <= 60U) ? 1U : 0U,
                 (g_ntc_avg >= 120U) ? 1U : 0U);


    /* 过温：<=815（约60℃）连续 500ms 确认；>=941（约55℃）恢复。
       只有 g_ntc_state==0（NTC 正常）才判过温：开路/短路时读数不可信，
       不参与这个判据，避免“短路被算成超高温、开路被算成极冷” */
    Fault_Update(FAULT_IDX_OT,
                 ((g_ntc_state == 0U) && (g_ntc_avg <= NTC_OT_TRIP)) ? 1U : 0U,
                 ((g_ntc_state != 0U) || (g_ntc_avg >= NTC_OT_CLEAR)) ? 1U : 0U);


#if (FAULT_TX_ENABLE == 1)
    /* 有故障变化就立刻叫醒发送任务，让它马上补发一帧，不必等 100ms 周期 */
    if ((g_newly_confirmed | g_newly_cleared) != 0U)
    {
      xTaskNotifyGive((TaskHandle_t)defaultTaskHandle);
    }
#endif

#if (FAULT_TX_ENABLE == 0)
    /* 对端帧时效检查（只有 B 侧需要：A 侧自己发 0x303，永远收不到它）：
       500ms（5 个周期）没收到可信 0x303 就判“结论过期”。
       无符号差值天然处理 tick 回绕，不用写 if (now < last) 那种分支 */
    {
      TickType_t gap = (TickType_t)(xTaskGetTickCount() - g_peer303_tick);

      g_peer_stale = (gap > pdMS_TO_TICKS(500U)) ? 1U : 0U;
    }

    /* 温度帧时效：500ms 才一帧，放宽到 5 秒；同样用无符号差值抗回绕 */
    {
      TickType_t gap302 = (TickType_t)(xTaskGetTickCount() - g_peer302_tick);

      g_peer302_stale = (gap302 > pdMS_TO_TICKS(5000U)) ? 1U : 0U;
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(100U));
  }
}

void vHealthTask(void *argument)
{
  TickType_t now;
  uint32_t flags;

  (void)argument;

  for (;;)
  {
    now = xTaskGetTickCount();
    flags = 0U;

    if ((TickType_t)(now - g_hb_adc) > pdMS_TO_TICKS(HEALTH_ADC_TIMEOUT_MS))
    {
      flags |= 0x01U;                  /* bit0：采集任务不跳了 */
    }
    if ((TickType_t)(now - g_hb_tx) > pdMS_TO_TICKS(HEALTH_TX_TIMEOUT_MS))
    {
      flags |= 0x02U;                  /* bit1：发送任务不跳了 */
    }
    if ((TickType_t)(now - g_hb_rx) > pdMS_TO_TICKS(HEALTH_RX_TIMEOUT_MS))
    {
      flags |= 0x04U;                  /* bit2：接收任务不跳了 */
    }

    g_health_flags = flags;
    g_health_check_count++;

    if (g_log_enable != 0U)
    {
      Log_Status();                     /* 优先级最低的任务里做阻塞发送，不占别人的时间 */
    }

#if (MY_ID != 0x301)
    OLED_Update();                      /* 整帧刷新约 30~40ms，放在这个 1s 周期的慢任务里最安全 */
    LED_Toggle();                       /* B 板只做“还活着”的指示：1 秒翻转一次，不参与报警 */
#endif

    vTaskDelay(pdMS_TO_TICKS(HEALTH_PERIOD_MS));
  }
}

/*
 * Log_Status — 往 USART1（115200 8N1）打一行状态。
 * 用 sprintf 只在本地拼缓冲，再整块发出去，不依赖 stdio 的 fputc 重定向；
 * 调用的任务优先级必须够低，因为它会把 CPU 阻塞到这一行发完（约 7ms）。
 */
static void Log_Status(void)
{
  char buf[96];
  int  len;

#if (FAULT_TX_ENABLE == 1)
  len = sprintf(buf,
                "[A] v=%umV t=%uC f=0x%04X d=%u s=%u r=%u tx=%lu hb=%lu/%u\r\n",
                (unsigned int)g_vbat_mv,
                (unsigned int)g_ntc_temp_c,
                (unsigned int)g_fault_flags,
                (unsigned int)g_data_valid,
                (unsigned int)g_bms_state,        /* 0=INIT 1=CHECK 2=STBY 3=MON 4=FAULT */
                (unsigned int)g_selfcheck_ret,    /* 0x07 才是自检全过 */
                (unsigned long)g_can_tx_count,
                (unsigned long)g_health_check_count,
                (unsigned int)g_health_flags);
#else
  len = sprintf(buf,
                "[B] pv=%umV pt=%uC pf=0x%04X v=%u/%u st=%u/%u xc=%lu/%lu s=%u r=%u rx=%lu hb=%lu/%u\r\n",
                (unsigned int)g_peer_vbat_mv,
                (unsigned int)g_peer_temp_c,
                (unsigned int)g_peer_fault,
                (unsigned int)g_peer_vbat_valid,
                (unsigned int)g_peer_temp_valid,
                (unsigned int)g_peer_stale,
                (unsigned int)g_peer302_stale,
                (unsigned long)g_peer_xcheck_ok,
                (unsigned long)g_peer_xcheck_err,
                (unsigned int)g_bms_state,        /* 本板自己的状态机状态 */
                (unsigned int)g_selfcheck_ret,
                (unsigned long)g_can_rx_count,
                (unsigned long)g_health_check_count,
                (unsigned int)g_health_flags);
#endif

  if (len > 0)
  {
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 20U);
  }
}
/*********************** OLED 显示（只有 B 板） ***********************/
#if (MY_ID != 0x301)
static void OLED_Update(void)
{
  char line[32];
  char fs[24];                        /* 故障位解码后的文字，如 "OV UV OT" */
  uint8_t n;
  uint16_t pf;

  pf = (uint16_t)g_peer_fault;

  n = 0U;
  fs[0] = '\0';
  if (pf == 0U)
  {
    (void)sprintf(fs, "OK");
  }
  else
  {
    if ((pf & 0x0001U) != 0U) { fs[n++] = 'O'; fs[n++] = 'V';  fs[n++] = ' '; }   /* 过压 */
    if ((pf & 0x0002U) != 0U) { fs[n++] = 'U'; fs[n++] = 'V';  fs[n++] = ' '; }   /* 欠压 */
    if ((pf & 0x0004U) != 0U) { fs[n++] = 'O'; fs[n++] = 'T';  fs[n++] = ' '; }   /* 过温 */
    if ((pf & 0x0008U) != 0U) { fs[n++] = 'O'; fs[n++] = 'P';  fs[n++] = ' '; }   /* NTC 开路 */
    if ((pf & 0x0010U) != 0U) { fs[n++] = 'S'; fs[n++] = 'H';  fs[n++] = ' '; }   /* NTC 短路 */
    if ((pf & 0x0020U) != 0U) { fs[n++] = 'D'; fs[n++] = 'G';  fs[n++] = ' '; }   /* CAN 降级 */
    if ((pf & 0x0040U) != 0U) { fs[n++] = 'B'; fs[n++] = 'O';  fs[n++] = ' '; }   /* CAN bus-off */
    fs[n] = '\0';
  }

  OLED_Clear();                       /* 先清显存，再整屏重画，不用逐格擦 */

  OLED_ShowString(0U, 0U, "BMS-B DASH");   /* B 板是仪表：只显示、不执行 */

  (void)sprintf(line, "PV %4umV", (unsigned int)g_peer_vbat_mv);
  OLED_ShowString(0U, 1U, line);      /* 第 1 行：对端电压（A 板采的） */

  (void)sprintf(line, "PT %2uC", (unsigned int)g_peer_temp_c);
  OLED_ShowString(0U, 2U, line);      /* 第 2 行：对端温度 */

  (void)sprintf(line, "RX %lu V%u/T%u", (unsigned long)g_can_rx_count,
                (unsigned int)g_peer_vbat_valid, (unsigned int)g_peer_temp_valid);
  OLED_ShowString(0U, 3U, line);      /* 第 3 行：收到帧数 + 对端两个有效位 */

  (void)sprintf(line, "XC %lu/%lu", (unsigned long)g_peer_xcheck_ok, (unsigned long)g_peer_xcheck_err);
  OLED_ShowString(0U, 4U, line);      /* 第 4 行：自洽性 通过/冲突 */

  (void)sprintf(line, "ST %u/%u", (unsigned int)g_peer_stale, (unsigned int)g_peer302_stale);
  OLED_ShowString(0U, 5U, line);      /* 第 5 行：电压帧/温度帧的时效标志，1 = 超时没收到 */

  (void)sprintf(line, "FLT %s", fs);
  OLED_ShowString(0U, 6U, line);      /* 第 6 行：对端故障字解码成文字，比十六进制好读 */

  (void)sprintf(line, "HWM %u HB %lu", (unsigned int)uxTaskGetStackHighWaterMark(NULL),
                (unsigned long)g_health_check_count);
  OLED_ShowString(0U, 7U, line);      /* 第 7 行：本任务剩余栈（字）+ 心跳计数 */

  OLED_Refresh();                     /* 整帧一次发出去 */
}
#endif

#if (MY_ID == 0x301)
/*********************** CAN 总线故障进故障字（只编进 A 板） ***********************/

/* 通用位去抖：条件成立连续 CONFIRM 拍才置位，条件消失连续 RECOVER 拍才清除
   cnt 里存的是“连续成立的拍数”，0 表示已经确认恢复 */
static void Fault_BitUpdate(uint32_t mask, uint8_t cond, uint8_t *cnt)
{
  if (cond != 0U)
  {
    if (*cnt < CAN_FAULT_RECOVER_TICKS)
    {
      (*cnt)++;
      if ((*cnt >= CAN_FAULT_CONFIRM_TICKS) && ((g_fault_flags & mask) == 0U))
      {
        g_fault_flags |= mask;                 /* 确认：置位 */
      }
    }
  }
  else
  {
    if (*cnt > 0U)
    {
      (*cnt)--;
      if (*cnt == 0U)
      {
        g_fault_flags &= ~mask;                /* 连续正常满 RECOVER 拍：清除 */
      }
    }
  }
}

/* 每 100ms 读一次 CAN1->ESR：
   BOFF(bit2) = 已经在总线关闭；EWGF(bit0)/EPVF(bit1) = 错误计数越线，属于“降级但还能通信”。
   BOFF 优先，因为 bus-off 同时也会把错误计数顶满，不该同时报两个 */
static void Can_FaultUpdate(void)
{
  static uint8_t bo_cnt;                       /* bus-off 连续拍数 */
  static uint8_t deg_cnt;                      /* 降级连续拍数 */
  uint8_t        deg_before;
  uint32_t       esr;

  esr = CAN1->ESR;
  deg_before = (uint8_t)(((g_fault_flags & FAULT_CAN_DEGRADED) != 0U) ? 1U : 0U);

  Fault_BitUpdate(FAULT_CAN_BUSOFF,    ((esr & 0x04U) != 0U) ? 1U : 0U,               &bo_cnt);
  Fault_BitUpdate(FAULT_CAN_DEGRADED, (((esr & 0x03U) != 0U) && ((esr & 0x04U) == 0U)) ? 1U : 0U, &deg_cnt);

  if ((deg_before == 0U) && ((g_fault_flags & FAULT_CAN_DEGRADED) != 0U))
  {
    g_can_deg_cnt++;                           /* 只在“从无到有”那一次计数 */
  }

  if ((esr & 0x04U) != 0U)      { g_can_fault_state = 2U; }
  else if ((esr & 0x03U) != 0U) { g_can_fault_state = 1U; }
  else                          { g_can_fault_state = 0U; }
}

/*********************** BMS 工作状态机（只编进 A 板） ***********************/

/* 空函数：本板没有 TPS22919，负载回路不存在。
   接上真实负载开关后，这里改成拉高/拉低它的 ON 脚即可，状态机不用动。 */
static void LoadSwitch_Enable(void)
{
}

static void LoadSwitch_Disable(void)
{
}

/* 按键扫描：pressed 是当前电平（1=按下），*cnt 是连续计数
   返回 1 表示“这一次按住刚好够了消抖时间”，松开才归零，所以按住不放只触发一次 */
static uint8_t Key_Scan(uint8_t pressed, volatile uint8_t *cnt)
{
  if (pressed == 0U)                 /* 松开了：计数归零，下次按下重新数 */
  {
    *cnt = 0U;
    return 0U;
  }

  if (*cnt == KEY_LOCKED)            /* 已经触发过，还没松手：不再触发 */
  {
    return 0U;
  }

  (*cnt)++;                          /* 还按着：累计一拍 */

  if (*cnt >= KEY_DEBOUNCE_TICKS)    /* 满 3 拍 = 300ms，认定是真按下 */
  {
    *cnt = KEY_LOCKED;               /* 锁死，等松手 */
    return 1U;
  }

  return 0U;
}

/* 上电自检：三项都过才返回 0x07 */
static uint8_t BMS_SelfCheck(void)
{
  uint8_t ret = 0U;

  if (g_data_valid != 0U)                      /* bit0：ADC 已经在 100ms 内出过数据 */
  {
    ret |= 0x01U;
  }

  if ((CAN1->MCR & (1U << 6)) != 0U)           /* bit1：MCR 的 ABOM 在 bit6（不是 bit16，bit16 是 DBF 调试冻结）=1，bus-off 会自己恢复 */
  {
    ret |= 0x02U;
  }

  if ((CAN1->ESR & (1U << 2)) == 0U)           /* bit2：ESR 的 BOFF（bit2）=0，说明没处在总线关闭 */
  {
    ret |= 0x04U;
  }

  return ret;
}

/* 状态切换的唯一入口：先按新状态把执行器摆好，再记状态和时刻。
   作者工程也是这么做的，好处是“谁允许系统工作的”只有一处，不会散落到各个任务里。 */
static void BMS_SetState(uint8_t new_state)
{
  switch (new_state)
  {
    case BMS_ST_SELF_CHECK:
      LED_Off();                   /* 自检期间不亮，免得跟待机闪烁混淆 */
      BUZZER_Off();
      g_beep_on = 0U;
      LoadSwitch_Disable();        /* 还没许可，负载必须断开 */
      break;

    case BMS_ST_STANDBY:
      LED_Off();                   /* 从灭开始慢闪，第一眼看得出“没在值班” */
      BUZZER_Off();
      g_beep_on = 0U;
      LoadSwitch_Disable();
      break;

    case BMS_ST_MONITOR:
      LED_On();                    /* 常亮 = 我在监测 */
      BUZZER_Off();
      g_beep_on = 0U;
      LoadSwitch_Enable();         /* 这里才是“允许带载”的唯一时刻 */
      break;

    case BMS_ST_FAULT:
      LED_On();                    /* 先亮，随后由状态机按 200ms 快闪 */
      BUZZER_On();                 /* 立刻响，不等 500ms，报警要抢时间 */
      g_beep_on = 1U;
      LoadSwitch_Disable();        /* 故障第一件事是切负载 */
      break;

    default:                       /* INIT 及非法值：全部复位到最安全的样子 */
      LED_Off();
      BUZZER_Off();
      g_beep_on = 0U;
      LoadSwitch_Disable();
      break;
  }

  g_bms_state = new_state;                    /* 记下新状态 */
  g_state_tick = xTaskGetTickCount();         /* 记下进入时刻，状态内计时都靠它 */
  g_led_tick   = g_state_tick;                /* 灯的计时也一起归零，避免继承上一状态的相位 */
  g_beep_tick  = g_state_tick;                /* 蜂鸣器同理 */
}

/* 每 100ms 调一次，所有迁移与执行器动作都在这里 */
static void BMS_StateMachine(void)
{
  TickType_t now = xTaskGetTickCount();
  uint8_t    start_edge;   /* PB6 这次刚好按住够 300ms */
  uint8_t    reset_edge;   /* PA2 同上 */

  start_edge = Key_Scan(KEY_Read(KEY_START), &g_key_press_cnt);
  reset_edge = Key_Scan(KEY_Read(KEY_FAULT_RESET), &g_key_reset_cnt);

  /* 最高优先级：只要故障位非 0，不管在哪个状态，先掉进 FAULT */
  if ((g_fault_flags != 0U) && (g_bms_state != BMS_ST_FAULT))
  {
    BMS_SetState(BMS_ST_FAULT);
  }

  switch (g_bms_state)
  {
    case BMS_ST_INIT:                       /* 上电第一拍：直接进自检等待 */
      BMS_SetState(BMS_ST_SELF_CHECK);
      break;

    case BMS_ST_SELF_CHECK:
      /* 两个条件同时满足才做判定：时间到 200ms，且 ADC 真的出过数据。
         g_data_valid 是 Adc 任务算完平均才置 1 的，刚上电可能是 0，
         只看时间会让自检在数据还没出来时就误判失败。 */
      if ((g_data_valid != 0U) &&
          ((TickType_t)(now - g_state_tick) >= pdMS_TO_TICKS(SELF_CHECK_MS)))
      {
        g_selfcheck_ret = BMS_SelfCheck();

        if (g_selfcheck_ret == 0x07U)       /* 三项全过 */
        {
          BMS_SetState(BMS_ST_STANDBY);

#if (BMS_AUTO_START == 1)
          BMS_SetState(BMS_ST_MONITOR);     /* 演示模式：不用按 PB6，直接值班 */
#endif
        }
        else
        {
          BMS_SetState(BMS_ST_FAULT);       /* 自检不过本身就是故障，灯闪加蜂鸣器响 */
        }
      }
      else if ((TickType_t)(now - g_state_tick) >= pdMS_TO_TICKS(SELF_CHECK_TIMEOUT_MS))
      {
        g_selfcheck_ret = BMS_SelfCheck();  /* 2s 还没数据：记录是哪一位没过，再判故障 */
        BMS_SetState(BMS_ST_FAULT);
      }
      break;

    case BMS_ST_STANDBY:
      if (start_edge != 0U)                 /* 人按了 START：放行 */
      {
        BMS_SetState(BMS_ST_MONITOR);
      }
      else if ((TickType_t)(now - g_led_tick) >= pdMS_TO_TICKS(LED_STANDBY_MS))
      {
        g_led_tick = now;                   /* 慢闪：每 500ms 翻一次 */
        LED_Toggle();
      }
      break;

    case BMS_ST_MONITOR:                    /* 值班中：灯常亮，什么都不用做 */
      break;

    case BMS_ST_FAULT:
      if ((TickType_t)(now - g_led_tick) >= pdMS_TO_TICKS(LED_FAULT_MS))
      {
        g_led_tick = now;                   /* 快闪：每 200ms 翻一次 */
        LED_Toggle();
      }

      if (g_beep_on != 0U)                  /* 响够了就停 */
      {
        if ((TickType_t)(now - g_beep_tick) >= pdMS_TO_TICKS(BEEP_ON_MS))
        {
          BUZZER_Off();
          g_beep_on = 0U;
          g_beep_tick = now;
        }
      }
      else                                  /* 停够了再响 */
      {
        if ((TickType_t)(now - g_beep_tick) >= pdMS_TO_TICKS(BEEP_OFF_MS))
        {
          BUZZER_On();
          g_beep_on = 1U;
          g_beep_tick = now;
        }
      }

      /* 故障必须“已经全清”且“人按了 PA2”才退回待机：
         只满足其一都不走，防止故障还在就被人按着键复位 */
      if ((reset_edge != 0U) && (g_fault_flags == 0U))
      {
        BMS_SetState(BMS_ST_STANDBY);
      }
      break;

    default:                                /* 理论到不了，到了就复位到 INIT */
      BMS_SetState(BMS_ST_INIT);
      break;
  }
}
#endif   /* MY_ID == 0x301：状态机、按键、蜂鸣器动作只属于 A 板 */

/* FreeRTOS 钩子：栈溢出时不让它默默死掉，用 PC13 打出“三快一停”的节奏方便肉眼判断 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  volatile uint32_t d;
  uint8_t i;

  (void)xTask;
  (void)pcTaskName;

  RCC->APB2ENR |= (1U << 4);
  GPIOC->CRH &= ~(0xFU << 20);
  GPIOC->CRH |=  (0x2U << 20);

  while (1)
  {
    for (i = 0U; i < 6U; i++)               /* 6 次翻转 = 三快闪 */
    {
      GPIOC->ODR ^= (1U << 13);
      for (d = 0U; d < 200000U; d++)
      {
      }
    }
    for (d = 0U; d < 1200000U; d++)          /* 长停顿，和 HardFault 的快闪区分开 */
    {
    }
  }
}
  /* USER CODE END Application */
