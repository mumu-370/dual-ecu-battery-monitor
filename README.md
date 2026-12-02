# Dual-ECU Battery Monitor

**双 ECU 电池监测系统**：两块 STM32F103 通过 500 kbps CAN 组网，运行 FreeRTOS，完成电压/温度采样、七位故障字判定、五态工作状态机与 OLED 仪表显示。

A dual-node battery monitoring demo on STM32F103 + FreeRTOS + CAN: one node samples voltage and NTC temperature, runs a five-state machine with LED/buzzer actuators, and broadcasts three periodic frames; the other node validates the frames and renders an 8-line OLED dashboard.

> 这是一个学习型项目，目标是把「多任务 + 总线通信 + 故障判据 + 状态机 + 仪表」这条链路完整走一遍。重点不在功能多，而在**判据链怎么设计**、**故障时系统怎么表现**。

## 功能一览

- ADC + DMA 连续采样，任务侧取 8 点滑动平均
- 10K NTC 61 点查表，先分类（正常/开路/短路）再换算温度
- 三帧周期报文：`0x301` 电压 100 ms、`0x302` 温度 500 ms、`0x303` 故障 100 ms
- CRC-8/SAE-J1850 校验、4 位 Alive 计数器、接收侧时效判据
- 七位故障字：过压 / 欠压 / 过温 / NTC 开路 / NTC 短路 / CAN 降级 / CAN bus-off
- 五态工作状态机：`INIT → SELF_CHECK → STANDBY → MONITOR / FAULT`
- 执行器：LED 灯语、蜂鸣器、负载开关（硬件缺失，留空函数）
- B 板 8 行 OLED 仪表 + 接收侧四道判据（到没到 / 真不真 / 站不站得住 / 自己还活着吗）
- 稳定性：栈溢出检查、HardFault 灯语、软件 I2C 总线解锁、bus-off 软件兜底

## 两块板的分工

| | A 板（`MY_ID = 0x301`，主机） | B 板（`MY_ID = 0x302`，仪表） |
|---|---|---|
| 采样 | ADC+DMA 采电压与 NTC | 不采样（模拟前端在 A 板） |
| 故障判定 | 五项电池故障 + 两项 CAN 故障 | 只做接收侧四道判据 |
| 状态机 | INIT / SELF_CHECK / STANDBY / MONITOR / FAULT | 无（`#if` 编译期裁掉） |
| 执行器 | LED、蜂鸣器、负载开关（占位） | 仅 LED 做 1 s 心跳，OLED 显示 |
| 发送 | `0x301` / `0x302` / `0x303` | 不发送 |

两块板烧的是**同一套代码**，靠 `Core/Src/freertos.c` 顶部的 `MY_ID` 在编译期裁角色。

## 硬件与引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| 电池电压 | PA0 / ADC_IN0 | 分压比 1.5，满量程 4950 mV；SW2 选择“电位器”或“电池分压” |
| NTC 温度 | PA1 / ADC_IN1 | 10K NTC + 10K 上拉，25℃ 约 2029 ADC 码 |
| CAN 收发 | **PA11 / PA12** | CAN1 默认引脚（RX/TX），外接 TJA1050 |
| 串口日志 | PA9 / PA10 | USART1，115200 8N1 |
| LED | PC13 | **低电平点亮**；A 板表示状态，B 板 1 s 心跳 |
| 启动键 START | PB6 | 上拉输入，按下为低；**只有 A 板有**（B 板同一脚给了 OLED） |
| 复位键 RESET | PA2 | 上拉输入，按下为低；两块板都有 |
| 蜂鸣器 | PA8 / TIM1_CH1 | PSC=71、ARR=499（2 kHz）；**驱动级低电平通电**，`On = CCR1 125`、`Off = CCR1 500` |
| OLED | PB6=SCL / PB7=SDA | SSD1306 128×64，软件 I2C；若你的板是 PA4=SCL、PA3=SDA，改 `bsp_oled.h` 顶部四个宏 |

![ECU-A 引脚](docs/hardware/ecu-a-pinout.png)

## 工程结构

```
dual-ecu-battery-monitor/
├── Core/
│   ├── Inc/                  # FreeRTOSConfig.h、ntc_table.h、bsp_*.h
│   └── Src/
│       ├── main.c            # 时钟、CAN、USART 初始化，ADC+DMA 寄存器级配置，CAN 接收回调
│       ├── freertos.c        # 四个任务、状态机、协议收发、日志、故障判据
│       ├── bsp_gpio.c        # LED(PC13)、按键(PB6/PA2)，寄存器直写
│       ├── bsp_buzzer.c      # 蜂鸣器 PA8 + TIM1_CH1 PWM
│       └── bsp_oled.c        # SSD1306 + 软件 I2C + 6×8 字模
├── Drivers/                  # STM32F1 HAL + CMSIS（CubeMX 生成）
├── Middlewares/              # FreeRTOS 内核
├── MDK-ARM/                  # Keil 工程（0-1myFreertos.uvprojx）
├── docs/hardware/            # 原理图引脚截图
└── 0-1myFreertos.ioc         # CubeMX 配置
```

## CAN 协议

标准帧，500 kbps，采样点 75%（Prescaler 9、BS1 5TQ、BS2 2TQ、SJW 1TQ）。

### 0x301 电压帧（100 ms）

| 字节 | 内容 |
|---|---|
| Byte0~1 | 电压 mV，大端；无效时两字节均 `0xFF` |
| Byte2 | SOH，暂固定 `0xFF`；数据无效时 `0x00` |
| Byte3 | 状态：**3 = 已放行监测（MONITOR）**，0 = 未监测或故障停机 |
| Byte4 | Alive，低 4 位，0~15 循环 |
| Byte5~6 | 保留，0 |
| Byte7 | Byte0~6 的 CRC8 |

### 0x302 温度帧（500 ms）

| 字节 | 内容 |
|---|---|
| Byte0 | 温度 ℃，0~60 饱和；**NTC 开路/短路或数据过期时为 `0xFF`** |
| Byte1~3 | 保留，0 |
| Byte4 | 独立 Alive，低 4 位 |
| Byte5~6 | 保留，0 |
| Byte7 | CRC8 |

### 0x303 故障帧（100 ms，边沿时立刻补发）

| 字节 | 内容 |
|---|---|
| Byte0~1 | 故障掩码，大端 |
| Byte4 | 独立 Alive，低 4 位 |
| Byte7 | CRC8 |

| 位 | 掩码 | 含义 |
|---|---|---|
| 0 | `0x0001` | 过压 OV |
| 1 | `0x0002` | 欠压 UV |
| 2 | `0x0004` | 过温 OT |
| 3 | `0x0008` | NTC 开路 |
| 4 | `0x0010` | NTC 短路 |
| 5 | `0x0020` | CAN 降级（`ESR` 的 EWGF/EPVF 置位，仍能通信） |
| 6 | `0x0040` | CAN bus-off（`ESR` 的 BOFF 置位） |

### CRC-8 / SAE-J1850

poly `0x1D`、init `0xFF`、xorout `0xFF`、MSB 先行。自检：`"123456789"` → `0x4B`。

## 任务

| 任务 | 优先级 | 周期 | 栈（字） | 职责 |
|---|---|---|---|---|
| `vAdcTask` | 25 | 100 ms | 128 | 8 点平均、电压换算、NTC 分类+查表、五项电池故障 |
| `StartDefaultTask` | 24 | 100 ms 绝对时间轴 | 128 | A：`Can_FaultUpdate` + 状态机 + 组帧发送；B：时效判定 |
| `vCanRxTask` | 20 | 200 ms 超时轮转 | 256 | 出队、CRC / Alive / 时效 / 有效性 / 交叉校验 |
| `vHealthTask` | 5 | 1 s | 384 | 三任务心跳、串口状态行、OLED 整帧刷新 |

阻塞操作（串口一行约 7 ms、OLED 整帧约 30~40 ms）全部放在最低优先级的 Health 任务里，不压 100 ms 的发送节拍。

## 工作状态机（A 板）

| 状态 | 灯（PC13） | 蜂鸣器 | 负载 | Byte3 |
|---|---|---|---|---|
| INIT | 灭 | 静 | 断 | 0 |
| SELF_CHECK | 灭 | 静 | 断 | 0 |
| STANDBY | 500 ms 慢闪 | 静 | 断 | 0 |
| MONITOR | 常亮 | 静 | 通 | 3 |
| FAULT | 200 ms 快闪 | 500 ms 响 / 500 ms 停 | 断 | 0 |

迁移规则：

1. **故障优先**：`g_fault_flags != 0` 且不在 FAULT → 立刻进 FAULT，打断任何状态。
2. **自检门**：上电等 200 ms 且 ADC 出过数据，再查三项——ADC 有效、`MCR` 的 **ABOM（bit6）**、`ESR` 的 BOFF 为 0；`0x07` 全过才进 STANDBY，否则进 FAULT；2 s 没数据也判失败。
3. **人许可**：STANDBY 下 PB6 连按 300 ms（3 拍消抖，按住不放只触发一次）→ MONITOR。
4. **人确认**：FAULT 下必须“故障位已全清”且“按下 PA2”，才退回 STANDBY。自动去抖恢复只清故障位，不解除停机。

## 故障判据

| 故障 | 触发 | 恢复 |
|---|---|---|
| 过压 OV | > 4200 mV | < 4100 mV |
| 欠压 UV | < 3000 mV | > 3100 mV |
| 过温 OT | ≤ 815 码（约 60℃）且 NTC 分类正常 | ≥ 941 码（约 55℃）或 NTC 异常 |
| NTC 开路 | ≥ 3900 码 | ≤ 3850 码 |
| NTC 短路 | ≤ 60 码 | ≥ 120 码 |
| CAN 降级 | `ESR` 的 EWGF/EPVF 连续 300 ms | 连续 1000 ms 正常 |
| CAN bus-off | `ESR` 的 BOFF 连续 300 ms | 连续 1000 ms 正常 |

电池五项：持续异常 500 ms 才确认置位，持续正常 1000 ms 才清除；置位/清除都产生一次边沿，A 侧用任务通知立刻补发一帧 `0x303`。

**有效性拆分**：电压只看新鲜度（`g_vbat_valid`）；温度要求“新鲜 + NTC 分类正常”（`g_temp_valid`）。NTC 断线时温度发 `0xFF`，对端不会拿假温度去判过温。

## 接收侧判据链（B 板）

1. **帧到没到**：`0x303` 超 500 ms、`0x302` 超 5 s 置 stale
2. **数据真不真**：对端声明 `0xFFFF` / `0xFF` 则置无效
3. **结论站不站得住**：拿收到的电压温度复算 OV/UV/OT，与故障字低三位比对；温度阈值用 56℃ 留出对端去抖余量，CAN 两位不参与复算
4. **自己还活着吗**：三个任务心跳超时置 `g_health_flags`

## B 板 OLED 显示（每秒刷新）

| 行 | 内容 |
|---|---|
| 0 | `BMS-B DASH` |
| 1 | `PV 3944mV` 对端电压 |
| 2 | `PT 23C` 对端温度 |
| 3 | `RX 1324 V1/T1` 收帧数 + 对端两个有效位 |
| 4 | `XC 1324/0` 自洽性通过/冲突 |
| 5 | `ST 0/0` 电压帧/温度帧时效标志 |
| 6 | `FLT OK` 或 `FLT OV UV OT OP SH DG BO` |
| 7 | `HWM xx HB yy` 本任务剩余栈 + 心跳计数 |

## 几个关键设计点

- **DMA 循环搬运**：ADC 连续转换 + DMA 循环写 16 格缓冲，任务每 100 ms 取最近 8 对快照，要最新值不要队列。
- **先建队列再开中断**：`HAL_CAN_ActivateNotification` 与 NVIC 使能挪到 `xQueueCreate` 之后，回调里再加空句柄保护。否则复位瞬间来帧会往空队列入队，`configASSERT` 关中断死循环（现象是 LED 全灭 + 屏幕全白）。
- **蜂鸣器的“静音电平”是恒高**：这块板驱动级低电平通电，`Off` 必须写 `CCR1 = ARR + 1`；写 0 会一直响。
- **软件 I2C 必须能解锁**：`I2C_BusRecover()` 打 9 个 SCL 脉冲 + 补 STOP，解决复位打断传输后从机拉死 SDA 导致屏幕冻结。
- **bus-off 双保险**：硬件 ABOM 已开（约 3 ms 自愈），软件再兜底——BOFF 连续 3 s 不消失就 `HAL_CAN_Stop/Start` 并重新使能 RX 中断。
- **自诊断**：`configCHECK_FOR_STACK_OVERFLOW = 2`（溢出钩子三快闪一停）、`HardFault_Handler` 改 LED 狂闪，一眼区分“总线锁死 / 栈溢出 / HardFault / 没跑起来”。

## 编译与烧录

1. 改 `Core/Src/freertos.c` 的 `MY_ID`：A 板 `0x301`，B 板 `0x302`
2. Keil 打开 `MDK-ARM/0-1myFreertos.uvprojx` 编译（若 IDE 已开着，新增的 `bsp_*.c` 需手动 `Add Existing Files` 一次）
3. 分别烧录两块板，接同一 CAN 总线（CANH-CANH、CANL-CANL、共地）
4. **每次烧完按一次 NRST**，避免 IDE 停在入口点的误判

编译体积参考：A 板 `Code=17608 RO=548 RW=440 ZI=15376`，B 板 `Code=17796 RO=1184 RW=420 ZI=16396`，0 error 0 warning。

## 演示脚本（约 5 分钟）

| 动作 | 预期现象 |
|---|---|
| 上电静置 | A：灯 500 ms 慢闪、静音；B：屏出 8 行数据，灯 1 s 心跳 |
| 按 A 板 PB6 | A：灯常亮、`g_bms_state = 3`；`0x301` 的 Byte3 由 0 变 3；B 屏 `RX` 持续增长 |
| 拧电位器过 4200 mV | 500 ms 后 A 进 FAULT：灯 200 ms 快闪、蜂鸣器 0.5 s 响 / 0.5 s 停、Byte3 回 0；B 屏第 6 行变 `FLT OV` |
| 拧回 3.9 V 等 1 s，按 PA2 | 故障位清 0，但状态仍是 FAULT（还在闪）；按完 PA2 才回 STANDBY 慢闪 |
| 拔 NTC | A：`f` 变 `0x0008`，温度 Byte0 变 `0xFF`；B 屏 `PT` 保留最后有效值，`T1` 变 `T0` |
| 拔 CAN 线 | A：bus-off 计数上升；连续 300 ms 后故障字加 `0x0040`，B 屏第 5 行 `ST` 变 1 |
| 总线正常时连续按 B 板复位十几次 | 每次都能重新出画面（验证“中断早于队列”的死机已修复） |

## 已知限制

- 无电流采样（硬件缺 INA226），`0x304` 电流/功率/SOC 帧未实现
- SOH 固定 `0xFF`，状态字节只用 0 和 3，分不出充放电
- 负载开关没有器件，`LoadSwitch_*` 是空函数占位，真实切断只能靠 SW1
- 未焊 120 Ω 终端电阻，短线可通，长线或高干扰下需补
- B 板无启动键（PB6/PB7 用于 OLED），也不运行状态机，只做仪表

## 致谢

整体思路与目录组织参考了 [Nway-J/stm32-freertos-can-battery-monitor](https://github.com/Nway-J/stm32-freertos-can-battery-monitor)（MIT）。本仓库按自己的硬件与协议重新实现，并增加了五态状态机、七位故障字、CAN 降级/bus-off 判据与接收侧交叉校验。
