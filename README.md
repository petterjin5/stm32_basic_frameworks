# basic_framework v1.0
### 前言
基于自身多竞赛项目原因，作者开发了本项目，用于适配各类竞赛不同环境下的各种不同的需求，以致于方便解决各项目的电控问题。这是一个通用嵌入式控制框架，可用于机器人主控或其他设备。你可以基于这些良好抽象的功能打造自己的模块或应用，用串口收发实现控制，不需要繁琐修改硬件代码。


本项目基于 **STM32F103C8T6 / STM32F407VET6 + FreeRTOS (CMSIS_RTOS_V2) + STM32 HAL** 构建的轻量级、模块化纯 C 语言嵌入式基础框架，采用严格单向三层架构（BSP / Modules / Application）。

- **长期定位**：作为面向**各类机器人（云台 / 底盘 / 机械臂）与加工机（多轴定位 / 主轴）**的长期通用模板底座——兼容脉冲步进与 CAN/串口总线电机混合编组，追求跨项目复用、极简可控、易扩展与易移植。

### 文档导航

| 文档 | 内容说明 |
| :--- | :--- |
| **`README.md`（当前）** | 项目定位、模块进度、共库逻辑、引脚总表、编译构建、串口指令与接线速查 |
| **[docs/framework_doc.md](docs/framework_doc.md)** | **框架开发总文档（！！！要使用框架直接看这里就行！！！）**：架构图、API 手册、FreeRTOS 任务、F407 移植、实测数据、排坑记录与优化 Roadmap  |
| **[docs/motor_control_guide.md](docs/motor_control_guide.md)** | **电机控制与换机指南（！！！要接电机看这里！！！）**：公式换算、参数逐行注解、多电机扩展、省脚方案与串口实测剧本  |

---

## 一、三层架构与完成进度

依赖方向严格保持单向：`Core/ -> application/ -> modules/ -> bsp/ -> STM32 HAL / CMSIS`，`application/` 与 `modules/` **禁止直接调用任何 `HAL_*` 函数**。

| 核心能力 / 模块 | 当前状态 | 说明 |
| :--- | :--- | :--- |
| 三层 C 语言架构（BSP / Module / Application） | **已完成并上板闭环** | `BSP + Modules + Application` 全链路跑通，`modules/` 与 `application/` 零 HAL 依赖 |
| UART / CAN / I2C / TIM / GPIO 外设封装（每外设 ≥2 种模式） | **已完成并上板实测** | `UART`(阻塞/IT/DMA+IDLE)、`CAN`(阻塞/IT)、`I2C`(阻塞/DMA)、`TIM`(IT/PWM/OC_TOGGLE)、`GPIO`(写/翻转/读 + `NONE` 占位) |
| 统一错误码与线程安全日志（禁止静默失败） | **已完成并实测** | `common/fw_err.h` + `bsp/bsp_log.c/.h`，支持 `!test` 校验失败、I2C 无从机错误及无效电机编号 `ERR_NOT_READY` |
| FreeRTOS 任务划分与通信机制（队列/信号量/互斥锁） | **已完成并测出栈水位** | `commTask`(1024B, 剩 384B)、`monTask`(768B, 剩 392B)、`defaultTask`(512B) |
| 通用电机抽象层与驱动（`modules/motor/`） | **已完成并上板实测** | 统一电机抽象层 `modules/motor/motor_if` + 通用脉冲/方向驱动 `modules/motor/motor_step_dir`（达川 `DC4218HB4401` 42 步进 + 律为 TB6600，12V/1.0A/8 细分）；支持单串口控多电机 |
| 跨芯片移植适配（多型号 STM32） | **已完成并上板实测（STM32F407VET6）** | `ports/stm32f407vet6/` 零复制共享根目录 `common/`、`bsp/`、`modules/`；168 MHz / APB1 84 MHz / DMA2 下串口心跳 6 分钟零漂移，步进电机全指令实测通过 |
| 文档与版本管理 | 持续维护中 | 含架构设计文档、API 手册、接线与串口指令速查、优化路线图及渐进式 Git 提交历史 |

### 多芯片目录约定与零复制共库逻辑

- **默认主板在根目录，移植工程放 `ports/`**：`STM32F103C8T6` 工程保留在仓库根目录（开箱即用，避免搬动 `.ioc` 与生成目录带来路径风险）；新增主控统一放在 `ports/<mcu>/`（如 `ports/stm32f407vet6/`）。后续若扩展到 3 块以上芯片或进入 `v2.0`，可再统一归位至 `ports/`。
- **零复制共库（Single Source of Truth）**：`ports/stm32f407vet6/` 通过 Keil 相对路径（`../../../common`、`../../../bsp`、`../../../modules`）直接引用根目录**同一份**核心源码——**0 复制、0 修改**，后续修复 Bug 或升级驱动时双芯片自动同步生效。
- **模块化 BSP 按需裁剪**：各 `bsp_*.c` 彼此独立，目标板 CubeMX 开了哪些外设，工程里就只加对应的 `.c` 文件（例如 F407 最小移植未启用 CAN/I2C，因此仅添加 `bsp_uart.c`、`bsp_log.c`、`bsp_tim.c`、`bsp_gpio.c` 4 个文件，不拖入 `bsp_can.c` / `bsp_i2c.c`）。

---

## 二、主控硬件资源分配（STM32F103C8T6）

- **主频**：HSE 8 MHz 经 PLL ×9 倍频至 **72 MHz**（APB1 = 36 MHz，APB2 = 72 MHz，定时器时钟 = 72 MHz）
- **FreeRTOS**：`CMSIS_V2`，堆大小 `configTOTAL_HEAP_SIZE = 6144` 字节，`HAL` 时基源为 **`TIM4`**（避开 `SysTick` 冲突）
- **DMA1 通道无冲突规划**（F103C8T6 共 DMA1 Ch1~Ch7）：

| 外设 / 功能 | 引脚 | 模式与参数 | DMA / 中断优先级（FreeRTOS 安全 ≥5） |
| :--- | :--- | :--- | :--- |
| **SWD 调试下载** | `PA13` / `PA14` | Serial Wire | — |
| **USART1**（日志 & 多电机指令） | `PA9` (TX) / `PA10` (RX) | 115200 8N1，DMA+IDLE 接收 / 阻塞或 DMA 发送 | RX: `DMA1_Channel5` (Pri 6)<br>TX: `DMA1_Channel4` (Pri 6)<br>`USART1_IRQn` (Pri 6) |
| **TIM2**（多轴步进脉冲，OC Toggle） | `PA0`~`PA3` (`TIM2_CH1`~`CH4`) | 72 分频（**1 MHz**）、`ARR=65535`、`Toggle on match`，单定时器 4 路独立调速与精准计步 | `TIM2_IRQn` (Pri 6) |
| **GPIO**（步进 `DIR` / `ENA`） | Motor 0: `PB12` / `PB13`<br>Motor 1: `PB14` / `PB15` | 推挽输出，支持 `BSP_GPIO_NONE` 省略 `ENA` 或共用省脚 | — |
| **TIM3**（系统节拍/PWM） | 内部时钟（PWM 待复用） | 7200 分频、100 重装 → **10 ms (100 Hz)** | `TIM3_IRQn` (Pri 5) |
| **CAN1**（电机/总线） | `PA11` (RX, **内部上拉**) / `PA12` (TX) | 1 Mbps（`Prescaler=4, BS1=6TQ, BS2=2TQ`），当前回环模式 | `USB_HP_CAN1_TX` / `USB_LP_CAN1_RX0` (Pri 6) |
| **I2C1**（预留 MPU6050） | `PB6` (SCL) / `PB7` (SDA) | Standard Mode 100 kHz，7 位地址 | RX: `DMA1_Channel7` (Pri 6)<br>TX: `DMA1_Channel6` (Pri 6)<br>`I2C1_EV/ER` (Pri 6) |
| **TIM4**（HAL 时基） | 内部时钟 | 1 ms Tick | `TIM4_IRQn` (Pri 15) |

> **预留空闲外设（零冲突）**：`SPI1 (PA4~PA7)`、`USART3 (PB10/PB11，预留蓝牙 / RS485 总线电机)`、`TIM1_CH1 (PA8，预留舵机 / 主轴 PWM)`。

---

## 三、快速构建、烧录与串口指令

1. **开发环境**：STM32CubeMX 6.11.1 + Keil MDK-ARM V5（ARMCC V5.06 `--c99` + **MicroLIB**，工程文件 [MDK-ARM/framework.uvprojx](MDK-ARM/framework.uvprojx)）。
2. **编译**：
   - **默认主板 STM32F103C8T6**：打开 [MDK-ARM/framework.uvprojx](MDK-ARM/framework.uvprojx) 按 **`F7`**；实测（`ARMCC V5.06 update 5`）：**`0 Error(s), 0 Warning(s)`**，`Code=39108 B`、`RO-data=816 B`、`RW-data=220 B`、`ZI-data=12332 B`（Flash ≈ **39.2 KB / 64 KB**，静态 RAM ≈ **12.3 KB / 20 KB**）。
   - **移植工程 STM32F407VET6**：打开 [ports/stm32f407vet6/MDK-ARM/stm32f407vet6.uvprojx](ports/stm32f407vet6/MDK-ARM/stm32f407vet6.uvprojx) 按 **`F7`**；实测：**`0 Error(s), 0 Warning(s)`**，`Code=29692 B`、`RO-data=888 B`、`RW-data=184 B`、`ZI-data=13784 B`（Flash ≈ **30.0 KB / 512 KB**，静态 RAM ≈ **13.6 KB / 192 KB**）。
3. **烧录与串口观察**：
   - 使用 ST-Link 通过 SWD（`SWDIO/SWCLK/GND/3.3V`）按 **`F8`** 下载；
   - USB 转 TTL（CH340）直连 `PA9 -> RXD`、`PA10 -> TXD`、`GND -> GND`，串口助手设为 **`115200 8N1`**，按 **`RESET`** 查看开机日志、I2C 自检错误码、2 秒定时心跳、CAN 回环报文及电机就绪提示。
---

## 四、串口指令速查手册（`USART1`，`115200 8N1`）

- **发送设置**：波特率 `115200`、8 位数据位、1 位停止位、无校验（`8N1`）；**取消勾选“16进制发送”**；命令区分大小写（全小写）、参数之间用**英文空格**分隔；固件会自动剥离末尾 `\r` / `\n`（勾选或不勾选“发送新行”均可）。

| 指令格式 | 示例 | 预期串口回显与作用 |
| :--- | :--- | :--- |
| `?` | `?` | `[I][CMD] m <id> <deg> <rpm> \| v <id> <rpm> \| e <id> <0\|1> \| s <id\|all> \| q <id>`（打印指令帮助） |
| `m <id> <deg> <rpm>` | `m 0 90 20`<br>`m 0 -360 30` | `[I][MOTOR] move id=0 deg=90.0 rpm=20.0 -> OK`（相对转指定角度，正负定方向，到步数中断自动停） |
| `v <id> <rpm>` | `v 0 40`<br>`v 0 -40`<br>`v 0 0` | `[I][MOTOR] vel id=0 rpm=40.0 -> OK`（定速连续转，正负定方向，`0` 停止） |
| `e <id> <0\|1>` | `e 0 0`<br>`e 0 1` | `[I][MOTOR] enable id=0 en=0 -> OK`（`0`=先停脉冲再脱机释放，`1`=使能锁轴） |
| `s <id>` | `s 0` | `[I][MOTOR] stop id=0 -> OK`（单轴急停） |
| `s all` | `s all` | `[I][MOTOR] stop all OK`（全部已注册电机一键急停） |
| `q <id>` | `q 0` | `[I][MOTOR] id=0 pos=90.0deg rpm=0.0 en=1 busy=0`（查询输出轴角度、转速、使能与忙闲状态） |
| `!<任意文本>` | `!test` | `[E][COMM] frame check failed: ERR_CHECKSUM (len=...)`（模拟校验失败，验证统一错误码日志） |
| `<其他文本>` | `hello` | `[I][COMM] rx(5): hello \| free_stack=...B`（原样回显并输出 `commTask` 剩余栈） |

- **当前电机槽位映射**：`id=0` 为实机光轴 `1:1`（`200 × 8 × 1.0 = 1600` 脉冲/圈，`PA0 / PB12 / PB13`）；`id=1` 为预留示例 `5:1`（`200 × 8 × 5.0 = 8000` 脉冲/圈，`PA1 / PB14 / PB15`）；`id=2~7` 尚未注册（调用返回 `ERR_NOT_READY`）。

---

## 五、电机实测接线与 TB6600 拨码速查

- **实测硬件清单**：`STM32F103C8T6` + 律为 `TB6600`（`9–42VDC`，当前 **12V** 供电）+ 达川智能 `DC4218HB4401`（42 开环步进，`1.8°` / `1.5A` / 光轴 `1:1`）+ `CH340` USB 转 TTL。

### 5.1 接线总表

| 连接段 | 起点引脚 | ──► | 终点引脚 | 说明 |
| :--- | :--- | :---: | :--- | :--- |
| **CH340 ↔ STM32**（串口） | `PA9` (`USART1_TX`)<br>`PA10` (`USART1_RX`)<br>`GND` | ──►<br>◄──<br>─── | `RXD`<br>`TXD`<br>`GND` | 建议 3 根完整杜邦线直连；ST-Link 供电时 CH340 `VCC` **悬空不接** |
| **STM32 ↔ TB6600**（Motor 0，共阴极） | `PA0` (`TIM2_CH1`)<br>`PB12` (`DIR`)<br>`PB13` (`ENA`)<br>`GND` | ──►<br>──►<br>──►<br>─── | `脉冲+`<br>`方向+`<br>`使能+`<br>`脉冲- / 方向- / 使能-` | 首测可将 `使能+ / 使能-` 悬空（TB6600 默认强制使能锁轴）；转通后再接 `PB13` 测 `e 0 0/1` |
| **STM32 ↔ TB6600**（Motor 1，预留） | `PA1` (`TIM2_CH2`)<br>`PB14` / `PB15`<br>`GND` | ──►<br>──►<br>─── | `脉冲+`<br>`方向+ / 使能+`<br>`脉冲- / 方向- / 使能-` | 代码已注册为示例 `5:1` 槽位（`id=1`），接线即可控 |
| **TB6600 ↔ 12V 电源** | `+12V` 直流正极<br>`12V` 直流负极 | ──►<br>──► | `电源 正极`<br>`电源 负极` | 光耦隔离，**无需**与 STM32 共地；上电前务必核对正负极 |
| **TB6600 ↔ 步进电机** | `A+` / `A-`<br>`B+` / `B-` | ──►<br>──► | 黑 / 绿（A 相线圈）<br>红 / 蓝（B 相线圈） | 按原装 6P 线束颜色；若用杜邦线直插 6P 白座，断电用“两两短接手拧测阻力法”先确认成对绕组 |

### 5.2 TB6600 拨码开关设置（以开关本体数字与 `ON` 方向为准）

| 功能 | 拨码开关（`Sw`） | 状态 | 对应参数 |
| :--- | :--- | :--- | :--- |
| **细分** | `Sw1 / Sw2 / Sw3` | **`OFF, ON, OFF`** | **`8` 细分**（`1600` 脉冲/圈，与代码中 `.microstep = 8U` 严格一致；切勿拨 `ON, ON, ON` 的 `NC` 档） |
| **电流** | `Sw4 / Sw5 / Sw6` | **`ON, OFF, ON`** | **`1.0A`**（峰值 `1.2A`，适合额定 `1.5A` 电机安全调试；严禁拨至 `≥ 2.0A` 防烧线圈） |

> **安全提醒**：`PA0~PA3` 为 3.3V 普通引脚（非 5V 容忍），控制端务必采用共阴极接法；**严禁在 12V 通电状态下拔插电机 4 根粗线**，且不要将未接端的杜邦线金属针悬空靠近板子。
