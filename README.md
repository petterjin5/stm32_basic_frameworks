# Omnissiah Link 2027 电控组考核任务一：basic_framework

基于 **STM32F103C8T6 + FreeRTOS (CMSIS_RTOS_V2) + STM32 HAL** 构建的轻量级、模块化纯 C 语言嵌入式基础框架，参考湖南大学跃鹿战队 `basic_framework` 三层架构设计。

- **长期定位**：不止用于完成任务一考核，更作为面向**各类机器人（云台 / 底盘 / 机械臂）与加工机（多轴定位 / 主轴）**的长期通用模板底座——兼容脉冲步进与 CAN/串口总线电机混合编组，追求跨项目复用、极简可控、易扩展与易移植。

> 详细架构设计、模板复用边界、API 手册、电机抽象层与协议、FreeRTOS 任务分析、移植步骤、实测数据与排坑记录请查阅：
> **[docs/framework_doc.md](docs/framework_doc.md)**

---

## 一、三层架构与完成进度

依赖方向严格保持单向：`Core/ -> application/ -> modules/ -> bsp/ -> STM32 HAL / CMSIS`，`application/` 与 `modules/` **禁止直接调用任何 `HAL_*` 函数**。

| 考核要求 | 当前状态 | 说明 |
| :--- | :--- | :--- |
| 三层 C 语言架构（BSP / Module / Application） | **已完成并上板闭环** | `BSP + Modules + Application` 全链路跑通，`modules/` 与 `application/` 零 HAL 依赖 |
| UART / CAN / I2C / TIM / GPIO 外设封装（每外设 ≥2 种模式） | **已完成并上板实测** | `UART`(阻塞/IT/DMA+IDLE)、`CAN`(阻塞/IT)、`I2C`(阻塞/DMA)、`TIM`(IT/PWM/OC_TOGGLE)、`GPIO`(写/翻转/读 + `NONE` 占位) |
| 统一错误码与线程安全日志（禁止静默失败） | **已完成并实测** | `common/fw_err.h` + `bsp/bsp_log.c/.h`，支持 `!test` 校验失败、I2C 无从机错误及无效电机编号 `ERR_NOT_READY` |
| FreeRTOS 任务划分与通信机制（队列/信号量/互斥锁） | **已完成并测出栈水位** | `commTask`(1024B, 剩 384B)、`monTask`(768B, 剩 392B)、`defaultTask`(512B) |
| 购买硬件物资模块封装（`modules/`） | **已完成并上板实测** | 统一电机抽象层 `modules/motor/motor_if` + 通用脉冲/方向驱动 `modules/motor/motor_step_dir`（达川 `DC4218HB4401` 42 步进 + 律为 TB6600，12V/1.0A/8 细分）；支持单串口控多电机 |
| 第二块不同型号 STM32 最小移植（1 UART + 1 TIM） | 已设计移植隔离边界，待副板实测 | `common/` 与 `modules/` 零改动复用，仅需调整 `bsp_uart.c` / `bsp_tim.c` 映射表与 `main.c` 转发 |
| 完整 Git 渐进提交、Markdown 文档与演示视频 | 代码与文档已就绪，待推送与补材料 | 需推送至 GitHub/Gitee，补录真机演示视频并附 AI 对话记录 |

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
2. **编译**：用 Keil 打开 `MDK-ARM/framework.uvprojx`，按 **`F7`**（Build Target）。
   - 最新实测体积（`ARMCC V5.06 update 5`）：**`0 Error(s), 0 Warning(s)`**，`Code=39108 B`、`RO-data=816 B`、`RW-data=220 B`、`ZI-data=12332 B`（Flash ≈ **39.2 KB / 64 KB**，静态 RAM ≈ **12.3 KB / 20 KB**）。
3. **烧录与串口观察**：
   - 使用 ST-Link 通过 SWD（`SWDIO/SWCLK/GND/3.3V`）按 **`F8`** 下载；
   - USB 转 TTL（CH340）直连 `PA9 -> RXD`、`PA10 -> TXD`、`GND -> GND`，串口助手设为 **`115200 8N1`**，按 **`RESET`** 查看开机日志、I2C 自检错误码、2 秒定时心跳、CAN 回环报文及电机就绪提示。
4. **单串口控多电机测试指令**（XCOM 取消勾选“16进制发送”）：
   - `?`：打印指令帮助
   - `m <id> <deg> <rpm>`：相对转动指定角度（如 `m 0 90 20`、`m 0 -360 30`）
   - `v <id> <rpm>`：定速连续转，正负号控制方向，`0` 停止（如 `v 0 40`）
   - `e <id> <0|1>`：脱机释放 / 上电锁轴（如 `e 0 0`）
   - `s <id>` / `s all`：单轴急停 / 全部急停
   - `q <id>`：查询输出轴累计角度、转速、使能与忙闲状态
