# basic_framework 开发文档

> **文档导航**：[仓库首页 (README)](../README.md) ｜ **框架开发总文档（当前）** ｜ [电机控制与换机指南](motor_control_guide.md)

- **目标平台**：STM32F103C8T6（默认主板，72 MHz，64 KB Flash / 20 KB RAM）& STM32F407VET6（已实测移植，168 MHz，512 KB Flash / 192 KB RAM）
- **操作系统**：FreeRTOS（CMSIS-RTOS v2 接口，Heap_4 = 6144 Bytes）
- **工具链**：STM32CubeMX 6.11.1（`STM32Cube FW_F1 V1.8.7`）+ Keil MDK-ARM（`ARMCC V5.06 update 5`，`--c99`，MicroLIB）
- **架构模式**：严格单向三层纯 C 架构（BSP / Modules / Application）
- **框架定位**：面向**各类机器人（云台 / 底盘 / 机械臂）与加工机（多轴定位 / 主轴）**的长期通用纯 C 模板底座——兼容脉冲步进与 CAN/串口总线电机混合编组，保持极简可控、易扩展、易移植。

---

## 1. 系统架构图与分层原则

本框架采用严格的单向分层架构，底层硬件驱动完全收敛在 `bsp/` 目录内，**`application/` 与 `modules/` 严禁直接包含任何 `stm32f1xx_hal*.h` 或 CubeMX 外设头文件（如 `usart.h`、`can.h`、`i2c.h`、`tim.h`、`gpio.h`）**。

```mermaid
flowchart TD
    CORE["Core/ (CubeMX生成: 时钟/引脚/HAL初始化与中断入口)"] --> APP
    APP["Application 层 (application/: 任务调度、电机装配表与单串口指令, 零HAL)"] --> MOD
    MOD["Modules 层 (modules/motor/: motor_if统一抽象 + motor_step_dir驱动, 零HAL)"] --> BSP
    BSP["BSP 层 (bsp/: UART/CAN/I2C/TIM/GPIO封装 + LOG, 注册制与HAL回调分发)"] --> HAL
    HAL["STM32 HAL 驱动层 (Drivers/STM32F1xx_HAL_Driver)"] --> CMSIS
    CMSIS["CMSIS & FreeRTOS 内核 (Middlewares/Third_Party/FreeRTOS)"]
    ERR["common/fw_err.h (统一错误码, 全层共用, 零HAL依赖)"] -.-> APP
    ERR -.-> MOD
    ERR -.-> BSP
```

### 1.1 目录结构说明

```text
basic_framework/
├── Core/                         # CubeMX 生成的硬件初始化与中断向量入口（只在此层调 App_Init 与回调转发）
├── Drivers/                      # ST 官方 HAL 库与 CMSIS 头文件
├── Middlewares/                  # FreeRTOS 内核与 CMSIS_RTOS_V2 封装
├── MDK-ARM/                      # Keil MDK 工程（framework.uvprojx，编译器输出目录已由 .gitignore 忽略）
├── common/
│   └── fw_err.h                  # 全局统一错误码 fw_err_t 与可读字符串转换 fw_err_str()
├── bsp/                          # 板级外设封装层（全工程唯一允许直接调用 HAL_* 的用户代码层）
│   ├── bsp_uart.c/.h             # UART 封装（阻塞/DMA发送 + IT/DMA-IDLE接收）
│   ├── bsp_can.c/.h              # CAN 封装（阻塞/IT发送 + FIFO0中断接收 + 按ID分发）
│   ├── bsp_i2c.c/.h              # I2C 封装（阻塞/DMA读写 + 在线探测 + 异常回调）
│   ├── bsp_tim.c/.h              # TIM 封装（定时中断IT + PWM输出 + OC_TOGGLE多路独立脉冲）
│   ├── bsp_gpio.c/.h             # GPIO 封装（统一引脚编号表 + BSP_GPIO_NONE 空脚占位）
│   └── bsp_log.c/.h              # 线程安全分级日志（基于 bsp_uart + 互斥锁 + 中断调用拦截）
├── modules/                      # 硬件模块驱动层（零 HAL，跨芯片/跨项目直接复制复用）
│   └── motor/
│       ├── motor_if.c/.h         # 统一电机抽象层（虚函数表 + 静态注册表 + 急停/更新入口）
│       └── motor_step_dir.c/.h   # 通用脉冲/方向驱动（通吃 TB6600/DM542/TMC2209/脉冲伺服）
├── application/
│   └── app_main.c/.h             # 应用入口、项目电机装配表与 FreeRTOS 任务调度（commTask、monTask）
├── docs/
│   ├── framework_doc.md          # 本文档（架构、API、移植、实测与排坑总册）
│   ├── motor_control_guide.md    # 电机控制与换机指南（公式换算、参数注解、多电机与串口教学）
│   └── images/
│       ├── port_test1.png        # F103 串口实测截图
│       ├── motor_test1~11.*      # F103 步进电机接线与串口实测图（.png / .jpg）
│       └── f407_test1~2.jpg      # F407 串口心跳与步进电机全指令实测截图
├── ports/
│   └── stm32f407vet6/            # STM32F407VET6 最小移植工程（零复制共享根目录 common/bsp/modules）
│       ├── stm32f407vet6.ioc     # CubeMX 配置（168MHz / DMA2 / 32位TIM2设ARR=65535）
│       ├── Core/ Drivers/ Middlewares/ MDK-ARM/
│       └── application_f407/
│           └── app_f407.c/.h     # F407 精简应用（UART1 + TIM3 心跳 + 单串口控多电机）
├── framework.ioc                 # STM32F103C8T6 CubeMX 工程配置文件（根目录默认主板）
└── README.md                     # 仓库首页导航
```

### 1.2 模板复用与改动边界

| 层级 / 目录 | 换项目或换主控芯片时怎么改 |
| :--- | :--- |
| `common/` + `modules/` | **零修改直接复制**（无任何 HAL 依赖，与具体 MCU、引脚和减速比完全解耦） |
| `bsp/*.c` | 换芯片或调整接线时，**只改映射表**（`port_to_hal()` / `bus_to_hal()` / `id_to_hal()` / `s_gpio_map[]`） |
| `application/` | 换机器人或加工机项目时，**只改电机装配表与业务逻辑**（增删电机、改 `gear_ratio` 或接入新总线驱动） |

### 1.3 多芯片目录约定与“零复制共库”逻辑

1. **目录约定（默认主板在根目录 + 新芯片放 `ports/<mcu>/`）**：
   - 本框架保留已完成验证的 `STM32F103C8T6` 工程在根目录，确保开箱即用且不破坏既有 `.ioc` / `MDK-ARM/` 相对路径；
   - 新增芯片工程统一置于 `ports/<mcu>/`（当前已落地 `ports/stm32f407vet6/`）。未来若同时维护 3 块以上芯片或规划 `v2.0` 大重构，可将默认主板一并归位到 `ports/stm32f103c8t6/`。
2. **零复制共库机制**：
   - `ports/stm32f407vet6/MDK-ARM/stm32f407vet6.uvprojx` 直接配置相对路径 `../../../common`、`../../../bsp`、`../../../modules`（以及 `../application_f407`），不往 `ports/` 下拷贝任何核心文件；
   - 后续升级 `common/`、`bsp/` 或 `modules/`（例如加 `bsp_dwt`、`daemon` 看门狗或梯形加减速），**改 1 处，F103 与 F407 同步生效**，避免多份副本分叉。
3. **模块化 BSP 按需裁剪原则**：
   - 每个 `bsp_*.c` 各自独立，仅包含自身外设的 CubeMX 头文件（如 `bsp_can.c` 包含 `can.h`、`bsp_i2c.c` 包含 `i2c.h`）；
   - 目标板工程只添加 CubeMX 实际开启的外设对应的 `.c` 文件（F407 最小移植未启用 CAN/I2C，因此仅引入 `bsp_uart.c`、`bsp_log.c`、`bsp_tim.c`、`bsp_gpio.c` 4 个文件，若误加未启用的模块会因缺少头文件直接报错）。

---

## 2. 核心设计理由

1. **为什么使用“不透明句柄 + 静态对象池”而不是动态 `malloc`？**
   - 头文件只暴露前置声明 `typedef struct bsp_uart_s bsp_uart_t;`（不透明指针），内部结构体字段完全隐藏在 `.c` 文件里；
   - STM32F103C8T6 仅有 20 KB RAM，使用固定大小的静态数组（如 `s_uart_pool[3]`、`s_can_pool[8]`、`s_i2c_pool[6]`、`s_tim_pool[8]`、`s_motors[8]`、`s_pool[4]`）可杜绝长期运行中的堆内存碎片与分配不可预测性，且一旦超出上限立即返回 `FW_ERR_NO_MEM`。
2. **为什么采用“配置注册 + 弱回调集中分发”？**
   - 上层只需填写配置结构体并调用 `BSP_*_Register(&cfg, &handle)`；底层在 `bsp_*.c` 中重写 HAL 弱回调函数（如 `HAL_UARTEx_RxEventCallback`、`HAL_CAN_RxFifo0MsgPendingCallback`、`HAL_I2C_MemRxCpltCallback`、`HAL_TIM_OC_DelayElapsedCallback`），根据底层句柄、通道或 CAN ID 自动路由到对应实例的注册回调。新增外设设备时**无需修改 BSP 源码**。
3. **为什么不让业务层传 `&huart1`、而是传枚举 `BSP_UART_1` / `BSP_GPIO_STEP0_DIR`？**
   - 彻底切断 `application/` 与 `Core/` 的头文件耦合；当移植到另一款不同系列 STM32（甚至句柄命名差异如 `hcan` vs `hcan1` / `hfdcan1`）时，**仅需修改 `bsp_*.c` 内的映射表**。
4. **为什么显式规定 `fw_err_t` 与“禁止静默失败”？**
   - 所有可能失败的接口均将 `HAL_StatusTypeDef` 显式映射为 `fw_err_t`（超时、忙、参数错、初始化失败、校验失败等），调用方必须检查并记录；在 `bsp_i2c.c` 异常路径及时清理 `s_active_inst`，在 `motor_if.c` 对未注册槽位或不支持的动作显式返回 `FW_ERR_NOT_READY`。
5. **为什么 `HAL` 时基选用 `TIM4` 且外设中断抢占优先级全部设 `>= 5`？**
   - FreeRTOS 使用 `SysTick` 作为系统调度滴答，HAL 时基改为 `TIM4` 可避免 `HAL_Delay()` / 超时判定与调度器冲突；
   - `FreeRTOSConfig.h` 中 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`，在中断回调中调用了 `osMessageQueuePut` / `osSemaphoreRelease` 等 RTOS API，因此将 `USART1`、`DMA1_Ch4/5/6/7`、`TIM2`、`TIM3`、`CAN`、`I2C1` 中断抢占优先级统一设为 `5` 或 `6`（数值 ≥ 5），避免触发 `configASSERT`。
6. **为什么设计 `modules/motor/motor_if` 统一电机抽象层？**
   - 采用纯 C 虚函数表 `motor_ops_t` 实现多态，**零 `malloc`、每槽位仅占 8 字节**，可将开环脉冲步进（TB6600/DM542/TMC2209）、未来 CAN/RS485 总线电机（张大头闭环步进、大疆 M3508/GM6020）和 PWM 舵机/主轴混插在同一张 `s_motors[MOTOR_MAX_NUM]` 表里，统一按编号 `id` 与输出轴物理单位（角度 `deg` / 转速 `rpm`）控制，共用一套串口指令与 `Motor_StopAll()` 急停。
   - `motor_ops_t` 预留可选周期钩子 `void (*update)(void *ctx, float dt_s)`（当前开环步进填 `NULL` 零开销），后续叠加加工机梯形加减速或机器人 1 kHz PID 闭环时接口零变动。
7. **为什么多电机步进脉冲选用 `TIM2` 4 通道 `OC Toggle` 而不是普通 PWM？**
   - 普通 PWM 模式下同一定时器的 4 个通道共用 1 个 `ARR`（决定频率），无法让多台电机独立调速；改用 `OC Toggle` 后 `ARR` 固定跑满 `65535`，4 个通道（`PA0~PA3`）各自用 `CCR1~CCR4` 按 `uint16_t` 自动回绕独立翻转（每 2 次翻转计 1 个完整脉冲），**单靠 1 个 `TIM2` 即可并发驱动 4 路不同转速、不同减速比且精准计步自动停机的步进电机**。
   - `motor_step_dir.c` 底层使用 `int32_t step_pos` 整数累计脉冲数（仅在查询状态时换算为浮点角度），防止加工机反复往返产生浮点累计漂移。
8. **如何兼容多减速比与节省引脚？**
   - 每台电机通过配置结构体 `motor_step_dir_cfg_t` 独立登记步距角、细分与减速比，驱动内部统一用公式换算：
     $$P_{\text{rev}} = \text{steps\_per\_rev} \times \text{microstep} \times \text{gear\_ratio}$$
     $$N = \text{round}\!\left(\frac{|\theta|}{360} \times P_{\text{rev}}\right), \qquad f = \frac{|\text{RPM}|}{60} \times P_{\text{rev}}$$
     更换减速比或细分时只需改 `app_main.c` 配置表里的单个数字，驱动与业务源码零修改。
   - 省脚策略由简到繁：① 将 `ena_pin` 设为 `BSP_GPIO_NONE` 省略 `ENA`（TB6600 默认悬空强制使能，立省 1/3 引脚）；② 多台共用 1 根总 `ENA`（并联超过 2 台时需加三极管如 S8050 扩流，避免超出单脚 25 mA 上限）；③ 用 3 脚接 `74HC595` 扩展低速 `DIR/ENA`；④ 终极方案改用 `CAN1` / `USART3` 挂总线电机，2 线串联多台。

---

## 3. 统一错误码与模块 API 文档

### 3.1 统一错误码（`common/fw_err.h`）

| 枚举名 | 数值 | 含义与典型触发场景 |
| :--- | :--- | :--- |
| `FW_OK` | `0` | 操作成功 |
| `FW_ERR_PARAM` | `1` | 空指针、缓冲区长度为 0、CAN DLC > 8、7 位 I2C 地址越界（`0` 或 `> 0x7F`）、未注册实例或非法电机配置 |
| `FW_ERR_INIT` | `2` | 硬件初始化失败（如 `HAL_CAN_ConfigFilter` / `HAL_CAN_Start` / 中断使能失败、器件 ID 校验异常） |
| `FW_ERR_TIMEOUT` | `3` | 通信或等待空闲邮箱超时（由 `HAL_TIMEOUT` 或 `HAL_GetTick()` 超时映射） |
| `FW_ERR_BUSY` | `4` | 外设忙或端口/槽位重复注册（如 `BSP_CAN_TX_IT` 邮箱已满、I2C 总线未释放/无上拉卡忙、`Motor_Register` ID 重复） |
| `FW_ERR_CHECKSUM` | `5` | 协议帧头/校验和校验失败（已在通信任务 `!` 测试路径验证） |
| `FW_ERR_NO_MEM` | `6` | 静态实例池已满，或 FreeRTOS 队列/信号量/任务/互斥锁创建内存不足 |
| `FW_ERR_NOT_READY` | `7` | 端口尚未启用、电机槽位未注册、驱动不支持该操作（函数指针为 `NULL`）或电机未使能 |
| `FW_ERR_HAL` | `8` | 其他 HAL 硬件错误（如 `HAL_I2C_ErrorCallback` 总线 NACK / 总线错误） |

辅助转换函数：`static inline const char *fw_err_str(fw_err_t err)`，将枚举转为 `"OK"`、`"ERR_TIMEOUT"` 等字符串供日志打印。

---

### 3.2 `bsp_uart` 接口与模式说明（`bsp/bsp_uart.h`）

- **配置类型**：`bsp_uart_cfg_t`（`port`、`tx_mode`、`rx_mode`、`rx_buf`、`rx_buf_size`、`rx_cb`、`user_ctx`）
- **API 列表**：
  - `fw_err_t BSP_UART_Register(const bsp_uart_cfg_t *cfg, bsp_uart_t **out_inst)`：注册串口实例，返回句柄。
  - `fw_err_t BSP_UART_StartRx(bsp_uart_t *inst)`：按配置模式启动接收（`DMA+IDLE` 模式内部自动关闭 DMA 半传输中断 `DMA_IT_HT`，仅在帧空闲或缓冲区满时触发回调，并在 `HAL_UART_ErrorCallback` 自动重启接收防止串口假死）。
  - `fw_err_t BSP_UART_Send(bsp_uart_t *inst, const uint8_t *data, uint16_t len, uint32_t timeout_ms)`：发送数据；若为 DMA 模式，调用方需保证发送缓存在传输结束前有效。

### 3.3 `bsp_can` 接口与模式说明（`bsp/bsp_can.h`）

- **报文结构体**：`bsp_can_msg_t`（`uint32_t id; uint8_t len; uint8_t data[8];`）
- **配置类型**：`bsp_can_cfg_t`（`bus`、`tx_mode`、`tx_id`、`rx_id` [支持 `BSP_CAN_RX_ID_ANY`]、`rx_cb`、`tx_cb`、`user_ctx`）
- **API 列表**：
  - `fw_err_t BSP_CAN_Register(const bsp_can_cfg_t *cfg, bsp_can_t **out_inst)`：首次注册时自动配置全通滤波器（FilterBank 0 -> FIFO0）、调用 `HAL_CAN_Start` 并激活 RX0/TX 邮箱空中断，随后分配实例。
  - `fw_err_t BSP_CAN_Send(bsp_can_t *inst, const uint8_t *data, uint8_t len, uint32_t timeout_ms)`：发送标准数据帧（1~8 字节）。阻塞模式轮询邮箱空闲与发送完成；中断模式写完邮箱后立即返回并在完成后触发 `tx_cb`。

### 3.4 `bsp_i2c` 接口与模式说明（`bsp/bsp_i2c.h`）

- **配置类型**：`bsp_i2c_cfg_t`（`bus`、7 位 `dev_addr` [内部自动左移 1 位]、`mode`、`done_cb`、`user_ctx`）
- **API 列表**：
  - `fw_err_t BSP_I2C_Register(const bsp_i2c_cfg_t *cfg, bsp_i2c_t **out_inst)`：注册 I2C 从机实例。
  - `fw_err_t BSP_I2C_IsDeviceReady(bsp_i2c_t *inst, uint32_t timeout_ms)`：尝试 2 次探测器件是否在线应答。
  - `fw_err_t BSP_I2C_MemWrite(bsp_i2c_t *inst, uint8_t reg, const uint8_t *data, uint16_t len, uint32_t timeout_ms)`：写 8 位寄存器地址连续数据（按实例配置走阻塞或 DMA）。
  - `fw_err_t BSP_I2C_MemRead(bsp_i2c_t *inst, uint8_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms)`：读 8 位寄存器地址连续数据（按实例配置走阻塞或 DMA，完成/错误均回调 `done_cb(err, ctx)`）。

### 3.5 `bsp_tim` 接口与模式说明（`bsp/bsp_tim.h`）

- **配置类型**：`bsp_tim_cfg_t`（`id`、`mode` [`BSP_TIM_MODE_IT` / `BSP_TIM_MODE_PWM` / `BSP_TIM_MODE_OC_TOGGLE`]、`channel`、`cb`、`user_ctx`）
- **API 列表**：
  - `fw_err_t BSP_TIM_Register(const bsp_tim_cfg_t *cfg, bsp_tim_t **out_inst)`：注册定时器实例（IT 模式同定时器限注册 1 次；PWM 与 OC_TOGGLE 允许同定时器注册不同通道）。
  - `fw_err_t BSP_TIM_Start(bsp_tim_t *inst)` / `fw_err_t BSP_TIM_Stop(bsp_tim_t *inst)`：启停计数中断、PWM 输出或 OC_TOGGLE 通道中断（`OC_TOGGLE` 内部自动从当前 `CNT + oc_half_ticks` 预约首个翻转沿并清除残留标志，防误触发）。
  - `fw_err_t BSP_TIM_SetCompare(bsp_tim_t *inst, uint32_t ccr)` / `fw_err_t BSP_TIM_SetDuty(bsp_tim_t *inst, float duty_pct)`：PWM 模式下直接设 CCR 或按百分比（0~100%）设占空比。
  - `fw_err_t BSP_TIM_SetOcHalfTicks(bsp_tim_t *inst, uint16_t half_ticks)`：OC_TOGGLE 模式下在线设置半周期 tick 数（`TIM2` 为 1 MHz 时即微秒数，`half_ticks = 500000 / freq_hz`，下限 `10` 防中断风暴）。
  - `void BSP_TIM_PeriodElapsedDispatch(void *htim)`：供 `Core/Src/main.c` 的 `HAL_TIM_PeriodElapsedCallback` 转发调用，避免与 `TIM4` HAL 时基回调重定义冲突。
  - 内部重写 `HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)`：按通道推进 `CCR += oc_half_ticks`（`uint16_t` 自动回绕），每翻转 2 次（1 个完整脉冲）回调上层计步。

### 3.6 `bsp_gpio` 接口与引脚表（`bsp/bsp_gpio.h`）

- **枚举类型**：`bsp_gpio_id_t`（`BSP_GPIO_NONE = 0`、`BSP_GPIO_STEP0_DIR [PB12]`、`BSP_GPIO_STEP0_ENA [PB13]`、`BSP_GPIO_STEP1_DIR [PB14]`、`BSP_GPIO_STEP1_ENA [PB15]`、`BSP_GPIO_MAX`）。
- **API 列表**：
  - `fw_err_t BSP_GPIO_Write(bsp_gpio_id_t id, uint8_t level)`：写输出电平；传入 `BSP_GPIO_NONE` 直接返回 `FW_OK`（支持省略可选引脚）。
  - `fw_err_t BSP_GPIO_Toggle(bsp_gpio_id_t id)`：翻转输出电平。
  - `fw_err_t BSP_GPIO_Read(bsp_gpio_id_t id, uint8_t *out_level)`：读输入电平（预留给限位开关、急停按钮等）。
- 硬件映射集中维护在 `bsp/bsp_gpio.c` 的 `s_gpio_map[BSP_GPIO_MAX]` 常量表中，无注册锁死，天然支持多台电机共用一根总 `ENA` 引脚。

### 3.7 `bsp_log` 接口（`bsp/bsp_log.h`）

- `fw_err_t BSP_Log_Init(bsp_uart_t *uart_inst)`：绑定日志串口并创建 `osMutexNew` 互斥锁。
- `void BSP_Log_Print(bsp_log_lvl_t lvl, const char *tag, const char *fmt, ...)`：内部通过 `__get_IPSR() != 0U` 拦截中断上下文误调用（防止在 ISR 中拿互斥锁死机），线程安全格式化输出 `[tick][E/W/I][TAG] ...`。
- 快捷宏：`LOG_E(tag, ...)`、`LOG_W(tag, ...)`、`LOG_I(tag, ...)`（编译期受 `BSP_LOG_LEVEL` 控制）。

### 3.8 各外设传输模式对比与适用场景

| 外设 | 已实现模式 | 适用场景对比 |
| :--- | :--- | :--- |
| **UART** | **DMA + IDLE 中断接收**（`BSP_UART_RX_DMA_IDLE`） | 适合蓝牙/上位机不定长协议帧与多电机文本指令，CPU 零搬运开销，帧结束自动通知 |
| UART | **中断定长接收**（`BSP_UART_RX_IT`） | 适合固定字节数控制指令（如遥控器/固定头尾协议） |
| UART | **阻塞发送**（`BSP_UART_TX_BLOCKING`） / **DMA 发送**（`BSP_UART_TX_DMA`） | 阻塞适合开机日志与低频调试；DMA 适合高频波形上报，不阻塞控制任务 |
| **CAN** | **阻塞发送**（`BSP_CAN_TX_BLOCKING`） | 适合上电参数配置或确保立即送出的低频关键报文，超时返回 `FW_ERR_TIMEOUT` |
| CAN | **中断非阻塞发送**（`BSP_CAN_TX_IT`）+ **FIFO0 中断接收** | 适合云台/底盘 1 kHz 高频闭环控制与实时电机反馈接收，不阻塞任务 |
| **I2C** | **阻塞模式**（`BSP_I2C_MODE_BLOCKING`） | 适合上电探测器件在线、一次性配置 MPU6050 寄存器，逻辑简单可靠 |
| I2C | **DMA 模式**（`BSP_I2C_MODE_DMA`） | 适合运行期 50~200 Hz 周期性批量读取传感器 14 字节原始数据，释放 CPU |
| **TIM** | **定时中断**（`BSP_TIM_MODE_IT`） | 适合固定频率节拍、系统心跳与周期采样触发 |
| TIM | **PWM 输出**（`BSP_TIM_MODE_PWM`） | 适合舵机角度、直流电机与加工机主轴调速 |
| TIM | **输出比较翻转**（`BSP_TIM_MODE_OC_TOGGLE`） | 单定时器 4 通道独立调频与精准计步，适合多台不同转速/减速比步进电机并发运转 |

### 3.9 `modules/motor` 统一电机抽象层、通用步进驱动与单串口多电机协议

> **新手实操教程**：换电机怎么用公式算参数、逐字段代码注解、多电机扩展与串口联调剧本，请直接看 **[电机控制与换机指南](motor_control_guide.md)**。

- **`motor_if.h` 统一 API**（静态槽位上限 `MOTOR_MAX_NUM = 8U`）：
  - `Motor_Register(id, ops, drv_ctx)`：驱动自注册到统一编号槽位（禁止重复注册）。
  - `Motor_Enable(id, enable)` / `Motor_SetVel(id, rpm)` / `Motor_MoveRel(id, deg, rpm)` / `Motor_Stop(id)` / `Motor_GetState(id, &st)`：上层统一控制与状态查询接口。
  - `Motor_StopAll()`：一键全轴急停；`Motor_UpdateAll(dt_s)`：预留周期更新入口（给以后梯形加减速 / PID 闭环用）。
- **`motor_step_dir.h` 通用脉冲/方向驱动**（`MOTOR_STEP_DIR_MAX = 4U`）：
  - `Motor_StepDir_Register(motor_id, &cfg)`：按配置参数（定时器/通道、`dir_pin`/`ena_pin`、`dir_invert`、`ena_active_low`、`steps_per_rev`、`microstep`、`gear_ratio`、`tim_clk_hz`、`max_freq_hz`）创建实例并自动注册到 `motor_if`。
  - 启动脉冲前先写 `DIR`，`OC_TOGGLE` 首个翻转沿安排在 ≥ 10 µs 之后，天然满足 TB6600 的 5 µs 方向建立时间，无需死等延时。
#### 实测硬件接线与 TB6600 拨码清单

- **硬件型号**：`STM32F103C8T6` + 律为 `TB6600`（`9–42VDC`，当前 **12V** 供电）+ 达川智能 `DC4218HB4401`（42 开环步进，步距角 `1.8°` = 200 整步/圈，额定 `1.5A`，当前光轴 `1:1`）+ `CH340` USB 转 TTL。

| 连接段 | 起点引脚 | ──► | 终点引脚 | 接线要点 |
| :--- | :--- | :---: | :--- | :--- |
| **CH340 ↔ STM32**（串口） | `PA9` (`USART1_TX`)<br>`PA10` (`USART1_RX`)<br>`GND` | ──►<br>◄──<br>─── | `RXD`<br>`TXD`<br>`GND` | 3 根完整杜邦线直连（避免中继转接虚接）；ST-Link 供电时 CH340 `VCC` 悬空不接 |
| **STM32 ↔ TB6600**（Motor 0，共阴极） | `PA0` (`TIM2_CH1`)<br>`PB12` (`DIR`)<br>`PB13` (`ENA`)<br>`GND` | ──►<br>──►<br>──►<br>─── | `脉冲+`<br>`方向+`<br>`使能+`<br>`脉冲- / 方向- / 使能-` | 首测可将 `使能+ / 使能-` 悬空（TB6600 默认强制使能锁轴）；确认能转后再接 `PB13` 测 `e 0 0/1` |
| **STM32 ↔ TB6600**（Motor 1，预留） | `PA1` (`TIM2_CH2`)<br>`PB14` / `PB15`<br>`GND` | ──►<br>──►<br>─── | `脉冲+`<br>`方向+ / 使能+`<br>`脉冲- / 方向- / 使能-` | 代码已注册示例减速比 `5:1`（`id=1`），接线即可控 |
| **TB6600 ↔ 12V 电源** | `+12V` 正极 / 负极 | ──► | `电源 正极` / `电源 负极` | 光耦隔离，12V 负极**无需**与 STM32 共地；上电前务必核对极性 |
| **TB6600 ↔ 步进电机** | `A+` / `A-`、`B+` / `B-` | ──► | 黑 / 绿（A 相）、红 / 蓝（B 相） | 对应原装 6P 转 4 线线束；若用杜邦线直插 6P 白座，需先断电用“两两短接手拧测阻力法”确认同一组线圈（短接后拧轴出现明显一顿一顿阻力即为同组） |

| TB6600 拨码开关 | 拨码位置（以本体数字与 `ON` 方向为准） | 参数与说明 |
| :--- | :--- | :--- |
| **细分 `Sw1 / Sw2 / Sw3`** | **`OFF, ON, OFF`** | **`8` 细分**（`1600` 脉冲/圈，与 `m0_cfg.microstep = 8U` 一致；勿拨 `ON, ON, ON` 无效档 `NC`） |
| **电流 `Sw4 / Sw5 / Sw6`** | **`ON, OFF, ON`** | **`1.0A`**（峰值 `1.2A`，适合额定 `1.5A` 电机安全调试；严禁拨 `≥ 2.0A` 防烧线圈） |

- **安全红线**：`PA0~PA3` 为 3.3V 普通引脚（非 5V 容忍），务必采用共阴极接法；**严禁在 12V 通电状态下拔插电机 4 根粗线**；杜邦线较细时请将电流控制在 `0.5A~1.0A` 并尽快换用原装粗线束。

#### 串口通信与调试指令完整手册（`USART1`，`115200 8N1`）

- **串口与格式要求**：XCOM 选择 `115200 8N1`，**取消勾选“16进制发送”**；命令严格区分大小写（全小写），参数间使用**英文单空格**分隔；`commTask` 会自动去除末尾 `\r` / `\n` 并补 `\0`（勾选或不勾选“发送新行”均可）；单帧最大长度 `APP_RX_BUF_SIZE = 64` 字节。

| 指令格式 | 参数说明 | 示例 | 预期串口回显与行为 |
| :--- | :--- | :--- | :--- |
| `?` | 无参数 | `?` | `[I][CMD] m <id> <deg> <rpm> \| v <id> <rpm> \| e <id> <0\|1> \| s <id\|all> \| q <id>`（打印全部可用指令） |
| `m <id> <deg> <rpm>` | `id` 电机编号（整数）；`deg` 相对角度（正负定方向）；`rpm` 速度（需 `> 0`） | `m 0 90 20`<br>`m 0 -360 30` | `[I][MOTOR] move id=0 deg=90.0 rpm=20.0 -> OK`（启动 `OC_TOGGLE` 定步脉冲，到步数在中断内自动停机） |
| `v <id> <rpm>` | `id` 电机编号；`rpm` 目标转速（`>0` 正转，`<0` 反转，`0` 停止） | `v 0 40`<br>`v 0 -40`<br>`v 0 0` | `[I][MOTOR] vel id=0 rpm=40.0 -> OK`（连续转动；同向在线调速直接改半周期无顿挫） |
| `e <id> <0\|1>` | `id` 电机编号；`0` 脱机释放，`1` 使能锁轴（非 0 视为 1） | `e 0 0`<br>`e 0 1` | `[I][MOTOR] enable id=0 en=0 -> OK`（脱机前自动先停脉冲再撤使能，保证安全） |
| `s <id>` | `id` 电机编号 | `s 0` | `[I][MOTOR] stop id=0 -> OK`（停止该轴脉冲并清零剩余步数） |
| `s all` | 固定关键字 `all` | `s all` | `[I][MOTOR] stop all OK`（遍历全部已注册槽位一键急停） |
| `q <id>` | `id` 电机编号 | `q 0` | `[I][MOTOR] id=0 pos=90.0deg rpm=0.0 en=1 busy=0`（失败打印 `[E][MOTOR] query id=<id> -> <ERR>`） |
| `!<任意文本>` | 以英文 `!` 开头 | `!test` | `[E][COMM] frame check failed: ERR_CHECKSUM (len=...)`（模拟校验失败，验证统一错误码日志） |
| `<其他文本>` | 未匹配以上规则的非空文本 | `hello` | `[I][COMM] rx(5): hello \| free_stack=...B`（走默认回显并打印 `commTask` 剩余栈） |

- **当前已注册电机槽位**：
  - `id = 0`：达川 `DC4218HB4401` 光轴 `1:1`（`200 × 8 × 1.0 = 1600` 脉冲/圈，限频 `8000 Hz`，引脚 `PA0 / PB12 / PB13`）。
  - `id = 1`：预留示例 `5:1`（`200 × 8 × 5.0 = 8000` 脉冲/圈，限频 `8000 Hz`，引脚 `PA1 / PB14 / PB15`）。
  - `id = 2 ~ 7`：未注册（任意指令调用均返回 `ERR_NOT_READY`）。
- **常见返回码速查**：
  - `ERR_NOT_READY`：电机 `id` 未注册（如 `m 9 90 20`）或当前处于脱机状态（`e 0 0` 后发 `m`/`v`）。
  - `ERR_PARAM`：`m` 指令转速 `<= 0`、或目标频率换算低至 `< 1 Hz`。
  - `ERR_CHECKSUM`：收到 `!` 开头的测试帧，主动触发错误日志路径。
  - 若输入电机指令却打印 `rx(...): ...`：说明格式未匹配（常见为误用中文空格、大写字母或少传参数）。

---

## 4. FreeRTOS 任务划分与通信机制

`FreeRTOSConfig.h` 配有 `configTOTAL_HEAP_SIZE = 6144` Bytes（Heap_4）及 `configMAX_PRIORITIES = 56`。系统运行期任务规划如下：

| 任务名 | 优先级 | 栈大小 | 实测最小剩余栈（高水位） | 触发方式 / 周期 | 通信机制（IPC） | 设计理由 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`defaultTask`** | `osPriorityNormal` | `512 B` | 启动后 `osDelay(1)` 轮转 | 开机运行 `App_Init()` | — | 作为 CubeMX 标准引导入口，将所有业务初始化交接给 `application/` |
| **`commTask`** | `osPriorityNormal` | `1024 B` | **`384 B`**（峰值使用 ~640 B） | 事件驱动（阻塞等队列） | `osMessageQueue` (`s_rx_queue`, 4×68B) | 接收串口文本帧后执行 `sscanf` 多电机指令解析并分发给 `motor_if`；升至 1024B 为浮点解析留足栈余量 |
| **`monTask`** | `osPriorityBelowNormal` | `768 B` | **`392 B`**（峰值使用 ~376 B） | 定时触发（**2000 ms / 0.5 Hz**） | `osSemaphore` (`s_hb_sem`, 二值信号量) + `s_can_rx_queue` (4×16B) | 由 `TIM3` 10ms 中断分频 200 次释放信号量唤醒；优先级低于 `commTask`，保证监控与测试打印绝不抢占通信与电机指令响应 |
| **日志互斥锁** | — | — | — | 多任务并发打印时加锁 | `osMutex` (`s_log_mutex`, 超时 50 ms) | 防止 `commTask` 与 `monTask` 同时写 `s_log_buf` 导致串口字符交错乱序 |

```text
XCOM 串口指令 ("m 0 90 20")
   │  USART1 DMA+IDLE 中断（仅拷贝入队，零耗时）
   ▼
s_rx_queue ──► commTask (handle_motor_cmd) ──► motor_if (按 id 分发)
                                                   │
                                                   ▼
                                         motor_step_dir (算脉冲/频率、写 DIR)
                                                   │
                                                   ▼
                                         bsp_tim (TIM2 OC_TOGGLE) + bsp_gpio
                                         └─ 到剩余步数 0 时在中断内瞬间停脉冲
```

> **关键原则**：所有中断回调（`on_uart1_rx`、`on_tim3_period`、`on_pulse_done`、`on_can_rx`、`on_can_tx_done`、`on_i2c_done`）只做最小状态记录或投递队列/信号量，**耗时解析与串口打印全部下沉到任务上下文**。

---

## 5. 跨芯片最小移植指南（以 1 UART + 1 TIM 为例）

将本框架移植到其他型号 STM32（如 STM32F4 / G4 / F0 系列）跑通 1 路 UART 和 1 路 Timer 时，改动边界清晰：

1. **用 CubeMX 为新芯片生成底层工程**：
   - 使能目标串口（配好异步通信、全局中断及 TX/RX DMA）、目标定时器（开启定时中断）、FreeRTOS（`CMSIS_V2`）及独立 HAL 时基定时器；
   - 确保串口/DMA/TIM 的 NVIC 抢占优先级 `>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`。
2. **完全零修改直接复用的文件**：
   - `common/fw_err.h`
   - `modules/motor/motor_if.c/.h`、`modules/motor/motor_step_dir.c/.h`
   - `bsp/bsp_uart.h`、`bsp/bsp_tim.h`、`bsp/bsp_gpio.h`、`bsp/bsp_log.h`、`bsp/bsp_log.c`
   - 上层 `application/` 业务代码（按目标板保留所需外设即可）
3. **只需适配 3 处硬件绑定（无需重写逻辑）**：
   - 在 `bsp/bsp_uart.c` 中修改 `#include "usart.h"` 对应的外部句柄映射 `port_to_hal()`；
   - 在 `bsp/bsp_tim.c` 中修改 `id_to_hal()` 映射到新芯片的 `&htimx`；若迁步进功能，同步更新 `bsp/bsp_gpio.c` 的 `s_gpio_map[]`；
   - 在新工程 `Core/Src/main.c` 的 `HAL_TIM_PeriodElapsedCallback` 中加 1 行 `BSP_TIM_PeriodElapsedDispatch(htim);`，并在 `freertos.c` 加 1 行 `App_Init();`。

### STM32F407VET6 最小移植实测记录（已完成并真机验收）

| 项目 | 记录内容 |
| :--- | :--- |
| 目标 MCU 与时钟 | **`STM32F407VET6`**（8 MHz HSE → **168 MHz** 主频，APB1 定时器 **84 MHz**，FreeRTOS V10.3.1 Heap **8192 B**） |
| 零修改共享文件（13 个） | `common/fw_err.h`、`bsp/bsp_{uart,log,tim,gpio}.c/.h`、`modules/motor/{motor_if,motor_step_dir}.c/.h` |
| 移植新增 / 修改文件 | 新增 `ports/stm32f407vet6/application_f407/app_f407.c/.h`；仅在 `Core/Src/main.c`（`#include "bsp_tim.h"` + `BSP_TIM_PeriodElapsedDispatch(htim)`）与 `Core/Src/freertos.c`（`#include "app_f407.h"` + `App_Init()`）各加 **2 行** |
| 编译与资源占用 | **`0 Error(s), 0 Warning(s)`**；`Code=29692 B`、`RO-data=888 B`、`RW-data=184 B`、`ZI-data=13784 B`（Flash ≈ **30.0 KB / 512 KB**，静态 RAM ≈ **13.6 KB / 192 KB**） |
| 实测跑通项 | `[x]` `USART1` DMA+IDLE 收发、`?` 帮助、`!test -> ERR_CHECKSUM` 非静默错误返回<br>`[x]` `TIM3` 10 ms / 2 s 心跳长跑验证（`366000 ms`、`hb#183`、`tim3_ticks=36600` 零漂移，`comm_free=332B` / `mon_free=456B`）<br>`[x]` `TIM2 OC_TOGGLE` 步进电机全指令验收（`m 0 90 20`、`m 0 -360 30`、`v 0 40`、`s all`、`e 0 0`、`e 0 1` 全部实测通过） |


#### F103 → F407 关键硬件差异对照

| 差异点 | STM32F103C8T6 | STM32F407VET6 | 处理方式 |
| :--- | :--- | :--- | :--- |
| APB1 定时器时钟 | 72 MHz | **84 MHz** | `TIM2` 分频改 `84-1`（保持 1 MHz），`TIM3` 改 `8400-1, ARR=100-1`（保持 10 ms） |
| `USART1` DMA 控制器 | `DMA1_Channel4/5` | **`DMA2_Stream2/7`** | `bsp_uart.c` 通过 `huart->hdmarx` 自动解耦，**源码零修改** |
| `TIM2` 计数器位宽 | 16 位（`0~65535`） | **32 位** | CubeMX 必须手动将 `TIM2 ARR` 设为 **`65535`**，保证与 `bsp_tim.c` 的 `uint16_t` 自动回绕一致 |
| `FreeRTOSConfig.h` | FW_F1 V1.8.7 需手动补 3 个宏 | FW_F4 V10.3.1 已原生自带 | 直接生成即编过，无需补宏 |

![f407_test1](images\f407_test1.jpg)
![f407_test2](images\f407_test2.jpg)
![f407_test3](images\f407_test3.jpg)

---

## 6. 实测数据与验收结果

### 6.1 编译与资源占用实测

基于 Keil MDK-ARM（`Armcc V5.06 update 5`，`--c99`，勾选 `Use MicroLIB`）编译实测结果：
- **STM32F103C8T6（`framework.uvprojx`，含 UART/CAN/I2C/TIM/GPIO + `modules/motor/`）**：**`0 Error(s), 0 Warning(s)`**；`Code = 39108 B`、`RO-data = 816 B`、`RW-data = 220 B`、`ZI-data = 12332 B`（Flash ≈ **39.2 KB / 64 KB [61.3%]**，静态 RAM ≈ **12.3 KB / 20 KB [61.3%]**，FreeRTOS Heap 6144 B）。
- **STM32F407VET6（`ports/stm32f407vet6/MDK-ARM/stm32f407vet6.uvprojx`，最小移植）**：**`0 Error(s), 0 Warning(s)`**；`Code = 29692 B`、`RO-data = 888 B`、`RW-data = 184 B`、`ZI-data = 13784 B`（Flash ≈ **30.0 KB / 512 KB [5.9%]**，静态 RAM ≈ **13.6 KB / 192 KB [7.1%]**，FreeRTOS Heap 8192 B）。

### 6.2 真机串口实测项目汇总（XCOM `115200 8N1`）

| 测试项 | 验证方式与输入 | 实测日志与结果 | 结论 |
| :--- | :--- | :--- | :--- |
| **开机初始化 & 日志** | 按板子 `RESET` 复位 | `[0][I][APP] Framework started! ...`（后续版本 `[2]` ms）及 `ready: id=0(1:1) id=1(5:1)` | 通过 |
| **UART DMA+IDLE 不定长收发** | 上位机发送 `hello` | `[339562][I][COMM] rx(7): hello`（含 XCOM 勾选发送新行的 `\r\n`），带回任务剩余栈监控 | 通过 |
| **协议校验错误码路径** | 上位机发送 `!test` | `[359164][E][COMM] frame check failed: ERR_CHECKSUM (len=7)` | 通过（非静默失败） |
| **TIM3 100Hz 定时中断 + 信号量** | 每 200 次中断触发 `monTask` | 时间戳严格按 `1990 -> 3990 -> 5990 -> ... -> 33990` 递增，间隔精准 `2000 ms`，自定义计数器 `hello this is message#1/2/3/4` 连续递增 | 通过（零漂移） |
| **CAN1 1Mbps 回环双模式** | `0x101` 阻塞发送 4B (`AA seq 01 55`) + `0x102` 中断发送 4B (`BB seq 02 66`) | 队列均完整收到 `rx id=0x101` 与 `rx id=0x102` 数据，`tx_it_done` 随发包逐次递增 | 通过 |
| **I2C1 双模式无从机异常自检** | `PB6/PB7` 悬空探测 `0x68`（阻塞 `IsDeviceReady` + DMA 读 `0x75`） | 打印 `[25][W][I2C] probe 0x68 (blocking): ERR_BUSY` 与 `[49][W][I2C] dma read start: ERR_BUSY`，且未阻塞心跳与 CAN 任务 | 通过（明确报错不死机） |
| **步进电机定步/调速/急停/使能** | `m 0 90 20` -> `q 0`、`m 0 -360 30`、`v 0 40` -> `s all`、`e 0 0/1`、无效 ID | `[25242][I][MOTOR] move id=0 deg=90.0 rpm=20.0 -> OK`、`[38466][I][MOTOR] id=0 pos=90.0deg rpm=0.0 en=1 busy=0`；确认全部功能真机跑通（正反转、连续调速、急停、脱机锁轴与错误码返回） | 通过 |

**串口实测记录**

![串口实测](images/port_test1.png)

**硬件实测记录**：

- **实测1：纯脉冲驱动电机**
- **硬件型号**：`STM32F103C8T6` + 律为 `TB6600`（`9–42VDC`，当前 **12V** 供电）+ 达川智能 `DC4218HB4401`（42 开环步进，步距角 `1.8°` = 200 整步/圈，额定 `1.5A`，当前光轴 `1:1` ,`1.0A /12V`）+ `CH340` USB 转 TTL。

| 连接段 | 起点引脚 | ──► | 终点引脚 | 接线要点 |
| :--- | :--- | :---: | :--- | :--- |
| **CH340 ↔ STM32**（串口） | `PA9` (`USART1_TX`)<br>`PA10` (`USART1_RX`)<br>`GND` | ──►<br>◄──<br>─── | `RXD`<br>`TXD`<br>`GND` | 3 根完整杜邦线直连（避免中继转接虚接）；ST-Link 供电时 CH340 `VCC` 悬空不接 |
| **STM32 ↔ TB6600**（Motor 0，共阴极） | `PA0` (`TIM2_CH1`)<br>`PB12` (`DIR`)<br>`PB13` (`ENA`)<br>`GND` | ──►<br>──►<br>──►<br>─── | `脉冲+`<br>`方向+`<br>`使能+`<br>`脉冲- / 方向- / 使能-` | 首测可将 `使能+ / 使能-` 悬空（TB6600 默认强制使能锁轴）；确认能转后再接 `PB13` 测 `e 0 0/1` |
| **STM32 ↔ TB6600**（Motor 1，预留） | `PA1` (`TIM2_CH2`)<br>`PB14` / `PB15`<br>`GND` | ──►<br>──►<br>─── | `脉冲+`<br>`方向+ / 使能+`<br>`脉冲- / 方向- / 使能-` | 代码已注册示例减速比 `5:1`（`id=1`），接线即可控 |
| **TB6600 ↔ 12V 电源** | `+12V` 正极 / 负极 | ──► | `电源 正极` / `电源 负极` | 光耦隔离，12V 负极**无需**与 STM32 共地；上电前务必核对极性 |
| **TB6600 ↔ 步进电机** | `A+` / `A-`、`B+` / `B-` | ──► | 黑 / 绿（A 相）、红 / 蓝（B 相） | 对应原装 6P 转 4 线线束；若用杜邦线直插 6P 白座，需先断电用“两两短接手拧测阻力法”确认同一组线圈（短接后拧轴出现明显一顿一顿阻力即为同组） |

| TB6600 拨码开关 | 拨码位置（以本体数字与 `ON` 方向为准） | 参数与说明 |
| :--- | :--- | :--- |
| **细分 `Sw1 / Sw2 / Sw3`** | **`OFF, ON, OFF`** | **`8` 细分**（`1600` 脉冲/圈，与 `m0_cfg.microstep = 8U` 一致；勿拨 `ON, ON, ON` 无效档 `NC`） |
| **电流 `Sw4 / Sw5 / Sw6`** | **`ON, OFF, ON`** | **`1.0A`**（峰值 `1.2A`，适合额定 `1.5A` 电机安全调试；严禁拨 `≥ 2.0A` 防烧线圈） |

- **安全红线**：`PA0~PA3` 为 3.3V 普通引脚（非 5V 容忍），务必采用共阴极接法；**严禁在 12V 通电状态下拔插电机 4 根粗线**；杜邦线较细时请将电流控制在 `0.5A~1.0A` 并尽快换用原装粗线束。
- 定角度精准转动：发 `m 0 90 20` → 电机以 20 RPM 转 90° 自动停；再发 `q 0` 核对打印 `pos=90.0deg busy=0`。
- 反向整圈校验：发 `m 0 -360 30` → 反向精准转 1 整圈停回原位（胶带指针校验）。
- 连续调速 + 急停：发 `v 0 40`（连续正转）→ 发 `v 0 -40`（直接反转）→ 发 `s all`（瞬间急停）。
- 多电机与错误码验收：发 `m 1 90 30` 再发 `q 1`（验证预留 `5:1` 的 1 号槽位独立计步）；发 `m 9 90 20`（验证无效编号返回 `ERR_NOT_READY`，不静默失败）。

![电机实测1](images/motor_test1.png)
![电机实测2](images/motor_test2.png)
![电机实测3](images/motor_test3.png)
![电机实测4](images/motor_test4.png)
![电机实测5](images/motor_test5.png)
![电机实测6](images/motor_test6.png)
![电机实测7](images/motor_test7.jpg)
![电机实测8](images/motor_test8.jpg)
![电机实测9](images/motor_test9.jpg)
![电机实测10](images/motor_test10.jpg)
![电机实测11](images/motor_test11.jpg)

---

## 7. 问题与排查记录（Issue Log）

| 序号 | 现象 / 报错 | 根因定位 | 解决方法与收获 |
| :--- | :--- | :--- | :--- |
| 1 | CubeMX 生成 Keil 工程报错 `MDK-ARM V5.32project generation have a problem`（`FileNotFoundException: task1.uvprojx`） | 最初工程路径含中文目录，失败后残留的 `.mxproject` 和残缺 `MDK-ARM/` 导致后续改英文路径仍走旧工程更新流程报错 | 全程使用纯英文无空格路径，清理残留 `.mxproject` 与残缺目录，并在 CubeMX 将 `Min Version` 设为 `V5.27` 后成功生成 |
| 2 | `cmsis_os2.c` 编译报错：`#include CMSIS_device_header`、`INCLUDE_xTaskGetCurrentTaskHandle` 未定义及 `L6200E: Symbol SysTick_Handler multiply defined` | `STM32Cube FW_F1 V1.8.7` 生成的 `FreeRTOSConfig.h` 未定义 `CMSIS_device_header` 与 `INCLUDE_xTaskGetCurrentTaskHandle`，且同时与 `port.c` 重复定义了 `SysTick_Handler` | 在 `Core/Inc/FreeRTOSConfig.h` 的 `/* USER CODE BEGIN Defines */` 保护区内显式定义 `CMSIS_device_header "stm32f1xx.h"`、`INCLUDE_xTaskGetCurrentTaskHandle 1` 和 `USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 1`，CubeMX 重新生成不被覆盖 |
| 3 | Keil ARMCC V5 开启 `--c99`（无 GNU 扩展）下 `LOG_I("TAG", "msg")` 无可变参数时易报宏语法错误 | `##__VA_ARGS__` 属于 GCC/GNU 扩展，在 `<uGnu>0</uGnu>` 下需遵循纯 ISO C99 | 将 `bsp_log.h` 宏改为 `#define LOG_I(tag, ...) BSP_Log_Print(BSP_LOG_LVL_INFO, tag, __VA_ARGS__)` |
| 4 | 新增 `bsp_tim.c` 时直接写 `HAL_TIM_PeriodElapsedCallback` 会触发 `L6200E` 符号重定义 | 选择 `TIM4` 作为 HAL 时基时，CubeMX 已在 `Core/Src/main.c` 自动生成了 `HAL_TIM_PeriodElapsedCallback` | 在 `bsp_tim.h` 暴露 `void BSP_TIM_PeriodElapsedDispatch(void *htim)`，在 `main.c` 的 `USER CODE BEGIN Callback 1` 中仅加 1 行转发调用 |
| 5 | 初期串口打印任务剩余栈显示 `free_stack=0B` | 经核对 `Middlewares/.../cmsis_os2.c` 源码，`osThreadGetStackSpace(NULL)` 显式拦截空指针返回 `0U`（与原生 `uxTaskGetStackHighWaterMark(NULL)` 不同） | 传入 `osThreadGetId()` 或保存的任务句柄 `s_comm_tid` / `s_mon_tid`，成功测出真实剩余栈 `384B` / `392B` |
| 6 | 新增 `I2C1` 后无意间出现 `[12][E][APP] can register failed`，随后 CAN 发送全报 `ERR_PARAM` | `can.c` 默认把 `PA11 (CAN_RX)` 配为浮空输入 `GPIO_NOPULL`；未接 CAN 收发器时引脚静电漂低，`HAL_CAN_Start()` 10 ms 等待隐性高电平超时返回错误 | 将 CubeMX 中 `PA11` 改为内部上拉 **`Pull-up`**，重编译烧录后 CAN 每次上电 100% 稳定启动 |
| 7 | 配置 `TIM2` 与步进 `DIR/ENA` 后复查代码发现 `tim.c` 为 `TIM_OCMODE_TIMING`、`gpio.c` 初始化了 `PC13~15` | CubeMX 中 `TIM2` CH1~4 模式仍停留在 `Frozen`（引脚不会翻转），且芯片图将 `PB13~15` 误点为 `PC13~15`（后备供电域最大仅 3 mA，带不动光耦） | 回到 CubeMX 将 `TIM2` 4 通道均改为 `Toggle on match`，清除 `PC13~15` 并改为 `PB12~15` 输出，重新生成代码 |
| 8 | 接线调试中途 XCOM 变成 `R:0` 完全无日志 | CH340 与面包板之间拼接了中继公母转接杜邦线，出现松动虚接/线序接串 | 去掉中继转接改为 3 根杜邦线直连（`PA9->RXD`、`PA10->TXD`、`GND->GND`）并在 XCOM 重新关闭/打开串口后恢复 |
| 9 | 软件已正常发完 400 个脉冲（`pos=90.0deg`）但步进电机不转 | 4 根杜邦线直接按顺序插在电机 6P 白座上，与原装线束 `A+黑/A-绿/B+红/B-蓝` 的线圈针脚顺序不匹配（A/B 组绕组接串） | 断电拔线后用“两两短接手拧测阻力法”重新找出真正成对的 A/B 线圈接入 TB6600，随后全功能跑通 |

---

## 8. 后续演进与优化路线（Roadmap）

结合通用嵌入式优化原则、`HNUYueLuRM/basic_framework`（机器人电控）与 `grblHAL`（CNC / 加工机）的工程实践，`v1.0` 基线发布后按投入产出比分阶段推进以下优化：

| 阶段 | 优化项 | 预期收益与设计要点 |
| :--- | :--- | :--- |
| **P0（底层加固）** | ① `TIM2_IRQn` 提权至 `2`（高于 `MAX_SYSCALL=5`）<br>② 内存瘦身 + 栈溢出检测<br>③ 新增 `bsp_dwt`（基于 `DWT->CYCCNT`） | `on_pulse_done` 不调任何 RTOS API，提权后彻底消除临界区带来的步进脉冲抖动；`startup` 的 `Heap_Size` 缩至 `0x0`、`configTIMER_TASK_STACK_DEPTH` 减半可省 ~1 KB RAM，并开启 `configCHECK_FOR_STACK_OVERFLOW = 2`；`bsp_dwt` 在 M3/M4 原生提供不占定时器的微秒级 `dt` |
| **P1（工程可靠化）** | ④ 新增 `modules/daemon` 离线守护看门狗（静态池版）<br>⑤ 抽离 `board_cfg.h` 与 `app_cmd.c`<br>⑥ `bsp_log` 升级 DMA + RingBuffer 异步发送 | 通信或总线电机失联超时自动触发 `Motor_StopAll()` 防飞车/撞机；换机型仅改 `board_cfg.h`；日志打印由 ~5 ms 阻塞压至 `< 30 µs`，不卡控制环 |
| **P2（按需演进）** | ⑦ 新增 `modules/algorithm/`（梯形加减速挂接 `motor_ops_t.update` + PID）<br>⑧ 接入 CAN / RS485 总线电机插件<br>⑨ PC 端 `mock_bsp.c` 单元测试<br>⑩ ≥3 子系统时引入静态无 `malloc` 版 `message_center` 与 CMake + GCC 并行构建 | 加工机高速防失步、机器人闭环控制、利用零 HAL 特性在电脑秒级回归测试运动换算与边界错误码 |

### 明确不做与避坑项

- **不做 Tickless Idle 低功耗休眠**：本框架定位为机器人与加工机，功耗大头在电机与驱动器，引入休眠会打断脉冲与实时通信响应。
- **不盲改 CMSIS_V2 关键宏**：当前使用 `CMSIS_RTOS_V2`（`osPriorityNormal = 24`，且 `cmsis_os2.c` 强引用 `xTimerCreate`），**不能**直接把 `configMAX_PRIORITIES` 改成 `8`，也**不能**直接关 `configUSE_TIMERS = 0`。
