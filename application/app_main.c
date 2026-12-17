#include "app_main.h"
#include "bsp_uart.h"
#include "bsp_log.h"
#include "bsp_tim.h"
#include "bsp_can.h"
#include "bsp_i2c.h"
#include "cmsis_os2.h"
#include <string.h>

#define APP_RX_BUF_SIZE 64U  /* 把代码里所有 APP_RX_BUF_SIZE 原样替换成 64U , 末尾的 U 表示无符号整数*/

/*把“长度 len（2 字节无符号整数 uint16_t）”和“64 字节数组 data[64]（每格 1 字节 uint8_t）”打包成一种新类型，命名 app_rx_frame_t */
/*（后面直接用 app_rx_frame_t frame; 就能声明变量，不用每次写 struct ...）。*/
typedef struct {
    uint16_t len;
    uint8_t  data[APP_RX_BUF_SIZE];
} app_rx_frame_t;

static uint8_t           s_uart1_rx_buf[APP_RX_BUF_SIZE];
static bsp_uart_t         *s_uart1                  = NULL;     /*初始化为 NULL（0 地址）*/
static bsp_tim_t          *s_tim3                   = NULL;          
static osMessageQueueId_t  s_rx_queue               = NULL;     /*消息队列 ID*/
static osSemaphoreId_t     s_hb_sem                 = NULL;     /*信号量 ID*/
static osThreadId_t        s_comm_tid               = NULL;     /*任务（线程）ID*/
static osThreadId_t        s_mon_tid                = NULL;
static volatile uint32_t   s_tim3_ticks             = 0U;       /*禁止编译器优化*/
static bsp_can_t          *s_can_blk                = NULL;
static bsp_can_t          *s_can_it                 = NULL;
static osMessageQueueId_t  s_can_rx_queue           = NULL;
static volatile uint32_t   s_can_tx_it_cnt          = 0U;
static uint8_t             s_can_seq                = 0U;
static bsp_i2c_t          *s_i2c_blk                = NULL;
static bsp_i2c_t          *s_i2c_dma                = NULL;
static uint8_t             s_i2c_who_am_i           = 0U;
static volatile fw_err_t   s_i2c_dma_res            = FW_ERR_NOT_READY;

/* UART DMA+IDLE 接收回调（中断上下文）：仅打包丢进队列，绝不做耗时处理,UART DMA+IDLE 中断回调：只把帧送进队列 */
static void on_uart1_rx(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    /*如果队列还没建好或者收到 0 字节，直接退出*/
    if (s_rx_queue == NULL || len == 0U) {
        return;
    }
    app_rx_frame_t frame;
    /*若数据长度超过64，则强制改为64*/
    frame.len = (len > APP_RX_BUF_SIZE) ? APP_RX_BUF_SIZE : len;
    memcpy(frame.data, data, frame.len);
    /* CMSIS_V2 中 timeout=0 支持在 ISR 内安全调用 */
    (void)osMessageQueuePut(s_rx_queue, &frame, 0U, 0U);        /*发到FreeRTOS消息队列：osMessageQueuePut（队列ID, 要放进去的数据地址, 消息优先级, 超时时间）*/
}

/* TIM3 10ms 中断回调：每 200 次（2秒）释放一次信号量唤醒监控任务 （time3周期:10）*/
static void on_tim3_period(void *ctx)
{
    (void)ctx;
    s_tim3_ticks++;     /*计时+10ms*/
    if ((s_tim3_ticks % 200U) == 0U && s_hb_sem != NULL) {
        (void)osSemaphoreRelease(s_hb_sem);
    }
}

/* CAN 接收中断回调：把收到的 CAN 报文塞进队列，绝不在中断里打印 */
static void on_can_rx(const bsp_can_msg_t *msg, void *ctx)
{
    (void)ctx;
    if (s_can_rx_queue != NULL && msg != NULL) {
        (void)osMessageQueuePut(s_can_rx_queue, msg, 0U, 0U);
    }
}

/* CAN 中断发送完成回调：累加计数，证明 TX 完成中断真的触发了 */
static void on_can_tx_done(void *ctx)
{
    (void)ctx;
    s_can_tx_it_cnt++;
}

/* I2C DMA 完成或总线出错回调：只记下结果码，不在中断里打印 */
static void on_i2c_done(fw_err_t err, void *ctx)
{
    (void)ctx;
    s_i2c_dma_res = err;
}

/* 通信任务：平时阻塞等队列不占 CPU，收到帧立刻醒来处理 */
static void comm_task_entry(void *arg)
{
    (void)arg;
    app_rx_frame_t frame;
    LOG_I("APP", "Framework started! Send any text (start with '!' to test err)");

    for (;;) {
        if (osMessageQueueGet(s_rx_queue, &frame, NULL, osWaitForever) == osOK) {       /*osMessageQueueGet(队列ID, 接收存放地址, 优先级输出指针, 超时时间)*/
            if (frame.data[0] == '!') {
                /* 模拟数据校验失败路径，验证统一错误码日志 */
                fw_err_t err = FW_ERR_CHECKSUM;
                LOG_E("COMM", "frame check failed: %s (len=%u)", fw_err_str(err), frame.len);
            } else {
                LOG_I("COMM", "rx(%u): %.*s | free_stack=%luB",
                      frame.len,
                      (int)frame.len,
                      (const char *)frame.data,
                      (unsigned long)osThreadGetStackSpace(osThreadGetId()));
            }
        }
    }
}

/* 监控任务（低优先级）：由 TIM3 信号量每 2 秒唤醒一次，打印节拍和真实剩余栈 */
static void monitor_task_entry(void *arg)
{
    (void)arg;
    uint32_t cnt = 0U;

    for (;;) {
        if (osSemaphoreAcquire(s_hb_sem, osWaitForever) == osOK) {
            cnt++;
            LOG_I("MON", "tim3_ticks=%lu | comm_free=%luB | mon_free=%luB",
                (unsigned long)s_tim3_ticks,
                (unsigned long)osThreadGetStackSpace(s_comm_tid),
                (unsigned long)osThreadGetStackSpace(s_mon_tid));
            LOG_I("MON","hello this is message#%lu",
                (unsigned long)cnt);                           

            /* 每 2 秒用两种模式各发 1 帧 CAN（Loopback 模式下会立刻回环自收） */
            s_can_seq++;
            uint8_t tx_blk[4] = { 0xAAU, s_can_seq, 0x01U, 0x55U };
            uint8_t tx_it[4]  = { 0xBBU, s_can_seq, 0x02U, 0x66U };

            fw_err_t e1 = BSP_CAN_Send(s_can_blk, tx_blk, 4U, 20U);
            fw_err_t e2 = BSP_CAN_Send(s_can_it,  tx_it,  4U, 0U);
            if (e1 != FW_OK || e2 != FW_OK) {
                LOG_E("CAN", "tx err: blk=%s it=%s", fw_err_str(e1), fw_err_str(e2));
            }

            /* 把队列里刚回环收到的帧全部取出来打印（最多等 10ms） */
            bsp_can_msg_t rx;
            while (osMessageQueueGet(s_can_rx_queue, &rx, NULL, 10U) == osOK) {
                LOG_I("CAN", "rx id=0x%03lX len=%u data=%02X %02X %02X %02X | tx_it_done=%lu",
                      (unsigned long)rx.id, rx.len,
                      rx.data[0], rx.data[1], rx.data[2], rx.data[3],
                      (unsigned long)s_can_tx_it_cnt);
            }
        }
    }
}

void App_Init(void)
{
    /* 1. 注册串口与日志 */
    bsp_uart_cfg_t uart_cfg = {
        .port        = BSP_UART_1,
        .tx_mode     = BSP_UART_TX_BLOCKING,
        .rx_mode     = BSP_UART_RX_DMA_IDLE,
        .rx_buf      = s_uart1_rx_buf,
        .rx_buf_size = sizeof(s_uart1_rx_buf),
        .rx_cb       = on_uart1_rx,
        .user_ctx    = NULL
    };
    if (BSP_UART_Register(&uart_cfg, &s_uart1) != FW_OK || BSP_Log_Init(s_uart1) != FW_OK) {
        return;
    }


    /* 2. 先创建 IPC（队列 + 二值信号量），再启任务和中断 */
    /*创建消息队列*/
    s_rx_queue     = osMessageQueueNew(4U, sizeof(app_rx_frame_t), NULL);
    s_hb_sem       = osSemaphoreNew(1U, 0U, NULL);
    s_can_rx_queue = osMessageQueueNew(4U, sizeof(bsp_can_msg_t), NULL);
    /*若创建队列失败则报错*/
    if (s_rx_queue == NULL || s_hb_sem == NULL || s_can_rx_queue == NULL) {
        LOG_E("APP", "ipc create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }
    const osThreadAttr_t comm_attr = {
        .name = "commTask", .stack_size = 768U, .priority = osPriorityNormal
    };
    const osThreadAttr_t mon_attr = {
        .name = "monTask", .stack_size = 768U, .priority = osPriorityBelowNormal
    };
    /*创建任务*/
    s_comm_tid = osThreadNew(comm_task_entry, NULL, &comm_attr);
    s_mon_tid  = osThreadNew(monitor_task_entry, NULL, &mon_attr);
    /*若创建失败则报错*/
    if (s_comm_tid == NULL || s_mon_tid == NULL) {
        LOG_E("APP", "task create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }


    /* 3. 最后再启动串口接收和 TIM3 定时中断 */
    /*正式开启串口 1 的 DMA+IDLE 接收，如果启动失败打印错误码*/
    fw_err_t err = BSP_UART_StartRx(s_uart1);
    if (err != FW_OK) {
        LOG_E("APP", "uart start rx failed: %s", fw_err_str(err));
    }

    /*填一份 TIM3 的配置单：用 TIM3、选定时中断模式、到期调用 on_tim3_period*/
    bsp_tim_cfg_t tim_cfg = {
        .id = BSP_TIM_3, .mode = BSP_TIM_MODE_IT, .cb = on_tim3_period, .user_ctx = NULL
    };
    /*向 BSP 层注册 TIM3，成功的话把生成的句柄填进 s_tim3*/
    err = BSP_TIM_Register(&tim_cfg, &s_tim3);
    /* 只有上一步注册成功（err == FW_OK），才真正启动 TIM3 计数和中断*/
    if (err == FW_OK) {
        err = BSP_TIM_Start(s_tim3);
    }
    /*不管是第 3 步注册失败，还是第 4 步启动失败，都在这里统一报红字日志*/
    if (err != FW_OK) {
        LOG_E("APP", "tim3 init failed: %s", fw_err_str(err));
    }
        bsp_can_cfg_t can_blk_cfg = {
        .bus = BSP_CAN_1, .tx_mode = BSP_CAN_TX_BLOCKING,
        .tx_id = 0x101U, .rx_id = 0x101U,
        .rx_cb = on_can_rx, .tx_cb = NULL, .user_ctx = NULL
    };
    
    /*先建队列，最后注册开外设*/
    bsp_can_cfg_t can_it_cfg = {
        .bus = BSP_CAN_1, .tx_mode = BSP_CAN_TX_IT,
        .tx_id = 0x102U, .rx_id = 0x102U,
        .rx_cb = on_can_rx, .tx_cb = on_can_tx_done, .user_ctx = NULL
    };
    if (BSP_CAN_Register(&can_blk_cfg, &s_can_blk) != FW_OK ||
        BSP_CAN_Register(&can_it_cfg,  &s_can_it)  != FW_OK) {
        LOG_E("APP", "can register failed");
    }

    /* 4. I2C 双模式自检（按 MPU6050 地址 0x68、WHO_AM_I 寄存器 0x75 探测） */
    bsp_i2c_cfg_t i2c_blk_cfg = {
        .bus = BSP_I2C_1, .dev_addr = 0x68U, .mode = BSP_I2C_MODE_BLOCKING,
        .done_cb = NULL, .user_ctx = NULL
    };
    bsp_i2c_cfg_t i2c_dma_cfg = {
        .bus = BSP_I2C_1, .dev_addr = 0x68U, .mode = BSP_I2C_MODE_DMA,
        .done_cb = on_i2c_done, .user_ctx = NULL
    };
    if (BSP_I2C_Register(&i2c_blk_cfg, &s_i2c_blk) == FW_OK &&
        BSP_I2C_Register(&i2c_dma_cfg, &s_i2c_dma) == FW_OK) {
        fw_err_t probe_err = BSP_I2C_IsDeviceReady(s_i2c_blk, 20U);
        LOG_W("I2C", "probe 0x68 (blocking): %s", fw_err_str(probe_err));

        fw_err_t dma_err = BSP_I2C_MemRead(s_i2c_dma, 0x75U, &s_i2c_who_am_i, 1U, 0U);
        if (dma_err != FW_OK) {
            LOG_W("I2C", "dma read start: %s", fw_err_str(dma_err));
        } else {
            osDelay(20U);
            LOG_W("I2C", "dma read done: %s (who=0x%02X)",
                  fw_err_str(s_i2c_dma_res), s_i2c_who_am_i);
        }
    } else {
        LOG_E("APP", "i2c register failed");
    }    
}
