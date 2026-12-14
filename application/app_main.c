#include "app_main.h"
#include "bsp_uart.h"
#include "bsp_log.h"
#include "cmsis_os2.h"
#include <string.h>

#define APP_RX_BUF_SIZE 64U

typedef struct {
    uint16_t len;
    uint8_t  data[APP_RX_BUF_SIZE];
} app_rx_frame_t;

static uint8_t           s_uart1_rx_buf[APP_RX_BUF_SIZE];
static bsp_uart_t       *s_uart1    = NULL;
static osMessageQueueId_t s_rx_queue = NULL;

/* UART DMA+IDLE 接收回调（中断上下文）：仅打包丢进队列，绝不做耗时处理 */
static void on_uart1_rx(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    if (s_rx_queue == NULL || len == 0U) {
        return;
    }
    app_rx_frame_t frame;
    frame.len = (len > APP_RX_BUF_SIZE) ? APP_RX_BUF_SIZE : len;
    memcpy(frame.data, data, frame.len);
    /* CMSIS_V2 中 timeout=0 支持在 ISR 内安全调用 */
    (void)osMessageQueuePut(s_rx_queue, &frame, 0U, 0U);
}

/* 通信任务：平时阻塞等队列不占 CPU，收到帧立刻醒来处理 */
static void comm_task_entry(void *arg)
{
    (void)arg;
    app_rx_frame_t frame;
    LOG_I("APP", "Framework started! Send any text (start with '!' to test err)");

    for (;;) {
        if (osMessageQueueGet(s_rx_queue, &frame, NULL, osWaitForever) == osOK) {
            if (frame.data[0] == '!') {
                /* 模拟数据校验失败路径，验证统一错误码日志 */
                fw_err_t err = FW_ERR_CHECKSUM;
                LOG_E("COMM", "frame check failed: %s (len=%u)", fw_err_str(err), frame.len);
            } else {
                LOG_I("COMM", "rx(%u): %.*s | free_stack=%luB",
                      frame.len,
                      (int)frame.len,
                      (const char *)frame.data,
                      (unsigned long)osThreadGetStackSpace(NULL));
            }
        }
    }
}

void App_Init(void)
{
    bsp_uart_cfg_t cfg = {
        .port        = BSP_UART_1,
        .tx_mode     = BSP_UART_TX_BLOCKING,
        .rx_mode     = BSP_UART_RX_DMA_IDLE,
        .rx_buf      = s_uart1_rx_buf,
        .rx_buf_size = sizeof(s_uart1_rx_buf),
        .rx_cb       = on_uart1_rx,
        .user_ctx    = NULL
    };

    fw_err_t err = BSP_UART_Register(&cfg, &s_uart1);
    if (err != FW_OK) {
        return;
    }
    if (BSP_Log_Init(s_uart1) != FW_OK) {
        return;
    }

    /* 先建队列，再开串口接收，防止中断早于队列初始化 */
    s_rx_queue = osMessageQueueNew(4U, sizeof(app_rx_frame_t), NULL);
    if (s_rx_queue == NULL) {
        LOG_E("APP", "queue create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }

    const osThreadAttr_t comm_attr = {
        .name       = "commTask",
        .stack_size = 768U,          /* CMSIS_V2 单位是字节：768B */
        .priority   = osPriorityNormal
    };
    if (osThreadNew(comm_task_entry, NULL, &comm_attr) == NULL) {
        LOG_E("APP", "commTask create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }

    err = BSP_UART_StartRx(s_uart1);
    if (err != FW_OK) {
        LOG_E("APP", "uart start rx failed: %s", fw_err_str(err));
    }
}
