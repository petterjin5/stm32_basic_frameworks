#include "bsp_uart.h"
#include "usart.h"

#define BSP_UART_MAX_INSTANCES 3U

struct bsp_uart_s {
    UART_HandleTypeDef *huart;
    bsp_uart_tx_mode_t  tx_mode;
    bsp_uart_rx_mode_t  rx_mode;
    uint8_t            *rx_buf;
    uint16_t            rx_buf_size;
    bsp_uart_rx_cb_t    rx_cb;
    void               *user_ctx;
    uint8_t             in_use;
};

static struct bsp_uart_s s_uart_pool[BSP_UART_MAX_INSTANCES];

static fw_err_t hal_status_to_fw(HAL_StatusTypeDef st)
{
    switch (st) {
        case HAL_OK:      return FW_OK;
        case HAL_BUSY:    return FW_ERR_BUSY;
        case HAL_TIMEOUT: return FW_ERR_TIMEOUT;
        default:          return FW_ERR_HAL;
    }
}

/* 跨芯片移植时只需维护此端口映射表 */
static UART_HandleTypeDef *port_to_hal(bsp_uart_port_t port)
{
    switch (port) {
        case BSP_UART_1: return &huart1;
        default:         return NULL;
    }
}

static struct bsp_uart_s *find_by_hal(UART_HandleTypeDef *huart)
{
    for (uint32_t i = 0; i < BSP_UART_MAX_INSTANCES; ++i) {
        if (s_uart_pool[i].in_use && s_uart_pool[i].huart == huart) {
            return &s_uart_pool[i];
        }
    }
    return NULL;
}

fw_err_t BSP_UART_Register(const bsp_uart_cfg_t *cfg, bsp_uart_t **out_inst)
{
    if (cfg == NULL || out_inst == NULL) {
        return FW_ERR_PARAM;
    }
    UART_HandleTypeDef *huart = port_to_hal(cfg->port);
    if (huart == NULL) {
        return FW_ERR_NOT_READY;
    }
    if (find_by_hal(huart) != NULL) {
        return FW_ERR_BUSY;
    }
    if (cfg->rx_cb != NULL && (cfg->rx_buf == NULL || cfg->rx_buf_size == 0U)) {
        return FW_ERR_PARAM;
    }

    for (uint32_t i = 0; i < BSP_UART_MAX_INSTANCES; ++i) {
        if (!s_uart_pool[i].in_use) {
            struct bsp_uart_s *inst = &s_uart_pool[i];
            inst->huart       = huart;
            inst->tx_mode     = cfg->tx_mode;
            inst->rx_mode     = cfg->rx_mode;
            inst->rx_buf      = cfg->rx_buf;
            inst->rx_buf_size = cfg->rx_buf_size;
            inst->rx_cb       = cfg->rx_cb;
            inst->user_ctx    = cfg->user_ctx;
            inst->in_use      = 1U;
            *out_inst         = inst;
            return FW_OK;
        }
    }
    return FW_ERR_NO_MEM;
}

fw_err_t BSP_UART_StartRx(bsp_uart_t *inst)
{
    if (inst == NULL || !inst->in_use || inst->rx_buf == NULL || inst->rx_buf_size == 0U) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->rx_mode == BSP_UART_RX_DMA_IDLE) {
        st = HAL_UARTEx_ReceiveToIdle_DMA(inst->huart, inst->rx_buf, inst->rx_buf_size);
        if (st == HAL_OK && inst->huart->hdmarx != NULL) {
            /* 关闭 DMA 半传输中断，仅在空闲或收满时回调 */
            __HAL_DMA_DISABLE_IT(inst->huart->hdmarx, DMA_IT_HT);
        }
    } else {
        st = HAL_UART_Receive_IT(inst->huart, inst->rx_buf, inst->rx_buf_size);
    }
    return hal_status_to_fw(st);
}

fw_err_t BSP_UART_Send(bsp_uart_t *inst, const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (inst == NULL || !inst->in_use || data == NULL || len == 0U) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->tx_mode == BSP_UART_TX_DMA) {
        st = HAL_UART_Transmit_DMA(inst->huart, (uint8_t *)data, len);
    } else {
        st = HAL_UART_Transmit(inst->huart, (uint8_t *)data, len, timeout_ms);
    }
    return hal_status_to_fw(st);
}

/* ---------- HAL 弱回调集中分发（屏蔽给 BSP 内部） ---------- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    struct bsp_uart_s *inst = find_by_hal(huart);
    if (inst == NULL || inst->rx_mode != BSP_UART_RX_DMA_IDLE) {
        return;
    }
    if (inst->rx_cb != NULL && Size > 0U) {
        inst->rx_cb(inst->rx_buf, Size, inst->user_ctx);
    }
    (void)BSP_UART_StartRx(inst);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    struct bsp_uart_s *inst = find_by_hal(huart);
    if (inst == NULL || inst->rx_mode != BSP_UART_RX_IT) {
        return;
    }
    if (inst->rx_cb != NULL) {
        inst->rx_cb(inst->rx_buf, inst->rx_buf_size, inst->user_ctx);
    }
    (void)BSP_UART_StartRx(inst);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    struct bsp_uart_s *inst = find_by_hal(huart);
    if (inst != NULL && inst->rx_buf != NULL) {
        /* 发生溢出/帧错误后重启接收，防止串口静默死亡 */
        (void)BSP_UART_StartRx(inst);
    }
}
