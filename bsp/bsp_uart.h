#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include <stddef.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_UART_1 = 0,
    BSP_UART_2,
    BSP_UART_3
} bsp_uart_port_t;

typedef enum {
    BSP_UART_TX_BLOCKING = 0,   /* 阻塞发送：适合初始化阶段或简单调试 */
    BSP_UART_TX_DMA             /* DMA发送：适合高频波形/遥测，不阻塞任务 */
} bsp_uart_tx_mode_t;

typedef enum {
    BSP_UART_RX_IT = 0,         /* 中断定长接收：适合固定字节指令 */
    BSP_UART_RX_DMA_IDLE        /* DMA+空闲中断：适合蓝牙/上位机不定长协议帧 */
} bsp_uart_rx_mode_t;

typedef struct bsp_uart_s bsp_uart_t;

/**
 * @brief 接收完成回调函数类型（在中断上下文中调用，禁止阻塞操作）
 */
typedef void (*bsp_uart_rx_cb_t)(const uint8_t *data, uint16_t len, void *ctx);

typedef struct {
    bsp_uart_port_t    port;
    bsp_uart_tx_mode_t tx_mode;
    bsp_uart_rx_mode_t rx_mode;
    uint8_t           *rx_buf;      /* 由调用方提供接收缓冲区，避免动态malloc */
    uint16_t           rx_buf_size;
    bsp_uart_rx_cb_t   rx_cb;       /* 可为 NULL（仅发送场景） */
    void              *user_ctx;    /* 透传给回调的上下文指针 */
} bsp_uart_cfg_t;

fw_err_t BSP_UART_Register(const bsp_uart_cfg_t *cfg, bsp_uart_t **out_inst);
fw_err_t BSP_UART_StartRx(bsp_uart_t *inst);
fw_err_t BSP_UART_Send(bsp_uart_t *inst, const uint8_t *data, uint16_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
