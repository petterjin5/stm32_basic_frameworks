#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 收到任意 CAN ID 都触发回调的通配符 */
#define BSP_CAN_RX_ID_ANY 0xFFFFFFFFU

typedef enum {
    BSP_CAN_1 = 0,
    BSP_CAN_2
} bsp_can_bus_t;

/* CAN 没有 DMA，因此封装“阻塞发送”和“中断非阻塞发送”两种模式 */
typedef enum {
    BSP_CAN_TX_BLOCKING = 0,   /* 阻塞发：等到硬件发完才返回，适合初始化配置命令 */
    BSP_CAN_TX_IT              /* 中断发：丢进邮箱立刻返回，适合 1kHz 高频控制，不卡任务 */
} bsp_can_tx_mode_t;

/* 一帧标准 CAN 报文（11位 ID + 最多 8 字节数据） */
typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  data[8];
} bsp_can_msg_t;

typedef struct bsp_can_s bsp_can_t;

typedef void (*bsp_can_rx_cb_t)(const bsp_can_msg_t *msg, void *ctx);
typedef void (*bsp_can_tx_cb_t)(void *ctx);

typedef struct {
    bsp_can_bus_t     bus;
    bsp_can_tx_mode_t tx_mode;
    uint32_t          tx_id;      /* 本实例发送时用的标准 CAN ID（如 0x200） */
    uint32_t          rx_id;      /* 想监听的 CAN ID（填 BSP_CAN_RX_ID_ANY 收全部） */
    bsp_can_rx_cb_t   rx_cb;      /* 收到匹配帧的中断回调（可为 NULL） */
    bsp_can_tx_cb_t   tx_cb;      /* IT 模式下发完一帧的中断回调（可为 NULL） */
    void             *user_ctx;
} bsp_can_cfg_t;

fw_err_t BSP_CAN_Register(const bsp_can_cfg_t *cfg, bsp_can_t **out_inst);
fw_err_t BSP_CAN_Send(bsp_can_t *inst, const uint8_t *data, uint8_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
