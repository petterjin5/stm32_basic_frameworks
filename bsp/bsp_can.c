#include "bsp_can.h"
#include "can.h"
#include <string.h>

#define BSP_CAN_MAX_INSTANCES 8U

struct bsp_can_s {
    CAN_HandleTypeDef *hcan;
    bsp_can_tx_mode_t  tx_mode;
    uint32_t           tx_id;
    uint32_t           rx_id;
    bsp_can_rx_cb_t    rx_cb;
    bsp_can_tx_cb_t    tx_cb;
    void              *user_ctx;
    uint8_t            in_use;
};

static struct bsp_can_s  s_can_pool[BSP_CAN_MAX_INSTANCES];
static struct bsp_can_s *s_tx_owner[3];   /* 记录 3 个硬件发送邮箱分别是谁发出的 */
static uint8_t           s_can1_started = 0U;

static fw_err_t hal_status_to_fw(HAL_StatusTypeDef st)
{
    switch (st) {
        case HAL_OK:      return FW_OK;
        case HAL_BUSY:    return FW_ERR_BUSY;
        case HAL_TIMEOUT: return FW_ERR_TIMEOUT;
        default:          return FW_ERR_HAL;
    }
}

/* F103C8T6 只有 1 路 CAN，CubeMX 在 can.h 里默认生成句柄名叫 hcan */
static CAN_HandleTypeDef *bus_to_hal(bsp_can_bus_t bus)
{
    switch (bus) {
        case BSP_CAN_1: return &hcan;
        default:        return NULL;
    }
}

static uint8_t mailbox_to_idx(uint32_t mb)
{
    if (mb == CAN_TX_MAILBOX0) return 0U;
    if (mb == CAN_TX_MAILBOX1) return 1U;
    return 2U;
}


/* CubeMX 的 MX_CAN_Init 不会配滤波器、不会 Start、也不会开中断通知，必须这里补齐 */
static fw_err_t can_bus_start_once(CAN_HandleTypeDef *h)
{
    if (s_can1_started) {
        return FW_OK;
    }

    /* 1. 配 0 号滤波器为“全通模式”：接收所有 CAN ID 到 FIFO0（不配会一帧都收不到！） */
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank           = 0U;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000U;
    filter.FilterIdLow          = 0x0000U;
    filter.FilterMaskIdHigh     = 0x0000U;
    filter.FilterMaskIdLow      = 0x0000U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(h, &filter) != HAL_OK) {
        return FW_ERR_INIT;
    }
    /* 2. 启动 CAN 外设（脱离初始化模式，进入正常工作/回环模式） */
    if (HAL_CAN_Start(h) != HAL_OK) {
        return FW_ERR_INIT;
    }
    /* 3. 开启“FIFO0 收到报文中断”和“发送邮箱空中断” */
    if (HAL_CAN_ActivateNotification(h, CAN_IT_RX_FIFO0_MSG_PENDING |
                                        CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK) {
        return FW_ERR_INIT;
    }

    s_can1_started = 1U;
    return FW_OK;
}


fw_err_t BSP_CAN_Register(const bsp_can_cfg_t *cfg, bsp_can_t **out_inst)
{
    if (cfg == NULL || out_inst == NULL) {
        return FW_ERR_PARAM;
    }
    CAN_HandleTypeDef *h = bus_to_hal(cfg->bus);
    if (h == NULL) {
        return FW_ERR_NOT_READY;
    }

    fw_err_t err = can_bus_start_once(h);
    if (err != FW_OK) {
        return err;
    }

    for (uint32_t i = 0; i < BSP_CAN_MAX_INSTANCES; ++i) {
        if (!s_can_pool[i].in_use) {
            struct bsp_can_s *inst = &s_can_pool[i];
            inst->hcan     = h;
            inst->tx_mode  = cfg->tx_mode;
            inst->tx_id    = cfg->tx_id;
            inst->rx_id    = cfg->rx_id;
            inst->rx_cb    = cfg->rx_cb;
            inst->tx_cb    = cfg->tx_cb;
            inst->user_ctx = cfg->user_ctx;
            inst->in_use   = 1U;
            *out_inst      = inst;
            return FW_OK;
        }
    }
    return FW_ERR_NO_MEM;
}

fw_err_t BSP_CAN_Send(bsp_can_t *inst, const uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    if (inst == NULL || !inst->in_use || data == NULL || len == 0U || len > 8U) {
        return FW_ERR_PARAM;
    }

    CAN_TxHeaderTypeDef hdr = {0};
    hdr.StdId = inst->tx_id;
    hdr.IDE   = CAN_ID_STD;      /* 标准帧（11位ID） */
    hdr.RTR   = CAN_RTR_DATA;    /* 数据帧（非远程请求帧） */
    hdr.DLC   = len;             /* 数据字节数：1~8 */

    uint32_t start = HAL_GetTick();
    if (inst->tx_mode == BSP_CAN_TX_BLOCKING) {
        /* 阻塞模式：先等有空邮箱，超时返回 FW_ERR_TIMEOUT */
        while (HAL_CAN_GetTxMailboxesFreeLevel(inst->hcan) == 0U) {
            if ((HAL_GetTick() - start) >= timeout_ms) {
                return FW_ERR_TIMEOUT;
            }
        }
    } else if (HAL_CAN_GetTxMailboxesFreeLevel(inst->hcan) == 0U) {
        /* 中断非阻塞模式：邮箱满立刻返回 FW_ERR_BUSY，不卡任务 */
        return FW_ERR_BUSY;
    }

    uint32_t mailbox = 0U;
    HAL_StatusTypeDef st = HAL_CAN_AddTxMessage(inst->hcan, &hdr, (uint8_t *)data, &mailbox);
    if (st != HAL_OK) {
        return hal_status_to_fw(st);
    }

    if (inst->tx_mode == BSP_CAN_TX_IT) {
        s_tx_owner[mailbox_to_idx(mailbox)] = inst;
        return FW_OK;
    }

    /* 阻塞模式：继续等到刚才那个邮箱真正发送完毕（或超时） */
    while (HAL_CAN_IsTxMessagePending(inst->hcan, mailbox) != 0U) {
        if ((HAL_GetTick() - start) >= timeout_ms) {
            return FW_ERR_TIMEOUT;
        }
    }
    return FW_OK;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h)
{
    /* 用 while 把 FIFO0 里积压的帧全部读空，防止连续来包漏读 */
    while (HAL_CAN_GetRxFifoFillLevel(h, CAN_RX_FIFO0) > 0U) {
        CAN_RxHeaderTypeDef rx_hdr;
        bsp_can_msg_t msg = {0};

        if (HAL_CAN_GetRxMessage(h, CAN_RX_FIFO0, &rx_hdr, msg.data) != HAL_OK) {
            break;
        }
        msg.id  = (rx_hdr.IDE == CAN_ID_STD) ? rx_hdr.StdId : rx_hdr.ExtId;
        msg.len = (rx_hdr.DLC > 8U) ? 8U : (uint8_t)rx_hdr.DLC;

        for (uint32_t i = 0; i < BSP_CAN_MAX_INSTANCES; ++i) {
            if (s_can_pool[i].in_use &&
                s_can_pool[i].hcan == h &&
                s_can_pool[i].rx_cb != NULL &&
                (s_can_pool[i].rx_id == BSP_CAN_RX_ID_ANY || s_can_pool[i].rx_id == msg.id)) {
                s_can_pool[i].rx_cb(&msg, s_can_pool[i].user_ctx);
            }
        }
    }
}

static void dispatch_tx_done(uint8_t mb_idx)
{
    struct bsp_can_s *inst = s_tx_owner[mb_idx];
    s_tx_owner[mb_idx] = NULL;
    if (inst != NULL && inst->in_use && inst->tx_cb != NULL) {
        inst->tx_cb(inst->user_ctx);
    }
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *h) { (void)h; dispatch_tx_done(0U); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *h) { (void)h; dispatch_tx_done(1U); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *h) { (void)h; dispatch_tx_done(2U); }
