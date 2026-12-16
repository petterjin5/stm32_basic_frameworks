#include "bsp_i2c.h"
#include "i2c.h"

#define BSP_I2C_MAX_INSTANCES 6U

struct bsp_i2c_s {
    I2C_HandleTypeDef *hi2c;
    uint16_t           addr_8bit;   /* 已左移 1 位后的 HAL 8 位地址 */
    bsp_i2c_mode_t     mode;
    bsp_i2c_done_cb_t  done_cb;
    void              *user_ctx;
    uint8_t            in_use;
};

static struct bsp_i2c_s  s_i2c_pool[BSP_I2C_MAX_INSTANCES];
static struct bsp_i2c_s *s_active_inst = NULL;  /* 记录当前正在跑 DMA 的实例 */

static fw_err_t hal_status_to_fw(HAL_StatusTypeDef st)
{
    switch (st) {
        case HAL_OK:      return FW_OK;
        case HAL_BUSY:    return FW_ERR_BUSY;
        case HAL_TIMEOUT: return FW_ERR_TIMEOUT;
        default:          return FW_ERR_HAL;
    }
}

/* 跨芯片移植只需维护此映射表 */
static I2C_HandleTypeDef *bus_to_hal(bsp_i2c_bus_t bus)
{
    switch (bus) {
        case BSP_I2C_1: return &hi2c1;
        default:        return NULL;
    }
}

fw_err_t BSP_I2C_Register(const bsp_i2c_cfg_t *cfg, bsp_i2c_t **out_inst)
{
    if (cfg == NULL || out_inst == NULL || cfg->dev_addr == 0U || cfg->dev_addr > 0x7FU) {
        return FW_ERR_PARAM;
    }
    I2C_HandleTypeDef *h = bus_to_hal(cfg->bus);
    if (h == NULL) {
        return FW_ERR_NOT_READY;
    }

    for (uint32_t i = 0; i < BSP_I2C_MAX_INSTANCES; ++i) {
        if (!s_i2c_pool[i].in_use) {
            struct bsp_i2c_s *inst = &s_i2c_pool[i];
            inst->hi2c      = h;
            inst->addr_8bit = (uint16_t)((uint16_t)cfg->dev_addr << 1);
            inst->mode      = cfg->mode;
            inst->done_cb   = cfg->done_cb;
            inst->user_ctx  = cfg->user_ctx;
            inst->in_use    = 1U;
            *out_inst       = inst;
            return FW_OK;
        }
    }
    return FW_ERR_NO_MEM;
}

fw_err_t BSP_I2C_IsDeviceReady(bsp_i2c_t *inst, uint32_t timeout_ms)
{
    if (inst == NULL || !inst->in_use) {
        return FW_ERR_PARAM;
    }
    /* 连续尝试 2 次探测从机应答（ACK），无器件时会返回 FW_ERR_HAL / FW_ERR_TIMEOUT */
    HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(inst->hi2c, inst->addr_8bit, 2U, timeout_ms);
    return hal_status_to_fw(st);
}

fw_err_t BSP_I2C_MemWrite(bsp_i2c_t *inst, uint8_t reg, const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (inst == NULL || !inst->in_use || data == NULL || len == 0U) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->mode == BSP_I2C_MODE_DMA) {
        if (s_active_inst != NULL) {
            return FW_ERR_BUSY;
        }
        s_active_inst = inst;
        st = HAL_I2C_Mem_Write_DMA(inst->hi2c, inst->addr_8bit, reg,
                                   I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len);
        if (st != HAL_OK) {
            s_active_inst = NULL;
        }
    } else {
        st = HAL_I2C_Mem_Write(inst->hi2c, inst->addr_8bit, reg,
                               I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, timeout_ms);
    }
    return hal_status_to_fw(st);
}

fw_err_t BSP_I2C_MemRead(bsp_i2c_t *inst, uint8_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (inst == NULL || !inst->in_use || data == NULL || len == 0U) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->mode == BSP_I2C_MODE_DMA) {
        if (s_active_inst != NULL) {
            return FW_ERR_BUSY;
        }
        s_active_inst = inst;
        st = HAL_I2C_Mem_Read_DMA(inst->hi2c, inst->addr_8bit, reg,
                                  I2C_MEMADD_SIZE_8BIT, data, len);
        if (st != HAL_OK) {
            s_active_inst = NULL;
        }
    } else {
        st = HAL_I2C_Mem_Read(inst->hi2c, inst->addr_8bit, reg,
                              I2C_MEMADD_SIZE_8BIT, data, len, timeout_ms);
    }
    return hal_status_to_fw(st);
}

static void finish_dma_transfer(I2C_HandleTypeDef *h, fw_err_t err)
{
    struct bsp_i2c_s *inst = s_active_inst;
    if (inst == NULL || inst->hi2c != h) {
        return;
    }
    /* 先清空占用标记再调用回调，允许回调里直接发起下一次传输 */
    s_active_inst = NULL;
    if (inst->done_cb != NULL) {
        inst->done_cb(err, inst->user_ctx);
    }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) { finish_dma_transfer(hi2c, FW_OK); }
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c) { finish_dma_transfer(hi2c, FW_OK); }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)     { finish_dma_transfer(hi2c, FW_ERR_HAL); }

