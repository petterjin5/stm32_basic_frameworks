#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_I2C_1 = 0,
    BSP_I2C_2
} bsp_i2c_bus_t;

/* 支持阻塞和 DMA 两种模式 */
typedef enum {
    BSP_I2C_MODE_BLOCKING = 0,  /* 阻塞：适合上电配置 MPU6050 寄存器、探测器件在线 */
    BSP_I2C_MODE_DMA            /* DMA：适合运行期 50~200Hz 读传感器原始数据，不卡任务 */
} bsp_i2c_mode_t;

typedef struct bsp_i2c_s bsp_i2c_t;

/* DMA 读写完成或出错时的中断回调：err == FW_OK 表示成功，否则表示总线出错 */
typedef void (*bsp_i2c_done_cb_t)(fw_err_t err, void *ctx);

typedef struct {
    bsp_i2c_bus_t     bus;
    uint8_t           dev_addr;   /* 填 7 位器件地址即可（如 MPU6050 填 0x68），内部自动左移 1 位 */
    bsp_i2c_mode_t    mode;
    bsp_i2c_done_cb_t done_cb;    /* DMA 模式完成/出错回调（阻塞模式填 NULL） */
    void             *user_ctx;
} bsp_i2c_cfg_t;

fw_err_t BSP_I2C_Register(const bsp_i2c_cfg_t *cfg, bsp_i2c_t **out_inst);
fw_err_t BSP_I2C_IsDeviceReady(bsp_i2c_t *inst, uint32_t timeout_ms);
fw_err_t BSP_I2C_MemWrite(bsp_i2c_t *inst, uint8_t reg, const uint8_t *data, uint16_t len, uint32_t timeout_ms);
fw_err_t BSP_I2C_MemRead(bsp_i2c_t *inst, uint8_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
