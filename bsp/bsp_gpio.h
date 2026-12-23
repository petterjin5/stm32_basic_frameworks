#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdint.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 抽象引脚编号：以后换芯片、加限位开关/急停按钮/更多电机，只需在此加枚举并在 .c 改映射表 */
typedef enum {
    BSP_GPIO_NONE = 0,     /* 空引脚占位：用于省略 ENA 省引脚，写操作直接返回 FW_OK */
    BSP_GPIO_STEP0_DIR,    /* 0号电机方向脚 (PB12) */
    BSP_GPIO_STEP0_ENA,    /* 0号电机使能脚 (PB13) */
    BSP_GPIO_STEP1_DIR,    /* 1号电机方向脚 (PB14) */
    BSP_GPIO_STEP1_ENA,    /* 1号电机使能脚 (PB15) */
    BSP_GPIO_MAX           /* 哨兵值：用于越界检查 */
} bsp_gpio_id_t;

/* 写电平：level = 0 输出低电平，非 0 输出高电平 */
fw_err_t BSP_GPIO_Write(bsp_gpio_id_t id, uint8_t level);

/* 翻转电平 */
fw_err_t BSP_GPIO_Toggle(bsp_gpio_id_t id);

/* 读电平：结果写入 *out_level（0 或 1），留给以后接限位开关/急停按钮 */
fw_err_t BSP_GPIO_Read(bsp_gpio_id_t id, uint8_t *out_level);

#ifdef __cplusplus
}
#endif

#endif /* BSP_GPIO_H */
