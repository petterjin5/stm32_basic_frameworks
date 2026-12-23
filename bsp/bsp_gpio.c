#include "bsp_gpio.h"
#include "gpio.h"
#include <stddef.h>

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} bsp_gpio_hw_t;

/* 跨芯片移植或调整接线时，全工程只需改这一张表 */
static const bsp_gpio_hw_t s_gpio_map[BSP_GPIO_MAX] = {
    [BSP_GPIO_NONE]      = { NULL,  0U          },
    [BSP_GPIO_STEP0_DIR] = { GPIOB, GPIO_PIN_12 },
    [BSP_GPIO_STEP0_ENA] = { GPIOB, GPIO_PIN_13 },
    [BSP_GPIO_STEP1_DIR] = { GPIOB, GPIO_PIN_14 },
    [BSP_GPIO_STEP1_ENA] = { GPIOB, GPIO_PIN_15 }
};

fw_err_t BSP_GPIO_Write(bsp_gpio_id_t id, uint8_t level)
{
    if (id == BSP_GPIO_NONE) {
        return FW_OK; /* 可选引脚未接，直接跳过不算错 */
    }
    if (id >= BSP_GPIO_MAX || s_gpio_map[id].port == NULL) {
        return FW_ERR_PARAM;
    }
    HAL_GPIO_WritePin(s_gpio_map[id].port,
                      s_gpio_map[id].pin,
                      (level != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return FW_OK;
}

fw_err_t BSP_GPIO_Toggle(bsp_gpio_id_t id)
{
    if (id == BSP_GPIO_NONE) {
        return FW_OK;
    }
    if (id >= BSP_GPIO_MAX || s_gpio_map[id].port == NULL) {
        return FW_ERR_PARAM;
    }
    HAL_GPIO_TogglePin(s_gpio_map[id].port, s_gpio_map[id].pin);
    return FW_OK;
}

fw_err_t BSP_GPIO_Read(bsp_gpio_id_t id, uint8_t *out_level)
{
    if (out_level == NULL || id == BSP_GPIO_NONE ||
        id >= BSP_GPIO_MAX || s_gpio_map[id].port == NULL) {
        return FW_ERR_PARAM;
    }
    GPIO_PinState st = HAL_GPIO_ReadPin(s_gpio_map[id].port, s_gpio_map[id].pin);
    *out_level = (st == GPIO_PIN_SET) ? 1U : 0U;
    return FW_OK;
}
