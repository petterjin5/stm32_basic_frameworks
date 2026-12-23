#ifndef MOTOR_STEP_DIR_H
#define MOTOR_STEP_DIR_H

#include <stdint.h>
#include "fw_err.h"
#include "bsp_tim.h"
#include "bsp_gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bsp_tim_id_t  pul_tim_id;     /* 脉冲定时器（如 BSP_TIM_2） */
    bsp_tim_ch_t  pul_tim_ch;     /* 脉冲通道（CH1~CH4 对应 PA0~PA3） */
    bsp_gpio_id_t dir_pin;        /* 方向引脚（如 BSP_GPIO_STEP0_DIR） */
    bsp_gpio_id_t ena_pin;        /* 使能引脚（填 BSP_GPIO_NONE 可省脚） */
    uint8_t       dir_invert;     /* 1=方向逻辑取反（转反了改 1，不用重新接线） */
    uint8_t       ena_active_low; /* 1=低电平使能（常见 TB6600）；0=高电平使能 */
    uint16_t      steps_per_rev;  /* 电机本体整步数（1.8°步进填 200） */
    uint16_t      microstep;      /* 驱动器拨码细分（如 8） */
    float         gear_ratio;     /* 减速比：光轴填 1.0f，5:1 填 5.0f，19.2:1 填 19.2f */
    uint32_t      tim_clk_hz;     /* 定时器计数频率（TIM2 72分频填 1000000U） */
    uint32_t      max_freq_hz;    /* 安全限频（Hz，防止发太快失步，如 10000U） */
} motor_step_dir_cfg_t;

/* 创建并自动注册到 motor_if 的 motor_id 槽位，之后上层全部通过 Motor_xxx(motor_id, ...) 控制 */
fw_err_t Motor_StepDir_Register(uint8_t motor_id, const motor_step_dir_cfg_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEP_DIR_H */
