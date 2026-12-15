#ifndef BSP_TIM_H
#define BSP_TIM_H

#include <stdint.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 抽象定时器编号：上层不接触 &htim3，方便跨芯片移植 */
typedef enum {
    BSP_TIM_1 = 0,
    BSP_TIM_2,
    BSP_TIM_3
} bsp_tim_id_t;

typedef enum {
    BSP_TIM_CH_1 = 0,
    BSP_TIM_CH_2,
    BSP_TIM_CH_3,
    BSP_TIM_CH_4
} bsp_tim_ch_t;

/* 支持两种模式：周期定时中断 / PWM 输出 */
typedef enum {
    BSP_TIM_MODE_IT = 0,   /* 定时中断：适合固定周期采样、控制节拍、心跳 */
    BSP_TIM_MODE_PWM       /* PWM输出：适合舵机角度控制、电机调速、呼吸灯 */
} bsp_tim_mode_t;

typedef struct bsp_tim_s bsp_tim_t;

/* 定时中断回调（运行在中断上下文，禁止耗时或阻塞调用） */
typedef void (*bsp_tim_cb_t)(void *ctx);

typedef struct {
    bsp_tim_id_t   id;
    bsp_tim_mode_t mode;
    bsp_tim_ch_t   channel;   /* 仅 PWM 模式使用 */
    bsp_tim_cb_t   cb;        /* 仅 IT 模式使用 */
    void          *user_ctx;  /* 透传给回调的上下文指针 */
} bsp_tim_cfg_t;

fw_err_t BSP_TIM_Register(const bsp_tim_cfg_t *cfg, bsp_tim_t **out_inst);
fw_err_t BSP_TIM_Start(bsp_tim_t *inst);
fw_err_t BSP_TIM_Stop(bsp_tim_t *inst);
fw_err_t BSP_TIM_SetCompare(bsp_tim_t *inst, uint32_t ccr);
fw_err_t BSP_TIM_SetDuty(bsp_tim_t *inst, float duty_pct);

/* 供 main.c 的 HAL_TIM_PeriodElapsedCallback 转发调用（用 void* 避免暴露 HAL） */
void BSP_TIM_PeriodElapsedDispatch(void *htim);

#ifdef __cplusplus
}
#endif

#endif /* BSP_TIM_H */