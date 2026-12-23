#include "motor_step_dir.h"
#include "motor_if.h"
#include <stddef.h>

#define MOTOR_STEP_DIR_MAX 4U

typedef struct {
    motor_step_dir_cfg_t cfg;
    bsp_tim_t           *tim;
    float                pulses_per_out_rev; /* 输出轴转 1 圈所需总脉冲数 */
    volatile int32_t     step_pos;           /* 精确整步累计坐标 */
    volatile uint32_t    remain_steps;       /* 定步模式剩余脉冲数 */
    volatile int8_t      dir_sign;           /* +1 正转，-1 反转 */
    volatile uint8_t     mode_move;          /* 0=定速连续，1=定步到点自动停 */
    volatile uint8_t     running;            /* 1=运行中，0=静止 */
    uint8_t              enabled;            /* 1=已使能，0=脱机 */
    float                cur_rpm;            /* 当前目标转速 */
    fw_err_t             last_err;
    uint8_t              in_use;
} motor_step_dir_t;

static motor_step_dir_t s_pool[MOTOR_STEP_DIR_MAX];

/* TIM2 OC_TOGGLE 每发出 1 个完整脉冲就进一次（中断上下文，严禁打印/阻塞） */
static void on_pulse_done(void *ctx)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    inst->step_pos += inst->dir_sign;

    if (inst->mode_move != 0U) {
        if (inst->remain_steps > 0U) {
            inst->remain_steps--;
        }
        if (inst->remain_steps == 0U) {
            (void)BSP_TIM_Stop(inst->tim);
            inst->running   = 0U;
            inst->mode_move = 0U;
            inst->cur_rpm   = 0.0f;
        }
    }
}

/* 将输出轴转速 (RPM) 换算为 OC_TOGGLE 半周期 tick 数 */
static fw_err_t rpm_to_half_ticks(const motor_step_dir_t *inst, float abs_rpm, uint16_t *out_half)
{
    if (abs_rpm <= 0.0f || out_half == NULL) {
        return FW_ERR_PARAM;
    }
    float freq = (abs_rpm / 60.0f) * inst->pulses_per_out_rev;
    if (freq < 1.0f) {
        return FW_ERR_PARAM;
    }
    if (freq > (float)inst->cfg.max_freq_hz) {
        freq = (float)inst->cfg.max_freq_hz; /* 限频保护，防止高速失步 */
    }
    uint32_t half = (uint32_t)((float)inst->cfg.tim_clk_hz / (2.0f * freq) + 0.5f);
    if (half < 10U) {
        half = 10U;
    } else if (half > 65535U) {
        half = 65535U;
    }
    *out_half = (uint16_t)half;
    return FW_OK;
}

static fw_err_t apply_dir(motor_step_dir_t *inst, int8_t sign)
{
    uint8_t level = (sign >= 0) ? 1U : 0U;
    if (inst->cfg.dir_invert != 0U) {
        level = (level != 0U) ? 0U : 1U;
    }
    inst->dir_sign = (sign >= 0) ? 1 : -1;
    return BSP_GPIO_Write(inst->cfg.dir_pin, level);
}

static fw_err_t step_dir_stop(void *ctx)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    fw_err_t err = BSP_TIM_Stop(inst->tim);
    inst->running      = 0U;
    inst->mode_move    = 0U;
    inst->remain_steps = 0U;
    inst->cur_rpm      = 0.0f;
    inst->last_err     = err;
    return err;
}

static fw_err_t step_dir_enable(void *ctx, uint8_t enable)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    if (enable == 0U && inst->running != 0U) {
        (void)step_dir_stop(inst); /* 脱机前先停脉冲，安全保护 */
    }
    uint8_t en    = (enable != 0U) ? 1U : 0U;
    uint8_t level = inst->cfg.ena_active_low ? (en ? 0U : 1U) : en;
    fw_err_t err  = BSP_GPIO_Write(inst->cfg.ena_pin, level);
    if (err == FW_OK) {
        inst->enabled = en;
    }
    inst->last_err = err;
    return err;
}

static fw_err_t step_dir_set_vel(void *ctx, float rpm)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    if (rpm == 0.0f) {
        return step_dir_stop(inst);
    }
    if (!inst->enabled) {
        inst->last_err = FW_ERR_NOT_READY;
        return FW_ERR_NOT_READY;
    }

    int8_t   sign    = (rpm > 0.0f) ? 1 : -1;
    float    abs_rpm = (rpm > 0.0f) ? rpm : -rpm;
    uint16_t half    = 0U;
    fw_err_t err     = rpm_to_half_ticks(inst, abs_rpm, &half);
    if (err != FW_OK) {
        inst->last_err = err;
        return err;
    }

    /* 若已在同方向连续运转，直接改半周期实现无顿挫在线调速 */
    if (inst->running && !inst->mode_move && inst->dir_sign == sign) {
        err = BSP_TIM_SetOcHalfTicks(inst->tim, half);
        if (err == FW_OK) {
            inst->cur_rpm = rpm;
        }
        inst->last_err = err;
        return err;
    }

    /* 切换方向或从静止启动：先停脉冲避免中断竞争，再设方向和频率后重启 */
    (void)BSP_TIM_Stop(inst->tim);
    err = apply_dir(inst, sign);
    if (err == FW_OK) {
        err = BSP_TIM_SetOcHalfTicks(inst->tim, half);
    }
    if (err == FW_OK) {
        inst->mode_move    = 0U;
        inst->remain_steps = 0U;
        inst->running      = 1U;
        inst->cur_rpm      = rpm;
        err = BSP_TIM_Start(inst->tim);
        if (err != FW_OK) {
            inst->running = 0U;
            inst->cur_rpm = 0.0f;
        }
    }
    inst->last_err = err;
    return err;
}

static fw_err_t step_dir_move_rel(void *ctx, float deg, float rpm)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    if (!inst->enabled) {
        inst->last_err = FW_ERR_NOT_READY;
        return FW_ERR_NOT_READY;
    }
    if (rpm <= 0.0f) {
        inst->last_err = FW_ERR_PARAM;
        return FW_ERR_PARAM;
    }

    float    abs_deg = (deg >= 0.0f) ? deg : -deg;
    uint32_t steps   = (uint32_t)((abs_deg / 360.0f) * inst->pulses_per_out_rev + 0.5f);
    if (steps == 0U) {
        return FW_OK;
    }

    uint16_t half = 0U;
    fw_err_t err  = rpm_to_half_ticks(inst, rpm, &half);
    if (err != FW_OK) {
        inst->last_err = err;
        return err;
    }

    int8_t sign = (deg >= 0.0f) ? 1 : -1;
    (void)BSP_TIM_Stop(inst->tim);
    err = apply_dir(inst, sign);
    if (err == FW_OK) {
        err = BSP_TIM_SetOcHalfTicks(inst->tim, half);
    }
    if (err == FW_OK) {
        inst->remain_steps = steps;
        inst->mode_move    = 1U;
        inst->running      = 1U;
        inst->cur_rpm      = (sign > 0) ? rpm : -rpm;
        err = BSP_TIM_Start(inst->tim);
        if (err != FW_OK) {
            inst->running      = 0U;
            inst->mode_move    = 0U;
            inst->remain_steps = 0U;
            inst->cur_rpm      = 0.0f;
        }
    }
    inst->last_err = err;
    return err;
}

static fw_err_t step_dir_get_state(void *ctx, motor_state_t *out_state)
{
    motor_step_dir_t *inst = (motor_step_dir_t *)ctx;
    int32_t pos            = inst->step_pos;
    out_state->pos_deg     = ((float)pos * 360.0f) / inst->pulses_per_out_rev;
    out_state->vel_rpm     = inst->running ? inst->cur_rpm : 0.0f;
    out_state->enabled     = inst->enabled;
    out_state->busy        = inst->running;
    out_state->last_err    = inst->last_err;
    return FW_OK;
}

static const motor_ops_t s_step_dir_ops = {
    .enable    = step_dir_enable,
    .set_vel   = step_dir_set_vel,
    .move_rel  = step_dir_move_rel,
    .stop      = step_dir_stop,
    .get_state = step_dir_get_state,
    .update    = NULL /* 开环定速/定步由硬件中断驱动，以后加梯形加减速时填这里 */
};

fw_err_t Motor_StepDir_Register(uint8_t motor_id, const motor_step_dir_cfg_t *cfg)
{
    if (cfg == NULL || cfg->steps_per_rev == 0U || cfg->microstep == 0U ||
        cfg->gear_ratio <= 0.0f || cfg->tim_clk_hz < 1000U || cfg->max_freq_hz == 0U ||
        cfg->dir_pin == BSP_GPIO_NONE || cfg->dir_pin >= BSP_GPIO_MAX) {
        return FW_ERR_PARAM;
    }

    motor_step_dir_t *inst = NULL;
    for (uint32_t i = 0U; i < MOTOR_STEP_DIR_MAX; ++i) {
        if (!s_pool[i].in_use) {
            inst = &s_pool[i];
            break;
        }
    }
    if (inst == NULL) {
        return FW_ERR_NO_MEM;
    }

    bsp_tim_cfg_t tim_cfg = {
        .id       = cfg->pul_tim_id,
        .mode     = BSP_TIM_MODE_OC_TOGGLE,
        .channel  = cfg->pul_tim_ch,
        .cb       = on_pulse_done,
        .user_ctx = inst
    };
    fw_err_t err = BSP_TIM_Register(&tim_cfg, &inst->tim);
    if (err != FW_OK) {
        return err;
    }

    inst->cfg                = *cfg;
    inst->pulses_per_out_rev = (float)cfg->steps_per_rev * (float)cfg->microstep * cfg->gear_ratio;
    inst->step_pos           = 0;
    inst->remain_steps       = 0U;
    inst->dir_sign           = 1;
    inst->mode_move          = 0U;
    inst->running            = 0U;
    inst->enabled            = 1U;
    inst->cur_rpm            = 0.0f;
    inst->last_err           = FW_OK;
    inst->in_use             = 1U;

    err = Motor_Register(motor_id, &s_step_dir_ops, inst);
    if (err != FW_OK) {
        inst->in_use = 0U;
        return err;
    }
    /* 上电默认使能锁轴，收到指令即可直接转；发 e <id> 0 可随时脱机释放 */
    (void)step_dir_enable(inst, 1U);
    return FW_OK;
}
