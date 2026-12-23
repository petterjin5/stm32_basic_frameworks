#include "bsp_tim.h"
#include "tim.h"
#include <stddef.h>

#define BSP_TIM_MAX_INSTANCES 8U
#define BSP_TIM_OC_MIN_HALF   10U /* 最小半周期 10us（最高 50kHz），防中断风暴 */

struct bsp_tim_s {
    TIM_HandleTypeDef *htim;
    bsp_tim_mode_t     mode;
    uint32_t           hal_ch;
    uint32_t           active_ch;     /* 用于 OC 中断按通道快速分发 */
    bsp_tim_cb_t       cb;
    void              *user_ctx;
    volatile uint16_t  oc_half_ticks; /* OC_TOGGLE 半周期（1MHz 下即微秒数） */
    volatile uint8_t   oc_edge;       /* 0/1 交替，每 2 次翻转计 1 个完整脉冲 */
    uint8_t            in_use;
};

static struct bsp_tim_s s_tim_pool[BSP_TIM_MAX_INSTANCES];

static fw_err_t hal_status_to_fw(HAL_StatusTypeDef st)
{
    switch (st) {
        case HAL_OK:      return FW_OK;
        case HAL_BUSY:    return FW_ERR_BUSY;
        case HAL_TIMEOUT: return FW_ERR_TIMEOUT;
        default:          return FW_ERR_HAL;
    }
}

/* 跨芯片移植时只需修改此映射表 */
static TIM_HandleTypeDef *id_to_hal(bsp_tim_id_t id)
{
    switch (id) {
        case BSP_TIM_2: return &htim2;
        case BSP_TIM_3: return &htim3;
        default:        return NULL;
    }
}

static uint32_t ch_to_hal(bsp_tim_ch_t ch)
{
    switch (ch) {
        case BSP_TIM_CH_1: return TIM_CHANNEL_1;
        case BSP_TIM_CH_2: return TIM_CHANNEL_2;
        case BSP_TIM_CH_3: return TIM_CHANNEL_3;
        default:           return TIM_CHANNEL_4;
    }
}

static uint32_t ch_to_active(bsp_tim_ch_t ch)
{
    switch (ch) {
        case BSP_TIM_CH_1: return (uint32_t)HAL_TIM_ACTIVE_CHANNEL_1;
        case BSP_TIM_CH_2: return (uint32_t)HAL_TIM_ACTIVE_CHANNEL_2;
        case BSP_TIM_CH_3: return (uint32_t)HAL_TIM_ACTIVE_CHANNEL_3;
        default:           return (uint32_t)HAL_TIM_ACTIVE_CHANNEL_4;
    }
}

static uint32_t hal_ch_to_flag(uint32_t hal_ch)
{
    switch (hal_ch) {
        case TIM_CHANNEL_1: return TIM_FLAG_CC1;
        case TIM_CHANNEL_2: return TIM_FLAG_CC2;
        case TIM_CHANNEL_3: return TIM_FLAG_CC3;
        default:            return TIM_FLAG_CC4;
    }
}

static uint8_t is_duplicate(TIM_HandleTypeDef *htim, bsp_tim_mode_t mode, uint32_t hal_ch)
{
    for (uint32_t i = 0U; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (!s_tim_pool[i].in_use || s_tim_pool[i].htim != htim || s_tim_pool[i].mode != mode) {
            continue;
        }
        /* IT 模式一个定时器只注册一次；PWM / OC_TOGGLE 允许同定时器注册不同通道 */
        if (mode == BSP_TIM_MODE_IT || s_tim_pool[i].hal_ch == hal_ch) {
            return 1U;
        }
    }
    return 0U;
}

fw_err_t BSP_TIM_Register(const bsp_tim_cfg_t *cfg, bsp_tim_t **out_inst)
{
    if (cfg == NULL || out_inst == NULL) {
        return FW_ERR_PARAM;
    }
    TIM_HandleTypeDef *htim = id_to_hal(cfg->id);
    if (htim == NULL) {
        return FW_ERR_NOT_READY;
    }
    uint32_t hal_ch = ch_to_hal(cfg->channel);
    if (is_duplicate(htim, cfg->mode, hal_ch)) {
        return FW_ERR_BUSY;
    }

    for (uint32_t i = 0U; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (!s_tim_pool[i].in_use) {
            struct bsp_tim_s *inst = &s_tim_pool[i];
            inst->htim          = htim;
            inst->mode          = cfg->mode;
            inst->hal_ch        = hal_ch;
            inst->active_ch     = ch_to_active(cfg->channel);
            inst->cb            = cfg->cb;
            inst->user_ctx      = cfg->user_ctx;
            inst->oc_half_ticks = 500U; /* 默认 1kHz，上层启动前会改写 */
            inst->oc_edge       = 0U;
            inst->in_use        = 1U;
            *out_inst           = inst;
            return FW_OK;
        }
    }
    return FW_ERR_NO_MEM;
}

fw_err_t BSP_TIM_Start(bsp_tim_t *inst)
{
    if (inst == NULL || !inst->in_use) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->mode == BSP_TIM_MODE_PWM) {
        st = HAL_TIM_PWM_Start(inst->htim, inst->hal_ch);
    } else if (inst->mode == BSP_TIM_MODE_OC_TOGGLE) {
        if (inst->oc_half_ticks < BSP_TIM_OC_MIN_HALF) {
            return FW_ERR_PARAM;
        }
        /* 从当前计数值起预约首个翻转沿，并清除上次残留标志，防止立刻误触发 */
        inst->oc_edge = 0U;
        uint16_t next = (uint16_t)(__HAL_TIM_GET_COUNTER(inst->htim) + inst->oc_half_ticks);
        __HAL_TIM_SET_COMPARE(inst->htim, inst->hal_ch, next);
        __HAL_TIM_CLEAR_FLAG(inst->htim, hal_ch_to_flag(inst->hal_ch));
        st = HAL_TIM_OC_Start_IT(inst->htim, inst->hal_ch);
    } else {
        st = HAL_TIM_Base_Start_IT(inst->htim);
    }
    return hal_status_to_fw(st);
}

fw_err_t BSP_TIM_Stop(bsp_tim_t *inst)
{
    if (inst == NULL || !inst->in_use) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st;
    if (inst->mode == BSP_TIM_MODE_PWM) {
        st = HAL_TIM_PWM_Stop(inst->htim, inst->hal_ch);
    } else if (inst->mode == BSP_TIM_MODE_OC_TOGGLE) {
        /* HAL 内部只停本通道，若其他通道仍在跑则不会关闭 TIM2 主计数器 */
        st = HAL_TIM_OC_Stop_IT(inst->htim, inst->hal_ch);
    } else {
        st = HAL_TIM_Base_Stop_IT(inst->htim);
    }
    return hal_status_to_fw(st);
}

fw_err_t BSP_TIM_SetCompare(bsp_tim_t *inst, uint32_t ccr)
{
    if (inst == NULL || !inst->in_use || inst->mode != BSP_TIM_MODE_PWM) {
        return FW_ERR_PARAM;
    }
    __HAL_TIM_SET_COMPARE(inst->htim, inst->hal_ch, ccr);
    return FW_OK;
}

fw_err_t BSP_TIM_SetDuty(bsp_tim_t *inst, float duty_pct)
{
    if (inst == NULL || !inst->in_use || inst->mode != BSP_TIM_MODE_PWM) {
        return FW_ERR_PARAM;
    }
    if (duty_pct < 0.0f) {
        duty_pct = 0.0f;
    } else if (duty_pct > 100.0f) {
        duty_pct = 100.0f;
    }
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(inst->htim);
    uint32_t ccr = (uint32_t)((duty_pct / 100.0f) * (float)(arr + 1U));
    __HAL_TIM_SET_COMPARE(inst->htim, inst->hal_ch, ccr);
    return FW_OK;
}

fw_err_t BSP_TIM_SetOcHalfTicks(bsp_tim_t *inst, uint16_t half_ticks)
{
    if (inst == NULL || !inst->in_use ||
        inst->mode != BSP_TIM_MODE_OC_TOGGLE ||
        half_ticks < BSP_TIM_OC_MIN_HALF) {
        return FW_ERR_PARAM;
    }
    inst->oc_half_ticks = half_ticks;
    return FW_OK;
}

void BSP_TIM_PeriodElapsedDispatch(void *htim)
{
    TIM_HandleTypeDef *h = (TIM_HandleTypeDef *)htim;
    for (uint32_t i = 0U; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (s_tim_pool[i].in_use &&
            s_tim_pool[i].mode == BSP_TIM_MODE_IT &&
            s_tim_pool[i].htim == h &&
            s_tim_pool[i].cb != NULL) {
            s_tim_pool[i].cb(s_tim_pool[i].user_ctx);
        }
    }
}

/* HAL 弱回调重写：TIM2 任意通道匹配翻转后自动进来，按通道分发 */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    for (uint32_t i = 0U; i < BSP_TIM_MAX_INSTANCES; ++i) {
        struct bsp_tim_s *inst = &s_tim_pool[i];
        if (!inst->in_use ||
            inst->mode != BSP_TIM_MODE_OC_TOGGLE ||
            inst->htim != htim ||
            inst->active_ch != (uint32_t)htim->Channel) {
            continue;
        }

        uint16_t cur = (uint16_t)__HAL_TIM_GET_COMPARE(htim, inst->hal_ch);
        __HAL_TIM_SET_COMPARE(htim, inst->hal_ch, (uint16_t)(cur + inst->oc_half_ticks));

        inst->oc_edge ^= 1U;
        if (inst->oc_edge == 0U && inst->cb != NULL) {
            inst->cb(inst->user_ctx);
        }
        break;
    }
}
