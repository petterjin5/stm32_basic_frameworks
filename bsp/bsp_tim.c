#include "bsp_tim.h"
#include "tim.h"

#define BSP_TIM_MAX_INSTANCES 6U

struct bsp_tim_s {
    TIM_HandleTypeDef *htim;
    bsp_tim_mode_t     mode;
    uint32_t           hal_ch;
    bsp_tim_cb_t       cb;
    void              *user_ctx;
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

static uint8_t is_duplicate(TIM_HandleTypeDef *htim, bsp_tim_mode_t mode, uint32_t hal_ch)
{
    for (uint32_t i = 0; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (!s_tim_pool[i].in_use || s_tim_pool[i].htim != htim || s_tim_pool[i].mode != mode) {
            continue;
        }
        /* IT 模式一个定时器只注册一次；PWM 允许同定时器注册不同通道 */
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

    for (uint32_t i = 0; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (!s_tim_pool[i].in_use) {
            struct bsp_tim_s *inst = &s_tim_pool[i];
            inst->htim     = htim;
            inst->mode     = cfg->mode;
            inst->hal_ch   = hal_ch;
            inst->cb       = cfg->cb;
            inst->user_ctx = cfg->user_ctx;
            inst->in_use   = 1U;
            *out_inst      = inst;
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
    HAL_StatusTypeDef st = (inst->mode == BSP_TIM_MODE_PWM)
                           ? HAL_TIM_PWM_Start(inst->htim, inst->hal_ch)
                           : HAL_TIM_Base_Start_IT(inst->htim);
    return hal_status_to_fw(st);
}

fw_err_t BSP_TIM_Stop(bsp_tim_t *inst)
{
    if (inst == NULL || !inst->in_use) {
        return FW_ERR_PARAM;
    }
    HAL_StatusTypeDef st = (inst->mode == BSP_TIM_MODE_PWM)
                           ? HAL_TIM_PWM_Stop(inst->htim, inst->hal_ch)
                           : HAL_TIM_Base_Stop_IT(inst->htim);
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

void BSP_TIM_PeriodElapsedDispatch(void *htim)
{
    TIM_HandleTypeDef *h = (TIM_HandleTypeDef *)htim;
    for (uint32_t i = 0; i < BSP_TIM_MAX_INSTANCES; ++i) {
        if (s_tim_pool[i].in_use &&
            s_tim_pool[i].mode == BSP_TIM_MODE_IT &&
            s_tim_pool[i].htim == h &&
            s_tim_pool[i].cb != NULL) {
            s_tim_pool[i].cb(s_tim_pool[i].user_ctx);
        }
    }
}