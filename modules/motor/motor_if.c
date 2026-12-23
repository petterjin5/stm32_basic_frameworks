#include "motor_if.h"
#include <stddef.h>

typedef struct {
    const motor_ops_t *ops;
    void              *ctx;
    uint8_t            used;
} motor_slot_t;

static motor_slot_t s_motors[MOTOR_MAX_NUM];

static motor_slot_t *get_slot(uint8_t id)
{
    if (id >= MOTOR_MAX_NUM || !s_motors[id].used) {
        return NULL;
    }
    return &s_motors[id];
}

fw_err_t Motor_Register(uint8_t id, const motor_ops_t *ops, void *drv_ctx)
{
    if (id >= MOTOR_MAX_NUM || ops == NULL || drv_ctx == NULL) {
        return FW_ERR_PARAM;
    }
    if (s_motors[id].used) {
        return FW_ERR_BUSY; /* 禁止同一编号重复注册 */
    }
    s_motors[id].ops  = ops;
    s_motors[id].ctx  = drv_ctx;
    s_motors[id].used = 1U;
    return FW_OK;
}

fw_err_t Motor_Enable(uint8_t id, uint8_t enable)
{
    motor_slot_t *slot = get_slot(id);
    if (slot == NULL || slot->ops->enable == NULL) {
        return FW_ERR_NOT_READY;
    }
    return slot->ops->enable(slot->ctx, enable);
}

fw_err_t Motor_SetVel(uint8_t id, float rpm)
{
    motor_slot_t *slot = get_slot(id);
    if (slot == NULL || slot->ops->set_vel == NULL) {
        return FW_ERR_NOT_READY;
    }
    return slot->ops->set_vel(slot->ctx, rpm);
}

fw_err_t Motor_MoveRel(uint8_t id, float deg, float rpm)
{
    motor_slot_t *slot = get_slot(id);
    if (slot == NULL || slot->ops->move_rel == NULL) {
        return FW_ERR_NOT_READY;
    }
    return slot->ops->move_rel(slot->ctx, deg, rpm);
}

fw_err_t Motor_Stop(uint8_t id)
{
    motor_slot_t *slot = get_slot(id);
    if (slot == NULL || slot->ops->stop == NULL) {
        return FW_ERR_NOT_READY;
    }
    return slot->ops->stop(slot->ctx);
}

fw_err_t Motor_GetState(uint8_t id, motor_state_t *out_state)
{
    if (out_state == NULL) {
        return FW_ERR_PARAM;
    }
    motor_slot_t *slot = get_slot(id);
    if (slot == NULL || slot->ops->get_state == NULL) {
        return FW_ERR_NOT_READY;
    }
    return slot->ops->get_state(slot->ctx, out_state);
}

void Motor_StopAll(void)
{
    for (uint8_t i = 0U; i < MOTOR_MAX_NUM; ++i) {
        if (s_motors[i].used && s_motors[i].ops->stop != NULL) {
            (void)s_motors[i].ops->stop(s_motors[i].ctx);
        }
    }
}

void Motor_UpdateAll(float dt_s)
{
    for (uint8_t i = 0U; i < MOTOR_MAX_NUM; ++i) {
        if (s_motors[i].used && s_motors[i].ops->update != NULL) {
            s_motors[i].ops->update(s_motors[i].ctx, dt_s);
        }
    }
}
