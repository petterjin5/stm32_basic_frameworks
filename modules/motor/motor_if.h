#ifndef MOTOR_IF_H
#define MOTOR_IF_H

#include <stdint.h>
#include "fw_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_MAX_NUM 8U /* 统一电机表最大槽位数，可混插步进/CAN/舵机等不同电机 */

/* 统一电机运行状态（物理单位：输出轴角度 deg、转速 rpm） */
typedef struct {
    float    pos_deg;  /* 输出轴累计角度（度） */
    float    vel_rpm;  /* 输出轴当前转速（RPM，正转>0，反转<0，停止=0） */
    uint8_t  enabled;  /* 1=使能锁轴，0=脱机释放 */
    uint8_t  busy;     /* 1=运动中，0=静止空闲 */
    fw_err_t last_err; /* 最近一次错误码 */
} motor_state_t;

/* 统一驱动虚函数表：任意新电机只需实现支持的函数，不支持的填 NULL */
typedef struct {
    fw_err_t (*enable)(void *ctx, uint8_t enable);
    fw_err_t (*set_vel)(void *ctx, float rpm);
    fw_err_t (*move_rel)(void *ctx, float deg, float rpm);
    fw_err_t (*stop)(void *ctx);
    fw_err_t (*get_state)(void *ctx, motor_state_t *out_state);
    void     (*update)(void *ctx, float dt_s); /* 预留周期钩子：给以后梯形加减速 / PID 闭环用 */
} motor_ops_t;

/* 底层驱动调用：将自己注册到统一电机表的指定编号 id (0 ~ MOTOR_MAX_NUM-1) */
fw_err_t Motor_Register(uint8_t id, const motor_ops_t *ops, void *drv_ctx);

/* 上层业务统一控制接口（完全不关心底层是什么电机、什么总线、什么减速比） */
fw_err_t Motor_Enable(uint8_t id, uint8_t enable);
fw_err_t Motor_SetVel(uint8_t id, float rpm);
fw_err_t Motor_MoveRel(uint8_t id, float deg, float rpm);
fw_err_t Motor_Stop(uint8_t id);
fw_err_t Motor_GetState(uint8_t id, motor_state_t *out_state);

/* 一键全停（急停用）与统一周期更新（以后接闭环/加减速时在定时任务里调） */
void Motor_StopAll(void);
void Motor_UpdateAll(float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_IF_H */
