#ifndef BSP_LOG_H
#define BSP_LOG_H

#include "fw_err.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_LOG_LVL_ERR = 0,
    BSP_LOG_LVL_WARN,
    BSP_LOG_LVL_INFO
} bsp_log_lvl_t;

#ifndef BSP_LOG_LEVEL
#define BSP_LOG_LEVEL BSP_LOG_LVL_INFO
#endif

fw_err_t BSP_Log_Init(bsp_uart_t *uart_inst);
void     BSP_Log_Print(bsp_log_lvl_t lvl, const char *tag, const char *fmt, ...);

#define LOG_E(tag, ...) BSP_Log_Print(BSP_LOG_LVL_ERR,  tag, __VA_ARGS__)
#define LOG_W(tag, ...) BSP_Log_Print(BSP_LOG_LVL_WARN, tag, __VA_ARGS__)
#define LOG_I(tag, ...) BSP_Log_Print(BSP_LOG_LVL_INFO, tag, __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* BSP_LOG_H */
