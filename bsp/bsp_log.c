#include "bsp_log.h"
#include "main.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <stdarg.h>

#define BSP_LOG_BUF_SIZE 128U

static bsp_uart_t *s_log_uart  = NULL;
static osMutexId_t s_log_mutex = NULL;
static char        s_log_buf[BSP_LOG_BUF_SIZE];

static char lvl_char(bsp_log_lvl_t lvl)
{
    switch (lvl) {
        case BSP_LOG_LVL_ERR:  return 'E';
        case BSP_LOG_LVL_WARN: return 'W';
        default:               return 'I';
    }
}

fw_err_t BSP_Log_Init(bsp_uart_t *uart_inst)
{
    if (uart_inst == NULL) {
        return FW_ERR_PARAM;
    }
    s_log_uart = uart_inst;
    if (s_log_mutex == NULL) {
        s_log_mutex = osMutexNew(NULL);
        if (s_log_mutex == NULL) {
            return FW_ERR_NO_MEM;
        }
    }
    return FW_OK;
}

void BSP_Log_Print(bsp_log_lvl_t lvl, const char *tag, const char *fmt, ...)
{
    if (lvl > BSP_LOG_LEVEL || s_log_uart == NULL || fmt == NULL) {
        return;
    }
    /* 禁止在中断里调用日志，防止阻塞或拿互斥锁崩溃 */
    if (__get_IPSR() != 0U) {
        return;
    }

    uint8_t locked = 0U;
    if (s_log_mutex != NULL && osKernelGetState() == osKernelRunning) {
        if (osMutexAcquire(s_log_mutex, 50U) == osOK) {
            locked = 1U;
        }
    }

    int prefix = snprintf(s_log_buf, BSP_LOG_BUF_SIZE, "[%lu][%c][%s] ",
                          (unsigned long)osKernelGetTickCount(),
                          lvl_char(lvl),
                          (tag != NULL) ? tag : "SYS");
    if (prefix > 0 && (size_t)prefix < BSP_LOG_BUF_SIZE) {
        va_list ap;
        va_start(ap, fmt);
        int body = vsnprintf(s_log_buf + prefix, BSP_LOG_BUF_SIZE - (size_t)prefix, fmt, ap);
        va_end(ap);

        size_t total = (size_t)prefix + ((body > 0) ? (size_t)body : 0U);
        if (total > BSP_LOG_BUF_SIZE - 3U) {
            total = BSP_LOG_BUF_SIZE - 3U;
        }
        s_log_buf[total++] = '\r';
        s_log_buf[total++] = '\n';
        (void)BSP_UART_Send(s_log_uart, (const uint8_t *)s_log_buf, (uint16_t)total, 50U);
    }

    if (locked) {
        (void)osMutexRelease(s_log_mutex);
    }
}
