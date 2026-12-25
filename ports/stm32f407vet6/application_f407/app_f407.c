#include "app_f407.h"
#include "bsp_uart.h"
#include "bsp_log.h"
#include "bsp_tim.h"
#include "motor/motor_if.h"
#include "motor/motor_step_dir.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>

#define APP_RX_BUF_SIZE 64U

typedef struct {
    uint16_t len;
    uint8_t  data[APP_RX_BUF_SIZE];
} app_rx_frame_t;

static uint8_t           s_uart1_rx_buf[APP_RX_BUF_SIZE];
static bsp_uart_t       *s_uart1      = NULL;
static bsp_tim_t        *s_tim3       = NULL;
static osMessageQueueId_t s_rx_queue  = NULL;
static osSemaphoreId_t    s_hb_sem    = NULL;
static osThreadId_t       s_comm_tid  = NULL;
static osThreadId_t       s_mon_tid   = NULL;
static volatile uint32_t  s_tim3_ticks = 0U;

static void on_uart1_rx(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    if (s_rx_queue == NULL || len == 0U) {
        return;
    }
    app_rx_frame_t frame;
    frame.len = (len > APP_RX_BUF_SIZE) ? APP_RX_BUF_SIZE : len;
    memcpy(frame.data, data, frame.len);
    (void)osMessageQueuePut(s_rx_queue, &frame, 0U, 0U);
}

static void on_tim3_period(void *ctx)
{
    (void)ctx;
    s_tim3_ticks++;
    if ((s_tim3_ticks % 200U) == 0U && s_hb_sem != NULL) {
        (void)osSemaphoreRelease(s_hb_sem);
    }
}

/* 电机装配表（与 F103 同脚位、同参数，零修改复用 motor_if + motor_step_dir） */
static void init_motors(void)
{
    const motor_step_dir_cfg_t m0_cfg = {
        .pul_tim_id     = BSP_TIM_2,
        .pul_tim_ch     = BSP_TIM_CH_1,       /* PA0 */
        .dir_pin        = BSP_GPIO_STEP0_DIR, /* PB12 */
        .ena_pin        = BSP_GPIO_STEP0_ENA, /* PB13 */
        .dir_invert     = 0U,
        .ena_active_low = 1U,
        .steps_per_rev  = 200U,
        .microstep      = 8U,
        .gear_ratio     = 1.0f,
        .tim_clk_hz     = 1000000U,           /* F407 TIM2: 84MHz / 84 = 1MHz */
        .max_freq_hz    = 8000U
    };

    const motor_step_dir_cfg_t m1_cfg = {
        .pul_tim_id     = BSP_TIM_2,
        .pul_tim_ch     = BSP_TIM_CH_2,       /* PA1 */
        .dir_pin        = BSP_GPIO_STEP1_DIR, /* PB14 */
        .ena_pin        = BSP_GPIO_STEP1_ENA, /* PB15 */
        .dir_invert     = 0U,
        .ena_active_low = 1U,
        .steps_per_rev  = 200U,
        .microstep      = 8U,
        .gear_ratio     = 5.0f,
        .tim_clk_hz     = 1000000U,
        .max_freq_hz    = 8000U
    };

    fw_err_t e0 = Motor_StepDir_Register(0U, &m0_cfg);
    fw_err_t e1 = Motor_StepDir_Register(1U, &m1_cfg);
    if (e0 != FW_OK || e1 != FW_OK) {
        LOG_E("MOTOR", "register err: m0=%s m1=%s", fw_err_str(e0), fw_err_str(e1));
    } else {
        LOG_I("MOTOR", "F407 ready: id=0(1:1) id=1(5:1), send '?' for help");
    }
}

static uint8_t handle_motor_cmd(const char *line)
{
    unsigned int id = 0U, en = 0U;
    float a = 0.0f, b = 0.0f;

    if (strcmp(line, "?") == 0) {
        LOG_I("CMD", "m <id> <deg> <rpm> | v <id> <rpm> | e <id> <0|1> | s <id|all> | q <id>");
        return 1U;
    }
    if (strcmp(line, "s all") == 0) {
        Motor_StopAll();
        LOG_I("MOTOR", "stop all OK");
        return 1U;
    }
    if (sscanf(line, "m %u %f %f", &id, &a, &b) == 3) {
        fw_err_t err = Motor_MoveRel((uint8_t)id, a, b);
        LOG_I("MOTOR", "move id=%u deg=%.1f rpm=%.1f -> %s", id, a, b, fw_err_str(err));
        return 1U;
    }
    if (sscanf(line, "v %u %f", &id, &a) == 2) {
        fw_err_t err = Motor_SetVel((uint8_t)id, a);
        LOG_I("MOTOR", "vel id=%u rpm=%.1f -> %s", id, a, fw_err_str(err));
        return 1U;
    }
    if (sscanf(line, "e %u %u", &id, &en) == 2) {
        fw_err_t err = Motor_Enable((uint8_t)id, (uint8_t)(en != 0U));
        LOG_I("MOTOR", "enable id=%u en=%u -> %s", id, en, fw_err_str(err));
        return 1U;
    }
    if (sscanf(line, "s %u", &id) == 1) {
        fw_err_t err = Motor_Stop((uint8_t)id);
        LOG_I("MOTOR", "stop id=%u -> %s", id, fw_err_str(err));
        return 1U;
    }
    if (sscanf(line, "q %u", &id) == 1) {
        motor_state_t st;
        fw_err_t err = Motor_GetState((uint8_t)id, &st);
        if (err == FW_OK) {
            LOG_I("MOTOR", "id=%u pos=%.1fdeg rpm=%.1f en=%u busy=%u",
                  id, st.pos_deg, st.vel_rpm, st.enabled, st.busy);
        } else {
            LOG_E("MOTOR", "query id=%u -> %s", id, fw_err_str(err));
        }
        return 1U;
    }
    return 0U;
}

static void comm_task_entry(void *arg)
{
    (void)arg;
    app_rx_frame_t frame;
    char line[APP_RX_BUF_SIZE + 1U];
    LOG_I("APP", "[STM32F407VET6] Framework started! Send '?' or '!'");

    for (;;) {
        if (osMessageQueueGet(s_rx_queue, &frame, NULL, osWaitForever) == osOK) {
            uint16_t n = frame.len;
            while (n > 0U && (frame.data[n - 1U] == '\r' || frame.data[n - 1U] == '\n')) {
                n--;
            }
            memcpy(line, frame.data, n);
            line[n] = '\0';

            if (line[0] == '!') {
                LOG_E("COMM", "frame check failed: %s (len=%u)",
                      fw_err_str(FW_ERR_CHECKSUM), frame.len);
            } else if (n > 0U && handle_motor_cmd(line) == 0U) {
                LOG_I("COMM", "rx(%u): %s | free_stack=%luB",
                      n, line, (unsigned long)osThreadGetStackSpace(osThreadGetId()));
            }
        }
    }
}

static void monitor_task_entry(void *arg)
{
    (void)arg;
    uint32_t cnt = 0U;
    for (;;) {
        if (osSemaphoreAcquire(s_hb_sem, osWaitForever) == osOK) {
            cnt++;
            LOG_I("MON", "[F407] hb#%lu | tim3_ticks=%lu | comm_free=%luB | mon_free=%luB",
                  (unsigned long)cnt,
                  (unsigned long)s_tim3_ticks,
                  (unsigned long)osThreadGetStackSpace(s_comm_tid),
                  (unsigned long)osThreadGetStackSpace(s_mon_tid));
        }
    }
}

void App_Init(void)
{
    bsp_uart_cfg_t uart_cfg = {
        .port        = BSP_UART_1,
        .tx_mode     = BSP_UART_TX_BLOCKING,
        .rx_mode     = BSP_UART_RX_DMA_IDLE,
        .rx_buf      = s_uart1_rx_buf,
        .rx_buf_size = sizeof(s_uart1_rx_buf),
        .rx_cb       = on_uart1_rx,
        .user_ctx    = NULL
    };
    if (BSP_UART_Register(&uart_cfg, &s_uart1) != FW_OK || BSP_Log_Init(s_uart1) != FW_OK) {
        return;
    }

    s_rx_queue = osMessageQueueNew(4U, sizeof(app_rx_frame_t), NULL);
    s_hb_sem   = osSemaphoreNew(1U, 0U, NULL);
    if (s_rx_queue == NULL || s_hb_sem == NULL) {
        LOG_E("APP", "ipc create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }

    const osThreadAttr_t comm_attr = {
        .name = "commTask", .stack_size = 1024U, .priority = osPriorityNormal
    };
    const osThreadAttr_t mon_attr = {
        .name = "monTask", .stack_size = 768U, .priority = osPriorityBelowNormal
    };
    s_comm_tid = osThreadNew(comm_task_entry, NULL, &comm_attr);
    s_mon_tid  = osThreadNew(monitor_task_entry, NULL, &mon_attr);
    if (s_comm_tid == NULL || s_mon_tid == NULL) {
        LOG_E("APP", "task create failed: %s", fw_err_str(FW_ERR_NO_MEM));
        return;
    }

    fw_err_t err = BSP_UART_StartRx(s_uart1);
    if (err != FW_OK) {
        LOG_E("APP", "uart start rx failed: %s", fw_err_str(err));
    }

    bsp_tim_cfg_t tim_cfg = {
        .id = BSP_TIM_3, .mode = BSP_TIM_MODE_IT, .cb = on_tim3_period, .user_ctx = NULL
    };
    err = BSP_TIM_Register(&tim_cfg, &s_tim3);
    if (err == FW_OK) {
        err = BSP_TIM_Start(s_tim3);
    }
    if (err != FW_OK) {
        LOG_E("APP", "tim3 init failed: %s", fw_err_str(err));
    }

    init_motors();
}
