#ifndef FW_ERR_H
#define FW_ERR_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 框架统一错误码（全层共用，零 HAL 依赖）
 */
typedef enum {
    FW_OK = 0,          /* 成功 */
    FW_ERR_PARAM,       /* 参数非法（空指针、越界、配置无效） */
    FW_ERR_INIT,        /* 初始化失败（如传感器 ID 错误） */
    FW_ERR_TIMEOUT,     /* 通信或等待超时 */
    FW_ERR_BUSY,        /* 外设/总线忙 */
    FW_ERR_CHECKSUM,    /* 数据帧校验失败 */
    FW_ERR_NO_MEM,      /* 实例池已满或内存不足 */
    FW_ERR_NOT_READY,   /* 未初始化或未就绪 */
    FW_ERR_HAL          /* 底层硬件/HAL 其他错误 */
} fw_err_t;

/**
 * @brief 将错误码转为可读字符串（供日志输出）
 */
static inline const char *fw_err_str(fw_err_t err)
{
    switch (err) {
        case FW_OK:            return "OK";
        case FW_ERR_PARAM:     return "ERR_PARAM";
        case FW_ERR_INIT:      return "ERR_INIT";
        case FW_ERR_TIMEOUT:   return "ERR_TIMEOUT";
        case FW_ERR_BUSY:      return "ERR_BUSY";
        case FW_ERR_CHECKSUM:  return "ERR_CHECKSUM";
        case FW_ERR_NO_MEM:    return "ERR_NO_MEM";
        case FW_ERR_NOT_READY: return "ERR_NOT_READY";
        case FW_ERR_HAL:       return "ERR_HAL";
        default:               return "ERR_UNKNOWN";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* FW_ERR_H */
