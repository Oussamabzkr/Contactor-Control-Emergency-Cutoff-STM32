#ifndef RTC_LOGGER_H
#define RTC_LOGGER_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "contactor_fsm.h"

typedef enum {
    FAULT_EVT_NONE              = 0,
    FAULT_EVT_PRECHARGE_TIMEOUT = 1,
    FAULT_EVT_CONTACTOR_WELD    = 2,
    FAULT_EVT_ESTOP             = 3,
    FAULT_EVT_BMS_CRITICAL      = 4
} FaultEventCode_t;

typedef struct {
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
    bool     rtc_valid;
} RtcTimestamp_t;

typedef struct {
    uint32_t         seq_id;
    RtcTimestamp_t   timestamp;
    uint32_t         uptime_ms;
    uint32_t         trip_us; //6666
    FaultEventCode_t code;
    ContactorState_t state_after;
    uint32_t         v_adc_mv;
} FaultRecord_t;


void FaultLog_Init(I2C_HandleTypeDef *hi2c);
bool RTC_SetTime(uint16_t year, uint8_t month, uint8_t day,
                 uint8_t hour, uint8_t min, uint8_t sec);
RtcTimestamp_t RTC_GetTime(void);

/* Non-blocking push called from 5 ms safety_monitor task */
void FaultLog_PushFromSafety(FaultEventCode_t code,
                             ContactorState_t state_after,
                             uint32_t v_adc_mv,
							 uint32_t trip_us);

/* I2C read + UART print called from 100 ms diag_task */
void FaultLog_ProcessPending(UART_HandleTypeDef *huart);
void FaultLog_DumpToUart(UART_HandleTypeDef *huart);

#endif /* RTC_LOGGER_H */
