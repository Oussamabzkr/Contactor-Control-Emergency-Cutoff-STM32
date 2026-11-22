#include "rtc_logger.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "eeprom_log.h"

#define DS3231_I2C_ADDR     (0x68U << 1)
#define PENDING_QUEUE_SIZE  8U
#define FAULT_RING_SIZE     16U

typedef struct {
    FaultEventCode_t code;
    ContactorState_t state_after;
    uint32_t         v_adc_mv;
    uint32_t         trip_us;  //66666
    uint32_t         uptime_ms;
} PendingFault_t;

static I2C_HandleTypeDef *s_hi2c = NULL;

/* Static lock-safe queue between safety_monitor (5 ms) and diag_task (100 ms) */
static PendingFault_t s_pending[PENDING_QUEUE_SIZE];
static volatile uint8_t s_pend_head  = 0U;
static volatile uint8_t s_pend_tail  = 0U;
static volatile uint8_t s_pend_count = 0U;

/* Static persistent fault history ring buffer (zero malloc) */
static FaultRecord_t s_ring[FAULT_RING_SIZE];
static uint8_t       s_ring_head  = 0U;
static uint8_t       s_ring_count = 0U;
static uint32_t      s_total_seq  = 0U;

static uint8_t dec_to_bcd(uint8_t val) {
    return (uint8_t)(((val / 10U) << 4) | (val % 10U));
}

static uint8_t bcd_to_dec(uint8_t val) {
    return (uint8_t)(((val >> 4) * 10U) + (val & 0x0FU));
}

static const char* fault_code_name(FaultEventCode_t code) {
    switch (code) {
        case FAULT_EVT_PRECHARGE_TIMEOUT: return "PRECHARGE_TIMEOUT";
        case FAULT_EVT_CONTACTOR_WELD:    return "CONTACTOR_WELD";
        case FAULT_EVT_ESTOP:             return "EMERGENCY_STOP";
        case FAULT_EVT_BMS_CRITICAL:      return "BMS_CRITICAL_FAULT";
        default:                          return "UNKNOWN_FAULT";
    }
}

void FaultLog_Init(I2C_HandleTypeDef *hi2c) {
    s_hi2c       = hi2c;
    s_pend_head  = 0U;
    s_pend_tail  = 0U;
    s_pend_count = 0U;
    s_ring_head  = 0U;
    s_ring_count = 0U;
    s_total_seq  = 0U;
}

bool RTC_SetTime(uint16_t year, uint8_t month, uint8_t day,
                 uint8_t hour, uint8_t min, uint8_t sec) {
    if (s_hi2c == NULL) return false;

    uint8_t buf[7];
    buf[0] = dec_to_bcd(sec);
    buf[1] = dec_to_bcd(min);
    buf[2] = dec_to_bcd(hour); // 24-hour mode (bit 6 = 0)
    buf[3] = 1U;               // Day of week (1..7)
    buf[4] = dec_to_bcd(day);
    buf[5] = dec_to_bcd(month);
    buf[6] = dec_to_bcd((uint8_t)(year % 100U));

    return (HAL_I2C_Mem_Write(s_hi2c, DS3231_I2C_ADDR, 0x00U,
                              I2C_MEMADD_SIZE_8BIT, buf, 7U, 50U) == HAL_OK);
}

RtcTimestamp_t RTC_GetTime(void) {
    RtcTimestamp_t ts = {2000U, 0U, 0U, 0U, 0U, 0U, false};
    if (s_hi2c == NULL) return ts;

    uint8_t buf[7] = {0};
    if (HAL_I2C_Mem_Read(s_hi2c, DS3231_I2C_ADDR, 0x00U,
                         I2C_MEMADD_SIZE_8BIT, buf, 7U, 20U) == HAL_OK) {
        ts.sec       = bcd_to_dec(buf[0] & 0x7FU);
        ts.min       = bcd_to_dec(buf[1] & 0x7FU);
        ts.hour      = bcd_to_dec(buf[2] & 0x3FU);
        ts.day       = bcd_to_dec(buf[4] & 0x3FU);
        ts.month     = bcd_to_dec(buf[5] & 0x1FU);
        ts.year      = (uint16_t)(2000U + bcd_to_dec(buf[6]));
        ts.rtc_valid = true;
    }
    return ts;
}

void FaultLog_PushFromSafety(FaultEventCode_t code,
                             ContactorState_t state_after,
                             uint32_t v_adc_mv,
							 uint32_t trip_us) {
    taskENTER_CRITICAL();
    if (s_pend_count < PENDING_QUEUE_SIZE) {
        s_pending[s_pend_head].code        = code;
        s_pending[s_pend_head].state_after = state_after;
        s_pending[s_pend_head].v_adc_mv    = v_adc_mv;
        s_pending[s_pend_head].trip_us     = trip_us;  //6666
        s_pending[s_pend_head].uptime_ms   = xTaskGetTickCount() * portTICK_PERIOD_MS;

        s_pend_head = (uint8_t)((s_pend_head + 1U) % PENDING_QUEUE_SIZE);
        s_pend_count++;
    }
    taskEXIT_CRITICAL();
}

void FaultLog_ProcessPending(UART_HandleTypeDef *huart) {
    char msg[192];

    while (1) {
        PendingFault_t item;
        bool has_item = false;

        taskENTER_CRITICAL();
        if (s_pend_count > 0U) {
            item = s_pending[s_pend_tail];
            s_pend_tail = (uint8_t)((s_pend_tail + 1U) % PENDING_QUEUE_SIZE);
            s_pend_count--;
            has_item = true;
        }
        taskEXIT_CRITICAL();

        if (!has_item) break;

        RtcTimestamp_t now = RTC_GetTime();
        s_total_seq++;

        FaultRecord_t rec = {
            .seq_id      = s_total_seq,
            .timestamp   = now,
            .uptime_ms   = item.uptime_ms,
			.trip_us     = item.trip_us, //6666
            .code        = item.code,
            .state_after = item.state_after,
            .v_adc_mv    = item.v_adc_mv
        };

        s_ring[s_ring_head] = rec;
        s_ring_head = (uint8_t)((s_ring_head + 1U) % FAULT_RING_SIZE);
        if (s_ring_count < FAULT_RING_SIZE) {
            s_ring_count++;
        }

        if (huart != NULL) {
                    snprintf(msg, sizeof(msg),
                             "\r\n[FAULT #%lu] %04u-%02u-%02u %02u:%02u:%02u%s | Event:%s | State:%s | ADC:%lumV | Trip:%luus | Up:%lums\r\n",
                             rec.seq_id,
                             now.year, now.month, now.day, now.hour, now.min, now.sec,
                             now.rtc_valid ? "" : "(NO_RTC)",
                             fault_code_name(rec.code),
                             ContactorFSM_StateName(rec.state_after),
                             rec.v_adc_mv,
                             rec.trip_us,          //6666
                             rec.uptime_ms);
                    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 100U);
            //555555
            uint8_t eep_evt = 0U;
                    switch (rec.code) {
                        case FAULT_EVT_PRECHARGE_TIMEOUT: eep_evt = 1U; break;
                        case FAULT_EVT_CONTACTOR_WELD:    eep_evt = 2U; break;
                        case FAULT_EVT_ESTOP:             eep_evt = 3U; break;
                        case FAULT_EVT_BMS_CRITICAL:      eep_evt = 4U; break;
                        default:                          eep_evt = 0U; break;
                    }
                    EEPROM_Log_QueueFault(eep_evt, (uint8_t)(now.year % 100U),
                                          now.month, now.day, now.hour, now.min, now.sec);
                    EEPROM_Log_Service_10ms();
            //55555
        }

    }
}

void FaultLog_DumpToUart(UART_HandleTypeDef *huart) {
    if (huart == NULL) return;
    char msg[192];

    snprintf(msg, sizeof(msg),
             "\r\n=== STORED FAULT HISTORY (%u / %u entries) ===\r\n",
             s_ring_count, FAULT_RING_SIZE);
    HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 100U);

    if (s_ring_count == 0U) {
        const char *empty = "  (No faults recorded since boot)\r\n";
        HAL_UART_Transmit(huart, (uint8_t*)empty, strlen(empty), 100U);
    } else {
        uint8_t start = (s_ring_count < FAULT_RING_SIZE) ? 0U : s_ring_head;
        for (uint8_t i = 0U; i < s_ring_count; i++) {
            uint8_t idx = (uint8_t)((start + i) % FAULT_RING_SIZE);
            const FaultRecord_t *r = &s_ring[idx];

            snprintf(msg, sizeof(msg),
                     "  #%lu | %04u-%02u-%02u %02u:%02u:%02u | %-18s | -> %-14s | ADC:%4lumV\r\n",
                     r->seq_id,
                     r->timestamp.year, r->timestamp.month, r->timestamp.day,
                     r->timestamp.hour, r->timestamp.min, r->timestamp.sec,
                     fault_code_name(r->code),
                     ContactorFSM_StateName(r->state_after),
                     r->v_adc_mv);
            HAL_UART_Transmit(huart, (uint8_t*)msg, strlen(msg), 100U);
        }
    }

    HAL_UART_Transmit(huart, (uint8_t*)"==============================================\r\n", 48U, 100U);
    EEPROM_Log_DumpUART();
}
