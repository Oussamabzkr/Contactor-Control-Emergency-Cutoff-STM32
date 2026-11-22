#ifndef CAN_IF_H
#define CAN_IF_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "contactor_fsm.h"


#define CAN_ID_BMS_STATUS       0x100U
#define CAN_ID_CONTACTOR_STATUS 0x200U

#define CAN_ID_TIME_SYNC        0x300U   // <-- ADD: [yr_2000, mo, day, hr, min, sec]

typedef struct {
    bool     valid;
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
} CanTimeSync_t;

typedef struct {
    bool     bms_fault;
    bool     can_timeout;
    bool     cmd_close;
    bool     cmd_open;
    bool     cmd_reset;
    uint32_t v_pack_mv;
    uint32_t rx_count;
    uint32_t tx_count;
} CanBusState_t;

typedef struct {
    FsmOutputs_t fsm;
    bool         aux_neg;
    bool         aux_pre;
    bool         aux_pos;
    bool         estop;
    uint32_t     v_adc_mv;
} CanTelemetry_t;

void          CAN_IF_Init(CAN_HandleTypeDef *hcan);
CanBusState_t CAN_IF_Process_10ms(const CanTelemetry_t *telem);
void          CAN_IF_ResetTimeout(void);
bool CAN_IF_ConsumeTimeSync(CanTimeSync_t *out_ts);
#endif /* CAN_IF_H */
