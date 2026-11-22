#ifndef CONTACTOR_FSM_H
#define CONTACTOR_FSM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATE_OFF            = 0,
    STATE_PRECHARGE      = 1,
    STATE_CLOSED         = 2,
    STATE_FAULT          = 3,
    STATE_EMERGENCY_OPEN = 4
} ContactorState_t;

typedef struct {
    bool     cmd_close;
    bool     cmd_open;
    bool     cmd_reset;
    bool     estop;
    bool     bms_fault;
    bool     aux_neg;
    bool     aux_pre;
    bool     aux_pos;
    uint32_t v_adc_mv;
    uint32_t v_pack_mv;
} FsmInputs_t;

typedef struct {
    bool             out_neg;
    bool             out_pre;
    bool             out_pos;
    bool             weld_fault;
    bool             precharge_timeout;
    ContactorState_t state;
} FsmOutputs_t;

void         ContactorFSM_Init(void);
FsmOutputs_t ContactorFSM_Step(const FsmInputs_t *in, uint32_t dt_ms);
const char*  ContactorFSM_StateName(ContactorState_t state);

#endif /* CONTACTOR_FSM_H */