#include "contactor_fsm.h"

#define PRECHARGE_TIMEOUT_MS  500U
#define WELD_DEBOUNCE_MS       20U

static ContactorState_t current_state    = STATE_OFF;
static uint32_t         precharge_ms     = 0U;
static uint32_t         weld_debounce_ms = 0U;
static bool             weld_latched     = false;
static bool             timeout_latched  = false;

static void get_state_outputs(ContactorState_t st, bool *neg, bool *pre, bool *pos) {
    switch (st) {
        case STATE_PRECHARGE:
            *neg = true;  *pre = true;  *pos = false;
            break;
        case STATE_CLOSED:
            *neg = true;  *pre = false; *pos = true;
            break;
        case STATE_OFF:
        case STATE_FAULT:
        case STATE_EMERGENCY_OPEN:
        default:
            *neg = false; *pre = false; *pos = false;
            break;
    }
}

void ContactorFSM_Init(void) {
    current_state    = STATE_OFF;
    precharge_ms     = 0U;
    weld_debounce_ms = 0U;
    weld_latched     = false;
    timeout_latched  = false;
}

FsmOutputs_t ContactorFSM_Step(const FsmInputs_t *in, uint32_t dt_ms) {
    bool neg = false, pre = false, pos = false;
    get_state_outputs(current_state, &neg, &pre, &pos);

    /* 1. Parallel Weld_Monitor: auxiliary reads closed while coil is commanded open */
    bool contact_stuck = (!neg && in->aux_neg) ||
                         (!pre && in->aux_pre) ||
                         (!pos && in->aux_pos);

    if (contact_stuck) {
        weld_debounce_ms += dt_ms;
        if (weld_debounce_ms >= WELD_DEBOUNCE_MS) {
            weld_latched = true;
        }
    } else {
        weld_debounce_ms = 0U;
        if (in->cmd_reset) {
            weld_latched = false;
        }
    }

    bool crit_fault = (in->estop || in->bms_fault);

    /* 2. Contactor_FSM transitions (matching verified Stateflow priorities) */
    switch (current_state) {
        case STATE_OFF:
            if (crit_fault) {
                current_state = STATE_EMERGENCY_OPEN;
            } else if (in->cmd_close && !weld_latched) {
                precharge_ms  = 0U;
                current_state = STATE_PRECHARGE;
            } else if (weld_latched) {
                current_state = STATE_FAULT;
            }
            break;

        case STATE_PRECHARGE:
            precharge_ms += dt_ms;
            if (crit_fault) {
                current_state = STATE_EMERGENCY_OPEN;
            } else if ((in->v_adc_mv * 10UL) >= (in->v_pack_mv * 9UL)) {
                current_state = STATE_CLOSED;
            } else if (precharge_ms >= PRECHARGE_TIMEOUT_MS) {
                timeout_latched = true;
                current_state   = STATE_FAULT;
            } else if (weld_latched) {
                current_state = STATE_FAULT;
            }
            break;

        case STATE_CLOSED:
            if (crit_fault) {
                current_state = STATE_EMERGENCY_OPEN;
            } else if (in->cmd_open) {
                current_state = STATE_OFF;
            } else if (weld_latched) {
                current_state = STATE_FAULT;
            }
            break;

        case STATE_FAULT:
            if (crit_fault) {
                current_state = STATE_EMERGENCY_OPEN;
            } else if (in->cmd_reset && !weld_latched) {
                timeout_latched = false;
                current_state   = STATE_OFF;
            }
            break;

        case STATE_EMERGENCY_OPEN:
            if (in->cmd_reset && !crit_fault && !weld_latched) {
                timeout_latched = false;
                current_state   = STATE_OFF;
            }
            break;

        default:
            current_state = STATE_FAULT;
            break;
    }

    /* 3. Update output pin commands for the active state */
    get_state_outputs(current_state, &neg, &pre, &pos);

    FsmOutputs_t out = {
        .out_neg           = neg,
        .out_pre           = pre,
        .out_pos           = pos,
        .weld_fault        = weld_latched,
        .precharge_timeout = timeout_latched,
        .state             = current_state
    };
    return out;
}

const char* ContactorFSM_StateName(ContactorState_t state) {
    switch (state) {
        case STATE_OFF:            return "OFF";
        case STATE_PRECHARGE:      return "PRECHARGE";
        case STATE_CLOSED:         return "CLOSED";
        case STATE_FAULT:          return "FAULT";
        case STATE_EMERGENCY_OPEN: return "EMERGENCY_OPEN";
        default:                   return "UNKNOWN";
    }
}