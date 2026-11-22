#include "can_if.h"

#define BMS_TIMEOUT_MS  250U  /* Trip if active BMS stream goes silent > 250 ms */

static CAN_HandleTypeDef *s_hcan = NULL;

static bool     s_bms_stream_seen = false;
static uint32_t s_ms_since_rx     = 0U;
static uint32_t s_rx_total        = 0U;
static uint8_t  s_tx_alive        = 0U;
static uint32_t s_tx_total        = 0U;

static bool     s_bms_fault_latched = false;
static bool     s_can_tmo_latched   = false;
static uint32_t s_v_pack_mv         = 3300UL;

static volatile CanTimeSync_t s_pending_time = {0};

void CAN_IF_Init(CAN_HandleTypeDef *hcan) {
    s_hcan = hcan;

    /* Accept all standard frames into FIFO0 */
    CAN_FilterTypeDef filter = {
        .FilterBank           = 0U,
        .FilterMode           = CAN_FILTERMODE_IDMASK,
        .FilterScale          = CAN_FILTERSCALE_32BIT,
        .FilterIdHigh         = 0x0000U,
        .FilterIdLow          = 0x0000U,
        .FilterMaskIdHigh     = 0x0000U,
        .FilterMaskIdLow      = 0x0000U,
        .FilterFIFOAssignment = CAN_RX_FIFO0,
        .FilterActivation     = ENABLE,
        .SlaveStartFilterBank = 14U
    };

    HAL_CAN_ConfigFilter(s_hcan, &filter);

        s_hcan->Instance->MCR |= CAN_MCR_ABOM; /* Enable hardware auto Bus-Off recovery */
        HAL_CAN_Start(s_hcan);
    HAL_CAN_Start(s_hcan);

}

void CAN_IF_ResetTimeout(void) {
    s_bms_stream_seen   = false;
    s_ms_since_rx       = 0U;
    s_bms_fault_latched = false;
    s_can_tmo_latched   = false;
}

CanBusState_t CAN_IF_Process_10ms(const CanTelemetry_t *telem) {
    CanBusState_t out = {
        .bms_fault   = false,
        .can_timeout = false,
        .cmd_close   = false,
        .cmd_open    = false,
        .cmd_reset   = false,
        .v_pack_mv   = s_v_pack_mv,
        .rx_count    = s_rx_total,
        .tx_count    = s_tx_total
    };

    bool got_bms_frame = false;
    uint8_t frame[8]   = {0};

    /* Drain all pending frames from hardware RX FIFO0 directly */
    while (s_hcan != NULL && HAL_CAN_GetRxFifoFillLevel(s_hcan, CAN_RX_FIFO0) > 0U) {
        CAN_RxHeaderTypeDef hdr;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(s_hcan, CAN_RX_FIFO0, &hdr, data) == HAL_OK) {
            s_rx_total++;
            if (hdr.IDE == CAN_ID_STD && hdr.StdId == CAN_ID_BMS_STATUS && hdr.DLC >= 5U) {
                            for (uint8_t i = 0U; i < 8U; i++) {
                                frame[i] = data[i];
                            }
                            got_bms_frame = true;
                        } else if (hdr.IDE == CAN_ID_STD && hdr.StdId == CAN_ID_TIME_SYNC && hdr.DLC >= 6U) {
                            if (data[1] >= 1U && data[1] <= 12U && data[2] >= 1U && data[2] <= 31U &&
                                data[3] <= 23U && data[4] <= 59U && data[5] <= 59U) {
                                s_pending_time.year  = (uint16_t)(2000U + data[0]);
                                s_pending_time.month = data[1];
                                s_pending_time.day   = data[2];
                                s_pending_time.hour  = data[3];
                                s_pending_time.min   = data[4];
                                s_pending_time.sec   = data[5];
                                s_pending_time.valid = true;
                            }
                        }
        }
    }

    if (got_bms_frame) {
        s_bms_stream_seen = true;
        s_ms_since_rx     = 0U;

        s_bms_fault_latched = (frame[0] != 0U);

        if      (frame[1] == 1U) out.cmd_close = true;
        else if (frame[1] == 2U) out.cmd_open  = true;
        else if (frame[1] == 3U) {
            out.cmd_reset     = true;
            s_can_tmo_latched = false;
        }

        uint16_t v_pack_dv = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8);
        s_v_pack_mv = (v_pack_dv > 0U) ? ((uint32_t)v_pack_dv * 100UL) : 3300UL;
    } else if (s_bms_stream_seen) {
        s_ms_since_rx += 10U;
        if (s_ms_since_rx >= BMS_TIMEOUT_MS) {
            s_can_tmo_latched = true;
        }
    }

    out.bms_fault   = (s_bms_fault_latched || s_can_tmo_latched);
    out.can_timeout = s_can_tmo_latched;
    out.v_pack_mv   = s_v_pack_mv;
    out.rx_count    = s_rx_total;

    /* Transmit Contactor Status (0x200) every 10 ms */
    if (s_hcan != NULL && telem != NULL && HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) > 0U) {
        uint8_t io_bits =
            (telem->fsm.out_neg ? (1U << 0) : 0U) |
            (telem->fsm.out_pre ? (1U << 1) : 0U) |
            (telem->fsm.out_pos ? (1U << 2) : 0U) |
            (telem->aux_neg     ? (1U << 3) : 0U) |
            (telem->aux_pre     ? (1U << 4) : 0U) |
            (telem->aux_pos     ? (1U << 5) : 0U) |
            (telem->estop       ? (1U << 6) : 0U);

        uint8_t fault_bits =
            (telem->fsm.weld_fault        ? (1U << 0) : 0U) |
            (telem->fsm.precharge_timeout ? (1U << 1) : 0U) |
            (s_bms_fault_latched          ? (1U << 2) : 0U) |
            (s_can_tmo_latched            ? (1U << 3) : 0U);

        uint16_t adc_mv16 = (uint16_t)telem->v_adc_mv;

        uint8_t tx_data[8] = {
            (uint8_t)telem->fsm.state,
            io_bits,
            fault_bits,
            (uint8_t)(adc_mv16 & 0xFFU),
            (uint8_t)((adc_mv16 >> 8) & 0xFFU),
            s_tx_alive++,
            0x00U,
            0x00U
        };

        CAN_TxHeaderTypeDef tx_hdr = {
            .StdId              = CAN_ID_CONTACTOR_STATUS,
            .ExtId              = 0U,
            .IDE                = CAN_ID_STD,
            .RTR                = CAN_RTR_DATA,
            .DLC                = 8U,
            .TransmitGlobalTime = DISABLE
        };

        uint32_t tx_mailbox = 0U;
        if (HAL_CAN_AddTxMessage(s_hcan, &tx_hdr, tx_data, &tx_mailbox) == HAL_OK) {
            s_tx_total++;
        }
    }

    out.tx_count = s_tx_total;
    return out;
}


bool CAN_IF_ConsumeTimeSync(CanTimeSync_t *out_ts) {
    if (!s_pending_time.valid || out_ts == NULL) {
        return false;
    }
    *out_ts = s_pending_time;
    s_pending_time.valid = false;
    return true;
}
