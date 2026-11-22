#include "eeprom_log.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>

#define AT24C32_I2C_ADDR    (0x57U << 1)
#define EEPROM_LOG_MAGIC    0x464C5431UL  /* "FLT1" */
#define ADDR_HEADER         0x0000U       /* Page 0: 0x0000..0x001F */
#define ADDR_RECORDS_BASE   0x0020U       /* Page 1+: 16 bytes per record */

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t count;
    uint16_t head;
    uint32_t total_seq;
    uint32_t crc32;
} EepromLogHeader_t; /* Exactly 16 bytes */

static I2C_HandleTypeDef  *s_hi2c  = NULL;
static UART_HandleTypeDef *s_huart = NULL;

static EepromLogHeader_t   s_hdr;
static EepromFaultRecord_t s_records[EEPROM_LOG_MAX_RECORDS];
static volatile bool       s_dirty = false;
static volatile uint8_t    s_last_written_idx = 0U;

static uint8_t calc_crc8(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0xFFU;
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x31U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint32_t calc_hdr_crc(const EepromLogHeader_t *h) {
    return h->magic ^ ((uint32_t)h->count << 16) ^ (uint32_t)h->head ^ h->total_seq;
}

static const char *event_name(uint8_t id) {
    switch (id) {
        case 1U: return "PRECHARGE_TIMEOUT";
        case 2U: return "WELD_DETECTED";
        case 3U: return "ESTOP_TRIGGERED";
        case 4U: return "BMS_CRITICAL_FAULT";
        default: return "UNKNOWN_FAULT";
    }
}

void EEPROM_Log_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart) {
    s_hi2c  = hi2c;
    s_huart = huart;
    memset(&s_hdr, 0, sizeof(s_hdr));
    memset(s_records, 0, sizeof(s_records));

    if (HAL_I2C_Mem_Read(s_hi2c, AT24C32_I2C_ADDR, ADDR_HEADER,
                         I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_hdr,
                         sizeof(s_hdr), 50U) == HAL_OK) {
        if (s_hdr.magic == EEPROM_LOG_MAGIC &&
            s_hdr.crc32 == calc_hdr_crc(&s_hdr) &&
            s_hdr.count <= EEPROM_LOG_MAX_RECORDS &&
            s_hdr.head  <  EEPROM_LOG_MAX_RECORDS) {
            for (uint8_t i = 0U; i < s_hdr.count; i++) {
                uint16_t addr = ADDR_RECORDS_BASE + ((uint16_t)i * sizeof(EepromFaultRecord_t));
                HAL_I2C_Mem_Read(s_hi2c, AT24C32_I2C_ADDR, addr,
                                 I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_records[i],
                                 sizeof(EepromFaultRecord_t), 50U);
            }
            return;
        }
    }

    /* First boot or uninitialized EEPROM: format header */
    s_hdr.magic     = EEPROM_LOG_MAGIC;
    s_hdr.count     = 0U;
    s_hdr.head      = 0U;
    s_hdr.total_seq = 0U;
    s_hdr.crc32     = calc_hdr_crc(&s_hdr);

    HAL_I2C_Mem_Write(s_hi2c, AT24C32_I2C_ADDR, ADDR_HEADER,
                      I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_hdr,
                      sizeof(s_hdr), 50U);
    HAL_Delay(6U);
}

/* Safe to call from StartSafetyTask (5 ms): RAM update only, zero I2C blocking */
void EEPROM_Log_QueueFault(uint8_t event_id, uint8_t yr, uint8_t mo, uint8_t dy,
                           uint8_t hr, uint8_t mn, uint8_t sc) {
    uint8_t idx = (uint8_t)s_hdr.head;
    s_hdr.total_seq++;

    EepromFaultRecord_t rec = {
        .seq      = s_hdr.total_seq,
        .event_id = event_id,
        .year     = yr,
        .month    = mo,
        .day      = dy,
        .hour     = hr,
        .min      = mn,
        .sec      = sc,
        .reserved = {0}
    };
    rec.crc8 = calc_crc8((const uint8_t *)&rec, sizeof(rec) - 1U);

    s_records[idx]     = rec;
    s_last_written_idx = idx;
    s_hdr.head         = (uint16_t)((idx + 1U) % EEPROM_LOG_MAX_RECORDS);
    if (s_hdr.count < EEPROM_LOG_MAX_RECORDS) {
        s_hdr.count++;
    }
    s_hdr.crc32 = calc_hdr_crc(&s_hdr);
    s_dirty     = true;
}

/* Call from StartCommTask (10 ms): writes dirty record + header to AT24C32 */
void EEPROM_Log_Service_10ms(void) {
    if (!s_dirty || s_hi2c == NULL) {
        return;
    }
    s_dirty = false;

    uint8_t  idx  = s_last_written_idx;
    uint16_t addr = ADDR_RECORDS_BASE + ((uint16_t)idx * sizeof(EepromFaultRecord_t));

    if (HAL_I2C_Mem_Write(s_hi2c, AT24C32_I2C_ADDR, addr,
                          I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_records[idx],
                          sizeof(EepromFaultRecord_t), 50U) == HAL_OK) {
        osDelay(6U); /* Wait for AT24C32 5 ms page write cycle */
        HAL_I2C_Mem_Write(s_hi2c, AT24C32_I2C_ADDR, ADDR_HEADER,
                          I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_hdr,
                          sizeof(s_hdr), 50U);
        osDelay(6U);
    }
}

void EEPROM_Log_DumpUART(void) {
    if (s_huart == NULL) {
        return;
    }
    char line[96];
    int len = snprintf(line, sizeof(line),
                       "\r\n=== NON-VOLATILE EEPROM FAULT LOG (%u records) ===\r\n",
                       s_hdr.count);
    HAL_UART_Transmit(s_huart, (uint8_t *)line, (uint16_t)len, 100U);

    if (s_hdr.count == 0U) {
        const char *empty = "  (No stored faults)\r\n";
        HAL_UART_Transmit(s_huart, (uint8_t *)empty, (uint16_t)strlen(empty), 100U);
        return;
    }

    uint8_t start = (s_hdr.count == EEPROM_LOG_MAX_RECORDS) ? (uint8_t)s_hdr.head : 0U;
    for (uint8_t i = 0U; i < s_hdr.count; i++) {
        uint8_t idx = (uint8_t)((start + i) % EEPROM_LOG_MAX_RECORDS);
        const EepromFaultRecord_t *r = &s_records[idx];
        uint8_t valid = (r->crc8 == calc_crc8((const uint8_t *)r, sizeof(*r) - 1U)) ? 1U : 0U;

        len = snprintf(line, sizeof(line),
                       "  [#%lu] 20%02u-%02u-%02u %02u:%02u:%02u | %s%s\r\n",
                       (unsigned long)r->seq, r->year, r->month, r->day,
                       r->hour, r->min, r->sec, event_name(r->event_id),
                       valid ? "" : " [CRC_ERR]");
        HAL_UART_Transmit(s_huart, (uint8_t *)line, (uint16_t)len, 100U);
    }
}

void EEPROM_Log_Clear(void) {
    memset(s_records, 0, sizeof(s_records));
    s_hdr.magic     = EEPROM_LOG_MAGIC;
    s_hdr.count     = 0U;
    s_hdr.head      = 0U;
    s_hdr.total_seq = 0U;
    s_hdr.crc32     = calc_hdr_crc(&s_hdr);
    s_dirty         = false;

    HAL_StatusTypeDef st = HAL_ERROR;
    if (s_hi2c != NULL) {
        for (uint8_t attempt = 0U; attempt < 10U; attempt++) {
            st = HAL_I2C_Mem_Write(s_hi2c, AT24C32_I2C_ADDR, ADDR_HEADER,
                                   I2C_MEMADD_SIZE_16BIT, (uint8_t *)&s_hdr,
                                   sizeof(s_hdr), 50U);
            if (st == HAL_OK) {
                osDelay(6U);
                break;
            }
            osDelay(5U);
        }
    }
    if (s_huart != NULL) {
        const char *msg = (st == HAL_OK)
            ? "\r\n[EEPROM] Non-volatile fault log erased.\r\n"
            : "\r\n[EEPROM] Erase failed (I2C busy).\r\n";
        HAL_UART_Transmit(s_huart, (uint8_t *)msg, (uint16_t)strlen(msg), 100U);
    }
}
