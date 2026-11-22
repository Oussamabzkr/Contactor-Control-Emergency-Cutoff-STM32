#ifndef EEPROM_LOG_H
#define EEPROM_LOG_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define EEPROM_LOG_MAX_RECORDS  16U

typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint8_t  event_id;
    uint8_t  year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
    uint8_t  reserved[4];
    uint8_t  crc8;
} EepromFaultRecord_t; /* Exactly 16 bytes (2 records per 32-byte EEPROM page) */

void EEPROM_Log_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart);
void EEPROM_Log_QueueFault(uint8_t event_id, uint8_t yr, uint8_t mo, uint8_t dy,
                           uint8_t hr, uint8_t mn, uint8_t sc);
void EEPROM_Log_Service_10ms(void);
void EEPROM_Log_DumpUART(void);
void EEPROM_Log_Clear(void);

#endif /* EEPROM_LOG_H */