/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "contactor_fsm.h"
#include "rtc_logger.h"
#include "can_if.h"
#include "eeprom_log.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DS3231_ADDR (0x68 << 1)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan;

I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;

UART_HandleTypeDef huart1;

osThreadId safety_monitorHandle;
uint32_t defaultTaskBuffer[ 256 ];
osStaticThreadDef_t defaultTaskControlBlock;
osThreadId comm_taskHandle;
uint32_t myTask02Buffer[ 256 ];
osStaticThreadDef_t myTask02ControlBlock;
osThreadId diag_taskHandle;
uint32_t myTask03Buffer[ 384 ];
osStaticThreadDef_t myTask03ControlBlock;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_CAN_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_IWDG_Init(void);
void StartSafetyMonitor(void const * argument);
void StartCommTask(void const * argument);
void StartDiagTask(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct {
    uint32_t last_cycles;
    uint32_t min_us;
    uint32_t max_us;
    uint64_t sum_us;
    uint32_t count;
} TaskTiming_t;

static volatile TaskTiming_t timing_safety = {0, 0xFFFFFFFF, 0, 0, 0};
static volatile TaskTiming_t timing_comm   = {0, 0xFFFFFFFF, 0, 0, 0};
static volatile TaskTiming_t timing_diag   = {0, 0xFFFFFFFF, 0, 0, 0};

static void dwt_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void record_period(volatile TaskTiming_t *t) {
    uint32_t now = DWT->CYCCNT;
    if (t->last_cycles != 0) {
        uint32_t delta_us = (now - t->last_cycles) / 72U; // 72 MHz Blue Pill clock
        if (delta_us < t->min_us) t->min_us = delta_us;
        if (delta_us > t->max_us) t->max_us = delta_us;
        t->sum_us += delta_us;
        t->count++;
    }
    t->last_cycles = now;
}
//777
static void record_exec_time(volatile TaskTiming_t *t, uint32_t start_cycles) {
    uint32_t elapsed_us = (DWT->CYCCNT - start_cycles) / 72U; // 72 MHz SYSCLK
    if (elapsed_us < t->min_us) t->min_us = elapsed_us;
    if (elapsed_us > t->max_us) t->max_us = elapsed_us;
    t->sum_us += elapsed_us;
    t->count++;
}
//777
static volatile bool         g_cmd_close  = false;
static volatile bool         g_cmd_open   = false;
static volatile bool         g_cmd_reset  = false;
//222
static volatile bool g_cmd_dump_log = false;
//2222
static volatile bool         g_bms_fault  = false;
static volatile uint32_t     g_v_pack_mv  = 3300UL; // 3.3V bench pot scale (overridden by CAN in Step C7)
static volatile FsmOutputs_t g_fsm_status = {0};
static volatile uint32_t     g_last_adc_mv = 0U;

//3333
static volatile CanTelemetry_t g_can_telem = {0};
static volatile CanBusState_t  g_can_state = {0};
//3333

//444444
extern IWDG_HandleTypeDef hiwdg;
static volatile uint32_t g_comm_heartbeat = 0U;
//444444

//5555

//static volatile bool g_cmd_dump_log     = false;
static volatile bool g_cmd_clear_eeprom = false;

//5555
//6666
static volatile uint32_t g_estop_trigger_cyc = 0U;
//6666


//888
#define UART_RX_BUF_SIZE 64U
static volatile char    s_uart_rx_buf[UART_RX_BUF_SIZE];
static volatile uint8_t s_uart_rx_head = 0U;
static volatile uint8_t s_uart_rx_tail = 0U;

static void Process_Uart_Commands(UART_HandleTypeDef *huart) {
    static char    line[48];
    static uint8_t pos = 0U;

    while (s_uart_rx_tail != s_uart_rx_head) {
        char c = s_uart_rx_buf[s_uart_rx_tail];
        s_uart_rx_tail = (uint8_t)((s_uart_rx_tail + 1U) % UART_RX_BUF_SIZE);

        if (c == '\r' || c == '\n') {
            if (pos > 0U) {
                line[pos] = '\0';
                pos = 0U;

                unsigned int yr, mo, dy, hr, mn, sc;
                char resp[96];
                if (sscanf(line, "TIME %u-%u-%u %u:%u:%u", &yr, &mo, &dy, &hr, &mn, &sc) == 6) {
                    if (yr >= 2000U && yr <= 2099U && mo >= 1U && mo <= 12U &&
                        dy >= 1U && dy <= 31U && hr <= 23U && mn <= 59U && sc <= 59U &&
                        RTC_SetTime((uint16_t)yr, (uint8_t)mo, (uint8_t)dy,
                                    (uint8_t)hr, (uint8_t)mn, (uint8_t)sc)) {
                        int n = snprintf(resp, sizeof(resp),
                                         "\r\n[RTC] Time synced: %04u-%02u-%02u %02u:%02u:%02u\r\n",
                                         yr, mo, dy, hr, mn, sc);
                        HAL_UART_Transmit(huart, (uint8_t *)resp, (uint16_t)n, 100U);
                    } else {
                        const char *err = "\r\n[RTC] Invalid date/time or I2C write failed.\r\n";
                        HAL_UART_Transmit(huart, (uint8_t *)err, (uint16_t)strlen(err), 100U);
                    }
                } else if (strcmp(line, "TIME?") == 0) {
                    RtcTimestamp_t now = RTC_GetTime();
                    int n = snprintf(resp, sizeof(resp),
                                     "\r\n[RTC] Current: %04u-%02u-%02u %02u:%02u:%02u%s\r\n",
                                     now.year, now.month, now.day, now.hour, now.min, now.sec,
                                     now.rtc_valid ? "" : " (NO_RTC)");
                    HAL_UART_Transmit(huart, (uint8_t *)resp, (uint16_t)n, 100U);
                }
            }
        } else if (pos < (sizeof(line) - 1U)) {
            line[pos++] = c;
        }
    }
}
//8888
static void write_contactor_outputs(bool neg, bool pre, bool pos) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, neg ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, pre ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, pos ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint32_t read_adc_mv_fast(void) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 1);
    uint32_t raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return (raw * 3300UL) / 4095UL;
}

static char scan_keypad_nonblocking(void) {
    const char keymap[4][4] = {
        {'1', '2', '3', 'A'},
        {'4', '5', '6', 'B'},
        {'7', '8', '9', 'C'},
        {'*', '0', '#', 'D'}
    };
    const uint16_t row_pins[4] = {GPIO_PIN_2, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5};
    const uint16_t col_pins[4] = {GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_10, GPIO_PIN_11};

    for (int r = 0; r < 4; r++) {
        for (int i = 0; i < 4; i++) {
            HAL_GPIO_WritePin(GPIOA, row_pins[i], (i == r) ? GPIO_PIN_RESET : GPIO_PIN_SET);
        }
        for (volatile int d = 0; d < 40; d++) { __NOP(); } // ~2 us settle time
        for (int c = 0; c < 4; c++) {
            if (HAL_GPIO_ReadPin(GPIOB, col_pins[c]) == GPIO_PIN_RESET) {
                return keymap[r][c];
            }
        }
    }
    return '\0';
}

/* Hardware E-Stop EXTI0 ISR: immediately cuts all contactor coils in < 5 us */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0) {
    	g_estop_trigger_cyc = DWT->CYCCNT;
        write_contactor_outputs(false, false, false);
    }
}
/*static char scan_keypad(void) {
    const char keymap[4][4] = {
        {'1', '2', '3', 'A'},
        {'4', '5', '6', 'B'},
        {'7', '8', '9', 'C'},
        {'*', '0', '#', 'D'}
    };
    GPIO_TypeDef* row_ports[4] = {GPIOA, GPIOA, GPIOA, GPIOA};
    uint16_t row_pins[4]       = {GPIO_PIN_2, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5};
    GPIO_TypeDef* col_ports[4] = {GPIOB, GPIOB, GPIOB, GPIOB};
    uint16_t col_pins[4]       = {GPIO_PIN_8, GPIO_PIN_9, GPIO_PIN_10, GPIO_PIN_11};

    for (int r = 0; r < 4; r++) {
        // Drive all rows HIGH, then pull active row LOW
        for (int i = 0; i < 4; i++) {
            HAL_GPIO_WritePin(row_ports[i], row_pins[i], (i == r) ? GPIO_PIN_RESET : GPIO_PIN_SET);
        }
        HAL_Delay(1);
        for (int c = 0; c < 4; c++) {
            if (HAL_GPIO_ReadPin(col_ports[c], col_pins[c]) == GPIO_PIN_RESET) {
                return keymap[r][c];
            }
        }
    }
    return '-';
}
static uint16_t read_precharge_adc(void) {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint16_t val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

static uint8_t bcd_to_dec(uint8_t val) {
    return (uint8_t)(((val >> 4) * 10) + (val & 0x0F));
}*/
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_CAN_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_IWDG_Init();
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN 2 */
  /*char msg[160];

    // 1. Test contactor outputs individually (Main- -> Precharge -> Main+)
    uint16_t out_pins[3] = {GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15};
    for (int i = 0; i < 3; i++) {
        HAL_GPIO_WritePin(GPIOB, out_pins[i], GPIO_PIN_SET);
        HAL_Delay(400);
        HAL_GPIO_WritePin(GPIOB, out_pins[i], GPIO_PIN_RESET);
        HAL_Delay(150);
    }

    // 2. Check DS3231 presence on I2C1
    HAL_StatusTypeDef rtc_ok = HAL_I2C_IsDeviceReady(&hi2c1, DS3231_ADDR, 3, 50);
    snprintf(msg, sizeof(msg), "\r\n=== Step C3 Bring-Up ===\r\nDS3231 I2C: %s\r\n",
             (rtc_ok == HAL_OK) ? "FOUND (0x68)" : "NOT FOUND");
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);*/
  dwt_init();
  ContactorFSM_Init();
  //2222
  FaultLog_Init(&hi2c1);
    // Optional: uncomment once to set DS3231 date/time, then re-comment so battery keeps time
    // RTC_SetTime(2026, 11, 17, 18, 45, 0);
  //2222
  //3333
  CAN_IF_Init(&hcan);
  //33333
  write_contactor_outputs(false, false, false);
  /* USER CODE END 2 */
  //4444444
  /* Freeze IWDG only when halted at an ST-Link debug breakpoint */
    __HAL_DBGMCU_FREEZE_IWDG();

    /* Check if MCU rebooted due to an IWDG watchdog timeout */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) {
        __HAL_RCC_CLEAR_RESET_FLAGS();
        const char *wdg_msg = "\r\n[BOOT WARNING] Recovered from IWDG Watchdog Reset!\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t *)wdg_msg, strlen(wdg_msg), 100);
    } else {
        __HAL_RCC_CLEAR_RESET_FLAGS();
    }

    /* Refresh IWDG right before starting the FreeRTOS scheduler */
    HAL_IWDG_Refresh(&hiwdg);
    //444444
    //55555
    EEPROM_Log_Init(&hi2c1, &huart1);
    //5555


  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of safety_monitor */
  osThreadStaticDef(safety_monitor, StartSafetyMonitor, osPriorityRealtime, 0, 256, defaultTaskBuffer, &defaultTaskControlBlock);
  safety_monitorHandle = osThreadCreate(osThread(safety_monitor), NULL);

  /* definition and creation of comm_task */
  osThreadStaticDef(comm_task, StartCommTask, osPriorityNormal, 0, 256, myTask02Buffer, &myTask02ControlBlock);
  comm_taskHandle = osThreadCreate(osThread(comm_task), NULL);

  /* definition and creation of diag_task */
  osThreadStaticDef(diag_task, StartDiagTask, osPriorityLow, 0, 384, myTask03Buffer, &myTask03ControlBlock);
  diag_taskHandle = osThreadCreate(osThread(diag_task), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
    	/*uint8_t aux1 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    	    uint8_t aux2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);
    	    uint8_t aux3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    	    uint8_t estop = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET) ? 1 : 0;
    	    uint16_t adc_raw = read_precharge_adc();
    	    uint32_t adc_mv = (adc_raw * 3300UL) / 4095UL;
    	    char key = scan_keypad();

    	    uint8_t rtc_buf[3] = {0};
    	    HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, rtc_buf, 3, 50);

    	    snprintf(msg, sizeof(msg),
    	             "RTC %02u:%02u:%02u | Aux:[%u %u %u] | EStop:%u | ADC:%4lumV | Key:%c\r\n",
    	             bcd_to_dec(rtc_buf[2] & 0x3F), bcd_to_dec(rtc_buf[1]), bcd_to_dec(rtc_buf[0] & 0x7F),
    	             aux1, aux2, aux3, estop, adc_mv, key);
    	    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

    	    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    	    HAL_Delay(500);*/

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 4;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_15TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA2 PA3 PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB10 PB11 PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE BEGIN 4 */
void USART1_IRQHandler(void) {
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        char ch = (char)(USART1->DR & 0xFFU);
        uint8_t next = (uint8_t)((s_uart_rx_head + 1U) % UART_RX_BUF_SIZE);
        if (next != s_uart_rx_tail) {
            s_uart_rx_buf[s_uart_rx_head] = ch;
            s_uart_rx_head = next;
        }
    }
}
/* USER CODE END 4 */
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartSafetyMonitor */
/**
  * @brief  Function implementing the safety_monitor thread.
  * @param  argument: Not used
  * @retval None
  */
void StartSafetyMonitor(void const * argument)
{
  /* USER CODE BEGIN StartSafetyMonitor */
	TickType_t last_wake = xTaskGetTickCount();
	  const TickType_t period = pdMS_TO_TICKS(5);

	  for(;;)
	  {
		  uint32_t cyc_start = DWT->CYCCNT;
	   // record_period(&timing_safety);
//3333
	    uint32_t raw_adc_mv = read_adc_mv_fast();
	        uint32_t scaled_bus_mv = (uint32_t)(((uint64_t)raw_adc_mv * g_v_pack_mv) / 3300ULL);

	        bool aux_neg = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET);
	        bool aux_pre = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET);
	        bool aux_pos = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET);
	        bool estop   = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET);

	        FsmInputs_t in = {
	            .cmd_close = g_cmd_close,
	            .cmd_open  = g_cmd_open,
	            .cmd_reset = g_cmd_reset,
	            .estop     = estop,
	            .bms_fault = g_bms_fault,
	            .aux_neg   = aux_neg,
	            .aux_pre   = aux_pre,
	            .aux_pos   = aux_pos,
	            .v_adc_mv  = scaled_bus_mv,
	            .v_pack_mv = g_v_pack_mv
	        };
	    //3333
	   /* FsmInputs_t in = {
	        .cmd_close = g_cmd_close,
	        .cmd_open  = g_cmd_open,
	        .cmd_reset = g_cmd_reset,
	        .estop     = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET),
	        .bms_fault = g_bms_fault,
	        .aux_neg   = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET),
	        .aux_pre   = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET),
	        .aux_pos   = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET),
	        .v_adc_mv  = read_adc_mv_fast(),
	        .v_pack_mv = g_v_pack_mv
	    };*/

	        /* Consume one-shot command pulses */
	        	    g_cmd_close = false;
	        	    g_cmd_open  = false;
	        	    g_cmd_reset = false;

	        	    uint32_t step_start_cyc = DWT->CYCCNT;
	        	    FsmOutputs_t out = ContactorFSM_Step(&in, 5U);
	        	    write_contactor_outputs(out.out_neg, out.out_pre, out.out_pos);
	        	    uint32_t step_exec_us = (DWT->CYCCNT - step_start_cyc) / 72U;

	        	    //22222
	        	    static ContactorState_t prev_state = STATE_OFF;
	        	    static bool             prev_weld  = false;
	        	    static bool             prev_tmo   = false;

	        	    if (out.weld_fault && !prev_weld) {
	        	        uint32_t trip_us = 20000U + step_exec_us;   /* 20 ms debounce + FSM step */
	        	        FaultLog_PushFromSafety(FAULT_EVT_CONTACTOR_WELD, out.state, in.v_adc_mv, trip_us);
	        	    }
	        	    if (out.precharge_timeout && !prev_tmo) {
	        	        uint32_t trip_us = 500000U + step_exec_us;  /* 500 ms timeout + FSM step */
	        	        FaultLog_PushFromSafety(FAULT_EVT_PRECHARGE_TIMEOUT, out.state, in.v_adc_mv, trip_us);
	        	    }
	        	    if (out.state == STATE_EMERGENCY_OPEN && prev_state != STATE_EMERGENCY_OPEN) {
	        	        FaultEventCode_t crit_code = in.estop ? FAULT_EVT_ESTOP : FAULT_EVT_BMS_CRITICAL;
	        	        uint32_t trip_us = step_exec_us;
	        	        if (in.estop && g_estop_trigger_cyc != 0U) {
	        	            trip_us = (DWT->CYCCNT - g_estop_trigger_cyc) / 72U;
	        	            g_estop_trigger_cyc = 0U;
	        	        }
	        	        FaultLog_PushFromSafety(crit_code, out.state, in.v_adc_mv, trip_us);
	        	    }

	        prev_state = out.state;
	        prev_weld  = out.weld_fault;
	        prev_tmo   = out.precharge_timeout;
///////2222
	    g_fsm_status  = out;
	    g_last_adc_mv = in.v_adc_mv;

	    //333333
	    g_can_telem.fsm      = out;
	        g_can_telem.aux_neg  = aux_neg;
	        g_can_telem.aux_pre  = aux_pre;
	        g_can_telem.aux_pos  = aux_pos;
	        g_can_telem.estop    = estop;
	        g_can_telem.v_adc_mv = raw_adc_mv;
	    //333333


	    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

	    ///444444
	    static uint32_t s_last_comm_hb   = 0U;
	    static uint16_t s_comm_stale_ms  = 0U;

	    if (g_comm_heartbeat != s_last_comm_hb) {
	        s_last_comm_hb  = g_comm_heartbeat;
	        s_comm_stale_ms = 0U;
	    } else {
	        s_comm_stale_ms += 5U;
	    }

	    /* Kick IWDG only if SafetyTask is running AND CommTask responded within 50 ms */
	    if (s_comm_stale_ms < 50U) {
	        HAL_IWDG_Refresh(&hiwdg);
	    }
	    //44444
	    record_exec_time(&timing_safety, cyc_start);//7777

	    //777
	    vTaskDelayUntil(&last_wake, period);
	  }
  /*TickType_t last_wake = xTaskGetTickCount();
 // const TickType_t period = pdMS_TO_TICKS(5);

  for(;;)
  {
    //record_period(&timing_safety);
   // HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
   // vTaskDelayUntil(&last_wake, period);
  }*/
  /* USER CODE END StartSafetyMonitor */
}
/* USER CODE END Header_StartSafetyMonitor */


/* USER CODE BEGIN Header_StartCommTask */
/**
* @brief Function implementing the comm_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCommTask */
void StartCommTask(void const * argument)
{
  /* USER CODE BEGIN StartCommTask */
	//3333
	TickType_t last_wake = xTaskGetTickCount();
	  const TickType_t period = pdMS_TO_TICKS(10);
	  char prev_key = '\0';

	  for(;;)
	  {
	    record_period(&timing_comm);

	    //4444
	    g_comm_heartbeat++;
//4444
	    char key = scan_keypad_nonblocking();
	    if (key != '\0' && prev_key == '\0') {
	        if      (key == 'A') g_cmd_close    = true;
	        else if (key == 'B') g_cmd_open     = true;
	        //555
	        else if (key == '*') g_cmd_clear_eeprom = true;
	        //5555
	        else if (key == 'C') g_cmd_dump_log = true;
	        else if (key == 'D') {
	            g_cmd_reset = true;
	            CAN_IF_ResetTimeout();
	        }
	    }
	    ///44444
	    /* Press '#' on the 4x4 keypad to simulate a firmware hang and test IWDG reset */
	        if (key == '#') {
	            const char *hang_msg = "\r\n[TEST] Simulating firmware hang (while(1))...\r\n";
	            HAL_UART_Transmit(&huart1, (uint8_t *)hang_msg, strlen(hang_msg), 50);
	            while (1) {
	                /* Intentional lockup to verify ~100 ms IWDG reset */
	            }
	        }

	        /* ... rest of your CommTask and osDelay(10) ... */
	    //44444
	    prev_key = key;

	    CanTelemetry_t telem_snap = g_can_telem;
	    CanBusState_t  can_st     = CAN_IF_Process_10ms(&telem_snap);

	    if (can_st.cmd_close) g_cmd_close = true;
	    if (can_st.cmd_open)  g_cmd_open  = true;
	    if (can_st.cmd_reset) g_cmd_reset = true;

	    g_bms_fault = can_st.bms_fault;
	    g_v_pack_mv = can_st.v_pack_mv;
	    g_can_state = can_st;

	    vTaskDelayUntil(&last_wake, period);

	//33333
	/*TickType_t last_wake = xTaskGetTickCount();
	  const TickType_t period = pdMS_TO_TICKS(10);
	  char prev_key = '\0';

	  for(;;)
	  {
	    record_period(&timing_comm);

	    char key = scan_keypad_nonblocking();
	    if (key != '\0' && prev_key == '\0') { // Rising-edge key press
	            if      (key == 'A') g_cmd_close    = true;
	            else if (key == 'B') g_cmd_open     = true;
	            else if (key == 'C') g_cmd_dump_log = true;
	            else if (key == 'D') g_cmd_reset    = true;
	        }*/
	 /*   if (key != '\0' && prev_key == '\0') { // Rising-edge key press
	        if      (key == 'A') g_cmd_close = true;
	        else if (key == 'B') g_cmd_open  = true;
	        else if (key == 'D') g_cmd_reset = true;
	    }*/
	    prev_key = key;

	    //5555
	   // EEPROM_Log_QueueFault(event_id, dt.year, dt.month, dt.date, dt.hours, dt.minutes, dt.seconds);
	    //5555

	    vTaskDelayUntil(&last_wake, period);

	  }
 /* TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // 10 ms period

  for(;;)
  {
    record_period(&timing_comm);
    vTaskDelayUntil(&last_wake, period);
  }*/
  /* USER CODE END StartCommTask */
}

/* USER CODE BEGIN Header_StartDiagTask */
/**
* @brief Function implementing the diag_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDiagTask */
void StartDiagTask(void const * argument)
{
  /* USER CODE BEGIN StartDiagTask */
	/* USER CODE BEGIN StartDiagTask */
	  TickType_t last_wake = xTaskGetTickCount();
	  const TickType_t period = pdMS_TO_TICKS(100);
	  uint32_t tick_div = 0;
	  char msg[180];

	  for(;;)
	  {
	    record_period(&timing_diag);

	    /* Immediately timestamp & log any newly occurred fault */
	    FaultLog_ProcessPending(&huart1);
//888
	    /* Service WebSerial commands (TIME YYYY-MM-DD HH:MM:SS / TIME?) */
	        Process_Uart_Commands(&huart1);

	        /* Apply any pending CAN 0x300 time sync frame */
	        CanTimeSync_t can_ts;
	        if (CAN_IF_ConsumeTimeSync(&can_ts)) {
	          RTC_SetTime(can_ts.year, can_ts.month, can_ts.day,
	                      can_ts.hour, can_ts.min, can_ts.sec);
	        }
//888
	    /* Dump full fault ring buffer when keypad 'C' is pressed */
	    if (g_cmd_dump_log) {
	      g_cmd_dump_log = false;
	      FaultLog_DumpToUart(&huart1);
	    }
	    //5555
	    	    /* Erase non-volatile EEPROM fault log when keypad '*' is pressed */
	    	    if (g_cmd_clear_eeprom) {
	    	      g_cmd_clear_eeprom = false;
	    	      EEPROM_Log_Clear();
	    	    }
	    //5555

	    if (++tick_div >= 10U) { // Periodic 1.0 s status heartbeat
	      tick_div = 0;
	      FsmOutputs_t st = g_fsm_status;
	      uint32_t s_avg = timing_safety.count ? (uint32_t)(timing_safety.sum_us / timing_safety.count) : 0;
//3333
	      CanBusState_t cst = g_can_state;
	            snprintf(msg, sizeof(msg),
	                     "State:%-14s | Out:%u%u%u | ADC:%4lumV | BMS:%u | CAN[RX:%lu TX:%lu] | Safety:%luus\r\n",
	                     ContactorFSM_StateName(st.state),
	                     st.out_neg, st.out_pre, st.out_pos,
	                     g_last_adc_mv, cst.bms_fault, cst.rx_count, cst.tx_count, s_avg);
	      ///33333



	     /* snprintf(msg, sizeof(msg),
	               "State:%-14s | Out[N/P/+]:%u%u%u | ADC:%4lumV | Weld:%u Tmo:%u | SafetyAvg:%luus\r\n",
	               ContactorFSM_StateName(st.state),
	               st.out_neg, st.out_pre, st.out_pos,
	               g_last_adc_mv, st.weld_fault, st.precharge_timeout, s_avg);*/
	      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
	    }

	    vTaskDelayUntil(&last_wake, period);
	  }
  /* USER CODE END StartDiagTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM4 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {

  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
