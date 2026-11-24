```mermaid
flowchart LR
    subgraph F407["Devebox STM32F407 (BMS Simulator Node)"]
        F407_UI["WK_UP: Close/Open/Reset<br/>K0: BMS Fault   K1: Pause CAN<br/>D2: Fault LED   D3: Heartbeat"]
        F407_CAN["CAN1 Controller"]
    end

    subgraph BUS["500 kbit/s CAN Bus (120Ω Terminated)"]
        T1["CAN Transceiver 1"]
        T2["CAN Transceiver 2"]
        F407_CAN --- T1
        T1 <-->|"CANH / CANL / GND"| T2
    end

    subgraph BP["STM32F103 Blue Pill (Contactor Controller)"]
        BP_CAN["CAN1"]
        BP_FSM["Safety & FSM (5 ms)<br/>IWDG Supervised"]
        BP_I2C["I2C1 Bus"]
        BP_UART["USART1 (115200 baud)"]
        T2 --- BP_CAN
    end

    subgraph IO["Field I/O & HMI"]
        OUT["PB13: Main Neg<br/>PB14: Precharge<br/>PB15: Main Pos"]
        IN["PB3..PB5: Aux Feedback<br/>PA0: E-Stop (EXTI0)<br/>PA1: Bus ADC Pot"]
        KEY["4x4 Keypad<br/>Rows: PA2..PA5 | Cols: PB8..PB11"]
        MEM["DS3231 RTC (0x68)<br/>AT24C32 EEPROM (0x57)"]
        PC["Serial Monitor / Logger"]
    end

    BP_FSM --> OUT
    IN --> BP_FSM
    KEY --> BP_FSM
    BP_I2C <--> MEM
    BP_UART --> PC
```
