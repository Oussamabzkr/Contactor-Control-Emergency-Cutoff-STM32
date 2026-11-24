# Item Definition and System Requirements Specification: Contactor Control

## 1. System Overview & Item Definition

The **Contactor Controller** is an embedded ECU responsible for safe high-voltage (HV) battery connection sequencing, continuous fault monitoring, auxiliary feedback validation, and immediate emergency isolation.

### Hardware & Subsystems

* **Controller Board**: STM32F103C8T6 (Blue Pill, ARM Cortex-M3 @ 72 MHz) running FreeRTOS with static memory allocation.

* **BMS Data Source**: STM32F407VET6 (Devebox) transmitting pack voltage, and fault flags over a CAN bus.

* **Actuators**: 3 contactor control outputs (Main Negative, Precharge, Main Positive) driven via low-voltage relays/LEDs.

* **Auxiliary Feedback**: 3 digital inputs connected to switches representing auxiliary physical contacts for weld and driver failure detection.

* **Precharge Voltage Sense**: Analog input (ADC) sampling a potentiometer to simulate load capacitor voltage rise.

* **User Interface**: 4x4 Keypad providing manual driver commands (`CLOSE`, `OPEN`, `RESET`).

* **Safety Input**: Dedicated Emergency Stop physical switch.

* **RTC & Diagnostic Logging**: DS3231 RTC module connected via I2C to provide real-time timestamps for fault logging over UART (USART1).

## 2. Safety Architecture
| Safety Goal ID | Safety Goal Description | ASIL (Ref) | Safe State | Max Fault Handling Time Interval (FHTI) |
| :--- | :--- | :--- | :--- | :--- |
| **SG-1** | Prevent high-voltage inrush current arcing and capacitor damage by enforcing controlled precharge. | ASIL C | De-energize all contactors (`STATE_FAULT` / `Out:000`) | $500\text{ ms}$ |
| **SG-2** | Detect contactor welding or auxiliary feedback contact mechanical mismatch. | ASIL D | De-energize all contactors (`STATE_FAULT` / `Out:000`) | $5\text{ ms}$ (1 RTOS cycle) |
| **SG-3** | Achieve immediate, low-latency contactor de-energization upon active Emergency Stop or critical BMS fault. | ASIL D | Hardware ISR cut / `STATE_EMERGENCY_OPEN` (`Out:000`) | $< 5\text{ }\mu\text{s}$ (E-Stop) / $\le 15\text{ ms}$ (BMS) |
| **SG-4** | Protect against loss of CAN communication or software lockup/deadlock. | ASIL C | De-energize all contactors (`STATE_EMERGENCY_OPEN` / IWDG Reset) | $250\text{ ms}$ (CAN) / $\sim 100\text{ ms}$ (IWDG) |

### Safety Goals

| Safety Goal ID | Description | Safe State Transition | Target FTTI | 
| ----- | ----- | ----- | ----- | 
| **SG-1** | De-energize high-voltage contactors immediately upon receiving an E-Stop request or critical BMS isolation fault. | `EMERGENCY_OPEN` | $\le 100\text{ ms}$ | 
| **SG-2** | Prevent closure of the Main Positive contactor if precharge voltage fails to achieve $\ge 90\%$ of pack voltage before timeout. | `FAULT` | $\le 100\text{ ms}$ | 
| **SG-3** | Detect contactor feedback mismatch (welded state) and lock out further closure attempts until system reset. | `FAULT` / `EMERGENCY_OPEN` | $\le 20\text{ ms}$ | 

## 4. Detailed System Requirements

### C-REQ-01: State Machine Execution

The controller shall implement a deterministic Finite State Machine (FSM) with five distinct states: `OFF`, `PRECHARGE`, `CLOSED`, `FAULT`, and `EMERGENCY_OPEN`.

* **Transitions**:

  * `OFF` $\rightarrow$ `PRECHARGE`: Triggered by Keypad `CLOSE` command when no active faults exist.

  * `PRECHARGE` $\rightarrow$ `CLOSED`: Triggered when $V_{precharge} \ge 90\% \times V_{pack}$ within $500\text{ ms}$.

  * `PRECHARGE` $\rightarrow$ `FAULT`: Triggered if precharge timeout ($500\text{ ms}$) elapses before reaching target voltage.

  * `CLOSED` $\rightarrow$ `OFF`: Triggered by Keypad `OPEN` command.

  * Any State $\rightarrow$ `EMERGENCY_OPEN`: Triggered by E-Stop switch press or critical BMS fault.

### C-REQ-02: Precharge Control & Sequencing

During the `PRECHARGE` state, the controller shall energize the Main Negative and Precharge contactor outputs simultaneously. The Main Positive contactor shall remain de-energized until the ADC reads $V_{precharge} \ge 90\% \times V_{pack}$.

### C-REQ-03: Aux Contact Weld Detection

The controller shall continuously evaluate the physical state of contactors by comparing GPIO output commands against auxiliary switch feedback inputs. If output state and feedback state disagree for longer than $20\text{ ms}$, a contactor weld/drive fault shall be latched and transition the system to `FAULT`.

### C-REQ-04: BMS CAN E2E Protection

The controller shall parse incoming BMS CAN frames adhering to S4 E2E protection protocol (4-bit rolling counter + AUTOSAR CRC-8 polynomial `0x1D`). Missing, repeated, or corrupted CAN frames occurring for 3 consecutive execution cycles ($30\text{ ms}$) shall trigger an immediate transition to `EMERGENCY_OPEN`.

### C-REQ-05: Keypad Driver Interface

The controller shall poll the 4x4 keypad to process user commands:

* **Key 'A' (`CLOSE`)**: Initiates precharge sequence if system is in `OFF` state.

* **Key 'B' (`OPEN`)**: Gracefully opens contactors in reverse order.

* **Key 'D' (`RESET`)**: Clears latched `FAULT` state if fault conditions are no longer active.

* Commands to close contactors shall be ignored while the system is in `FAULT` or `EMERGENCY_OPEN`.

### C-REQ-06: Task Supervision & Watchdog

The high-priority FreeRTOS `safety_task` ($5\text{ ms}$ period) shall service the Independent Watchdog (IWDG) hardware counter. If `safety_task` execution is starved or stalled for $>20\text{ ms}$, the IWDG shall reset the microcontroller, defaulting hardware pins to high-impedance safe state.

### C-REQ-07: Timestamped Fault Logging

Upon any state transition or fault detection event, the controller shall query the DS3231 RTC over I2C and transmit a structured ASCII text log over UART1. The log line format shall be:
`[YYYY-MM-DD HH:MM:SS] STATE_CHANGE: <OLD_STATE> -> <NEW_STATE> | REASON: <CAUSE>`

### C-REQ-08: Static Memory Management

All FreeRTOS tasks (`safety_monitor`, `comm_task`, `diag_task`), queues, timers, and semaphores must be allocated statically in memory (`xTaskCreateStatic`). Dynamic memory allocation (`malloc`, `pvPortMalloc`) is strictly prohibited.
