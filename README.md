# Contactor-Control & Emergency-Cutoff system using STM32

A deterministic, safety-critical High-Voltage (HV) Battery Junction Box (BJB) contactor controller built on **STM32F103C8T6 (Blue Pill)** with a **Devebox STM32F407VET6** Battery Management System (BMS) simulator over a **$500\text{ kbit/s}$ CAN bus**.

The firmware enforces precharge sequencing, auxiliary contact weld detection, hardware Emergency Stop (E-Stop) cutoff, dual-task Independent Watchdog (IWDG) supervision, DS3231 RTC fault timestamping, and CRC-protected non-volatile fault persistence in an AT24C32 EEPROM.

---

## 1. System Architecture

```text
+-----------------------------------+           500 kbit/s CAN           +-----------------------------------+
|      DEVEBOX STM32F407VET6        |         (CANH / CANL + 120R)       |     STM32F103C8T6 (BLUE PILL)     |
|        BMS & Vehicle Node         | <================================> |   HV Contactor Safety Controller  |
|                                   |   0x100: Pack V, BMS Fault, Cmds   |                                   |
| - WK_UP (PA0): Close/Open/Reset   |   0x200: FSM State, Aux, Bus V     | - FreeRTOS (5ms / 10ms / 100ms)   |
| - K0    (PE4): Inject BMS Fault   |                                    | - EXTI0 E-Stop (< 5 us Cutoff)    |
| - K1    (PE3): Pause CAN (Timeout)|                                    | - Supervised IWDG Hardware Reset  |
| - D3/D2 LEDs: Heartbeat & Fault   |                                    | - 4x4 Keypad & 115200 UART1 Log   |
+-----------------------------------+                                    +-----------------+-----------------+
                                                                                           | I2C1 (100 kHz)
                                                                           +---------------+---------------+
                                                                           |  DS3231 RTC (0x68) +          |
                                                                           |  AT24C32 4KB EEPROM (0x57)    |
                                                                           +-------------------------------+
```

### Key Safety & Real-Time Features
* **Deterministic Precharge & Contactor FSM:** Drives Main Negative (`OUT_NEG`), Precharge (`OUT_PRE`), and Main Positive (`OUT_POS`) contactors in strict sequence, requiring DC bus voltage to reach **$\ge 90\%$ of pack voltage within $500\text{ ms}$** before closing the main positive contactor.
* **Sub-5 $\mu\text{s}$ Hardware E-Stop:** `PA0` (`EXTI0` falling-edge interrupt) immediately de-energizes `PB13`–`PB15` in hardware ISR context before the next RTOS tick.
* **Contactor Weld & Feedback Supervision:** Continuously cross-checks physical auxiliary contacts (`PB3`–`PB5`) against commanded coil states to detect welded or stuck-open contacts.
* **Dual-Task Supervised IWDG Watchdog:** Hardware IWDG (`LSI` $40\text{ kHz}$, prescaler `/32`) is refreshed by the $5\text{ ms}$ real-time safety task **only** while both `StartSafetyMonitor` and `StartCommTask` remain alive and responsive (`< 50 ms` heartbeat staleness).
* **Non-Volatile Circular Fault Logger:** Captures faults lock-free in the $5\text{ ms}$ safety loop, timestamps them via the **DS3231 RTC (`0x68`)**, and commits 16-byte CRC8-protected records to the **AT24C32 EEPROM (`0x57`)**.

---

## 2. Hardware Pinout & Wiring

### STM32F103C8T6 (Blue Pill — Contactor Controller)

| Peripheral / Function | Pin(s) | Direction / Mode | Description |
| :--- | :--- | :--- | :--- |
| **Main Negative Coil (`OUT_NEG`)** | `PB13` | Output Push-Pull | Drives Main Negative contactor (`1` = Energized) |
| **Precharge Coil (`OUT_PRE`)** | `PB14` | Output Push-Pull | Drives Precharge relay (`1` = Energized) |
| **Main Positive Coil (`OUT_POS`)** | `PB15` | Output Push-Pull | Drives Main Positive contactor (`1` = Energized) |
| **Aux Contact Feedback** | `PB3`, `PB4`, `PB5` | Input Pull-Down | Mirror contacts for `NEG`, `PRE`, `POS` (`1` = Closed) |
| **Hardware E-Stop** | `PA0` | `EXTI0` Falling, Pull-Up | Active-Low E-Stop (`0` = Immediate hardware cutoff) |
| **DC Bus Voltage Sense** | `PA1` (`ADC1_IN1`) | Analog Input | $0\text{–}3.3\text{ V}$ ADC scaled dynamically to $0\text{–}400.0\text{ V}$ pack voltage |
| **4x4 Matrix Keypad Rows** | `PA2`–`PA5` | Output Push-Pull | Row scan lines `R1`–`R4` |
| **4x4 Matrix Keypad Cols** | `PB8`–`PB11` | Input Pull-Up | Column sense lines `C1`–`C4` |
| **CAN1 Transceiver** | `PA11` (RX), `PA12` (TX) | AF Push-Pull / Input | $500\text{ kbit/s}$ CAN (`VP230` @ $3.3\text{ V}$ or `TJA1050` @ $5\text{ V}$) |
| **I2C1 (RTC & EEPROM)** | `PB6` (SCL), `PB7` (SDA) | AF Open-Drain ($100\text{ kHz}$) | DS3231 (`0x68`) & AT24C32 (`0x57`) |
| **USART1 Diagnostic Console** | `PA9` (TX), `PA10` (RX) | AF Push-Pull / Input | $115200\text{ baud}$, 8N1 serial telemetry & fault dump |
| **RTOS Alive LED** | `PC13` | Output Push-Pull | Toggles every $5\text{ ms}$ safety cycle |

### Devebox STM32F407VET6 (BMS Simulator Node)

| Peripheral / Function | Pin(s) | Description |
| :--- | :--- | :--- |
| **CAN1 Transceiver** | `PD0` (RX), `PD1` (TX) | $500\text{ kbit/s}$ CAN bus interface (`120 }\Omega$` bus termination) |
| **`WK_UP` Button** | `PA0` | Sends remote Close / Open / Reset request over CAN (`0x100`) |
| **`K0` Button** | `PE4` | Toggles simulated BMS Critical Fault (`D2` LED indicator) |
| **`K1` Button** | `PE3` | Pauses/Resumes `0x100` CAN transmission to test heartbeat timeout |
| **Status LEDs** | `D3`, `D2` | `D3` blinks at $20\text{ Hz}$ during CAN TX; `D2` lights on BMS fault |

---

## 3. FreeRTOS Task Architecture

All tasks use **static memory allocation** (`osThreadStaticDef`) with `TIM4` configured as the HAL system tick source and ARM Cortex-M3 `DWT->CYCCNT` measuring execution determinism at $72\text{ MHz}$.

| Task Name | Priority | Period | Stack | Responsibilities |
| :--- | :--- | :--- | :--- | :--- |
| **`safety_monitor`** (`StartSafetyMonitor`) | `osPriorityRealtime` | $5\text{ ms}$ (`vTaskDelayUntil`) | $256\text{ words}$ | Fast ADC read, dynamic bus scaling, GPIO input sampling, `ContactorFSM_Step()`, coil output drive (`PB13`–`PB15`), lock-free fault queuing, and supervised `HAL_IWDG_Refresh()`. |
| **`comm_task`** (`StartCommTask`) | `osPriorityNormal` | $10\text{ ms}$ (`vTaskDelayUntil`) | $256\text{ words}$ | Increments `g_comm_heartbeat`, scans 4x4 keypad (rising-edge debounce), processes `CAN_IF_Process_10ms()` RX/TX frames and heartbeat timeout checks. |
| **`diag_task`** (`StartDiagTask`) | `osPriorityLow` | $100\text{ ms}$ (`vTaskDelayUntil`) | $384\text{ words}$ | Drains pending fault queue, reads DS3231 RTC (`0x68`), writes new records to AT24C32 EEPROM (`0x57`), executes UART log dumps (`'C'`) and EEPROM erase (`'*'`), prints $1.0\text{ s}$ status telemetry. |

---

## 4. CAN Bus Protocol (`500 kbit/s`)

* **Bit Timing:** $36\text{ MHz}$ APB1 clock, `Prescaler = 4`, `BS1 = 15 TQ`, `BS2 = 2 TQ`, `SJW = 1 TQ` $\rightarrow \frac{36\text{ MHz}}{4 \times (1 + 15 + 2)} = 500\text{ kbit/s}$.
* **Bus Recovery:** Hardware Automatic Bus-Off Management (`AutoBusOff = ENABLE`) and Automatic Retransmission (`AutoRetransmission = ENABLE`).

| CAN ID (11-Bit) | Direction | Rate | Payload & Protection Behavior |
| :--- | :--- | :--- | :--- |
| **`0x100`** | F407 BMS $\rightarrow$ Blue Pill | $20\text{ Hz}$ ($50\text{ ms}$) | **Pack Voltage** ($0\text{–}400,000\text{ mV}$), **BMS Critical Fault Flag**, and **Remote Close / Open / Reset** commands. Loss of `0x100` for **$> 250\text{ ms}$** triggers immediate `EMERGENCY_OPEN`. |
| **`0x200`** | Blue Pill $\rightarrow$ F407 BMS | $50\text{–}100\text{ Hz}$ | **FSM State** (`OFF`, `PRECHARGE`, `CLOSED`, `FAULT`, `EMERGENCY_OPEN`), **Coil States** (`PB13`–`PB15`), **Aux States**, **E-Stop / Weld Flags**, and **Scaled Bus Voltage**. |

---

## 5. Finite State Machine & Keypad Controls

### Contactor FSM Transitions
1. **`STATE_OFF` (`Out:000`):** All contactors open. Transitions to `STATE_PRECHARGE` on local (`'A'`) or CAN (`0x100`) close command when no faults or E-Stop are active.
2. **`STATE_PRECHARGE` (`Out:110`):** Closes `OUT_NEG` and `OUT_PRE`. If DC bus voltage reaches $\ge 90\%$ of pack voltage within $500\text{ ms}$, transitions to `STATE_CLOSED`; otherwise trips to `STATE_FAULT` (`PRECHARGE_TIMEOUT`).
3. **`STATE_CLOSED` (`Out:101`):** Energizes `OUT_POS` and opens `OUT_PRE`. Returns to `STATE_OFF` on open command (`'B'` or CAN).
4. **`STATE_FAULT` (`Out:000`):** Latched safe-open state triggered by `PRECHARGE_TIMEOUT` or `CONTACTOR_WELD`. Cleared back to `STATE_OFF` via `'D'` key or CAN Reset once fault conditions clear.
5. **`STATE_EMERGENCY_OPEN` (`Out:000`):** Highest-priority latched safe-open state triggered by hardware `E-Stop` (`PA0`), `BMS_CRITICAL_FAULT` (`0x100`), or CAN heartbeat loss ($> 250\text{ ms}$). Cannot be bypassed while E-Stop or BMS fault remains active.

### 4x4 Matrix Keypad Operator Interface

| Key | Action | System Behavior |
| :--- | :--- | :--- |
| **`A`** | Local Close Request | Initiates `OFF` $\rightarrow$ `PRECHARGE` $\rightarrow$ `CLOSED` sequence. |
| **`B`** | Local Open Request | Safely opens all contactors (`CLOSED` $\rightarrow$ `OFF`). |
| **`C`** | Dump Fault History | Prints both current-session RAM faults and all non-volatile AT24C32 EEPROM records over `UART1`. |
| **`D`** | Fault Reset | Resets latched `FAULT` / `EMERGENCY_OPEN` states back to `OFF` and clears CAN timeout flags. |
| **`*`** | Erase EEPROM Log | Clears all stored records in the AT24C32 EEPROM (with automatic `HAL_BUSY` retry). |
| **`#`** | Watchdog Fault-Injection | Forces an intentional `while(1)` task lockup to test the hardware IWDG reset. Triggers a hardware reboot back to safe `OFF` (`Out:000`) within $\sim 100\text{ ms}$, after which the controller immediately re-evaluates live E-Stop and CAN (`0x100`) states (returning to `EMERGENCY_OPEN` if a BMS fault is still active, or allowing normal `OFF`/`CLOSED` operation once clear). |

---

## 6. Non-Volatile EEPROM Memory Map (`AT24C32` @ `0x57`)

Records are 16 bytes each (2 records per 32-byte AT24C32 hardware page) so writes never cross a page boundary. Data records are written and verified (`6 ms` write cycle) **before** updating the header pointer at `0x0000` to ensure power-loss atomicity.

| EEPROM Address | Size | Structure | Contents |
| :--- | :--- | :--- | :--- |
| **`0x0000` – `0x000F`** | $16\text{ bytes}$ (Page 0) | `EepromLogHeader_t` | `magic` (`0x464C5431` `"FLT1"`), `count` ($0\text{–}16$), `head`, `total_seq`, `crc32` |
| **`0x0020` – `0x011F`** | $256\text{ bytes}$ (Pages 1–8) | `16 × EepromFaultRecord_t` | `seq` (`uint32`), `event_id` (`1..4`), `YY-MM-DD HH:MM:SS`, `reserved[4]`, `crc8` |

---

## 7. End-to-End Verification Matrix

| Test ID | Test Case | Stimulus / Procedure | Expected & Verified Result | Status |
| :--- | :--- | :--- | :--- | :--- |
| **T1** | **CAN Heartbeat & Determinism** | Idle bus (`0x100` at $20\text{ Hz}$), pot at minimum. | `State:OFF \| Out:000 \| BMS:0`, `RX` $+20/\text{s}$, `TX` $+50/\text{s}$, `Safety` period locked at $4999\text{–}5000\text{ }\mu\text{s}$. | **PASS** |
| **T2** | **Precharge Timeout** | Pot $< 360,000\text{ mV}$ ($< 90\%$), press `WK_UP` on F407. | Enters `PRECHARGE` (`Out:110`) for $500\text{ ms}$, trips to `FAULT` (`Out:000`), logs `PRECHARGE_TIMEOUT` with RTC timestamp. | **PASS** |
| **T3** | **Remote Close & Open** | Pot $> 360,000\text{ mV}$, press `WK_UP` twice. | 1st `WK_UP`: `OFF` $\rightarrow$ `PRECHARGE` (`Out:110`) $\rightarrow$ `CLOSED` (`Out:101`). 2nd `WK_UP`: returns to `OFF` (`Out:000`). | **PASS** |
| **T4** | **BMS Critical Fault Trip** | Contactors `CLOSED`, press `K0` on F407. | Trips to `EMERGENCY_OPEN` (`Out:000`, `BMS:1`) within $\le 15\text{ ms}$, logs `BMS_CRITICAL_FAULT`. | **PASS** |
| **T5** | **CAN Heartbeat Loss** | Contactors `CLOSED`, press `K1` on F407 to halt `0x100`. | Trips to `EMERGENCY_OPEN` (`Out:000`) after $250\text{ ms}$ timeout; recovers after resuming `K1` and pressing `D`. | **PASS** |
| **T6** | **Hardware E-Stop & Log Dump** | Short Blue Pill `PA0` to `GND`, release, press `WK_UP` & `'C'`. | Immediate cutoff (`Out:000`, `EMERGENCY_OPEN`), logs `EMERGENCY_STOP`, resets via `WK_UP`, dumps history on `'C'`. | **PASS** |
| **T7** | **Watchdog Steady-State** | Run $60\text{ s}$ idle + close/open cycles with IWDG active. | Zero spurious resets; `Safety` period remains $\sim 5000\text{ }\mu\text{s}$. | **PASS** |
| **T8** | **Watchdog Hang Fail-Safe** | Contactors `CLOSED` (`Out:101`), press `'#'` to lock `CommTask`. | Hardware IWDG resets MCU in $\sim 100\text{ ms}$, dropping coils to `Out:000` and printing `[BOOT WARNING] Recovered from IWDG Watchdog Reset!`. | **PASS** |
| **T9** | **Post-IWDG State Re-Sync** | Observe reboot behavior after `#` reset under active fault vs. clear bus. | Reboots to `OFF` (`Out:000`); if BMS fault (`K0`) is still active on CAN, immediately re-enters `EMERGENCY_OPEN`; if CAN is disconnected/clear, remains `OFF` and accepts normal `WK_UP` close. | **PASS** |
| **T10** | **EEPROM Persistence & Erase** | Log faults, remove all Blue Pill power for $5\text{ s}$, reboot, press `'C'` then `'*'`. | `'C'` restores all saved fault records & DS3231 timestamps with valid `crc8`; `'*'` erases EEPROM (`0 records`). | **PASS** |# Contactor-Control-Emergency-Cutoff-STM32
# Contactor-Control-Emergency-Cutoff-STM32
# Contactor-Control-Emergency-Cutoff-STM32
# Contactor-Control-Emergency-Cutoff-STM32
