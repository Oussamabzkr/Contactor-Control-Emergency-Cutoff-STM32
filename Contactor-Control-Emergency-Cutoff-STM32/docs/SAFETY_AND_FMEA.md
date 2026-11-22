# Functional Safety, FMEA & Requirements Traceability Matrix (RTM)

**Project:** High-Voltage (HV) Battery Junction Box Contactor Controller  
**Target MCU:** STM32F103C8T6 (Controller Node) & STM32F407VET6 (BMS Simulator)  
**RTOS Environment:** FreeRTOS (Static Memory Allocation)  
**Compliance Context:** ISO 26262 Functional Safety & Safety Engineering Principles  

---

## 1. System Safety Goals (SG)

| Safety Goal ID | Safety Goal Description | ASIL (Ref) | Safe State | Max Fault Handling Time Interval (FHTI) |
| :--- | :--- | :--- | :--- | :--- |
| **SG-1** | Prevent high-voltage inrush current arcing and capacitor damage by enforcing controlled precharge. | ASIL C | De-energize all contactors (`STATE_FAULT` / `Out:000`) | $500\text{ ms}$ |
| **SG-2** | Detect contactor welding or auxiliary feedback contact mechanical mismatch. | ASIL D | De-energize all contactors (`STATE_FAULT` / `Out:000`) | $5\text{ ms}$ (1 RTOS cycle) |
| **SG-3** | Achieve immediate, low-latency contactor de-energization upon active Emergency Stop or critical BMS fault. | ASIL D | Hardware ISR cut / `STATE_EMERGENCY_OPEN` (`Out:000`) | $< 5\text{ }\mu\text{s}$ (E-Stop) / $\le 15\text{ ms}$ (BMS) |
| **SG-4** | Protect against loss of CAN communication or software lockup/deadlock. | ASIL C | De-energize all contactors (`STATE_EMERGENCY_OPEN` / IWDG Reset) | $250\text{ ms}$ (CAN) / $\sim 100\text{ ms}$ (IWDG) |

---

## 2. Failure Mode and Effects Analysis (FMEA)

| Item / Function | Potential Failure Mode | Potential Cause | System Effect | Detection Mechanism | Firmware / Hardware Mitigation | Safe State & Reaction Time |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Precharge Resistor / Bus Sensing** | Bus voltage fails to reach $\ge 90\%$ of pack voltage during precharge. | Precharge resistor open, shorted load, or potentiometer miscalibration. | High inrush arcing across Main Positive contactor. | Analog bus sampling vs dynamic CAN pack voltage threshold in `StartSafetyMonitor`. | FSM timer aborts precharge sequence and trips `precharge_timeout` flag. | `STATE_FAULT` (`Out:000`) within $500\text{ ms}$. |
| **Main Contactor Contacts** | Main contactor contacts weld closed (`PB3`–`PB5` feedback remains `HIGH`). | High current arcing or mechanical contact binding. | HV battery remains connected to load despite open command. | Auxiliary feedback contact comparison (`PB3`–`PB5`) against coil drive lines (`PB13`–`PB15`). | Safety monitor detects status mismatch and sets `weld_fault` flag. | `STATE_FAULT` (`Out:000`) within $5\text{ ms}$. |
| **Operator E-Stop Circuit** | Emergency Stop switch opened during high-power operation. | Manual operator trigger or harness disconnect (`PA0`). | Immediate hazard requiring instant load disconnection. | Hardware `EXTI0` falling-edge interrupt trigger on `PA0`. | `HAL_GPIO_EXTI_Callback()` directly forces output pins (`PB13`–`PB15`) to `LOW` in ISR context. | `Out:000` in $< 5\text{ }\mu\text{s}$, latched in `STATE_EMERGENCY_OPEN`. |
| **CAN Communication Link** | Loss of CAN messages (`0x100`) from BMS simulator node. | Bus disconnection, transceiver failure, or physical layer short. | Controller operates without live BMS pack monitoring or health status. | Heartbeat staleness counter inside `CAN_IF_Process_10ms()`. | System tracks frame elapsed time; flags `can_timeout` if no valid `0x100` frame within $250\text{ ms}$. | `STATE_EMERGENCY_OPEN` (`Out:000`) within $250\text{ ms}$. |
| **Firmware Task Execution** | `StartCommTask` or `StartSafetyMonitor` deadlocks / hangs. | Infinite loop, stack overflow, or RTOS priority inversion. | System stops updating contactor states or responding to CAN commands. | Dual-task supervised heartbeat counter (`g_comm_heartbeat`). | `StartSafetyMonitor` suppresses `HAL_IWDG_Refresh()` if `CommTask` heartbeat stalls for $\ge 50\text{ ms}$. | Hardware IWDG reset within $\sim 100\text{ ms}$, enforcing `Out:000`. |
| **Non-Volatile Fault Log** | Fault history corrupted during sudden power failure mid-write. | Voltage decay during AT24C32 EEPROM page commit cycle. | Loss of diagnostic fault traceability. | CRC-8 payload checksum and `"FLT1"` magic word verification. | Two-stage atomic write sequence: record written and verified before updating header pointer (`0x0000`). | Corrupted records flagged as `[CRC_ERR]`; clean fallback. |

---

## 3. Requirements Traceability Matrix (RTM)

| Requirement ID | Safety Requirement Description | Linked Safety Goal | Implementation Module & Function | Verification & Test Case |
| :--- | :--- | :--- | :--- | :--- |
| **REQ-SAF-001** | The FSM shall evaluate DC bus voltage against $90\%$ of pack voltage and abort precharge if unreached within $500\text{ ms}$. | SG-1 | `Core/Src/contactor_fsm.c`<br/>`ContactorFSM_Step()` | **Test T2:** Precharge Timeout test (pot $< 90\%$, `WK_UP` press on F407). |
| **REQ-SAF-002** | The system shall sample auxiliary feedback contacts (`PB3`–`PB5`) every $5\text{ ms}$ and flag a weld fault if state mismatch occurs. | SG-2 | `Core/Src/contactor_fsm.c`<br/>`ContactorFSM_Step()` | **Test T6 / Bench Check:** Auxiliary contact mismatch injection. |
| **REQ-SAF-003** | An active-low signal on `PA0` (`EXTI0`) shall immediately force all contactor output lines (`PB13`–`PB15`) to `RESET` in ISR context. | SG-3 | `Core/Src/main.c`<br/>`HAL_GPIO_EXTI_Callback()` | **Test T6:** Hardware E-Stop pin short to `GND` ($< 5\text{ }\mu\text{s}$ oscilloscope / GPIO check). |
| **REQ-SAF-004** | If a BMS fault flag is set in CAN frame `0x100`, the FSM shall transition to `EMERGENCY_OPEN` within $\le 15\text{ ms}$. | SG-3 | `Core/Src/can_if.c`<br/>`CAN_IF_Process_10ms()` | **Test T4:** Press `K0` button on Devebox F407 to assert BMS fault. |
| **REQ-SAF-005** | If valid `0x100` CAN frames are absent for $> 250\text{ ms}$, the system shall assert `EMERGENCY_OPEN`. | SG-4 | `Core/Src/can_if.c`<br/>`CAN_IF_Process_10ms()` | **Test T5:** Press `K1` button on Devebox F407 to pause CAN transmission. |
| **REQ-SAF-006** | Hardware IWDG refresh shall require active execution from both `StartSafetyMonitor` ($5\text{ ms}$) and `StartCommTask` ($10\text{ ms}$). | SG-4 | `Core/Src/main.c`<br/>`StartSafetyMonitor()` | **Test T8:** Press `#` on keypad to lock `StartCommTask` (IWDG reboot within $\sim 100\text{ ms}$). |
| **REQ-DIAG-007** | All fault events shall be queued lock-free in RAM and asynchronously logged to AT24C32 EEPROM (`0x57`) with DS3231 timestamps and CRC-8 integrity. | SG-1..SG-4 | `Core/Src/rtc_logger.c`<br/>`Core/Src/eeprom_log.c` | **Test T10:** Power-cycle persistence check & keypad `'C'` dump / `'*'` erase verification. |

---

## 4. End-to-End Data Integrity & Fault Storage Architecture

```
  +-----------------------+     < 5 us Queue     +-----------------------+
  |  StartSafetyMonitor   | -------------------> |  s_pending[] Queue    |
  |  (5 ms, Realtime)     | (Lock-Free In RAM)   |  (RAM Ring Buffer)    |
  +-----------------------+                      +-----------+-----------+
                                                             |
                                                             v (100 ms Task)
  +-----------------------+     I2C1 (100 kHz)   +-----------------------+
  |    AT24C32 EEPROM     | <------------------- |    StartDiagTask      |
  |     Address 0x57      | (CRC-8 Protected)    |  - DS3231 RTC (0x68)  |
  +-----------------------+                      |  - UART Console Log   |
                                                 +-----------------------+
```

### Data Integrity Rules Applied

1. **Zero-Heap Static Memory:** All FreeRTOS tasks (`safety_monitor`, `comm_task`, `diag_task`), queues, and buffers use static allocation (`osThreadStaticDef`), eliminating runtime dynamic allocation failure modes.
2. **Deterministic Realtime Execution:** High-priority safety execution ($5\text{ ms}$) is completely decoupled from I2C bus latency; timestamping and EEPROM page writes ($6\text{ ms}$ write cycle) occur inside the $100\text{ ms}$ diagnostic task.
3. **CRC-8 Protection:** Each 16-byte record committed to the AT24C32 EEPROM includes an 8-bit cyclic redundancy check calculated with polynomial $0x31$ ($x^8 + x^5 + x^4 + 1$).
4. **Header Validation:** Header metadata at address `0x0000` contains a 32-bit magic identifier (`0x464C5431` `"FLT1"`) and header CRC-32 to prevent invalid memory reads following cold boot or uninitialized EEPROM state.