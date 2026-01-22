# IGNITION STM32F070 – README (English Version)

> **Project**: Inductive ignition control for a 2‑stroke moped engine running on STM32F070F6P6.
> **Architecture**: `FSM (Finite State Machine)` + interval scheduler on `TIM16` + period measurement on `TIM14` + centralized coil control module `coil_control`.

---

## 1. System Overview

The system generates a precise *dwell → spark → recovery* ignition sequence synchronized with the actual crankshaft period measured by **TIM14** (1 µs/tick). All time‑critical one‑shot intervals (pre‑dwell delay, dwell duration, spark window, recovery time, and inter‑spark gap for multi‑spark) are produced by **TIM16** (also 1 µs/tick).

Coil driving is managed **only** inside `coil_control.[ch]`, ensuring safety and isolation:
- `COIL_StartDwell()` — energize the primary coil (start charging),
- `COIL_SparkEdge()` — cut the current (falling edge → spark),
- `COIL_SetSafeOff()/COIL_StopAll()` — enforce safe coil OFF.

---

## 2. Hardware Interfaces and GPIO

- **IN2 (PA4, EXTI)** — crank sensor input; falling edge indicates the end of the previous period.
- **TAHOMETER (PB1)** — mirrors IN2 for an external tachometer.
- **OUT1 (PA5), OUT2 (PA6)** — coil driver outputs (both set/reset together).

---

## 3. Timers & IRQ Priorities

- **TIM14** — free‑running period counter (16‑bit + overflow counter). Snapshot: current counter + number of overflows.
- **TIM16** — accurate one‑shot timing engine used by the FSM.
- **IRQ priorities** (from `main.c`):
  - `EXTI4_15_IRQn` — priority 0 (highest),
  - `TIM16_IRQn` — priority 1,
  - `TIM14_IRQn` — priority 2.

```c
// HAL_TIM_PeriodElapsedCallback() routes TIM16 events to our handler
if (htim->Instance == TIM16) {
    TIM16_PeriodElapsedHandler();
} else if (htim->Instance == TIM14) {
    tim14_overflows++;
}
```


## 4. Finite State Machine (FSM)

| State           | Description                                      |
|-----------------|--------------------------------------------------|
| `INIT`          | Initial hardware/peripheral setup                |
| `WAITING_SPARK` | Idle between ignition cycles; compute RPM        |
| `SINGLE_SPARK`  | Single spark sequence                            |
| `MULTI_SPARK`   | Multi‑spark packet (3 sparks for low RPM)        |

```plantuml
@startuml FSM
[*] --> INIT
INIT --> WAITING_SPARK : init complete
WAITING_SPARK --> MULTI_SPARK  : [ rpm <= RPM_MULTI_THRESHOLD ]
WAITING_SPARK --> SINGLE_SPARK : [ rpm >  RPM_MULTI_THRESHOLD ]
MULTI_SPARK  --> WAITING_SPARK : [ packet_done ]
SINGLE_SPARK --> WAITING_SPARK : [ single_done ]
@enduml
```


## 5. TIM16 Timer Roles (Single‑Shot Interval Router)

Defined in `tim_scheduler.h`:

```c
typedef enum {
  TIMER_ROLE_NONE = 0,
  TIMER_ROLE_DELAY_START,      // delay -> start dwell
  TIMER_ROLE_DELAY_CHUNK,      // long delays split into chunks
  TIMER_ROLE_DWELL_END,        // end of dwell → spark edge
  TIMER_ROLE_SPARK_END,        // end of spark window → recovery
  TIMER_ROLE_RECOVERY,         // coil recovery interval
  TIMER_ROLE_GAP_NEXT_DWELL    // multi-spark gap before next dwell
} TimerRole;
```

ISR dispatch logic:

```plantuml
@startuml TIM16_Roles
start
    :Disable TIM16 IT; Disable TIM16;
    :Clear TIM Update flag;
    :Clear NVIC Pending IRQ;

    if (current_timer_role = DELAY_START) then (yes)
        :FSM_OnDelayStartElapsed();
    else if (current_timer_role = DELAY_CHUNK) then(yes)
        if (remaining_delay_us > 0) then (yes)
            :schedule next chunk;
        else (no)
            :FSM_OnDelayStartElapsed();
        endif
    else if (current_timer_role = DWELL_END) then (yes)
        :FSM_OnDwellEndElapsed();
    else if (current_timer_role = SPARK_END) then (yes)
        :FSM_OnSparkEndElapsed();
    else if (current_timer_role = RECOVERY) then (yes)
        :FSM_OnRecoveryElapsed();
    else if (current_timer_role = GAP_NEXT_DWELL) then (yes)
        :FSM_OnGapNextDwellElapsed();
    else ()
        :noop;
    endif

stop
@enduml
```

## 6. Event Flow (Single / Multi Spark)

### 6.1. Single Spark
1. **Period measurement**: EXTI(IN2↓) → `read_period_snapshot()` → `period_us`.
2. **FSM**: `FSM_new_period(period_us)` → compute RPM → choose branch.
3. **Delay until dwell**: `TM_schedule_delay_us(delay)` (auto chunking if needed).
4. **Start dwell** (`DELAY_START`): `COIL_StartDwell()` → arm dwell timer.
5. **Spark edge** (`DWELL_END`): `COIL_SparkEdge()` → arm spark timer.
6. **Spark end** (`SPARK_END`): coil safe‑off → arm recovery timer.
7. **Recovery end**: return to `WAITING_SPARK`.

### 6.2. Multi‑Spark
- Additional sparks follow the sequence: 
  `RECOVERY → GAP_NEXT_DWELL → DWELL_END → SPARK_END` until `done == total`.

---

## 7. Timing Computation (Angles → Microseconds)

- **Sensor offset** (`TDC_SENSOR_OFFSET_DEG = +4 ATDC`):
  ```c
  corrected_sensor_deg = selected_deg - TDC_SENSOR_OFFSET_DEG;
  ```

- **1 engine degree in µs**:
  ```c
  one_degree_us = (period_us + 180) / 360;
  ```

- **Absolute spark moment in current period**:
  ```c
  t_spark_us = (corrected_sensor_deg * one_degree_us) % period_us;
  ```

- **Dwell duration**:
  ```c
  dwell_us = min(DWELL_PULSE_US, period_us * DWELL_MAX_FRACTION);
  ```

- **Spark window**:
  ```c
  spark_us = clamp(SPARK_PULSE_US, 0 .. (period_us - t_spark_us));
  ```

- **Dwell start relative to current time**:
  ```c
  dwell_start_us = (t_spark_us > dwell_us) ? (t_spark_us - dwell_us) : 0;
  delay_from_now = (dwell_start_us > now_us)
                   ? dwell_start_us - now_us
                   : (period_us - now_us + dwell_start_us);
  ```

---

## 8. Safety & Robustness (TIM16 IRQ + NVIC)

To avoid phantom interrupts and race conditions:
- On **arming**: clear TIM16 update flag + clear NVIC pending.
- On **cancellation**: disable IT, clear TIM flag, clear NVIC pending, stop timer.
- On **ISR entry**: clear update + clear pending again for idempotent behavior.

---

## 9. Configuration Constants (2‑Stroke Moped Engine)

```c
#define TIMER_TICK_US               1u
#define RPM_COEFF_INT               60000000u
#define PERIOD_MIN_US               200u
#define PERIOD_MAX_US               1000000u
#define RPM_MULTI_THRESHOLD         480u
#define TDC_SENSOR_OFFSET_DEG       4
#define DWELL_MAX_FRACTION          0.30f
#define DWELL_MAX_FRACTION_Q15      9830u
#define DWELL_PULSE_US              2000u
#define SPARK_PULSE_US              150u
#define SINGLE_PULSE                1
#define MULTI_PULSES                3
#define MS_COIL_RECOVERY_US         200u
```

---
## 10. Public API

### From `tim_scheduler`
- `TM_schedule_delay_us()`
- `TM_schedule_after_us16()`
- `TM_cancel_current_delay()`
- `TIM16_PeriodElapsedHandler()`

### From `fsm`
- `FSM_new_period()`
- `FSM_OnDelayStartElapsed()`
- `FSM_OnDwellEndElapsed()`
- `FSM_OnSparkEndElapsed()`
- `FSM_OnRecoveryElapsed()`
- `FSM_OnGapNextDwellElapsed()`

### From `coil_control`
- `COIL_StartDwell()`
- `COIL_SparkEdge()`
- `COIL_SetSafeOff()`
- `COIL_StopAll()`

---

## 11. HAL Integration

- `HAL_GPIO_EXTI_Callback(IN2_Pin)` mirrors IN2, computes period, resets TIM14.
- `HAL_TIM_PeriodElapsedCallback()` routes TIM16/TIM14 to their handlers.

---

## 12. Debugging & Validation

- Use oscilloscope on OUT1/OUT2.
- Toggle debug GPIO inside TIM16 ISR to verify exact number of interrupts.
- Perform `TM_internal_stop()` near expiration to verify clean cancellation.

---

## 13. Author

**ARozin** (© 2025–2026)

---

## 14. Maintenance Notes

Keep README synchronized with FSM and scheduler source files.




