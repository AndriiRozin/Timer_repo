
### State Machine Overview
Total available 4 states:
|State         | Description                  |
|--------------|------------------------------|
|INIT          |init board                    |
|WAITING_SPARK |waiting coil charge activate  |
|SINGLE_SPARK  |single-sparking process       |
|MULTI_SPARK   |multiple-sparking process     |


```plantuml 
@startuml FSM
[*] --> INIT

INIT  --> WAITING_SPARK : init complete
WAITING_SPARK --> MULTI_SPARK   : [ rpm <= 480 ]
WAITING_SPARK --> SINGLE_SPARK  : [ rpm >  480 ]

MULTI_SPARK   --> WAITING_SPARK : [ 3 spark_done ]
SINGLE_SPARK  --> WAITING_SPARK : [ 1 spark_done ]
@enduml
```


### Function run_state_init()
```plantuml 
@startuml run_state_idle
start
    : init ports;
    : init timers;
    : init IRQ;
    :set_state(WAITING_SPARK)
    first_execution = true;
stop
@enduml
```

### Function run_state_waiting_spark()
```plantuml 
@startuml run_state_waiting_spark
start
if (first_execution = true ?) then (yes)
    :first_execution = false; 
    :result = ignitionAngleCalculation(rpm); 
     
else (no)
endif

if (current_angle = result ?) then (yes)
    if (rpm <= 480) then (yes)
        :set_state(MULTI_SPARK)
        first_execution = true;
    else (no)
        :set_state(SINGLE_SPARK)
        first_execution = true;
    endif
else (no)
endif
stop
@enduml
```

### Function run_state_SingleSpark()
```plantuml 
@startuml run_state_SingleSpark
start
if (first_execution = true ?) then (yes)
    :first_execution = false;
    :OUT1_pin = HIGH, OUT2_pin = HIGH; 
    :timeCharge = get_timeCharge();    
    :start_timer(timeCharge);
else (no)
endif

if (timer_expired >= timeCharge  ?) then (yes)
    :OUT1_pin = LOW, OUT2_pin = LOW;
    :set_state(WAITING_SPARK)
    first_execution = true;
else (no)
endif

stop
@enduml
```

### Function run_state_MultiSpark()
```plantuml 
@startuml run_state_MultiSpark
start
if (first execution = true ?) then (yes)
    :first_execution = false;
    :multi_counter = 3;  
    :timeCharge_us = get_timeCharge();
    :interval_us  = get_interval();    
else (no)
endif

' MultiSpark cycle
while (multi_counter > 0 ?) is (yes)
    :OUT1_pin = HIGH, OUT2 = HIGH;
    :start_timer(timeCharge_us);

    ' Waiting dwell
    if (timer_expired >= timeCharge_us ?) then (yes)        
        : OUT1_pin = LOW, OUT2_pin = LOW;
        : multi_counter = multi_counter - 1;
        
        ' Delay between sparks
        if (multi_counter > 0 ?) then (yes)
            : start_timer(interval_us);
            
            if (timer_expired >= interval_us?) then (yes)
                ' continue next spark;
            else (no)
                : wait interval;
            endif

        else (no)
        endif

    else (no)
        : waiting time_charge;
    endif

endwhile

:set_state(WAITING_SPARK)
first_execution = true;   
stop
@enduml
```

### Function HAL_GPIO_EXTI_Callback(GPIO_Pin == IN2_Pin)

```plantuml 
@startuml EXTI_IN2_activity
title EXTI Callback: HAL_GPIO_EXTI_Callback(GPIO_Pin == IN2_Pin)

start
if (GPIO_Pin == IN2_Pin?) then (yes)
  :state = HAL_GPIO_ReadPin(IN2_GPIO_Port, IN2_Pin);

  if (state == HIGH ?) then (HIGH)
    :TAHOMETER_pin = HIGH;
  else (LOW)
    :TAHOMETER_pin = LOW;
  endif

  :last_edge_us = get_TIM14();

  if (state == LOW?) then (fall)
    :now_us = TIM14 CNT;
    if (have_first_fall?) then (true)
      :last_period_us = now_us;
      if (200 < last_period_us < 1_000_000) then (valid)
        :last_rpm = 60 * 1e6 / last_period_us;
      else (invalid)
        note right
          Період поза допустимим діапазоном — RPM не оновлюємо
        end note
      endif
    else (first fall)
      note right
        Перша падуча грань: період ще невідомий
      end note
    endif

    :have_first_fall = true;
    :TIM14 CNT = 0; ' __HAL_TIM_SET_COUNTER
    :tim14_overflows = 0;
  else (rise or level)
    note right
      На підйомі: лише дзеркалимо IN2 → TAHOMETER,
      період не перераховується
    end note
  endif

else (no)
  note right
    Інший пін: ISR нічого не робить
  end note
endif
stop

legend left
  **Позначення**
  - SET/RESET — рівень IN2
  - edge_us = (overflows << 16) | CNT
  - RPM обчислюється лише на падучій грані (RESET)
  - Діапазон валідності: (200; 1_000_000) мікросекунд
endlegend
@enduml
```



