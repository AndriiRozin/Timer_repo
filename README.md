


```plantuml 
@startuml do_TRN
start
:Read A4 = (GPIOA->IDR & GPIO_IDR_4);
if (A4 == LOW?) then (yes)
  :TimeDegreeBufer++;
  if (enable_A4 == 0?) then (yes)
    :enable_A4 = 1;
    :pin PB1 = LOW;
    :DelayPin6 = TimeDegree - (TenDegree*OnlineDegree)/10 - TimeStorage;
    :ZeroRPM = 0;
    :TimePeriod = TimePeriodBufer;
    :TimePeriodBufer = 0;
    :turns = WHEEL1 / TimePeriod;
  else (no)
    :// остаёмся в низкой фазе;
  endif
else (no)
  if (enable_A4 == 1?) then (yes)
    :enable_A4 = 0;
    :pin PB1 = HIGH;
    :TimeDegree = TimeDegreeBufer;
    :TimeDegreeBufer = 0;
    :TenDegree = (10 * TimeDegree) / DEGREE;
    if (turns <= 999?) then (yes)
      :StartSpark(TimeStorage);
    else (no)
      :ZeroSpark = 1;
    endif
  else (no)
    :// остаёмся в высокой фазе;
  endif
endif
stop
@enduml
```



```plantuml 
@startuml do_ignition
start

if (DelayPin6 > 1?) then (yes)
  :DelayPin6 - 1;
else (no)
  if (DelayPin6 == 1?) then (yes)
    :DelayPin6 - 1;
    if (turns >= 1000?) then (yes)
      :StartSpark(TimeStorage);
      :EnbSpark = 1;
    endif
  endif
endif


if (DelaySparkOn > 1?) then (yes)
  :DelaySparkOn - 1;
else (no)
  if (DelaySparkOn == 1?) then (yes)
    :DelaySparkOn - 1;
    :SparkOn();
    :ZeroSpark = 0;
  endif
endif


if (timecharge != 0?) then (yes)
  :timecharge - 1;
else (no)
  if (EnbSpark == 1?) then (yes)
    :SparkOff();
    :EnbSpark = 0;
  endif
endif


if (ZeroRPM >= 50000?) then (yes)
  :turns = 0;
  :SparkOff();
else (no)
  :ZeroRPM++;
endif


if (TimePeriodBufer < 100000?) then (yes)
  :TimePeriodBufer++;

endif

stop
@enduml
```

