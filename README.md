# MBED-Nucleo-TEST

Прошивка АСТ на платформе Pololu Romi 2WD-2WS + NUCLEO-F401RE,
Mbed OS 6.17 LTS. Управление по USB или TCP через ESP8266.

## Сборка

Keil Studio Cloud → File → Import Project → from URL → URL этого репо
→ target NUCLEO-F401RE → Build.

Wi-Fi настраивается в `mbed_app.json` (`wifi-ssid`, `wifi-password`,
`tcp-port`). Пустой SSID — модуль не подключается, остальное работает.

## Пины

| Сигнал                      | Пин     |
|-----------------------------|---------|
| ШИМ скорости L / R          | PA_8 / PA_9   |
| Направление L / R           | PA_10 / PA_11 |
| HC-SR04 Trig front+back     | PB_0    |
| HC-SR04 Trig left+right     | PA_1    |
| Echo front / left / back / right | PA_4 / PA_0 / PB_13 / PB_14 |
| Энкодер (датчик линии)      | PC_7    |
| I2C SDA / SCL               | PB_9 / PB_8 |
| ESP8266 TX / RX / CH_PD     | PB_6 / PB_7 / PC_0 |
| IR-приёмник                 | PC_5    |
| B1 (USER)                   | PC_13   |

## Команды

`\r\n` в конце каждой:

```
f<ms>   вперёд на ms (0 — без лимита)
b<ms>   назад
l<ms>   поворот влево
ls<ms>  поворот влево медленно
r<ms>   поворот вправо
rs<ms>  поворот вправо медленно
n       стоп
h<deg>  поворот на азимут 0..359
s       запрос датчиков
```

Ответ на `s`:

```
H<heading> D<f>,<l>,<b>,<r> P<x>,<y> O<odo>\r\n
```

`H` — азимут, `D` — расстояния (см), `P` — координаты по одометру,
`O` — счётчик импульсов.

## Состав

```
main.cpp           сверхцикл, протокол, ISR
lsm303d.h/cpp      компас + расчёт heading
esp8266.h/cpp      AT-драйвер с TCP-сервером
ir_nec.h/cpp       NEC-декодер (KY-022)
TextLCD.h/cpp      LCD HD44780 через I2C-бэкпак PCF8574
mbed_app.json      Wi-Fi, baud
mbed-os.lib        mbed-os 6.17.0
```
