// Прошивка АСТ Romi 2WD-2WS на NUCLEO-F401RE.
// Команды по USB или TCP (через ESP8266): f/b/l/r/ls/rs/n/s/h.

#include "mbed.h"
#include "TextLCD.h"
#include "lsm303d.h"
#include "esp8266.h"
#include "ir_nec.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <cstring>

using namespace std::chrono;

/*==========================================================================
 *                              Константы
 *========================================================================*/

/* Размеры буферов */
#define BUFFER_SIZE             255
#define TX_BUFFER_SIZE          128

/* Параметры ШИМ моторов */
#define PWM_PERIOD_US           100               /* период ШИМ, мкс */
#define MOVE_PER_L              80                /* % заполнения, левый, движение */
#define MOVE_PER_R              80                /* % заполнения, правый, движение */
#define ROTATE_PER_L            65                /* % заполнения при повороте */
#define ROTATE_PER_R            65

#define DUTY_MOVE_L             (MOVE_PER_L      / 100.0f)
#define DUTY_MOVE_R             (MOVE_PER_R      / 100.0f)
#define DUTY_ROTATE_L           (ROTATE_PER_L    / 100.0f)
#define DUTY_ROTATE_R           (ROTATE_PER_R    / 100.0f)
#define DUTY_ROTATE_SLOW        (40              / 100.0f)

/* HC-SR04: длительность Trig-импульса и максимальное окно ожидания Echo */
#define TRIG_PULSE_US           10
#define ECHO_TIMEOUT_US         30000             /* ≈5,1 м */
#define US_TO_CM(us)            ((uint16_t)((us) / 58u))   /* пересчёт мкс→см */
#define DIST_INVALID            999

/* Управление по азимуту: допустимая ошибка */
#define AZIMUTH_TOLERANCE_DEG   5

/* Идентификаторы ответов */
#define ANS_NONE                0
#define ANS_SENSORS             5

/*==========================================================================
 *                       Структуры и состояния
 *========================================================================*/

/** Дескриптор приёма команд (один и тот же — для USB и Wi-Fi). */
typedef struct {
    volatile uint8_t in;            /* индекс записи */
    uint8_t          event;         /* флаг полученной команды */
    uint8_t          app;           /* флаг готовности отдать ответ */
    uint8_t          answer;        /* код ответа Response() */
    char             buffer[BUFFER_SIZE];
} rx_t;

/** Состояние автомата поворота на азимут. */
typedef enum {
    ONWARD,
    STOP_S,
    BACKWARD,
    ROTATE_L,
    ROTATE_R,
    ROTATE_AZIMUTH_START,
    ROTATE_AZIMUTH,
    ROTATE_AZIMUTH_REFINE,
    ROTATE_AZIMUTH_REFINE_TOUT,
    ROTATE_AZIMUTH_OK
} state_t;

/*==========================================================================
 *                       Прототипы функций
 *========================================================================*/

void Ini();
void Led1Ticker_isr();
void HowManyClicks();
void blue_button_isr();

uint8_t execute(char *buffer);
void    Response(uint8_t answer, char *data);
void    SendResponsePc();
void    SendResponseWiFi();

void Perception();
void Cognition();
void UsDistMeasure();

void TrigTimeout_Isr();
void TrigTimeout2_Isr();

void SonarEchoRise_isr();
void SonarEchoFall_isr();
void SonarEchoRise2_isr();
void SonarEchoFall2_isr();
void SonarEchoRise3_isr();
void SonarEchoFall3_isr();
void SonarEchoRise4_isr();
void SonarEchoFall4_isr();

void MoveTout_isr();
void Stop();
void Forward();
void Backward();
void RotateL();
void RotateL_slow();
void RotateR();
void RotateR_slow();

void encoder_risingedge();
void RotateAzRefineTout_isr();
void RotateToAzimuth();
void WhatDelta();

void wifi_command_cb(char *buffer);

/*==========================================================================
 *                    Объекты периферии (Interface)
 *========================================================================*/

DigitalOut       led1(LED1);
UnbufferedSerial pc(USBTX, USBRX);
UnbufferedSerial wifi_modem(PB_6, PB_7);
DigitalOut       CH_PD(PC_0);

I2C              i2c(PB_9, PB_8);                 /* SDA, SCL */
TextLCD_I2C      lcd(&i2c, 0x7E, TextLCD::LCD16x2);

LSM303D          compass(&i2c);
ESP8266          esp(&wifi_modem, &CH_PD, &led1);
IRReceiver       ir(PC_5);

InterruptIn      blue_button(PC_13);   /* USER_BUTTON на NUCLEO-F401RE */

/* Ультразвуковые дальномеры:
 * Trig переднего и заднего объединены на PB_0;
 * Trig левого и правого  объединены на PA_1.
 * Echo разнесены по отдельным линиям прерываний. */
DigitalOut       SonarTrig(PB_0);    /* передний и задний */
DigitalOut       SonarTrig2(PA_1);   /* левый  и правый  */

InterruptIn      SonarEcho(PA_4);    /* передний  */
InterruptIn      SonarEcho2(PA_0);   /* левый     */
InterruptIn      SonarEcho3(PB_13);  /* задний    */
InterruptIn      SonarEcho4(PB_14);  /* правый    */

/* Драйвер моторов: AIN2/BIN2 — ШИМ скорости, AIN1/BIN1 — направление. */
PwmOut           motor_velL(PA_8);   /* AIN2 — ШИМ скорости левого */
DigitalOut       motor_dirL(PA_10);  /* AIN1 — направление левого  */
PwmOut           motor_velR(PA_9);   /* BIN2 — ШИМ скорости правого */
DigitalOut       motor_dirR(PA_11);  /* BIN1 — направление правого  */

InterruptIn      encoder(PC_7);

/*==========================================================================
 *                              Таймеры
 *========================================================================*/

Ticker           Led1Ticker;

Timer            SonarEchoTimer;
Timer            SonarEchoTimer2;
Timer            SonarEchoTimer3;
Timer            SonarEchoTimer4;

Timeout          TrigTimeout;       /* сброс SonarTrig  */
Timeout          TrigTimeout2;      /* сброс SonarTrig2 */
Timeout          MoveTout;          /* ограничение времени движения */
Timeout          RotateAzRefineTout;

/*==========================================================================
 *                      Глобальные переменные
 *========================================================================*/

uint8_t button_cnt = 0;
uint8_t mode       = 0;

rx_t    rxpc;                       /* приём с USB    */
rx_t    rxwifi;                     /* приём с Wi-Fi  */
char    tx_buffer[TX_BUFFER_SIZE];

uint8_t PC_exist   = 0;
uint8_t WIFI_exist = 0;

uint16_t RawSonarDist  = 0, RawSonarDist2 = 0;
uint16_t RawSonarDist3 = 0, RawSonarDist4 = 0;
uint8_t  DistOk        = 0, Dist2Ok       = 0;
uint8_t  Dist3Ok       = 0, Dist4Ok       = 0;
uint16_t Dist          = DIST_INVALID;
uint16_t Dist2         = DIST_INVALID;
uint16_t Dist3         = DIST_INVALID;
uint16_t Dist4         = DIST_INVALID;

int16_t  M[3]          = {0, 0, 0};
uint16_t heading       = 0;
uint8_t  action        = 0;
uint16_t move_tout     = 0;          /* мс, лимит движения */

volatile int  odometr  = 0;          /* импульсы датчика линии */
int16_t  pos_x         = 0;          /* координата X в условных единицах */
int16_t  pos_y         = 0;          /* координата Y */

state_t  state_az      = ROTATE_AZIMUTH_OK;
uint16_t TargetAzimuth = 0;
uint8_t  iteration     = 0;
int16_t  delta         = 0;

/* Для приёма USB-команд по байтам — собираем строку до '\r' или '\n' */
volatile uint16_t pc_idx = 0;
volatile bool     pc_ready = false;

/*==========================================================================
 *                              MAIN
 *========================================================================*/

static void pc_rx_isr()
{
    uint8_t b;
    while (pc.readable()) {
        if (pc.read(&b, 1) == 1) {
            char c = (char)b;
            if (c == '\r' || c == '\n') {
                if (pc_idx > 0) {
                    rxpc.buffer[pc_idx] = '\0';
                    pc_idx = 0;
                    pc_ready = true;
                }
            } else if (pc_idx < BUFFER_SIZE - 1) {
                rxpc.buffer[pc_idx++] = c;
            }
        }
    }
}

int main()
{
    CH_PD = 0;
    Ini();

    /* Wi-Fi: SSID/пароль берём из mbed_app.json (config */
    esp.on_command(&wifi_command_cb);
    esp.init(MBED_CONF_APP_WIFI_SSID,
             MBED_CONF_APP_WIFI_PASSWORD,
             MBED_CONF_APP_TCP_PORT);

    while (true) {
        HowManyClicks();
        esp.process();
        SendResponseWiFi();

        /* Если по USB пришла строка — выполняем команду */
        if (pc_ready) {
            pc_ready = false;
            PC_exist = 1;
            WIFI_exist = 0;
            rxpc.answer = execute(rxpc.buffer);
            rxpc.app = 1;
        }
        SendResponsePc();
        Perception();
        Cognition();

        ThisThread::sleep_for(10ms);
    }
}

/*==========================================================================
 *                          Инициализация
 *========================================================================*/

void Ini()
{
    /* USB-консоль */
    pc.baud(115200);
    pc.attach(callback(&pc_rx_isr));

    /* Кнопка */
    blue_button.fall(&blue_button_isr);

    /* Светодиод-«пульс» 400 мс */
    Led1Ticker.attach(&Led1Ticker_isr, 400ms);

    /* LCD: подсветка, режим, контраст, стартовое сообщение */
    lcd.setBacklight(TextLCD::LightOn);
    lcd.setMode(TextLCD::DispOn);
    lcd.setContrast(0x20);
    lcd.cls();
    lcd.setAddress(0, 0);
    lcd.printf("Romi 2WD_2WS");
    lcd.setAddress(0, 1);
    lcd.printf("Start");

    /* HC-SR04: настройка обработчиков для всех четырёх каналов */
    SonarEcho.rise (&SonarEchoRise_isr);
    SonarEcho.fall (&SonarEchoFall_isr);
    SonarEcho2.rise(&SonarEchoRise2_isr);
    SonarEcho2.fall(&SonarEchoFall2_isr);
    SonarEcho3.rise(&SonarEchoRise3_isr);
    SonarEcho3.fall(&SonarEchoFall3_isr);
    SonarEcho4.rise(&SonarEchoRise4_isr);
    SonarEcho4.fall(&SonarEchoFall4_isr);

    SonarTrig  = 0;
    SonarTrig2 = 0;

    /* Драйвер моторов: ШИМ-период, нулевой стартовый duty */
    motor_velL.period_us(PWM_PERIOD_US);
    motor_velR.period_us(PWM_PERIOD_US);
    Stop();

    /* Энкодер */
    encoder.rise(&encoder_risingedge);

    /* Магнитометр */
    if (!compass.init()) {
        lcd.setAddress(0, 1);
        lcd.printf("LSM303D ERR     ");
    }

    /* ИК-приёмник */
    ir.start();

    /* Сброс состояний */
    button_cnt = 0;
    mode       = 0;
    state_az   = ROTATE_AZIMUTH_OK;
    odometr    = 0;
}

/*==========================================================================
 *                          Кнопка и режимы
 *========================================================================*/

void blue_button_isr()
{
    /* Простой счётчик кликов; режим выбирается по числу нажатий */
    button_cnt++;
    if (button_cnt > 3) {
        button_cnt = 1;
    }
    mode = button_cnt;
}

void HowManyClicks()
{
    if (mode) {
        switch (mode) {
        case 1:
            /* Режим 1: автономный — поехать вперёд на 1 с */
            move_tout = 1000;
            Forward();
            break;
        case 2:
            /* Режим 2: разворот на 180° */
            TargetAzimuth = (heading + 180) % 360;
            RotateToAzimuth();
            break;
        case 3:
            /* Режим 3: остановка и сброс одометра */
            Stop();
            odometr = 0;
            pos_x = 0;
            pos_y = 0;
            break;
        }
        mode = 0;
    }
}

/*==========================================================================
 *                     Парсер и выполнение команд
 *========================================================================*/

/**
 * Извлечение целочисленного аргумента после первой буквы команды.
 * Поддерживает запись «f200,2» — возвращает первое число (200).
 */
static uint16_t parse_arg(const char *s, int skip)
{
    char *endptr;
    long v = strtol(s + skip, &endptr, 10);
    if (v < 0)        v = 0;
    if (v > 65535)    v = 65535;
    return (uint16_t)v;
}

uint8_t execute(char *buffer)
{
    uint8_t answer = ANS_NONE;
    if (buffer == nullptr || buffer[0] == '\0') {
        return answer;
    }

    char c0 = buffer[0];
    char c1 = buffer[1];

    switch (c0) {
    case 'S':
    case 's':
        /* Запрос показаний датчиков (включая аварийный stop) */
        answer = ANS_SENSORS;
        Stop();
        break;

    case 'N':
    case 'n':
        Stop();
        break;

    case 'F':
    case 'f':
        move_tout = parse_arg(buffer, 1);
        Forward();
        break;

    case 'B':
    case 'b':
        move_tout = parse_arg(buffer, 1);
        Backward();
        break;

    case 'L':
    case 'l':
        if (c1 == 's' || c1 == 'S') {
            move_tout = parse_arg(buffer, 2);
            RotateL_slow();
        } else {
            move_tout = parse_arg(buffer, 1);
            RotateL();
        }
        break;

    case 'R':
    case 'r':
        if (c1 == 's' || c1 == 'S') {
            move_tout = parse_arg(buffer, 2);
            RotateR_slow();
        } else {
            move_tout = parse_arg(buffer, 1);
            RotateR();
        }
        break;

    case 'H':
    case 'h':
        TargetAzimuth = parse_arg(buffer, 1) % 360;
        RotateToAzimuth();
        break;

    default:
        /* неизвестная команда — игнорируем */
        break;
    }

    return answer;
}

/*==========================================================================
 *                        Формирование ответа
 *========================================================================*/

void Response(uint8_t answer, char *tbuff)
{
    /* Формат полного ответа на запрос датчиков:
     *   "H<heading> D<f>,<l>,<b>,<r> P<x>,<y> O<odo>\r\n" */
    switch (answer) {
    case ANS_SENSORS:
    default:
        snprintf(tbuff, TX_BUFFER_SIZE,
                 "H%u D%u,%u,%u,%u P%d,%d O%d\r\n",
                 (unsigned)heading,
                 (unsigned)Dist, (unsigned)Dist2,
                 (unsigned)Dist3, (unsigned)Dist4,
                 (int)pos_x, (int)pos_y,
                 (int)odometr);
        break;
    }
}

void SendResponsePc()
{
    if (rxpc.app) {
        Response(rxpc.answer, tx_buffer);
        pc.write(tx_buffer, strlen(tx_buffer));
        rxpc.answer = 0;
        rxpc.app    = 0;
    }
}

void SendResponseWiFi()
{
    if (rxwifi.app) {
        Response(rxwifi.answer, tx_buffer);
        esp.send(tx_buffer);
        rxwifi.answer = 0;
        rxwifi.app    = 0;
    }
}

void wifi_command_cb(char *buffer)
{
    /* Callback из ESP8266::process() — пришла строка по TCP */
    PC_exist   = 0;
    WIFI_exist = 1;
    /* копируем во внутренний буфер на случай реентерабельности */
    strncpy(rxwifi.buffer, buffer, BUFFER_SIZE - 1);
    rxwifi.buffer[BUFFER_SIZE - 1] = '\0';
    rxwifi.answer = execute(rxwifi.buffer);
    rxwifi.app    = 1;
}

/*==========================================================================
 *           Управление двигателями (драйвер Pololu 2130)
 *========================================================================*/

static void set_motor_left(float duty, bool forward)
{
    motor_dirL = forward ? 1 : 0;
    motor_velL.write(duty);
}

static void set_motor_right(float duty, bool forward)
{
    motor_dirR = forward ? 1 : 0;
    motor_velR.write(duty);
}

void Stop()
{
    set_motor_left (0.0f, true);
    set_motor_right(0.0f, true);
    action = STOP_S;
    /* На всякий случай сбрасываем таймер автомата азимута */
    MoveTout.detach();
}

void Forward()
{
    set_motor_left (DUTY_MOVE_L, true);
    set_motor_right(DUTY_MOVE_R, true);
    action = ONWARD;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void Backward()
{
    set_motor_left (DUTY_MOVE_L, false);
    set_motor_right(DUTY_MOVE_R, false);
    action = BACKWARD;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void RotateL()
{
    /* Поворот влево: левое назад, правое вперёд */
    set_motor_left (DUTY_ROTATE_L, false);
    set_motor_right(DUTY_ROTATE_R, true);
    action = ROTATE_L;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void RotateR()
{
    /* Поворот вправо: левое вперёд, правое назад */
    set_motor_left (DUTY_ROTATE_L, true);
    set_motor_right(DUTY_ROTATE_R, false);
    action = ROTATE_R;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void RotateL_slow()
{
    set_motor_left (DUTY_ROTATE_SLOW, false);
    set_motor_right(DUTY_ROTATE_SLOW, true);
    action = ROTATE_L;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void RotateR_slow()
{
    set_motor_left (DUTY_ROTATE_SLOW, true);
    set_motor_right(DUTY_ROTATE_SLOW, false);
    action = ROTATE_R;
    if (move_tout > 0) {
        MoveTout.attach(&MoveTout_isr, std::chrono::milliseconds(move_tout));
    }
}

void MoveTout_isr()
{
    /* Таймаут движения — останавливаем; если шёл поворот на азимут —
     * переводим автомат в финальное состояние */
    if (state_az != ROTATE_AZIMUTH_OK) {
        state_az = ROTATE_AZIMUTH_OK;
    }
    set_motor_left (0.0f, true);
    set_motor_right(0.0f, true);
    action = STOP_S;
}

/*==========================================================================
 *                    Поворот на абсолютный азимут
 *========================================================================*/

void WhatDelta()
{
    /* Знаковая разность с обходом нуля. delta>0 — нужно повернуть вправо. */
    int16_t d = (int16_t)((int32_t)TargetAzimuth - (int32_t)heading);
    if (d >  180) d -= 360;
    if (d < -180) d += 360;
    delta = d;
}

void RotateAzRefineTout_isr()
{
    state_az = ROTATE_AZIMUTH_REFINE_TOUT;
    Stop();
}

void RotateToAzimuth()
{
    state_az  = ROTATE_AZIMUTH_START;
    iteration = 0;
}

static void azimuth_step()
{
    switch (state_az) {
    case ROTATE_AZIMUTH_START:
        WhatDelta();
        if (abs(delta) <= AZIMUTH_TOLERANCE_DEG) {
            state_az = ROTATE_AZIMUTH_OK;
            Stop();
            break;
        }
        if (delta > 0) {
            move_tout = 0;
            RotateR_slow();
        } else {
            move_tout = 0;
            RotateL_slow();
        }
        state_az = ROTATE_AZIMUTH;
        break;

    case ROTATE_AZIMUTH:
        WhatDelta();
        if (abs(delta) <= AZIMUTH_TOLERANCE_DEG) {
            Stop();
            state_az = ROTATE_AZIMUTH_REFINE;
            RotateAzRefineTout.attach(&RotateAzRefineTout_isr,
                                      std::chrono::milliseconds(200));
        }
        break;

    case ROTATE_AZIMUTH_REFINE:
        /* ждём окончания инерции */
        break;

    case ROTATE_AZIMUTH_REFINE_TOUT:
        WhatDelta();
        if (abs(delta) <= AZIMUTH_TOLERANCE_DEG) {
            state_az = ROTATE_AZIMUTH_OK;
        } else {
            iteration++;
            if (iteration > 5) {
                state_az = ROTATE_AZIMUTH_OK;       /* сдаёмся */
            } else {
                state_az = ROTATE_AZIMUTH_START;
            }
        }
        break;

    case ROTATE_AZIMUTH_OK:
    default:
        break;
    }
}

/*==========================================================================
 *                  Восприятие и принятие решений
 *========================================================================*/

void Perception()
{
    UsDistMeasure();

    /* Чтение магнитометра и расчёт азимута из уже прочитанных значений
     * (одно I²C-чтение на цикл, без дублирующего обращения к датчику). */
    if (compass.read_mag(M)) {
        heading = compass.compute_heading(M[0], M[1]);
    }

    /* Грубая оценка координат: пройденная дистанция = odo*K, направление = heading */
    static int last_odo = 0;
    int delta_odo = odometr - last_odo;
    last_odo = odometr;
    if (delta_odo != 0 && action == ONWARD) {
        float rad = heading * 3.14159265f / 180.0f;
        pos_x += (int16_t)(delta_odo * cosf(rad));
        pos_y += (int16_t)(delta_odo * sinf(rad));
    }

    /* Вывод на LCD: четыре расстояния */
    lcd.setAddress(0, 0);
    lcd.printf("F%3u L%3u B%3u   ", (unsigned)Dist, (unsigned)Dist2, (unsigned)Dist3);
    lcd.setAddress(0, 1);
    lcd.printf("R%3u H%3u O%4d ",
               (unsigned)Dist4, (unsigned)heading, (int)odometr);
}

void Cognition()
{
    /* 1) Машина состояний поворота на азимут */
    azimuth_step();

    /* 2) Простая защита от столкновений: при движении вперёд
     *    тормозим, если переднее препятствие < 15 см.            */
    if (action == ONWARD && Dist != DIST_INVALID && Dist < 15) {
        Stop();
    }
    if (action == BACKWARD && Dist3 != DIST_INVALID && Dist3 < 15) {
        Stop();
    }

    /* 3) Обработка ИК-команд (мини-набор) */
    if (ir.available()) {
        uint32_t code = ir.read();
        /* Стандартные NEC-кнопки CH+/CH-/PLAY/STOP можно мапить здесь.
         * Пример: любая принятая команда — Stop. */
        (void)code;
        Stop();
    }
}

/*==========================================================================
 *                Измерение расстояний по HC-SR04
 *========================================================================*/

void UsDistMeasure()
{
    /* Очерёдность: пара front/back измеряется одновременно (SonarTrig=PB_0),
     * затем пара left/right (SonarTrig2=PA_1) — задержка между парами
     * исключает кросс-помеху. Все четыре датчика опрашиваются по
     * перепадам Echo через ISR. */
    static enum { ST_TRIG_FB, ST_WAIT_FB, ST_TRIG_LR, ST_WAIT_LR } st = ST_TRIG_FB;
    static Timer phase_t;
    static bool  phase_started = false;

    if (!phase_started) {
        phase_t.start();
        phase_started = true;
    }

    auto elapsed_ms = duration_cast<milliseconds>(phase_t.elapsed_time()).count();

    switch (st) {
    case ST_TRIG_FB:
        DistOk = 0; Dist3Ok = 0;
        SonarTrig = 1;
        TrigTimeout.attach(&TrigTimeout_Isr, std::chrono::microseconds(TRIG_PULSE_US));
        st = ST_WAIT_FB;
        phase_t.reset();
        break;

    case ST_WAIT_FB:
        if (elapsed_ms >= 60) {
            if (DistOk)  { Dist  = US_TO_CM(RawSonarDist);  if (Dist  > 400) Dist  = DIST_INVALID; }
            if (Dist3Ok) { Dist3 = US_TO_CM(RawSonarDist3); if (Dist3 > 400) Dist3 = DIST_INVALID; }
            st = ST_TRIG_LR;
            phase_t.reset();
        }
        break;

    case ST_TRIG_LR:
        Dist2Ok = 0; Dist4Ok = 0;
        SonarTrig2 = 1;
        TrigTimeout2.attach(&TrigTimeout2_Isr, std::chrono::microseconds(TRIG_PULSE_US));
        st = ST_WAIT_LR;
        phase_t.reset();
        break;

    case ST_WAIT_LR:
        if (elapsed_ms >= 60) {
            if (Dist2Ok) { Dist2 = US_TO_CM(RawSonarDist2); if (Dist2 > 400) Dist2 = DIST_INVALID; }
            if (Dist4Ok) { Dist4 = US_TO_CM(RawSonarDist4); if (Dist4 > 400) Dist4 = DIST_INVALID; }
            st = ST_TRIG_FB;
            phase_t.reset();
        }
        break;
    }
}

/*==========================================================================
 *                            ISR-обработчики
 *========================================================================*/

void Led1Ticker_isr()
{
    led1 = !led1;
}

void TrigTimeout_Isr()
{
    SonarTrig = 0;
}

void TrigTimeout2_Isr()
{
    SonarTrig2 = 0;
}

/* Передний дальномер */
void SonarEchoRise_isr()
{
    SonarEchoTimer.reset();
    SonarEchoTimer.start();
}
void SonarEchoFall_isr()
{
    SonarEchoTimer.stop();
    RawSonarDist = (uint16_t)
        duration_cast<microseconds>(SonarEchoTimer.elapsed_time()).count();
    DistOk = 1;
}

/* Левый */
void SonarEchoRise2_isr()
{
    SonarEchoTimer2.reset();
    SonarEchoTimer2.start();
}
void SonarEchoFall2_isr()
{
    SonarEchoTimer2.stop();
    RawSonarDist2 = (uint16_t)
        duration_cast<microseconds>(SonarEchoTimer2.elapsed_time()).count();
    Dist2Ok = 1;
}

/* Задний */
void SonarEchoRise3_isr()
{
    SonarEchoTimer3.reset();
    SonarEchoTimer3.start();
}
void SonarEchoFall3_isr()
{
    SonarEchoTimer3.stop();
    RawSonarDist3 = (uint16_t)
        duration_cast<microseconds>(SonarEchoTimer3.elapsed_time()).count();
    Dist3Ok = 1;
}

/* Правый */
void SonarEchoRise4_isr()
{
    SonarEchoTimer4.reset();
    SonarEchoTimer4.start();
}
void SonarEchoFall4_isr()
{
    SonarEchoTimer4.stop();
    RawSonarDist4 = (uint16_t)
        duration_cast<microseconds>(SonarEchoTimer4.elapsed_time()).count();
    Dist4Ok = 1;
}

/* Энкодер по правому колесу */
void encoder_risingedge()
{
    odometr++;
}
