// NEC-декодер для KY-022 (38 кГц, активный LOW).
// Фрейм: 9мс header + 4.5мс gap + 32 бита (0=1.12мс, 1=2.25мс).

#ifndef IR_NEC_H
#define IR_NEC_H

#include "mbed.h"

class IRReceiver {
public:
    explicit IRReceiver(PinName pin);

    void start();
    void stop();

    bool     available();
    uint32_t read();   // считывание сбрасывает флаг available

private:
    InterruptIn _in;
    Timer       _timer;

    enum state_t { ST_IDLE, ST_HEADER, ST_DATA };
    volatile state_t  _state;
    volatile uint8_t  _bit_cnt;
    volatile uint32_t _data;
    volatile bool     _ready;
    volatile uint32_t _last_us;

    void _fall_isr();
    void _rise_isr();
};

#endif /* IR_NEC_H */
