#include "ir_nec.h"

IRReceiver::IRReceiver(PinName pin)
    : _in(pin),
      _state(ST_IDLE), _bit_cnt(0), _data(0), _ready(false), _last_us(0)
{
    _in.mode(PullUp);
}

void IRReceiver::start()
{
    _state   = ST_IDLE;
    _bit_cnt = 0;
    _data    = 0;
    _ready   = false;
    _last_us = 0;
    /* Сбрасываем таймер в 0 перед запуском, чтобы первый перепад
     * не дал ложного «огромного» dt и не активировал состояние HEADER. */
    _timer.stop();
    _timer.reset();
    _timer.start();
    _in.fall(callback(this, &IRReceiver::_fall_isr));
    _in.rise(callback(this, &IRReceiver::_rise_isr));
}

void IRReceiver::stop()
{
    _in.fall(nullptr);
    _in.rise(nullptr);
    _timer.stop();
    _timer.reset();
}

bool IRReceiver::available()
{
    return _ready;
}

uint32_t IRReceiver::read()
{
    uint32_t d = _data;
    _ready = false;
    return d;
}

void IRReceiver::_fall_isr()
{
    /* Перепад HIGH→LOW: начинается новый импульс несущей либо стартовый burst. */
    uint32_t now = (uint32_t)std::chrono::duration_cast<std::chrono::microseconds>(
                        _timer.elapsed_time()).count();
    uint32_t dt  = now - _last_us;
    _last_us = now;

    switch (_state) {
    case ST_IDLE:
        _state = ST_HEADER;
        break;
    case ST_HEADER:
        /* Должен прийти после 9мс LOW + 4.5мс HIGH ≈ 13.5 мс от прошлого fall */
        if (dt > 12000 && dt < 15000) {
            _state   = ST_DATA;
            _bit_cnt = 0;
            _data    = 0;
        } else {
            _state = ST_IDLE;
        }
        break;
    case ST_DATA: {
        /* dt — длительность от прошлого fall до текущего fall (LOW + HIGH).
         * '0' ≈ 1.12 мс, '1' ≈ 2.25 мс. */
        if (dt > 800 && dt < 1400) {
            _data = (_data << 1);
        } else if (dt > 1900 && dt < 2700) {
            _data = (_data << 1) | 1;
        } else {
            _state = ST_IDLE;
            return;
        }
        _bit_cnt++;
        if (_bit_cnt >= 32) {
            _ready = true;
            _state = ST_IDLE;
        }
        break;
    }
    }
}

void IRReceiver::_rise_isr()
{
    /* Используется только для регистрации перепада, основная логика — на fall. */
}
