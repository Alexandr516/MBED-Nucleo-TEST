#include "esp8266.h"
#include <string.h>
#include <stdio.h>

ESP8266::ESP8266(UnbufferedSerial *serial, DigitalOut *ch_pd, DigitalOut *led)
    : _serial(serial), _ch_pd(ch_pd), _led(led),
      _cmd_cb(nullptr),
      _rx_head(0), _rx_tail(0),
      _cmd_len(0), _last_link_id(-1),
      _ps(PS_IDLE), _ipd_remain(0), _hdr_len(0)
{
}

void ESP8266::_rx_isr()
{
    uint8_t b;
    while (_serial->readable()) {
        if (_serial->read(&b, 1) == 1) {
            uint16_t next = (_rx_head + 1) % ESP_RX_BUF_SIZE;
            if (next != _rx_tail) {           /* буфер не переполнен */
                _rx_buf[_rx_head] = (char)b;
                _rx_head = next;
            }
            /* при переполнении байт теряется — допустимо для AT-сценария */
        }
    }
}

bool ESP8266::_rx_byte(uint8_t *b)
{
    if (_rx_tail == _rx_head) {
        return false;
    }
    *b = (uint8_t)_rx_buf[_rx_tail];
    _rx_tail = (_rx_tail + 1) % ESP_RX_BUF_SIZE;
    return true;
}

void ESP8266::_flush_rx()
{
    _rx_tail = _rx_head;
}

bool ESP8266::_wait_token(const char *token, uint32_t timeout_ms)
{
    Timer t;
    t.start();
    size_t pos = 0;
    size_t tlen = strlen(token);
    while (std::chrono::duration_cast<std::chrono::milliseconds>(t.elapsed_time()).count() < timeout_ms) {
        uint8_t b;
        if (_rx_byte(&b)) {
            if ((char)b == token[pos]) {
                pos++;
                if (pos == tlen) {
                    return true;
                }
            } else {
                pos = ((char)b == token[0]) ? 1 : 0;
            }
        }
    }
    return false;
}

bool ESP8266::_at_cmd(const char *cmd, const char *ok_token, uint32_t timeout_ms)
{
    _flush_rx();
    _serial->write(cmd, strlen(cmd));
    _serial->write("\r\n", 2);
    return _wait_token(ok_token, timeout_ms);
}

bool ESP8266::init(const char *ssid, const char *pass, uint16_t tcp_port)
{
    /* Активируем модуль: CH_PD = 1 */
    *_ch_pd = 1;
    ThisThread::sleep_for(std::chrono::milliseconds(500));

    /* Подписываемся на байтовые прерывания UART */
    _serial->attach(callback(this, &ESP8266::_rx_isr));

    /* AT (проверка живости) */
    if (!_at_cmd("AT", "OK", 1000)) {
        return false;
    }
    /* Отключаем эхо */
    _at_cmd("ATE0", "OK", 500);
    /* Режим Wi-Fi STA */
    _at_cmd("AT+CWMODE=1", "OK", 1000);

    /* Подключение к точке доступа, если SSID задан */
    if (ssid != nullptr && ssid[0] != '\0') {
        char buf[128];
        snprintf(buf, sizeof(buf), "AT+CWJAP=\"%s\",\"%s\"", ssid, pass ? pass : "");
        if (!_at_cmd(buf, "OK", 15000)) {
            /* Попытка подключения провалилась — продолжаем без сети */
        }
    }

    /* Множественные соединения (нужно для CIPSERVER) */
    if (!_at_cmd("AT+CIPMUX=1", "OK", 1000)) {
        return false;
    }
    /* Запуск TCP-сервера */
    char buf[64];
    snprintf(buf, sizeof(buf), "AT+CIPSERVER=1,%u", (unsigned)tcp_port);
    _at_cmd(buf, "OK", 2000);

    if (_led) {
        *_led = 1;   /* индикация готовности */
    }
    return true;
}

void ESP8266::process()
{
    /* Парсинг состояния: ищем "+IPD,<id>,<len>:DATA" */
    uint8_t b;
    while (_rx_byte(&b)) {
        char c = (char)b;
        switch (_ps) {
        case PS_IDLE:
        case PS_HEADER: {
            /* Накапливаем 5 символов и сравниваем */
            if (_hdr_len < sizeof(_hdr_buf) - 1) {
                _hdr_buf[_hdr_len++] = c;
                _hdr_buf[_hdr_len]   = '\0';
            }
            const char *m = strstr(_hdr_buf, "+IPD,");
            if (m != nullptr) {
                _ps = PS_LINK;
                _hdr_len = 0;
            }
            /* Скользящее окно — оставляем последние 4 символа */
            if (_hdr_len > 4) {
                memmove(_hdr_buf, _hdr_buf + (_hdr_len - 4), 4);
                _hdr_len = 4;
                _hdr_buf[_hdr_len] = '\0';
            }
            break;
        }
        case PS_LINK:
            if (c == ',') {
                _ps = PS_LEN;
                _ipd_remain = 0;
            } else if (c >= '0' && c <= '9') {
                _last_link_id = c - '0';
            }
            break;
        case PS_LEN:
            if (c == ':') {
                _ps = PS_DATA;
                _cmd_len = 0;
            } else if (c >= '0' && c <= '9') {
                _ipd_remain = _ipd_remain * 10 + (c - '0');
            }
            break;
        case PS_DATA:
            if (_cmd_len < sizeof(_cmd_buf) - 1) {
                _cmd_buf[_cmd_len++] = c;
            }
            if (_ipd_remain > 0) {
                _ipd_remain--;
            }
            if (_ipd_remain == 0) {
                _cmd_buf[_cmd_len] = '\0';
                _ps = PS_IDLE;
                if (_cmd_cb) {
                    _cmd_cb(_cmd_buf);
                }
                _cmd_len = 0;
            }
            break;
        }
    }
}

bool ESP8266::send(const char *data)
{
    if (_last_link_id < 0) {
        return false;
    }
    char hdr[40];
    int len = (int)strlen(data);
    snprintf(hdr, sizeof(hdr), "AT+CIPSEND=%d,%d", (int)_last_link_id, len);
    if (!_at_cmd(hdr, ">", 1000)) {
        return false;
    }
    _serial->write(data, len);
    return _wait_token("SEND OK", 2000);
}
