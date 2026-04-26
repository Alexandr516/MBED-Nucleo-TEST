// AT-драйвер ESP8266: STA + TCP-сервер с CIPMUX=1.
// RX через UART-прерывание + кольцевой буфер, парсинг +IPD,<id>,<len>:DATA.

#ifndef ESP8266_DRIVER_H
#define ESP8266_DRIVER_H

#include "mbed.h"

#define ESP_RX_BUF_SIZE      256


typedef void (*esp_cmd_callback_t)(char *buffer);

class ESP8266 {
public:
    ESP8266(UnbufferedSerial *serial, DigitalOut *ch_pd, DigitalOut *led);

    // Если ssid пустой — пропускаем AT+CWJAP (модуль остаётся не в сети).
    bool init(const char *ssid, const char *pass, uint16_t tcp_port);

    void on_command(esp_cmd_callback_t cb) { _cmd_cb = cb; }

    // Вызывать из главного цикла — разбирает накопившиеся данные.
    void process();

    // Послать строку последнему активному клиенту через AT+CIPSEND.
    bool send(const char *data);

private:
    UnbufferedSerial   *_serial;
    DigitalOut         *_ch_pd;
    DigitalOut         *_led;
    esp_cmd_callback_t  _cmd_cb;

    /* Кольцевой RX-буфер */
    volatile char     _rx_buf[ESP_RX_BUF_SIZE];
    volatile uint16_t _rx_head;
    volatile uint16_t _rx_tail;

    /* Сборка одной команды из +IPD,id,len:DATA */
    char     _cmd_buf[ESP_RX_BUF_SIZE];
    uint16_t _cmd_len;
    int8_t   _last_link_id;

    /* Парсер +IPD */
    enum parse_state_t {
        PS_IDLE,
        PS_HEADER,        /* ищем "+IPD," */
        PS_LINK,
        PS_LEN,
        PS_DATA
    };
    parse_state_t _ps;
    uint16_t      _ipd_remain;
    char          _hdr_buf[16];
    uint8_t       _hdr_len;

    void _rx_isr();
    bool _rx_byte(uint8_t *b);
    bool _at_cmd(const char *cmd, const char *ok_token, uint32_t timeout_ms);
    bool _wait_token(const char *token, uint32_t timeout_ms);
    void _flush_rx();
};

#endif /* ESP8266_DRIVER_H */
