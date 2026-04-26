#include "TextLCD.h"
#include <cstdio>
#include <cstdarg>
#include <cstring>

/* Биты на PCF8574, соответствующие сигналам HD44780. */
#define LCD_RS  (1u << 0)
#define LCD_RW  (1u << 1)
#define LCD_EN  (1u << 2)
#define LCD_BL  (1u << 3)

TextLCD_I2C::TextLCD_I2C(I2C *i2c, uint8_t addr, TextLCD::LCDType type)
    : _i2c(i2c), _addr(addr), _type(type), _bl(true)
{
    switch (type) {
    case TextLCD::LCD16x2: _cols = 16; _rows = 2; break;
    case TextLCD::LCD16x4: _cols = 16; _rows = 4; break;
    case TextLCD::LCD20x2: _cols = 20; _rows = 2; break;
    case TextLCD::LCD20x4: _cols = 20; _rows = 4; break;
    default:               _cols = 16; _rows = 2; break;
    }
    _init();
}

void TextLCD_I2C::_expander_write(uint8_t v)
{
    /* Накладываем флаг подсветки на каждую запись в PCF8574. */
    char data = (char)(v | (_bl ? LCD_BL : 0));
    _i2c->write(_addr, &data, 1);
}

void TextLCD_I2C::_write_4bits(uint8_t nibble, bool rs)
{
    /* Формируем 4-битное полу-слово: D7..D4 — данные, D0 — RS, D1=RW=0. */
    uint8_t v = (uint8_t)((nibble & 0x0F) << 4) | (rs ? LCD_RS : 0);
    /* Импульс E: 1 → 0, по фронту падающего E HD44780 защёлкивает данные. */
    _expander_write(v | LCD_EN);
    wait_us(2);
    _expander_write(v & ~LCD_EN);
    wait_us(50);
}

void TextLCD_I2C::_send(uint8_t b, bool rs)
{
    _write_4bits((uint8_t)(b >> 4),  rs);
    _write_4bits((uint8_t)(b & 0x0F), rs);
}

void TextLCD_I2C::_init()
{
    /* Питание стабилизировалось — ждём ≥40 мс согласно даташиту. */
    wait_us(50000);

    /* Гасим все сигналы, оставляем только подсветку. */
    _expander_write(0x00);
    wait_us(1000);

    /* Стандартная инициализационная последовательность HD44780 в 4-битный режим:
     *   три раза посылаем 0x03 (как 8-битный режим) с убывающими задержками,
     *   затем 0x02 — переключение в 4-битный режим. */
    _write_4bits(0x03, false); wait_us(5000);
    _write_4bits(0x03, false); wait_us(5000);
    _write_4bits(0x03, false); wait_us(150);
    _write_4bits(0x02, false);

    /* Function set: 4-битный интерфейс, 2 строки, 5x8 точек. */
    _cmd(0x28);
    /* Display off. */
    _cmd(0x08);
    /* Clear display. */
    _cmd(0x01);
    wait_us(2000);
    /* Entry mode: курсор инкрементируется, экран не сдвигается. */
    _cmd(0x06);
    /* Display on, cursor off, blink off. */
    _cmd(0x0C);
}

void TextLCD_I2C::cls()
{
    _cmd(0x01);
    wait_us(2000);
}

void TextLCD_I2C::setAddress(int col, int row)
{
    /* DDRAM-адреса для строк HD44780: row0=0x00, row1=0x40, row2=0x14, row3=0x54. */
    static const uint8_t row_offsets[] = { 0x00, 0x40, 0x14, 0x54 };
    if (row < 0)        row = 0;
    if (row >= _rows)   row = _rows - 1;
    if (col < 0)        col = 0;
    if (col >= _cols)   col = _cols - 1;
    _cmd((uint8_t)(0x80 | (col + row_offsets[row])));
}

void TextLCD_I2C::setBacklight(TextLCD::Backlight bl)
{
    _bl = (bl == TextLCD::LightOn);
    /* Отправляем «нулевую» команду — изменится только бит подсветки. */
    _expander_write(0x00);
}

void TextLCD_I2C::setMode(TextLCD::Mode mode)
{
    _cmd(mode == TextLCD::DispOn ? 0x0C : 0x08);
}

void TextLCD_I2C::putc(char c)
{
    _data((uint8_t)c);
}

void TextLCD_I2C::puts(const char *s)
{
    while (s != nullptr && *s) {
        putc(*s++);
    }
}

int TextLCD_I2C::printf(const char *fmt, ...)
{
    char    buf[64];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        puts(buf);
    }
    return n;
}
