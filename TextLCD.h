// LCD HD44780 через I2C-бэкпак на PCF8574 (4-битный режим).
// Распиновка бэкпака: P0=RS, P1=RW, P2=E, P3=BL, P4-P7=D4-D7.

#ifndef TEXTLCD_H
#define TEXTLCD_H

#include "mbed.h"

namespace TextLCD {
    enum LCDType   { LCD16x2, LCD16x4, LCD20x2, LCD20x4 };
    enum Backlight { LightOff, LightOn };
    enum Mode      { DispOff, DispOn };
}

class TextLCD_I2C {
public:
    TextLCD_I2C(I2C *i2c, uint8_t addr, TextLCD::LCDType type);

    void cls();
    void setAddress(int col, int row);
    void setBacklight(TextLCD::Backlight bl);
    void setMode(TextLCD::Mode mode);
    void setContrast(uint8_t /*c*/) {}   // у I2C-бэкпака контраст — резистором

    void putc(char c);
    void puts(const char *s);
    int  printf(const char *fmt, ...);

private:
    I2C              *_i2c;
    uint8_t           _addr;
    TextLCD::LCDType  _type;
    bool              _bl;
    int               _cols;
    int               _rows;

    void _init();
    void _expander_write(uint8_t v);
    void _write_4bits(uint8_t nibble, bool rs);
    void _send(uint8_t b, bool rs);
    void _cmd(uint8_t c)  { _send(c, false); }
    void _data(uint8_t d) { _send(d, true);  }
};

#endif /* TEXTLCD_H */
