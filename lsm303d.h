// LSM303D — компас + акселерометр по I2C.
// Адрес автоматически: 0x1D (SA0=0) или 0x1E (SA0=1).
#ifndef LSM303D_H
#define LSM303D_H

#include "mbed.h"

/* Адреса I2C (8-битные, с учётом R/W бита) */
#define LSM303D_ADDR_SA0_LOW    (0x1D << 1)
#define LSM303D_ADDR_SA0_HIGH   (0x1E << 1)

/* Регистры */
#define LSM303D_WHO_AM_I        0x0F   /* Должен вернуть 0x49 */
#define LSM303D_CTRL1           0x20
#define LSM303D_CTRL2           0x21
#define LSM303D_CTRL5           0x24
#define LSM303D_CTRL6           0x25
#define LSM303D_CTRL7           0x26
#define LSM303D_OUT_X_L_M       0x08
#define LSM303D_OUT_X_L_A       0x28

#define LSM303D_WHO_AM_I_VAL    0x49

class LSM303D {
public:
    explicit LSM303D(I2C *i2c);

    // Конфигурирует магнитометр (50 Гц, ±4 Гс, непрерывный режим).
    // Возвращает false если WHO_AM_I не совпал.
    bool init();

    bool read_mag(int16_t mag[3]);
    bool read_accel(int16_t acc[3]);

    // Азимут 0..359° через atan2(My, Mx). heading() читает датчик заново,
    // compute_heading() использует уже прочитанные значения.
    uint16_t heading();
    uint16_t compute_heading(int16_t mx, int16_t my);

    // Хард-айрон калибровка (в LSB магнитометра).
    void set_offset(int16_t ox, int16_t oy, int16_t oz);

private:
    I2C    *_i2c;
    char    _addr;            /* активный 8-битный адрес */
    int16_t _ox, _oy, _oz;    /* смещения хард-айрон */

    bool _read_reg(uint8_t reg, char *buf, int len);
    bool _write_reg(uint8_t reg, uint8_t val);
};

#endif /* LSM303D_H */
