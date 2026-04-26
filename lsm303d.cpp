#include "lsm303d.h"
#include <math.h>

LSM303D::LSM303D(I2C *i2c)
    : _i2c(i2c), _addr(LSM303D_ADDR_SA0_LOW), _ox(0), _oy(0), _oz(0)
{
}

bool LSM303D::init()
{
    /* Поиск устройства: пробуем оба возможных адреса */
    char who = 0;
    _addr = LSM303D_ADDR_SA0_LOW;
    if (!_read_reg(LSM303D_WHO_AM_I, &who, 1) || who != LSM303D_WHO_AM_I_VAL) {
        _addr = LSM303D_ADDR_SA0_HIGH;
        if (!_read_reg(LSM303D_WHO_AM_I, &who, 1) || who != LSM303D_WHO_AM_I_VAL) {
            return false;
        }
    }

    /* CTRL1: акселерометр 50 Гц, все оси (на будущее) */
    _write_reg(LSM303D_CTRL1, 0x57);
    /* CTRL2: акселерометр ±2 g, антиалиасинг 50 Гц */
    _write_reg(LSM303D_CTRL2, 0x00);
    /* CTRL5: магнитометр 50 Гц, высокое разрешение */
    _write_reg(LSM303D_CTRL5, 0x70);
    /* CTRL6: магнитометр ±4 гаусс */
    _write_reg(LSM303D_CTRL6, 0x20);
    /* CTRL7: магнитометр в непрерывный режим */
    _write_reg(LSM303D_CTRL7, 0x00);

    return true;
}

bool LSM303D::read_mag(int16_t mag[3])
{
    char raw[6];
    /* MSB регистра = 1 → автоинкремент адреса при чтении нескольких байт */
    if (!_read_reg(LSM303D_OUT_X_L_M | 0x80, raw, 6)) {
        return false;
    }
    mag[0] = (int16_t)((raw[1] << 8) | raw[0]);   /* X */
    mag[1] = (int16_t)((raw[3] << 8) | raw[2]);   /* Y */
    mag[2] = (int16_t)((raw[5] << 8) | raw[4]);   /* Z */
    return true;
}

bool LSM303D::read_accel(int16_t acc[3])
{
    char raw[6];
    if (!_read_reg(LSM303D_OUT_X_L_A | 0x80, raw, 6)) {
        return false;
    }
    acc[0] = (int16_t)((raw[1] << 8) | raw[0]);
    acc[1] = (int16_t)((raw[3] << 8) | raw[2]);
    acc[2] = (int16_t)((raw[5] << 8) | raw[4]);
    return true;
}

void LSM303D::set_offset(int16_t ox, int16_t oy, int16_t oz)
{
    _ox = ox;
    _oy = oy;
    _oz = oz;
}

uint16_t LSM303D::compute_heading(int16_t mx, int16_t my)
{
    /* Применяем хард-айрон калибровку */
    float fx = (float)(mx - _ox);
    float fy = (float)(my - _oy);

    /* atan2 даёт результат в радианах в диапазоне (-π, π).
     * Переводим в градусы 0..359 — азимут от направления X датчика. */
    float h = atan2f(fy, fx) * 180.0f / 3.14159265f;
    if (h < 0.0f) {
        h += 360.0f;
    }
    return (uint16_t)h;
}

uint16_t LSM303D::heading()
{
    int16_t m[3];
    if (!read_mag(m)) {
        return 0;
    }
    return compute_heading(m[0], m[1]);
}

bool LSM303D::_read_reg(uint8_t reg, char *buf, int len)
{
    char r = (char)reg;
    if (_i2c->write(_addr, &r, 1, true) != 0) {
        return false;
    }
    if (_i2c->read(_addr, buf, len) != 0) {
        return false;
    }
    return true;
}

bool LSM303D::_write_reg(uint8_t reg, uint8_t val)
{
    char buf[2] = { (char)reg, (char)val };
    return _i2c->write(_addr, buf, 2) == 0;
}
