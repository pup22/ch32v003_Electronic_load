#include "twi.h"
#include "ina226.h"

#define INA226_CONF_REG     0x00
#define INA226_SHUNTV_REG   0x01
#define INA226_BUSV_REG     0x02
#define INA226_MASK_REG     0x06
#define INA226_MANID_REG    0xFE

#define INA226_MANID        0x5449
#define INA226_CVRF         0x0008

static uint8_t _addr = 0x40;

static bool read16(uint8_t reg, uint16_t *value) {
    bool result = false;

    if (TWI_Start(_addr, false) == TWI_OK) {
        if (TWI_Write(reg)) {
            TWI_Stop();
            if (TWI_Start(_addr, true) == TWI_OK) {
                int16_t hi = TWI_Read(false);
                int16_t lo = TWI_Read(true);

                if ((hi >= 0) && (lo >= 0)) {
                    *value = ((uint16_t)hi << 8) | (uint16_t)lo;
                    result = true;
                }
            }
        }
        TWI_Stop();
    }
    return result;
}

static bool write16(uint8_t reg, uint16_t value) {
    bool result = false;

    if (TWI_Start(_addr, false) == TWI_OK) {
        result = TWI_Write(reg) && TWI_Write(value >> 8) && TWI_Write(value & 0xFF);
        TWI_Stop();
    }
    return result;
}

bool ina226_begin(uint8_t addr, avgmode_t avg, convtime_t vbusTime, convtime_t shuntTime) {
    uint16_t id;

    _addr = addr;
    return read16(INA226_MANID_REG, &id) && (id == INA226_MANID) &&
        write16(INA226_CONF_REG, 0x8000) && // Reset
        write16(INA226_CONF_REG, 0x4000 | ((uint16_t)avg << 9) | ((uint16_t)vbusTime << 6) | ((uint16_t)shuntTime << 3) | 0x07);
}

bool ina226_ready(bool *ready) {
    uint16_t mask;

    if (! read16(INA226_MASK_REG, &mask))
        return false;
    *ready = (mask & INA226_CVRF) != 0;
    return true;
}

bool ina226_read(int16_t *shuntRaw, uint16_t *busRaw) {
    uint16_t s, b;

    if (! (read16(INA226_SHUNTV_REG, &s) && read16(INA226_BUSV_REG, &b)))
        return false;
    *shuntRaw = (int16_t)s;
    *busRaw = b;
    return true;
}
