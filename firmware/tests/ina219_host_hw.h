/*
 * ina219_host_hw.h
 * Nahrada I2C pre test ina219.c na PC: simulovane registre INA219.
 */
#ifndef INA219_HOST_HW_H
#define INA219_HOST_HW_H

#include <stdbool.h>
#include <stdint.h>

extern uint16_t mock_reg[8];        /* registre INA219 */
extern bool     mock_present;       /* false = modul neodpoveda (NACK) */
extern uint8_t  mock_last_addr;
extern int      mock_reads;

static inline bool hw_write16(uint8_t addr, uint8_t reg, uint16_t value)
{
    mock_last_addr = addr;
    if (!mock_present || reg > 7u) return false;
    if (reg == 0x00u) mock_reg[0] = value;      /* zapisovatelny je iba config */
    return true;
}

static inline bool hw_read16(uint8_t addr, uint8_t reg, uint16_t* value)
{
    mock_last_addr = addr;
    mock_reads++;
    if (!mock_present || reg > 7u) return false;
    *value = mock_reg[reg];
    return true;
}

#endif /* INA219_HOST_HW_H */