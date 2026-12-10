/*
 * calib_host_hw.h
 * Nahrada Flash a prerusenia pre test calib.c na PC.
 */
#ifndef CALIB_HOST_HW_H
#define CALIB_HOST_HW_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern uint8_t mock_flash[2048];    /* stranka kalibracie, po zmazani 0xFF */
extern bool    mock_flash_fail;     /* true = zapis zlyha */
extern int     mock_flash_writes;

static inline bool hw_flash_free(void) { return true; }
static inline const calib_record_t *hw_flash_record(void) { return (const calib_record_t *)mock_flash; }
static inline bool hw_flash_write(const calib_record_t *rec)
{
    mock_flash_writes++;
    memset(mock_flash, 0xFF, sizeof mock_flash);
    if (mock_flash_fail) return false;
    memcpy(mock_flash, rec, sizeof *rec);
    return true;
}
static inline uint32_t hw_irq_save(void) { return 0; }
static inline void hw_irq_restore(uint32_t p) { (void)p; }

#endif /* CALIB_HOST_HW_H */
