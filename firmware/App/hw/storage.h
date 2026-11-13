/*
 * storage.h - save / load one data block in the last flash sector.
 *
 * Sector 7 of the STM32F411CE (128 KB at 0x08060000) is reserved for this. The block
 * is stored with a header (magic, version, length, checksum) so a blank or stale
 * sector is detected on load.
 *
 * Erasing takes 1-2 seconds and stalls the CPU (including the control-loop
 * interrupt, since code runs from the same flash bank). ONLY save while the robot is
 * stopped with the motors off.
 *
 * Keep the linker script from placing code here: in STM32F411CEUX_FLASH.ld change
 * FLASH LENGTH from 512K to 384K.
 */
#ifndef HW_STORAGE_H
#define HW_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

#define STORAGE_SECTOR_ADDR 0x08060000u
#define STORAGE_SECTOR_SIZE (128u * 1024u)

/* Erase sector 7 and write `len` bytes. Returns false on a flash error. */
bool storage_save(const void *data, uint32_t len, uint16_t version);

/* Copy the stored block into `data` if it is valid and has exactly this length and
 * version. Returns false otherwise (data untouched). */
bool storage_load(void *data, uint32_t len, uint16_t version);

/* Erase the sector (removes any stored block). */
bool storage_erase(void);

#endif /* HW_STORAGE_H */
