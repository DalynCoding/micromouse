/*
 * storage.c - see storage.h.
 */
#include "hw/storage.h"

#include <string.h>

#include "hw/pins.h"

#define STORAGE_MAGIC 0x4D4F5553u /* "MOUS" */

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t length;
    uint32_t checksum;
} storage_header_t;

/* FNV-1a, enough to catch a half-written or stale block */
static uint32_t checksum(const uint8_t *p, uint32_t len)
{
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; i < len; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

bool storage_erase(void)
{
    FLASH_EraseInitTypeDef erase = { 0 };
    uint32_t sector_error = 0;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = FLASH_SECTOR_7;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3; /* 2.7-3.6 V, 32-bit parallelism */

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_error);
    HAL_FLASH_Lock();
    return st == HAL_OK && sector_error == 0xFFFFFFFFu;
}

static bool program_words(uint32_t addr, const uint8_t *src, uint32_t len)
{
    for (uint32_t off = 0; off < len; off += 4u) {
        uint32_t word = 0xFFFFFFFFu;
        uint32_t n = (len - off) < 4u ? (len - off) : 4u;
        memcpy(&word, src + off, n);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + off, word) != HAL_OK) {
            return false;
        }
    }
    return true;
}

bool storage_save(const void *data, uint32_t len, uint16_t version)
{
    if (len == 0 || len > STORAGE_SECTOR_SIZE - sizeof(storage_header_t)) {
        return false;
    }
    if (!storage_erase()) {
        return false;
    }

    storage_header_t hdr = { 0 };
    hdr.magic = STORAGE_MAGIC;
    hdr.version = version;
    hdr.length = len;
    hdr.checksum = checksum((const uint8_t *)data, len);

    HAL_FLASH_Unlock();
    /* data first, header last: an interrupted save leaves no valid header */
    bool ok = program_words(STORAGE_SECTOR_ADDR + sizeof(hdr), (const uint8_t *)data, len);
    if (ok) {
        ok = program_words(STORAGE_SECTOR_ADDR, (const uint8_t *)&hdr, sizeof(hdr));
    }
    HAL_FLASH_Lock();
    return ok;
}

bool storage_load(void *data, uint32_t len, uint16_t version)
{
    const storage_header_t *hdr = (const storage_header_t *)STORAGE_SECTOR_ADDR;
    const uint8_t *payload = (const uint8_t *)(STORAGE_SECTOR_ADDR + sizeof(storage_header_t));
    if (hdr->magic != STORAGE_MAGIC || hdr->version != version || hdr->length != len) {
        return false;
    }
    if (checksum(payload, len) != hdr->checksum) {
        return false;
    }
    memcpy(data, payload, len);
    return true;
}
