/**
 * @file    nv_storage.c
 * @brief   Flash persistence for line calibration and menu parameters.
 * @version 1.2
 * @date    2026-07-30
 */

#include "nv_storage.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <ti/driverlib/dl_flashctl.h>

#include "Config/config_errors.h"

/* MSPM0G3507: last 1 KB sector of the 128 KB MAIN Flash. */
#define NV_STORAGE_FLASH_ADDR       0x0001FC00U
#define NV_STORAGE_MAGIC            0x4C494E45U  /* "LINE" */
#define NV_STORAGE_MENU_MAGIC_V1    0x4D454E55U  /* Legacy "MENU" */
#define NV_STORAGE_MENU_MAGIC_V2    0x324E454DU  /* "MEN2" */
#define NV_MENU_PARAM_COUNT         11U
#define NV_MENU_PARAM_WORD_COUNT    ((NV_MENU_PARAM_COUNT + 1U) / 2U)

/*
 * Storage layout (22 uint32_t = 88 bytes):
 *   [ 0] calibration magic
 *   [ 1.. 4] white averages, two uint16_t values per word
 *   [ 5.. 8] black averages, two uint16_t values per word
 *   [ 9..12] thresholds, two uint16_t values per word
 *   [13] calibration checksum (XOR of [0..12])
 *   [14] menu format V2 magic
 *   [15..20] 11 int16_t parameters, two values per word; final half is 0xFFFF
 *   [21] menu checksum (XOR of [14..20])
 *
 * Legacy V1 menu records used [14..19] and contained only 8 parameters.
 * They remain readable and are upgraded to V2 on the next parameter save.
 */
#define NV_CALIB_OFFSET             0U
#define NV_CALIB_WORD_COUNT         14U
#define NV_MENU_OFFSET              14U
#define NV_MENU_V1_WORD_COUNT       6U
#define NV_MENU_V2_WORD_COUNT       (1U + NV_MENU_PARAM_WORD_COUNT + 1U)
#define NV_TOTAL_WORD_COUNT         (NV_MENU_OFFSET + NV_MENU_V2_WORD_COUNT)

typedef enum {
    NV_MENU_FORMAT_INVALID = 0,
    NV_MENU_FORMAT_V1,
    NV_MENU_FORMAT_V2,
} NvMenuFormat_t;

static bool G_calib_valid;
static bool G_menu_valid;

static uint32_t compute_checksum(const uint32_t *data, uint32_t count)
{
    uint32_t checksum = 0U;
    uint32_t i;

    for (i = 0U; i < count; i++) {
        checksum ^= data[i];
    }
    return checksum;
}

static uint32_t pack16(const uint16_t *values, uint8_t even_index)
{
    return ((uint32_t)values[even_index]) |
        (((uint32_t)values[even_index + 1U]) << 16U);
}

static void unpack16(uint32_t word, uint16_t *values, uint8_t even_index)
{
    values[even_index] = (uint16_t)(word & 0xFFFFU);
    values[even_index + 1U] = (uint16_t)(word >> 16U);
}

static bool calibration_block_valid(void)
{
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;

    return (flash[NV_CALIB_OFFSET] == NV_STORAGE_MAGIC) &&
        (flash[NV_CALIB_OFFSET + NV_CALIB_WORD_COUNT - 1U] ==
         compute_checksum(&flash[NV_CALIB_OFFSET], NV_CALIB_WORD_COUNT - 1U));
}

static NvMenuFormat_t get_menu_format(void)
{
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;

    if ((flash[NV_MENU_OFFSET] == NV_STORAGE_MENU_MAGIC_V2) &&
        (flash[NV_MENU_OFFSET + NV_MENU_V2_WORD_COUNT - 1U] ==
         compute_checksum(&flash[NV_MENU_OFFSET], NV_MENU_V2_WORD_COUNT - 1U))) {
        return NV_MENU_FORMAT_V2;
    }

    if ((flash[NV_MENU_OFFSET] == NV_STORAGE_MENU_MAGIC_V1) &&
        (flash[NV_MENU_OFFSET + NV_MENU_V1_WORD_COUNT - 1U] ==
         compute_checksum(&flash[NV_MENU_OFFSET], NV_MENU_V1_WORD_COUNT - 1U))) {
        return NV_MENU_FORMAT_V1;
    }

    return NV_MENU_FORMAT_INVALID;
}

/** Erase the storage sector and program it with hardware-generated ECC. */
static int erase_and_write(const uint32_t *buffer, uint32_t word_count)
{
    DL_FLASHCTL_COMMAND_STATUS status;
    uint32_t interrupt_state;
    uint32_t i;

    if ((buffer == NULL) || (word_count == 0U) ||
        ((word_count & 1U) != 0U)) {
        return ERR_PARAM;
    }

    /*
     * Mask interrupts while a MAIN Flash command is active so an ISR cannot
     * fetch its vector or instructions from Flash. Preserve the caller's
     * original PRIMASK state.
     */
    interrupt_state = __get_PRIMASK();
    __disable_irq();

    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, NV_STORAGE_FLASH_ADDR,
                                DL_FLASHCTL_REGION_SELECT_MAIN);
    status = DL_FlashCTL_eraseMemoryFromRAM(FLASHCTL, NV_STORAGE_FLASH_ADDR,
        DL_FLASHCTL_COMMAND_SIZE_SECTOR);

    if (status == DL_FLASHCTL_COMMAND_STATUS_PASSED) {
        status = DL_FlashCTL_programMemoryBlockingFromRAM64WithECCGenerated(
            FLASHCTL, NV_STORAGE_FLASH_ADDR, (uint32_t *)buffer, word_count,
            DL_FLASHCTL_REGION_SELECT_MAIN);
    }

    if (interrupt_state == 0U) {
        __enable_irq();
    }

    if (status != DL_FLASHCTL_COMMAND_STATUS_PASSED) return ERR_FAULT;

    /* ECC is valid now, so direct read-back verification is safe. */
    for (i = 0U; i < word_count; i++) {
        const volatile uint32_t *verify =
            (const volatile uint32_t *)NV_STORAGE_FLASH_ADDR;
        if (verify[i] != buffer[i]) return ERR_FAULT;
    }

    return ERR_OK;
}

int NvStorage_Init(void)
{
    G_calib_valid = calibration_block_valid();
    G_menu_valid = (get_menu_format() != NV_MENU_FORMAT_INVALID);

    return G_calib_valid ? ERR_OK : ERR_NOT_INIT;
}

int NvStorage_SaveCalibration(const void *result)
{
    const uint16_t *white = (const uint16_t *)result;
    const uint16_t *black = white + 8U;
    const uint16_t *threshold = black + 8U;
    uint32_t buffer[NV_TOTAL_WORD_COUNT];
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;
    NvMenuFormat_t menu_format;
    uint8_t i;
    int ret;

    if (result == NULL) return ERR_PARAM;

    buffer[0] = NV_STORAGE_MAGIC;
    for (i = 0U; i < 4U; i++) {
        buffer[1U + i] = pack16(white, i * 2U);
        buffer[5U + i] = pack16(black, i * 2U);
        buffer[9U + i] = pack16(threshold, i * 2U);
    }
    buffer[13] = compute_checksum(buffer, 13U);

    /* Preserve either menu format; V1 is upgraded on the next menu save. */
    menu_format = get_menu_format();
    for (i = 0U; i < NV_MENU_V2_WORD_COUNT; i++) {
        buffer[NV_MENU_OFFSET + i] = 0xFFFFFFFFU;
    }
    if (menu_format == NV_MENU_FORMAT_V2) {
        for (i = 0U; i < NV_MENU_V2_WORD_COUNT; i++) {
            buffer[NV_MENU_OFFSET + i] = flash[NV_MENU_OFFSET + i];
        }
    } else if (menu_format == NV_MENU_FORMAT_V1) {
        for (i = 0U; i < NV_MENU_V1_WORD_COUNT; i++) {
            buffer[NV_MENU_OFFSET + i] = flash[NV_MENU_OFFSET + i];
        }
    }

    ret = erase_and_write(buffer, NV_TOTAL_WORD_COUNT);
    if (ret != ERR_OK) {
        G_calib_valid = false;
        G_menu_valid = false;
        return ret;
    }

    G_calib_valid = true;
    G_menu_valid = (menu_format != NV_MENU_FORMAT_INVALID);
    return ERR_OK;
}

int NvStorage_LoadCalibration(void *result)
{
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;
    uint16_t *white = (uint16_t *)result;
    uint16_t *black = white + 8U;
    uint16_t *threshold = black + 8U;
    uint8_t i;

    if (result == NULL) return ERR_PARAM;
    if (!G_calib_valid) return ERR_NOT_INIT;

    for (i = 0U; i < 4U; i++) {
        unpack16(flash[1U + i], white, i * 2U);
        unpack16(flash[5U + i], black, i * 2U);
        unpack16(flash[9U + i], threshold, i * 2U);
    }
    return ERR_OK;
}

bool NvStorage_IsValid(void)
{
    return G_calib_valid;
}

int NvStorage_SaveMenuParams(const int16_t *params, uint8_t count)
{
    uint32_t buffer[NV_TOTAL_WORD_COUNT];
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;
    uint32_t menu_block[NV_MENU_V2_WORD_COUNT];
    bool calib_valid;
    uint8_t i;
    int ret;

    if (params == NULL) return ERR_PARAM;
    if (count < NV_MENU_PARAM_COUNT) return ERR_PARAM;

    menu_block[0] = NV_STORAGE_MENU_MAGIC_V2;
    for (i = 0U; i < NV_MENU_PARAM_WORD_COUNT; i++) {
        uint8_t low_index = (uint8_t)(i * 2U);
        uint8_t high_index = (uint8_t)(low_index + 1U);
        uint32_t low = (uint16_t)params[low_index];
        uint32_t high = 0xFFFFU;

        if (high_index < NV_MENU_PARAM_COUNT) {
            high = (uint16_t)params[high_index];
        }
        menu_block[1U + i] = low | (high << 16U);
    }
    menu_block[NV_MENU_V2_WORD_COUNT - 1U] =
        compute_checksum(menu_block, NV_MENU_V2_WORD_COUNT - 1U);

    calib_valid = calibration_block_valid();
    if (calib_valid) {
        for (i = 0U; i < NV_CALIB_WORD_COUNT; i++) {
            buffer[i] = flash[i];
        }
    } else {
        for (i = 0U; i < NV_CALIB_WORD_COUNT; i++) {
            buffer[i] = 0xFFFFFFFFU;
        }
    }

    for (i = 0U; i < NV_MENU_V2_WORD_COUNT; i++) {
        buffer[NV_MENU_OFFSET + i] = menu_block[i];
    }

    ret = erase_and_write(buffer, NV_TOTAL_WORD_COUNT);
    if (ret != ERR_OK) {
        G_menu_valid = false;
        G_calib_valid = false;
        return ret;
    }

    G_calib_valid = calib_valid;
    G_menu_valid = true;
    return ERR_OK;
}

int NvStorage_LoadMenuParams(int16_t *params, uint8_t count)
{
    const uint32_t *flash = (const uint32_t *)NV_STORAGE_FLASH_ADDR;
    NvMenuFormat_t menu_format;
    uint8_t load_count;
    uint8_t i;

    if (params == NULL) return ERR_PARAM;
    if (count < NV_MENU_PARAM_COUNT) return ERR_PARAM;

    menu_format = get_menu_format();
    if (menu_format == NV_MENU_FORMAT_INVALID) {
        G_menu_valid = false;
        return ERR_NOT_INIT;
    }

    /* V1 overwrites only its 8 stored values; remaining defaults stay intact. */
    load_count = (menu_format == NV_MENU_FORMAT_V2) ?
        NV_MENU_PARAM_COUNT : 8U;
    for (i = 0U; i < load_count; i++) {
        uint32_t word = flash[NV_MENU_OFFSET + 1U + (i / 2U)];
        uint16_t raw = ((i & 1U) == 0U) ?
            (uint16_t)(word & 0xFFFFU) : (uint16_t)(word >> 16U);
        params[i] = (int16_t)raw;
    }

    G_menu_valid = true;
    return ERR_OK;
}
