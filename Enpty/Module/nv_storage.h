/**
 * @file    nv_storage.h
 * @brief   Flash persistence for line calibration and menu parameters.
 * @version 1.2
 * @date    2026-07-30
 *
 * The module uses the last 1 KB sector of MSPM0G3507 MAIN Flash at
 * 0x0001FC00. Writes erase and rewrite the whole sector, use hardware-
 * generated ECC, and preserve the other valid data block.
 */

#ifndef NV_STORAGE_H
#define NV_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize validity state from the records currently stored in Flash. */
int NvStorage_Init(void);

/** Save the interactive line-sensor calibration result. */
int NvStorage_SaveCalibration(const void *result);

/** Load the line-sensor calibration result into the caller's buffer. */
int NvStorage_LoadCalibration(void *result);

/** Return whether a valid calibration record is available. */
bool NvStorage_IsValid(void);

/** Save all menu parameters; count must cover the complete persisted schema. */
int NvStorage_SaveMenuParams(const int16_t *params, uint8_t count);

/**
 * Load menu parameters. Legacy 8-parameter records are supported; parameters
 * absent from a legacy record retain the values already present in the array.
 */
int NvStorage_LoadMenuParams(int16_t *params, uint8_t count);

#ifdef __cplusplus
}
#endif

#endif /* NV_STORAGE_H */
