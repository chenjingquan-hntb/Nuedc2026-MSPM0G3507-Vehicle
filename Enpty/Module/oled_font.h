/**
 * @file  oled_font.h
 * @brief Internal 5x7 glyph lookup for the OLED module
 */

#ifndef OLED_FONT_H
#define OLED_FONT_H

#include <stdint.h>

/**
 * @brief   Copy a 5-column glyph for a supported ASCII character.
 * @param   character: character to look up
 * @param   columns: output array of five column bytes
 * @retval  ERR_OK: glyph found
 * @retval  ERR_PARAM: columns is NULL
 * @retval  ERR_NOT_FOUND: unsupported character, blank glyph returned
 */
int OledFont_GetGlyph(char character, uint8_t columns[5]);

#endif /* OLED_FONT_H */
