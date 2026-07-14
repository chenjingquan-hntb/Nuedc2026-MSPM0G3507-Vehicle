/**
 * @file  test_oled.h
 * @brief OLED sensor-page test entry
 */

#ifndef TEST_OLED_H
#define TEST_OLED_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   Run deterministic OLED sensor-page tests.
 * @retval  ERR_OK: all tests passed.
 * @retval  ERR_FAULT: at least one assertion failed.
 */
int Test_Oled_RunAll(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_OLED_H */
