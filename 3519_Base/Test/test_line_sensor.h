/**
 * @file  test_line_sensor.h
 * @brief 八路灰度模块测试入口
 */

#ifndef TEST_LINE_SENSOR_H
#define TEST_LINE_SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   执行全部八路灰度纯算法测试。
 * @retval  ERR_OK: 全部测试通过。
 * @retval  ERR_FAULT: 至少一项断言失败。
 * @note    仅在 INCLUDE_TESTS 构建中使用。
 */
int Test_LineSensor_RunAll(void);

#ifdef __cplusplus
}
#endif

#endif /* TEST_LINE_SENSOR_H */
