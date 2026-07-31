/**
 * @file    attitude.c
 * @brief   自适应重力校正与静止 bias 约束的四元数姿态解算
 * @version 1.0
 * @date    2026-07-10
 */

#include <math.h>
#include <stddef.h>
#include "attitude.h"
#include "attitude_math.h"
#include "attitude_temperature.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_debug.h"

#define ATTITUDE_PI                         3.14159265358979323846f
#define ATTITUDE_RAD_TO_DEG                 (180.0f / ATTITUDE_PI)
#define ATTITUDE_DEG_TO_RAD                 (ATTITUDE_PI / 180.0f)

/** 模块内部唯一状态，避免向头文件暴露可变全局量。 */
typedef struct {
    bool initialized;
    bool ready;
    bool stationary;
    Attitude_Quaternion_t quaternion;
    Attitude_Vector_t gyro_bias_dps;
    Attitude_Vector_t gyro_motion_dps;
    Attitude_Vector_t pending_rotation_rad;
    Attitude_Vector_t accel_sum_mg;
    Attitude_Vector_t gyro_sum_dps;
    AttitudeTemperature_Model_t temperature_model;
    float temperature_sum_c;
    float last_temperature_c;
    float calibration_elapsed_s;
    float stationary_confidence;
    uint32_t calibration_sample_count;
    uint32_t accel_reject_count;
} Attitude_State_t;

/** 单帧内部计算结果，减少状态函数参数数量。 */
typedef struct {
    Attitude_Vector_t gyro_bias_dps;
    float accel_norm;
    float accel_weight;
    bool was_stationary;
    bool bias_allowed;
} Attitude_UpdateContext_t;

static Attitude_State_t G_attitude_state;
/** @brief 清空运行状态并建立合法单位四元数。 */
static int reset_runtime_state(void)
{
    G_attitude_state = (Attitude_State_t){0};
    G_attitude_state.quaternion.w = 1.0f;
    return ERR_OK;
}
/** @brief 计算三维向量模长。 */
static int calculate_vector_norm(const Attitude_Vector_t *vector, float *norm)
{
    if ((vector == NULL) || (norm == NULL)) {
        return ERR_PARAM;
    }

    *norm = sqrtf((vector->x * vector->x) + (vector->y * vector->y)
                  + (vector->z * vector->z));
    return ERR_OK;
}
/** @brief 校验一帧输入，防止非有限值污染持久状态。 */
static int validate_sample(const Attitude_Sample_t *sample)
{
    if (sample == NULL) {
        return ERR_PARAM;
    }
    if (!isfinite(sample->accel_mg.x) || !isfinite(sample->accel_mg.y)
        || !isfinite(sample->accel_mg.z) || !isfinite(sample->gyro_dps.x)
        || !isfinite(sample->gyro_dps.y) || !isfinite(sample->gyro_dps.z)
        || !isfinite(sample->temperature_c) || !isfinite(sample->dt_s)) {
        return ERR_PARAM;
    }
    if ((fabsf(sample->accel_mg.x) > ATTITUDE_ACCEL_AXIS_MAX_MG)
        || (fabsf(sample->accel_mg.y) > ATTITUDE_ACCEL_AXIS_MAX_MG)
        || (fabsf(sample->accel_mg.z) > ATTITUDE_ACCEL_AXIS_MAX_MG)
        || (fabsf(sample->gyro_dps.x) > ATTITUDE_GYRO_AXIS_MAX_DPS)
        || (fabsf(sample->gyro_dps.y) > ATTITUDE_GYRO_AXIS_MAX_DPS)
        || (fabsf(sample->gyro_dps.z) > ATTITUDE_GYRO_AXIS_MAX_DPS)
        || (sample->temperature_c < ATTITUDE_TEMPERATURE_MIN_C)
        || (sample->temperature_c > ATTITUDE_TEMPERATURE_MAX_C)
        || (sample->dt_s < ATTITUDE_DT_MIN_S)
        || (sample->dt_s > ATTITUDE_DT_MAX_S)) {
        return ERR_RANGE;
    }
    return ERR_OK;
}

/**
 * @brief   单次诊断日志 — 记录触发 ERR_RANGE 的具体越界值
 * @note    限频输出，防止阻塞调度器
 */
static void diagnose_range_fault(const Attitude_Sample_t *sample)
{
    static uint32_t silent = 0U;
    float abs_val;

    silent++;
    if (silent < 500U) return;
    silent = 0U;

    abs_val = fabsf(sample->accel_mg.x);
    if (abs_val > ATTITUDE_ACCEL_AXIS_MAX_MG) {
        Debug_Log(LOG_WARN, "ATT", "accel.x=%.1f mg exceeds max %.0f",
                  (double)sample->accel_mg.x, (double)ATTITUDE_ACCEL_AXIS_MAX_MG);
    }
    abs_val = fabsf(sample->accel_mg.y);
    if (abs_val > ATTITUDE_ACCEL_AXIS_MAX_MG) {
        Debug_Log(LOG_WARN, "ATT", "accel.y=%.1f mg exceeds max %.0f",
                  (double)sample->accel_mg.y, (double)ATTITUDE_ACCEL_AXIS_MAX_MG);
    }
    abs_val = fabsf(sample->accel_mg.z);
    if (abs_val > ATTITUDE_ACCEL_AXIS_MAX_MG) {
        Debug_Log(LOG_WARN, "ATT", "accel.z=%.1f mg exceeds max %.0f",
                  (double)sample->accel_mg.z, (double)ATTITUDE_ACCEL_AXIS_MAX_MG);
    }
    abs_val = fabsf(sample->gyro_dps.x);
    if (abs_val > ATTITUDE_GYRO_AXIS_MAX_DPS) {
        Debug_Log(LOG_WARN, "ATT", "gyro.x=%.1f dps exceeds max %.0f",
                  (double)sample->gyro_dps.x, (double)ATTITUDE_GYRO_AXIS_MAX_DPS);
    }
    abs_val = fabsf(sample->gyro_dps.y);
    if (abs_val > ATTITUDE_GYRO_AXIS_MAX_DPS) {
        Debug_Log(LOG_WARN, "ATT", "gyro.y=%.1f dps exceeds max %.0f",
                  (double)sample->gyro_dps.y, (double)ATTITUDE_GYRO_AXIS_MAX_DPS);
    }
    abs_val = fabsf(sample->gyro_dps.z);
    if (abs_val > ATTITUDE_GYRO_AXIS_MAX_DPS) {
        Debug_Log(LOG_WARN, "ATT", "gyro.z=%.1f dps exceeds max %.0f",
                  (double)sample->gyro_dps.z, (double)ATTITUDE_GYRO_AXIS_MAX_DPS);
    }
    if (sample->temperature_c < ATTITUDE_TEMPERATURE_MIN_C
        || sample->temperature_c > ATTITUDE_TEMPERATURE_MAX_C) {
        Debug_Log(LOG_WARN, "ATT", "temp=%.1f C out of [%.0f, %.0f]",
                  (double)sample->temperature_c,
                  (double)ATTITUDE_TEMPERATURE_MIN_C,
                  (double)ATTITUDE_TEMPERATURE_MAX_C);
    }
    if (sample->dt_s < ATTITUDE_DT_MIN_S || sample->dt_s > ATTITUDE_DT_MAX_S) {
        Debug_Log(LOG_WARN, "ATT", "dt=%.6f s out of [%.6f, %.6f]",
                  (double)sample->dt_s,
                  (double)ATTITUDE_DT_MIN_S,
                  (double)ATTITUDE_DT_MAX_S);
    }
}
/** @brief 按重力模长偏差计算加速度校正权重。 */
static int calculate_accel_weight(const Attitude_Vector_t *accel_mg,
                                  float *accel_norm, float *weight)
{
    float deviation_mg;
    int ret;

    if ((accel_mg == NULL) || (accel_norm == NULL) || (weight == NULL)) {
        return ERR_PARAM;
    }

    ret = calculate_vector_norm(accel_mg, accel_norm);
    if (ret != ERR_OK) {
        return ret;
    }
    deviation_mg = fabsf(*accel_norm - ATTITUDE_GRAVITY_MG);
    if (deviation_mg <= ATTITUDE_ACCEL_FULL_WEIGHT_MG) {
        *weight = 1.0f;
    } else if (deviation_mg >= ATTITUDE_ACCEL_REJECT_MG) {
        *weight = 0.0f;
    } else {
        *weight = (ATTITUDE_ACCEL_REJECT_MG - deviation_mg)
                  / (ATTITUDE_ACCEL_REJECT_MG
                     - ATTITUDE_ACCEL_FULL_WEIGHT_MG);
    }
    return ERR_OK;
}
/** @brief 更新用于静止检测的低通角速度。 */
static int update_motion_filter(const Attitude_Sample_t *sample)
{
    float alpha;
    Attitude_Vector_t *motion = &G_attitude_state.gyro_motion_dps;

    if (sample == NULL) {
        return ERR_PARAM;
    }
    alpha = sample->dt_s / (ATTITUDE_MOTION_TIME_CONSTANT_S + sample->dt_s);
    motion->x += alpha * (sample->gyro_dps.x - motion->x);
    motion->y += alpha * (sample->gyro_dps.y - motion->y);
    motion->z += alpha * (sample->gyro_dps.z - motion->z);
    return ERR_OK;
}
/** @brief 丢弃被运动打断的上电静止校准窗口。 */
static int clear_calibration_window(void)
{
    G_attitude_state.accel_sum_mg = (Attitude_Vector_t){0};
    G_attitude_state.gyro_sum_dps = (Attitude_Vector_t){0};
    G_attitude_state.temperature_sum_c = 0.0f;
    G_attitude_state.calibration_elapsed_s = 0.0f;
    G_attitude_state.calibration_sample_count = 0U;
    return ERR_OK;
}
/** @brief 累积上电静止样本，完成初始重力对准和 gyro bias。 */
static int update_calibration(const Attitude_Sample_t *sample,
                              float accel_weight)
{
    float gyro_norm;
    float inverse_count;
    int ret;

    if (sample == NULL) {
        return ERR_PARAM;
    }
    ret = calculate_vector_norm(&sample->gyro_dps, &gyro_norm);
    if (ret != ERR_OK) {
        return ret;
    }
    if ((accel_weight < ATTITUDE_ACCEL_TRUST_MIN)
        || (gyro_norm > ATTITUDE_CALIBRATION_GYRO_MAX_DPS)) {
        return clear_calibration_window();
    }

    G_attitude_state.accel_sum_mg.x += sample->accel_mg.x;
    G_attitude_state.accel_sum_mg.y += sample->accel_mg.y;
    G_attitude_state.accel_sum_mg.z += sample->accel_mg.z;
    G_attitude_state.gyro_sum_dps.x += sample->gyro_dps.x;
    G_attitude_state.gyro_sum_dps.y += sample->gyro_dps.y;
    G_attitude_state.gyro_sum_dps.z += sample->gyro_dps.z;
    G_attitude_state.temperature_sum_c += sample->temperature_c;
    G_attitude_state.calibration_elapsed_s += sample->dt_s;
    G_attitude_state.calibration_sample_count++;

    if ((G_attitude_state.calibration_elapsed_s + (0.5f * sample->dt_s))
        < ATTITUDE_CALIBRATION_TIME_S) {
        return ERR_OK;
    }
    inverse_count = 1.0f / (float)G_attitude_state.calibration_sample_count;
    G_attitude_state.gyro_bias_dps.x = G_attitude_state.gyro_sum_dps.x * inverse_count;
    G_attitude_state.gyro_bias_dps.y = G_attitude_state.gyro_sum_dps.y * inverse_count;
    G_attitude_state.gyro_bias_dps.z = G_attitude_state.gyro_sum_dps.z * inverse_count;
    G_attitude_state.accel_sum_mg.x *= inverse_count;
    G_attitude_state.accel_sum_mg.y *= inverse_count;
    G_attitude_state.accel_sum_mg.z *= inverse_count;
    G_attitude_state.last_temperature_c = G_attitude_state.temperature_sum_c
                                          * inverse_count;
    ret = AttitudeMath_AlignFromAccel(&G_attitude_state.accel_sum_mg,
                                      &G_attitude_state.quaternion);
    if (ret != ERR_OK) {
        return ret;
    }
    ret = AttitudeTemperature_Init(&G_attitude_state.temperature_model,
        G_attitude_state.last_temperature_c,
        &G_attitude_state.gyro_bias_dps);
    if (ret != ERR_OK) {
        return ret;
    }
    G_attitude_state.ready = true;
    G_attitude_state.stationary = true;
    G_attitude_state.stationary_confidence = 1.0f;
    return ERR_OK;
}
/** @brief 更新带迟滞的静止状态，并返回是否允许学习 bias。 */
static int update_stationary_state(const Attitude_Sample_t *sample,
                                   Attitude_UpdateContext_t *context)
{
    Attitude_Vector_t motion_corrected;
    Attitude_Vector_t raw_corrected;
    float motion_norm;
    float raw_norm;
    int ret;

    if ((sample == NULL) || (context == NULL)) {
        return ERR_PARAM;
    }
    motion_corrected.x = G_attitude_state.gyro_motion_dps.x - context->gyro_bias_dps.x;
    motion_corrected.y = G_attitude_state.gyro_motion_dps.y - context->gyro_bias_dps.y;
    motion_corrected.z = G_attitude_state.gyro_motion_dps.z - context->gyro_bias_dps.z;
    raw_corrected.x = sample->gyro_dps.x - context->gyro_bias_dps.x;
    raw_corrected.y = sample->gyro_dps.y - context->gyro_bias_dps.y;
    raw_corrected.z = sample->gyro_dps.z - context->gyro_bias_dps.z;
    ret = calculate_vector_norm(&motion_corrected, &motion_norm);
    if (ret != ERR_OK) {
        return ret;
    }
    ret = calculate_vector_norm(&raw_corrected, &raw_norm);
    if (ret != ERR_OK) {
        return ret;
    }
    context->bias_allowed = (context->accel_weight >= ATTITUDE_ACCEL_TRUST_MIN)
                            && (motion_norm < ATTITUDE_STATIONARY_GYRO_DPS)
                            && (raw_norm < ATTITUDE_CALIBRATION_GYRO_MAX_DPS);
    if (context->bias_allowed) {
        G_attitude_state.stationary_confidence += sample->dt_s
                                                  / ATTITUDE_STATIONARY_ENTER_S;
    } else {
        G_attitude_state.stationary_confidence -= sample->dt_s
                                                  / ATTITUDE_STATIONARY_EXIT_S;
    }
    G_attitude_state.stationary_confidence = fmaxf(0.0f,
        fminf(1.0f, G_attitude_state.stationary_confidence));
    if ((raw_norm >= ATTITUDE_CALIBRATION_GYRO_MAX_DPS)
        || (context->accel_weight <= 0.0f)) {
        G_attitude_state.stationary = false;
        G_attitude_state.stationary_confidence = 0.0f;
    } else if (G_attitude_state.stationary
               && (G_attitude_state.stationary_confidence <= ATTITUDE_STATIONARY_EXIT_LEVEL)) {
        G_attitude_state.stationary = false;
    } else if (!G_attitude_state.stationary
               && (G_attitude_state.stationary_confidence >= 1.0f)) {
        G_attitude_state.stationary = true;
    }
    return ERR_OK;
}
/** @brief 静止候选期间缓慢跟踪温变 bias。 */
static int update_gyro_bias(const Attitude_Sample_t *sample)
{
    float alpha;
    Attitude_Vector_t *bias = &G_attitude_state.gyro_bias_dps;

    if (sample == NULL) {
        return ERR_PARAM;
    }
    alpha = sample->dt_s / (ATTITUDE_BIAS_TIME_CONSTANT_S + sample->dt_s);
    bias->x += alpha * (sample->gyro_dps.x - bias->x);
    bias->y += alpha * (sample->gyro_dps.y - bias->y);
    bias->z += alpha * (sample->gyro_dps.z - bias->z);
    return AttitudeTemperature_Observe(&G_attitude_state.temperature_model,
        sample->temperature_c, &sample->gyro_dps, sample->dt_s);
}
/** @brief 融合角速度和可信重力方向，推进单位四元数。 */
static int update_quaternion(const Attitude_Sample_t *sample,
                             const Attitude_UpdateContext_t *context)
{
    Attitude_Quaternion_t *q = &G_attitude_state.quaternion;
    Attitude_Vector_t omega;
    float accel_x;
    float accel_y;
    float accel_z;
    float gravity_x;
    float gravity_y;
    float gravity_z;
    float error_x;
    float error_y;
    float error_z;

    if ((sample == NULL) || (context == NULL)) {
        return ERR_PARAM;
    }
    omega.x = (sample->gyro_dps.x - context->gyro_bias_dps.x) * ATTITUDE_DEG_TO_RAD;
    omega.y = (sample->gyro_dps.y - context->gyro_bias_dps.y) * ATTITUDE_DEG_TO_RAD;
    omega.z = (sample->gyro_dps.z - context->gyro_bias_dps.z) * ATTITUDE_DEG_TO_RAD;
    if (context->was_stationary) {
        if (context->bias_allowed) {
            G_attitude_state.pending_rotation_rad = (Attitude_Vector_t){0};
        } else {
            G_attitude_state.pending_rotation_rad.x += omega.x * sample->dt_s;
            G_attitude_state.pending_rotation_rad.y += omega.y * sample->dt_s;
            G_attitude_state.pending_rotation_rad.z += omega.z * sample->dt_s;
        }
        if (G_attitude_state.stationary) {
            omega = (Attitude_Vector_t){0};
        } else {
            omega.x = G_attitude_state.pending_rotation_rad.x / sample->dt_s;
            omega.y = G_attitude_state.pending_rotation_rad.y / sample->dt_s;
            omega.z = G_attitude_state.pending_rotation_rad.z / sample->dt_s;
            G_attitude_state.pending_rotation_rad = (Attitude_Vector_t){0};
        }
    }
    if ((context->accel_weight > 0.0f)
        && (context->accel_norm > ATTITUDE_ACCEL_NORM_MIN_MG)) {
        accel_x = sample->accel_mg.x / context->accel_norm;
        accel_y = sample->accel_mg.y / context->accel_norm;
        accel_z = sample->accel_mg.z / context->accel_norm;
        gravity_x = 2.0f * ((q->x * q->z) - (q->w * q->y));
        gravity_y = 2.0f * ((q->w * q->x) + (q->y * q->z));
        gravity_z = (q->w * q->w) - (q->x * q->x)
                    - (q->y * q->y) + (q->z * q->z);
        error_x = (accel_y * gravity_z) - (accel_z * gravity_y);
        error_y = (accel_z * gravity_x) - (accel_x * gravity_z);
        error_z = (accel_x * gravity_y) - (accel_y * gravity_x);
        omega.x += ATTITUDE_GRAVITY_GAIN * context->accel_weight * error_x;
        omega.y += ATTITUDE_GRAVITY_GAIN * context->accel_weight * error_y;
        omega.z += ATTITUDE_GRAVITY_GAIN * context->accel_weight * error_z;
    }
    return AttitudeMath_IntegrateQuaternion(q, &omega, sample->dt_s);
}
int Attitude_Init(void)
{
    int ret = reset_runtime_state();
    if (ret != ERR_OK) {
        return ret;
    }
    G_attitude_state.initialized = true;
    return ERR_OK;
}
int Attitude_DeInit(void)
{
    return reset_runtime_state();
}
int Attitude_SelfTest(void)
{
    Attitude_Quaternion_t *q = &G_attitude_state.quaternion;
    float norm;

    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    norm = sqrtf((q->w * q->w) + (q->x * q->x)
                 + (q->y * q->y) + (q->z * q->z));
    if (!isfinite(norm) || (norm < 0.99f) || (norm > 1.01f)) {
        return ERR_FAULT;
    }
    return ERR_OK;
}
int Attitude_Reset(void)
{
    int ret;

    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    ret = reset_runtime_state();
    if (ret != ERR_OK) {
        return ret;
    }
    G_attitude_state.initialized = true;
    return ERR_OK;
}
int Attitude_Update(const Attitude_Sample_t *sample)
{
    Attitude_UpdateContext_t context = {0};
    int ret;

    ret = validate_sample(sample);
    if (ret != ERR_OK) {
        if (ret == ERR_RANGE) diagnose_range_fault(sample);
        return ret;
    }
    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    G_attitude_state.last_temperature_c = sample->temperature_c;
    ret = update_motion_filter(sample);
    if (ret != ERR_OK) {
        return ret;
    }
    ret = calculate_accel_weight(&sample->accel_mg, &context.accel_norm,
                                 &context.accel_weight);
    if (ret != ERR_OK) {
        return ret;
    }
    if (context.accel_weight <= 0.0f) {
        G_attitude_state.accel_reject_count++;
    }
    if (!G_attitude_state.ready) {
        return update_calibration(sample, context.accel_weight);
    }
    ret = AttitudeTemperature_Predict(&G_attitude_state.temperature_model,
        sample->temperature_c, &G_attitude_state.gyro_bias_dps,
        &context.gyro_bias_dps);
    if (ret != ERR_OK) return ret;
    context.was_stationary = G_attitude_state.stationary;
    ret = update_stationary_state(sample, &context);
    if (ret != ERR_OK) {
        return ret;
    }
    if (context.bias_allowed) {
        ret = update_gyro_bias(sample);
    } else {
        ret = AttitudeTemperature_ResetWindow(
            &G_attitude_state.temperature_model);
    }
    if (ret != ERR_OK) return ret;
    return update_quaternion(sample, &context);
}
int Attitude_GetQuaternion(Attitude_Quaternion_t *quaternion)
{
    if (quaternion == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    if (!G_attitude_state.ready) {
        return ERR_BUSY;
    }
    *quaternion = G_attitude_state.quaternion;
    return ERR_OK;
}
int Attitude_GetEuler(Attitude_Euler_t *euler)
{
    const Attitude_Quaternion_t *q = &G_attitude_state.quaternion;
    float pitch_sine;

    if (euler == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    if (!G_attitude_state.ready) {
        return ERR_BUSY;
    }
    pitch_sine = 2.0f * ((q->w * q->y) - (q->z * q->x));
    pitch_sine = fmaxf(-1.0f, fminf(1.0f, pitch_sine));
    euler->roll_deg = atan2f(2.0f * ((q->w * q->x) + (q->y * q->z)),
        1.0f - (2.0f * ((q->x * q->x) + (q->y * q->y)))) * ATTITUDE_RAD_TO_DEG;
    euler->pitch_deg = asinf(pitch_sine) * ATTITUDE_RAD_TO_DEG;
    euler->yaw_deg = atan2f(2.0f * ((q->w * q->z) + (q->x * q->y)),
        1.0f - (2.0f * ((q->y * q->y) + (q->z * q->z)))) * ATTITUDE_RAD_TO_DEG;
    return ERR_OK;
}
int Attitude_GetGyroBias(Attitude_Vector_t *bias_dps)
{
    if (bias_dps == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    if (!G_attitude_state.ready) {
        *bias_dps = G_attitude_state.gyro_bias_dps;
        return ERR_OK;
    }
    return AttitudeTemperature_Predict(&G_attitude_state.temperature_model,
        G_attitude_state.last_temperature_c,
        &G_attitude_state.gyro_bias_dps, bias_dps);
}
int Attitude_GetStatus(Attitude_Status_t *status)
{
    if (status == NULL) {
        return ERR_PARAM;
    }
    if (!G_attitude_state.initialized) {
        return ERR_NOT_INIT;
    }
    status->ready = G_attitude_state.ready;
    status->stationary = G_attitude_state.stationary;
    status->temperature_compensation_ready =
        G_attitude_state.temperature_model.ready;
    status->calibration_progress = G_attitude_state.ready ? 1.0f
        : fminf(1.0f, G_attitude_state.calibration_elapsed_s
                       / ATTITUDE_CALIBRATION_TIME_S);
    status->accel_reject_count = G_attitude_state.accel_reject_count;
    status->temperature_c = G_attitude_state.last_temperature_c;
    status->temperature_span_c =
        G_attitude_state.temperature_model.temperature_max_c
        - G_attitude_state.temperature_model.temperature_min_c;
    status->gyro_temperature_slope_dps_per_c =
        G_attitude_state.temperature_model.slope_dps_per_c;
    status->temperature_observation_count =
        G_attitude_state.temperature_model.observation_count;
    return ERR_OK;
}
