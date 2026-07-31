#ifndef ACCEL_PROCESSOR_H
#define ACCEL_PROCESSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "Module/imu.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ACCEL_PROCESSOR_OFF = 0,
    ACCEL_PROCESSOR_SETTLING,
    ACCEL_PROCESSOR_CALIBRATING,
    ACCEL_PROCESSOR_READY,
    ACCEL_PROCESSOR_DEGRADED,
} AccelProcessor_State_t;

typedef struct {
    float raw_x_mg;
    float raw_y_mg;
    float raw_z_mg;
    float corrected_x_mps2;
    float corrected_y_mps2;
    float filtered_x_mps2;
    float filtered_y_mps2;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool calibrated;
    bool valid;
} AccelProcessor_Output_t;

typedef struct {
    AccelProcessor_State_t state;
    uint16_t calibration_samples;
    uint16_t calibration_target;
    uint32_t rejected_samples;
    uint32_t communication_errors;
    uint8_t consecutive_communication_errors;
    float offset_x_mg;
    float offset_y_mg;
    float cutoff_hz;
    int last_error;
} AccelProcessor_Status_t;

/** Start settling and boot calibration. The BMI088 accel die must be ready. */
int AccelProcessor_Init(uint32_t timestamp_ms);

/** Poll data-ready and process at most one fresh BMI088 sample. */
int AccelProcessor_Service(uint32_t timestamp_ms);

/** Process one known-fresh sample. Exposed for deterministic tests/simulation. */
int AccelProcessor_ProcessSample(const Imu_Vec3_t *sample_mg,
                                 uint32_t timestamp_ms);

/** Restart settling/calibration after a low-level sensor recovery. */
int AccelProcessor_Restart(uint32_t timestamp_ms);

/** Configure the Butterworth cutoff; coefficients are recalculated once. */
int AccelProcessor_SetCutoffHz(float cutoff_hz);

int AccelProcessor_GetOutput(AccelProcessor_Output_t *output);
int AccelProcessor_GetStatus(AccelProcessor_Status_t *status);
const char *AccelProcessor_StateName(AccelProcessor_State_t state);

#ifdef __cplusplus
}
#endif

#endif /* ACCEL_PROCESSOR_H */
