#include "accel_processor.h"

#include <math.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"

#define ACCEL_MG_TO_MPS2          (ACCEL_GRAVITY_MPS2 / 1000.0f)
#define ACCEL_FILTER_MAX_NYQUIST   0.45f
#define ACCEL_PI_F                 3.14159265358979323846f
#define ACCEL_SQRT2_F              1.41421356237309504880f

typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float s1;
    float s2;
} Biquad_t;

static AccelProcessor_Output_t G_output;
static AccelProcessor_Status_t G_status;
static Biquad_t G_filter_x;
static Biquad_t G_filter_y;
static uint32_t G_state_started_ms;
static float G_calibration_sum_x_mg;
static float G_calibration_sum_y_mg;
static Imu_Vec3_t G_previous_sample_mg;
static bool G_previous_sample_valid;
static bool G_initialized;
static float G_cutoff_hz = ACCEL_FILTER_CUTOFF_HZ;

static float abs_f(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static void biquad_reset(Biquad_t *filter, float input)
{
    if (filter == NULL) return;
    filter->s1 = input * (1.0f - filter->b0);
    filter->s2 = input * (filter->b2 - filter->a2);
}

static float biquad_process(Biquad_t *filter, float input)
{
    float output = (filter->b0 * input) + filter->s1;
    filter->s1 = (filter->b1 * input) - (filter->a1 * output) + filter->s2;
    filter->s2 = (filter->b2 * input) - (filter->a2 * output);
    return output;
}

static int configure_filter(float cutoff_hz)
{
    float k;
    float k_squared;
    float norm;
    float b0;
    float b1;
    float a1;
    float a2;

    if ((cutoff_hz <= 0.0f) ||
        (cutoff_hz >= (ACCEL_SAMPLE_RATE_HZ * ACCEL_FILTER_MAX_NYQUIST))) {
        return ERR_RANGE;
    }

    k = tanf((ACCEL_PI_F * cutoff_hz) / ACCEL_SAMPLE_RATE_HZ);
    k_squared = k * k;
    norm = 1.0f / (1.0f + (ACCEL_SQRT2_F * k) + k_squared);
    b0 = k_squared * norm;
    b1 = 2.0f * b0;
    a1 = 2.0f * (k_squared - 1.0f) * norm;
    a2 = (1.0f - (ACCEL_SQRT2_F * k) + k_squared) * norm;

    G_filter_x.b0 = b0;
    G_filter_x.b1 = b1;
    G_filter_x.b2 = b0;
    G_filter_x.a1 = a1;
    G_filter_x.a2 = a2;
    G_filter_y = G_filter_x;
    G_cutoff_hz = cutoff_hz;
    G_status.cutoff_hz = cutoff_hz;
    return ERR_OK;
}

static void reset_runtime(uint32_t timestamp_ms)
{
    G_output = (AccelProcessor_Output_t){0};
    G_status.state = ACCEL_PROCESSOR_SETTLING;
    G_status.calibration_samples = 0U;
    G_status.calibration_target = ACCEL_CALIBRATION_SAMPLE_COUNT;
    G_status.rejected_samples = 0U;
    G_status.communication_errors = 0U;
    G_status.consecutive_communication_errors = 0U;
    G_status.offset_x_mg = 0.0f;
    G_status.offset_y_mg = 0.0f;
    G_status.last_error = ERR_OK;
    G_state_started_ms = timestamp_ms;
    G_calibration_sum_x_mg = 0.0f;
    G_calibration_sum_y_mg = 0.0f;
    G_previous_sample_mg = (Imu_Vec3_t){0};
    G_previous_sample_valid = false;
    G_filter_x.s1 = 0.0f;
    G_filter_x.s2 = 0.0f;
    G_filter_y.s1 = 0.0f;
    G_filter_y.s2 = 0.0f;
}

static bool calibration_sample_is_valid(const Imu_Vec3_t *sample)
{
    float z_error;

    if (sample == NULL) return false;
    z_error = abs_f(abs_f(sample->z) - 1000.0f);
    if ((abs_f(sample->x) > ACCEL_CALIBRATION_XY_LIMIT_MG) ||
        (abs_f(sample->y) > ACCEL_CALIBRATION_XY_LIMIT_MG) ||
        (z_error > ACCEL_CALIBRATION_Z_TOLERANCE_MG)) {
        return false;
    }
    if (G_previous_sample_valid &&
        ((abs_f(sample->x - G_previous_sample_mg.x) > ACCEL_CALIBRATION_DELTA_LIMIT_MG) ||
         (abs_f(sample->y - G_previous_sample_mg.y) > ACCEL_CALIBRATION_DELTA_LIMIT_MG) ||
         (abs_f(sample->z - G_previous_sample_mg.z) > ACCEL_CALIBRATION_DELTA_LIMIT_MG))) {
        return false;
    }
    return true;
}

static void reject_calibration_sample(void)
{
    G_status.calibration_samples = 0U;
    G_status.rejected_samples++;
    G_calibration_sum_x_mg = 0.0f;
    G_calibration_sum_y_mg = 0.0f;
    G_previous_sample_valid = false;
}

static int register_communication_error(int error_code)
{
    G_status.last_error = error_code;
    G_status.communication_errors++;
    if (G_status.consecutive_communication_errors < UINT8_MAX) {
        G_status.consecutive_communication_errors++;
    }
    if (G_status.consecutive_communication_errors >= ACCEL_COMM_FAILURE_LIMIT) {
        G_status.state = ACCEL_PROCESSOR_DEGRADED;
        G_output.valid = false;
    }
    return error_code;
}

int AccelProcessor_Init(uint32_t timestamp_ms)
{
    int ret = configure_filter(G_cutoff_hz);
    if (ret != ERR_OK) return ret;
    reset_runtime(timestamp_ms);
    G_initialized = true;
    return ERR_OK;
}

int AccelProcessor_Restart(uint32_t timestamp_ms)
{
    if (!G_initialized) return ERR_NOT_INIT;
    reset_runtime(timestamp_ms);
    return ERR_OK;
}

int AccelProcessor_SetCutoffHz(float cutoff_hz)
{
    int ret = configure_filter(cutoff_hz);
    if (ret != ERR_OK) return ret;
    if (G_initialized && G_output.calibrated) {
        biquad_reset(&G_filter_x, G_output.corrected_x_mps2);
        biquad_reset(&G_filter_y, G_output.corrected_y_mps2);
        G_output.filtered_x_mps2 = G_output.corrected_x_mps2;
        G_output.filtered_y_mps2 = G_output.corrected_y_mps2;
    }
    return ERR_OK;
}

int AccelProcessor_Service(uint32_t timestamp_ms)
{
    Imu_Vec3_t sample;
    bool data_ready;
    int ret;

    if (!G_initialized) return ERR_NOT_INIT;
    if (G_status.state == ACCEL_PROCESSOR_DEGRADED) return G_status.last_error;
    if (G_status.state == ACCEL_PROCESSOR_SETTLING) {
        if ((timestamp_ms - G_state_started_ms) < ACCEL_SETTLING_TIME_MS) {
            return ERR_OK;
        }
        G_status.state = ACCEL_PROCESSOR_CALIBRATING;
        G_state_started_ms = timestamp_ms;
    }

    ret = Imu_IsAccelDataReady(&data_ready);
    if (ret != ERR_OK) return register_communication_error(ret);
    if (!data_ready) return ERR_OK;

    ret = Imu_ReadAccel(&sample);
    if (ret != ERR_OK) return register_communication_error(ret);
    G_status.consecutive_communication_errors = 0U;
    G_status.last_error = ERR_OK;
    return AccelProcessor_ProcessSample(&sample, timestamp_ms);
}

int AccelProcessor_ProcessSample(const Imu_Vec3_t *sample_mg,
                                 uint32_t timestamp_ms)
{
    float corrected_x;
    float corrected_y;

    if (sample_mg == NULL) return ERR_PARAM;
    if (!G_initialized) return ERR_NOT_INIT;
    if (G_status.state == ACCEL_PROCESSOR_SETTLING) return ERR_BUSY;
    if (G_status.state == ACCEL_PROCESSOR_DEGRADED) return G_status.last_error;

    G_output.raw_x_mg = sample_mg->x;
    G_output.raw_y_mg = sample_mg->y;
    G_output.raw_z_mg = sample_mg->z;

    if (G_status.state == ACCEL_PROCESSOR_CALIBRATING) {
        if (!calibration_sample_is_valid(sample_mg)) {
            reject_calibration_sample();
            return ERR_BUSY;
        }

        G_calibration_sum_x_mg += sample_mg->x;
        G_calibration_sum_y_mg += sample_mg->y;
        G_previous_sample_mg = *sample_mg;
        G_previous_sample_valid = true;
        G_status.calibration_samples++;
        if (G_status.calibration_samples < ACCEL_CALIBRATION_SAMPLE_COUNT) {
            return ERR_BUSY;
        }

        G_status.offset_x_mg =
            G_calibration_sum_x_mg / (float)ACCEL_CALIBRATION_SAMPLE_COUNT;
        G_status.offset_y_mg =
            G_calibration_sum_y_mg / (float)ACCEL_CALIBRATION_SAMPLE_COUNT;
        G_status.state = ACCEL_PROCESSOR_READY;
        G_output.calibrated = true;
    }

    corrected_x = (sample_mg->x - G_status.offset_x_mg) * ACCEL_MG_TO_MPS2;
    corrected_y = (sample_mg->y - G_status.offset_y_mg) * ACCEL_MG_TO_MPS2;
    G_output.corrected_x_mps2 = corrected_x;
    G_output.corrected_y_mps2 = corrected_y;

    if (!G_output.valid) {
        biquad_reset(&G_filter_x, corrected_x);
        biquad_reset(&G_filter_y, corrected_y);
        G_output.filtered_x_mps2 = corrected_x;
        G_output.filtered_y_mps2 = corrected_y;
    } else {
        G_output.filtered_x_mps2 = biquad_process(&G_filter_x, corrected_x);
        G_output.filtered_y_mps2 = biquad_process(&G_filter_y, corrected_y);
    }

    G_output.timestamp_ms = timestamp_ms;
    G_output.sequence++;
    G_output.valid = true;
    return ERR_OK;
}

int AccelProcessor_GetOutput(AccelProcessor_Output_t *output)
{
    if (output == NULL) return ERR_PARAM;
    if (!G_initialized) return ERR_NOT_INIT;
    *output = G_output;
    return G_output.valid ? ERR_OK : ERR_BUSY;
}

int AccelProcessor_GetStatus(AccelProcessor_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_initialized) return ERR_NOT_INIT;
    *status = G_status;
    return ERR_OK;
}

const char *AccelProcessor_StateName(AccelProcessor_State_t state)
{
    switch (state) {
        case ACCEL_PROCESSOR_OFF: return "off";
        case ACCEL_PROCESSOR_SETTLING: return "settling";
        case ACCEL_PROCESSOR_CALIBRATING: return "calibrating";
        case ACCEL_PROCESSOR_READY: return "ready";
        case ACCEL_PROCESSOR_DEGRADED: return "degraded";
        default: return "unknown";
    }
}
