/**
 * @file    bsp_tb6612.c
 * @brief   Dual-channel TB6612 brushed-motor driver abstraction
 * @version 1.1
 * @date    2026-07-24
 */

#include "bsp_tb6612.h"

#include <stddef.h>
#include <stdint.h>

#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

static BSP_Tb6612_Status_t G_tb6612_status;

static int validate_channel(BSP_Tb6612_Channel_t channel)
{
    return (channel < BSP_TB6612_CHANNEL_COUNT) ? ERR_OK : ERR_RANGE;
}

static int validate_stop_mode(BSP_Tb6612_StopMode_t stop_mode)
{
    return ((stop_mode == BSP_TB6612_STOP_COAST) ||
            (stop_mode == BSP_TB6612_STOP_BRAKE)) ? ERR_OK : ERR_RANGE;
}

#if (TB6612_HARDWARE_CONFIGURED != 0U)
typedef struct {
    DL_TIMER_CC_INDEX pwm_cc_index;
    uint32_t input_1_pin;
    uint32_t input_2_pin;
    int direction_sign;
} BSP_Tb6612_ChannelConfig_t;

static const BSP_Tb6612_ChannelConfig_t
    k_channel_config[BSP_TB6612_CHANNEL_COUNT] = {
    {
        TB6612_LEFT_PWM_CC_INDEX,
        TB6612_AIN1_PIN,
        TB6612_AIN2_PIN,
        TB6612_LEFT_DIRECTION_SIGN,
    },
    {
        TB6612_RIGHT_PWM_CC_INDEX,
        TB6612_BIN1_PIN,
        TB6612_BIN2_PIN,
        TB6612_RIGHT_DIRECTION_SIGN,
    },
};

static int get_channel_config(BSP_Tb6612_Channel_t channel,
                              const BSP_Tb6612_ChannelConfig_t **config)
{
    if (config == NULL) return ERR_PARAM;
    if (validate_channel(channel) != ERR_OK) return ERR_RANGE;
    *config = &k_channel_config[channel];
    return ERR_OK;
}

static int set_input_pair(BSP_Tb6612_Channel_t channel,
                          bool input_1, bool input_2)
{
    const BSP_Tb6612_ChannelConfig_t *config;
    int ret = get_channel_config(channel, &config);

    if (ret != ERR_OK) return ret;
    if (input_1) {
        DL_GPIO_setPins(TB6612_DIRECTION_PORT, config->input_1_pin);
    } else {
        DL_GPIO_clearPins(TB6612_DIRECTION_PORT, config->input_1_pin);
    }
    if (input_2) {
        DL_GPIO_setPins(TB6612_DIRECTION_PORT, config->input_2_pin);
    } else {
        DL_GPIO_clearPins(TB6612_DIRECTION_PORT, config->input_2_pin);
    }
    return ERR_OK;
}

static int set_direction(BSP_Tb6612_Channel_t channel, int direction)
{
    const BSP_Tb6612_ChannelConfig_t *config;
    int physical_direction;
    int ret = get_channel_config(channel, &config);

    if (ret != ERR_OK) return ret;
    physical_direction = direction * config->direction_sign;
    if (physical_direction > 0) return set_input_pair(channel, true, false);
    if (physical_direction < 0) return set_input_pair(channel, false, true);
    return set_input_pair(channel, false, false);
}

static int set_pwm_duty(BSP_Tb6612_Channel_t channel,
                        uint16_t duty_permyriad)
{
    const BSP_Tb6612_ChannelConfig_t *config;
    uint32_t duty_ticks;
    uint32_t compare_value;
    int ret;

    if (validate_channel(channel) != ERR_OK) return ERR_RANGE;
    if (duty_permyriad > BSP_TB6612_DUTY_MAX_PERMYRIAD) return ERR_RANGE;
    ret = get_channel_config(channel, &config);
    if (ret != ERR_OK) return ret;
    duty_ticks = ((uint32_t)duty_permyriad * TB6612_PWM_PERIOD_TICKS) /
                 BSP_TB6612_DUTY_MAX_PERMYRIAD;
    compare_value = TB6612_PWM_PERIOD_TICKS - duty_ticks;
    DL_Timer_setCaptureCompareValue(TB6612_PWM_PERIPH, compare_value,
                                    config->pwm_cc_index);
    return ERR_OK;
}

static int set_standby_pin(bool enabled)
{
#if defined(INCLUDE_TESTS)
    /* Unit-test builds exercise control logic without energizing the bridge. */
    (void)enabled;
    DL_GPIO_clearPins(TB6612_STBY_PORT, TB6612_STBY_PIN);
#else
    if (enabled) DL_GPIO_setPins(TB6612_STBY_PORT, TB6612_STBY_PIN);
    else DL_GPIO_clearPins(TB6612_STBY_PORT, TB6612_STBY_PIN);
#endif
    return ERR_OK;
}

static int initialize_safe_outputs(void)
{
    uint32_t direction_pins = TB6612_AIN1_PIN | TB6612_AIN2_PIN |
                              TB6612_BIN1_PIN | TB6612_BIN2_PIN;
    int ret;

    DL_GPIO_clearPins(TB6612_STBY_PORT, TB6612_STBY_PIN);
    DL_GPIO_clearPins(TB6612_DIRECTION_PORT, direction_pins);
    ret = set_pwm_duty(BSP_TB6612_CHANNEL_LEFT, 0U);
    if (ret != ERR_OK) return ret;
    ret = set_pwm_duty(BSP_TB6612_CHANNEL_RIGHT, 0U);
    if (ret != ERR_OK) return ret;
    if (!DL_Timer_isRunning(TB6612_PWM_PERIPH)) {
        DL_Timer_startCounter(TB6612_PWM_PERIPH);
    }
    return ERR_OK;
}
#else
static int set_standby_pin(bool enabled)
{
    (void)enabled;
#if defined(INCLUDE_TESTS)
    return ERR_OK;
#else
    return ERR_FAULT;
#endif
}
#endif

int BSP_Tb6612_Init(void)
{
    int ret;

    if (G_tb6612_status.initialized) return ERR_BUSY;
#if (TB6612_HARDWARE_CONFIGURED == 0U) && !defined(INCLUDE_TESTS)
    return ERR_FAULT;
#endif
    G_tb6612_status = (BSP_Tb6612_Status_t){0};
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    ret = initialize_safe_outputs();
#else
    ret = set_standby_pin(false);
#endif
    if (ret != ERR_OK) return ret;
    G_tb6612_status.stop_mode = BSP_TB6612_STOP_COAST;
    G_tb6612_status.initialized = true;
    return ERR_OK;
}

int BSP_Tb6612_DeInit(void)
{
    int ret;

    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
    ret = BSP_Tb6612_SetStandby(false);
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    DL_Timer_stopCounter(TB6612_PWM_PERIPH);
#endif
    G_tb6612_status.initialized = false;
    return ret;
}

int BSP_Tb6612_SelfTest(void)
{
    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    if (!DL_Timer_isRunning(TB6612_PWM_PERIPH)) return ERR_FAULT;
#elif !defined(INCLUDE_TESTS)
    return ERR_FAULT;
#endif
    return ERR_OK;
}

int BSP_Tb6612_SetOutput(BSP_Tb6612_Channel_t channel,
                         int16_t duty_permyriad)
{
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    int direction;
    uint16_t duty_absolute;
    int ret;
#endif

    if (validate_channel(channel) != ERR_OK) return ERR_RANGE;
    if ((duty_permyriad < -BSP_TB6612_DUTY_MAX_PERMYRIAD) ||
        (duty_permyriad > BSP_TB6612_DUTY_MAX_PERMYRIAD)) return ERR_RANGE;
    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    direction = (duty_permyriad > 0) - (duty_permyriad < 0);
    duty_absolute = (uint16_t)((duty_permyriad < 0) ?
        -(int32_t)duty_permyriad : duty_permyriad);
    if (((G_tb6612_status.duty_permyriad[channel] > 0) &&
         (duty_permyriad < 0)) ||
        ((G_tb6612_status.duty_permyriad[channel] < 0) &&
         (duty_permyriad > 0))) {
        ret = set_pwm_duty(channel, 0U);
        if (ret != ERR_OK) return ret;
    }
    ret = set_direction(channel, direction);
    if (ret != ERR_OK) return ret;
    ret = set_pwm_duty(channel, duty_absolute);
    if (ret != ERR_OK) return ret;
#endif
    G_tb6612_status.duty_permyriad[channel] = duty_permyriad;
    G_tb6612_status.stop_mode = BSP_TB6612_STOP_COAST;
    return ERR_OK;
}

int BSP_Tb6612_SetStandby(bool enabled)
{
    int ret;

    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
    if (!enabled) {
        ret = BSP_Tb6612_Stop(BSP_TB6612_STOP_COAST);
        if (ret != ERR_OK) return ret;
    }
    ret = set_standby_pin(enabled);
    if (ret != ERR_OK) return ret;
    G_tb6612_status.standby_enabled = enabled;
    return ERR_OK;
}

int BSP_Tb6612_Stop(BSP_Tb6612_StopMode_t stop_mode)
{
    int ret;

    if (validate_stop_mode(stop_mode) != ERR_OK) return ERR_RANGE;
    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
    ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_LEFT, 0);
    if (ret != ERR_OK) return ret;
    ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_RIGHT, 0);
    if (ret != ERR_OK) return ret;
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    if (stop_mode == BSP_TB6612_STOP_BRAKE) {
        ret = set_input_pair(BSP_TB6612_CHANNEL_LEFT, true, true);
        if (ret != ERR_OK) return ret;
        ret = set_input_pair(BSP_TB6612_CHANNEL_RIGHT, true, true);
        if (ret != ERR_OK) return ret;
    }
#endif
    G_tb6612_status.stop_mode = stop_mode;
    return ERR_OK;
}

int BSP_Tb6612_GetStatus(BSP_Tb6612_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_tb6612_status.initialized) return ERR_NOT_INIT;
    *status = G_tb6612_status;
    return ERR_OK;
}
