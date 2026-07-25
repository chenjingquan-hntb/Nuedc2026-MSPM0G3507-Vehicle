/**
 * @file    bsp_line_sensor.c
 * @brief   感为无 MCU 八路灰度传感器采样 BSP 实现
 * @version 1.0
 * @date    2026-07-14
 */

#include "bsp_line_sensor.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

static volatile uint16_t G_line_sensor_frames[2U][BSP_LINE_SENSOR_CHANNEL_COUNT];
static volatile uint32_t G_line_sensor_frame_faults[2U];
static volatile uint32_t G_line_sensor_frame_versions[2U];
static volatile uint32_t G_line_sensor_frame_sequences[2U];
static volatile uint32_t G_line_sensor_sequence;
static volatile uint8_t G_line_sensor_channel;
static volatile uint8_t G_line_sensor_capture_index;
static volatile uint8_t G_line_sensor_committed_index;
static volatile bool G_line_sensor_frame_ready;
static bool G_line_sensor_initialized;

/**
 * @brief   Select the analog multiplexer channel for the next conversion.
 * @param   channel: Zero-based channel index.
 * @retval  ERR_OK: Channel selected.
 * @retval  ERR_RANGE: Channel is outside the sensor range.
 */
static int select_channel(uint8_t channel)
{
    if (channel >= BSP_LINE_SENSOR_CHANNEL_COUNT) return ERR_RANGE;

    DL_GPIO_clearPins(LINE_SENSOR_MUX_A_PORT,
                      LINE_SENSOR_MUX_A_AD0_PIN | LINE_SENSOR_MUX_A_AD1_PIN);
    DL_GPIO_clearPins(LINE_SENSOR_MUX_B_PORT, LINE_SENSOR_MUX_B_AD2_PIN);
    if ((channel & 0x01U) != 0U) {
        DL_GPIO_setPins(LINE_SENSOR_MUX_A_PORT, LINE_SENSOR_MUX_A_AD0_PIN);
    }
    if ((channel & 0x02U) != 0U) {
        DL_GPIO_setPins(LINE_SENSOR_MUX_A_PORT, LINE_SENSOR_MUX_A_AD1_PIN);
    }
    if ((channel & 0x04U) != 0U) {
        DL_GPIO_setPins(LINE_SENSOR_MUX_B_PORT, LINE_SENSOR_MUX_B_AD2_PIN);
    }
    return ERR_OK;
}

/**
 * @brief   Reset both frame buffers and scanner metadata.
 * @retval  ERR_OK: Context reset and CH1 selected.
 * @retval  Other: GPIO channel selection error.
 */
static int reset_context(void)
{
    uint8_t buffer;
    uint8_t channel;

    for (buffer = 0U; buffer < 2U; buffer++) {
        for (channel = 0U; channel < BSP_LINE_SENSOR_CHANNEL_COUNT; channel++) {
            G_line_sensor_frames[buffer][channel] = 0U;
        }
        G_line_sensor_frame_faults[buffer] = 0U;
        G_line_sensor_frame_versions[buffer] = 0U;
        G_line_sensor_frame_sequences[buffer] = 0U;
    }
    G_line_sensor_sequence = 0U;
    G_line_sensor_channel = 0U;
    G_line_sensor_capture_index = 0U;
    G_line_sensor_committed_index = 1U;
    G_line_sensor_frame_ready = false;
    return select_channel(0U);
}

/**
 * @brief   Copy the committed buffer while its ISR producer is paused.
 * @param   frame: Destination frame.
 * @retval  ERR_OK: Snapshot copied without tearing.
 * @note    The bounded eight-sample copy is far below the 250 us trigger period.
 */
static int copy_committed_frame(BSP_LineSensor_Frame_t *frame)
{
    uint8_t committed_index;
    uint8_t channel;
    uint8_t attempt;
    uint32_t version_before;
    uint32_t version_after;

    for (attempt = 0U; attempt < 3U; attempt++) {
        committed_index = G_line_sensor_committed_index;
        version_before = G_line_sensor_frame_versions[committed_index];
        if ((version_before & 1U) != 0U) continue;
        for (channel = 0U; channel < BSP_LINE_SENSOR_CHANNEL_COUNT; channel++) {
            frame->raw[channel] = G_line_sensor_frames[committed_index][channel];
        }
        frame->sequence = G_line_sensor_frame_sequences[committed_index];
        frame->fault_flags = G_line_sensor_frame_faults[committed_index];
        version_after = G_line_sensor_frame_versions[committed_index];
        if ((version_before == version_after) &&
            ((version_after & 1U) == 0U)) return ERR_OK;
    }
    return ERR_BUSY;
}

/**
 * @brief   Publish the completed buffer using an O(1) index exchange.
 * @retval  ERR_OK: Frame published.
 * @note    Frame readiness is tracked separately so all sequence values are valid.
 */
static int commit_frame(void)
{
    G_line_sensor_sequence++;
    G_line_sensor_frame_sequences[G_line_sensor_capture_index] =
        G_line_sensor_sequence;
    G_line_sensor_frame_versions[G_line_sensor_capture_index]++;
    G_line_sensor_committed_index = G_line_sensor_capture_index;
    G_line_sensor_capture_index ^= 1U;
    G_line_sensor_frame_faults[G_line_sensor_capture_index] = 0U;
    G_line_sensor_frame_ready = true;
    return ERR_OK;
}

int BSP_LineSensor_Init(void)
{
    int ret;

    if (G_line_sensor_initialized) return ERR_BUSY;

    ret = reset_context();
    if (ret != ERR_OK) return ret;
    NVIC_ClearPendingIRQ(LINE_SENSOR_ADC_INST_INT_IRQN);
    NVIC_EnableIRQ(LINE_SENSOR_ADC_INST_INT_IRQN);
    DL_ADC12_enableConversions(LINE_SENSOR_ADC_INST);
    DL_TimerG_startCounter(LINE_SENSOR_SCAN_TIMER_INST);
    G_line_sensor_initialized = true;
    return ERR_OK;
}

int BSP_LineSensor_DeInit(void)
{
    int ret;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;

    DL_TimerG_stopCounter(LINE_SENSOR_SCAN_TIMER_INST);
    DL_ADC12_disableConversions(LINE_SENSOR_ADC_INST);
    NVIC_DisableIRQ(LINE_SENSOR_ADC_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(LINE_SENSOR_ADC_INST_INT_IRQN);
    G_line_sensor_initialized = false;
    ret = reset_context();
    if (ret != ERR_OK) return ret;
    return ERR_OK;
}

int BSP_LineSensor_SelfTest(void)
{
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if (!DL_TimerG_isRunning(LINE_SENSOR_SCAN_TIMER_INST)) return ERR_FAULT;
    if (!G_line_sensor_frame_ready) return ERR_BUSY;
    return ERR_OK;
}

int BSP_LineSensor_GetFrame(BSP_LineSensor_Frame_t *frame)
{
    int ret;

    if (frame == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if (!G_line_sensor_frame_ready) return ERR_BUSY;

    ret = copy_committed_frame(frame);
    if (ret != ERR_OK) return ret;
    return ERR_OK;
}

void BSP_LineSensor_IRQHandler(void)
{
    DL_ADC12_IIDX interrupt_index;

    interrupt_index = DL_ADC12_getPendingInterrupt(LINE_SENSOR_ADC_INST);
    if (interrupt_index == DL_ADC12_IIDX_MEM0_RESULT_LOADED) {
        if (G_line_sensor_channel == 0U) {
            G_line_sensor_frame_versions[G_line_sensor_capture_index]++;
        }
        G_line_sensor_frames[G_line_sensor_capture_index]
                            [G_line_sensor_channel] =
            DL_ADC12_getMemResult(LINE_SENSOR_ADC_INST,
                                  LINE_SENSOR_ADC_ADCMEM_0);
        G_line_sensor_channel++;
        if (G_line_sensor_channel >= BSP_LINE_SENSOR_CHANNEL_COUNT) {
            (void)commit_frame();
            G_line_sensor_channel = 0U;
        }
        (void)select_channel(G_line_sensor_channel);
        DL_ADC12_enableConversions(LINE_SENSOR_ADC_INST);
    } else if (interrupt_index == DL_ADC12_IIDX_OVERFLOW) {
        G_line_sensor_frame_faults[G_line_sensor_capture_index] |=
            BSP_LINE_SENSOR_FAULT_ADC_OVERFLOW;
        DL_ADC12_enableConversions(LINE_SENSOR_ADC_INST);
    } else if (interrupt_index == DL_ADC12_IIDX_TRIG_OVERFLOW) {
        G_line_sensor_frame_faults[G_line_sensor_capture_index] |=
            BSP_LINE_SENSOR_FAULT_TRIG_OVERFLOW;
        DL_ADC12_enableConversions(LINE_SENSOR_ADC_INST);
    }
}
