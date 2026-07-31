/**
 * @file    menu.c
 * @brief   四级按键菜单 + 参数整定 + Q1 循迹接入实现
 * @version 1.0
 * @date    2026-07-30
 */

#include "menu.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

#include "BSP/bsp_button.h"
#include "BSP/bsp_motor.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
#include "App/app_qd_control.h"
#include "BSP/bsp_can.h"
#include "BSP/bsp_qd4310.h"
#endif
#include "Module/line_follower.h"
#include "Module/line_sensor.h"
#include "Module/nv_storage.h"
#include "Module/oled.h"

/* Forward declarations */
struct MenuPage;
typedef struct MenuPage MenuPage_t;

typedef enum {
    MENU_ITEM_SUBMENU = 0,
    MENU_ITEM_ACTION,
    MENU_ITEM_PARAM,
} MenuItem_Type_t;

typedef struct {
    const char       *name;
    MenuItem_Type_t   type;
    union {
        const MenuPage_t *submenu;
        int             (*action)(void);
        Menu_ParamId_t    param_id;
    } target;
} MenuItem_t;

struct MenuPage {
    const char     *title;
    const MenuItem_t *items;
    uint8_t          item_count;
};

/* ---- Runtime parameter storage ---- */
static const Menu_ParamDef_t G_param_defs[MENU_PARAM_COUNT] = {
    { "BaseSpeed",  400,  100, 1000, 50, 0 },
    { "PosKP",      105,    1, 3000, 10, 0 },
    { "PosKD",     1300,    0, 5000, 10, 0 },
    { "SpdKP",       18,    0,  100,  5, 1 },
    { "SpdKD",        0,    0,  100,  5, 1 },
    { "SpdKI",        1,    0,  100,  5, 1 },
    { "StartDelay",2000,    0, 5000, 100, 0 },
    { "FinChan",      5,    1,    8,  1, 0 },
    { "FinHold",     10,    5,  100,  5, 0 },
    { "EMA Alpha",   33,    5,  100,  5, 0 },
    { "Reserved",     0,    0,    0,  1, 0 },
};

static int16_t G_params[MENU_PARAM_COUNT];

/* ---- Menu state ---- */
typedef enum {
    MENU_STATE_NAVIGATE = 0,
    MENU_STATE_EDIT,
    MENU_STATE_CALIBRATE,
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    MENU_STATE_QD_STATUS,
#endif
} Menu_State_t;

static const MenuPage_t *G_current_page;
static const MenuPage_t *G_page_stack[4];
static uint8_t           G_stack_depth;
static uint8_t           G_cursor;
static uint8_t           G_scroll_offset;
static Menu_State_t      G_menu_state;
static Menu_ParamId_t    G_edit_param;
static int16_t           G_edit_value;
static bool              G_initialized;
static bool              G_menu_active;
static bool              G_q1_running;
static bool              G_calib_save_error;
static bool              G_param_save_error;
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static int               G_qd_action_result;
static uint8_t           G_qd_status_view;
#endif

/* ---- Page definitions ---- */
static int action_start_q1(void);
static int action_stop_q1(void);
static int action_calibrate(void);
static int action_exit_menu(void);
static int render_calibrate(char lines[8][21 + 1]);
static int handle_calibrate(void);
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static int action_show_qd_status(void);
static int action_restart_qd(void);
static int action_stop_qd(void);
static int render_qd_status(char lines[8][21 + 1]);
static int handle_qd_status(void);
#endif

static const MenuPage_t G_page_tuning;
static const MenuPage_t G_page_q1;
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static const MenuPage_t G_page_qd;
#endif
static const MenuPage_t G_page_main;

/* ---- Q1 submenu items ---- */
static const MenuItem_t G_items_q1[] = {
    { "Start Q1",  MENU_ITEM_ACTION, { .action = action_start_q1  } },
    { "Stop Q1",   MENU_ITEM_ACTION, { .action = action_stop_q1   } },
    { "Calibrate", MENU_ITEM_ACTION, { .action = action_calibrate } },
    { "Back",      MENU_ITEM_ACTION, { .action = action_exit_menu } },
};

static const MenuPage_t G_page_q1 = {
    "Q1 Line Racing",
    G_items_q1,
    (uint8_t)(sizeof(G_items_q1) / sizeof(G_items_q1[0])),
};

/* ---- Tuning submenu items ---- */
static const MenuItem_t G_items_tuning[] = {
    { "Speed",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_BASE_SPEED    } },
    { "PosKP",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_POS_KP        } },
    { "PosKD",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_POS_KD        } },
    { "SpdKP",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_SPD_KP        } },
    { "SpdKD",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_SPD_KD        } },
    { "SpdKI",     MENU_ITEM_PARAM, { .param_id = MENU_PARAM_SPD_KI        } },
    { "StartDelay",MENU_ITEM_PARAM, { .param_id = MENU_PARAM_STARTUP_DELAY } },
    { "FinChan",   MENU_ITEM_PARAM, { .param_id = MENU_PARAM_FINISH_ACTIVE } },
    { "FinHold",   MENU_ITEM_PARAM, { .param_id = MENU_PARAM_FINISH_HOLD   } },
    { "EMA Alpha", MENU_ITEM_PARAM, { .param_id = MENU_PARAM_EMA_ALPHA     } },
    { "Back",      MENU_ITEM_ACTION,{ .action = action_exit_menu           } },
};

static const MenuPage_t G_page_tuning = {
    "Tuning Params",
    G_items_tuning,
    (uint8_t)(sizeof(G_items_tuning) / sizeof(G_items_tuning[0])),
};

#if APP_CAN_ENABLED && APP_QD4310_ENABLED
/* ---- QD4310 submenu items ---- */
static const MenuItem_t G_items_qd[] = {
    { "Live Status", MENU_ITEM_ACTION, { .action = action_show_qd_status } },
    { "Safe Restart",MENU_ITEM_ACTION, { .action = action_restart_qd    } },
    { "Emergency Stop", MENU_ITEM_ACTION, { .action = action_stop_qd   } },
    { "Back",        MENU_ITEM_ACTION, { .action = action_exit_menu     } },
};

static const MenuPage_t G_page_qd = {
    "QD4310 Motor",
    G_items_qd,
    (uint8_t)(sizeof(G_items_qd) / sizeof(G_items_qd[0])),
};
#endif

/* ---- Main menu items ---- */
static const MenuItem_t G_items_main[] = {
    { "Q1 Racing", MENU_ITEM_SUBMENU, { .submenu = &G_page_q1     } },
    { "Tuning",    MENU_ITEM_SUBMENU, { .submenu = &G_page_tuning } },
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    { "QD4310 Motor", MENU_ITEM_SUBMENU, { .submenu = &G_page_qd } },
#endif
    { "Exit Menu", MENU_ITEM_ACTION,  { .action = action_exit_menu } },
};

static const MenuPage_t G_page_main = {
    "2026DS Racer",
    G_items_main,
    (uint8_t)(sizeof(G_items_main) / sizeof(G_items_main[0])),
};

/* ---- Page rendering ---- */
static int render_navigate(const MenuPage_t *page, uint8_t cursor,
                           uint8_t scroll, char lines[8][21 + 1])
{
    uint8_t i;
    uint8_t display_row = 1U;

    (void)snprintf(lines[0], 22, "%-21s", page->title);

    for (i = scroll; (i < page->item_count) && (display_row < 7U); i++) {
        const MenuItem_t *item = &page->items[i];
        char prefix = (i == cursor) ? '>' : ' ';

        if (item->type == MENU_ITEM_PARAM) {
            const Menu_ParamDef_t *def =
                &G_param_defs[item->target.param_id];
            int16_t val = G_params[item->target.param_id];
            if (def->decimals == 1U) {
                int16_t int_part = val / 10;
                uint8_t frac = (uint8_t)((val >= 0) ? (val % 10) :
                                                  ((-val) % 10));
                char sign = (val < 0 && int_part == 0) ? '-' : ' ';
                (void)snprintf(lines[display_row], 22, "%c%-11s%c%d.%1u",
                               prefix, item->name, sign,
                               (int)(int_part >= 0 ? int_part : -int_part),
                               (unsigned)frac);
            } else {
                (void)snprintf(lines[display_row], 22, "%c%-11s %5d",
                               prefix, item->name, (int)val);
            }
        } else {
            (void)snprintf(lines[display_row], 22, "%c%s",
                           prefix, item->name);
        }
        display_row++;
    }
    for (; display_row < 7U; display_row++) {
        lines[display_row][0] = '\0';
    }
    (void)snprintf(lines[7], 22, "[^][v]  [OK]  [X]");
    return ERR_OK;
}

static int render_edit(Menu_ParamId_t param_id, int16_t edit_value,
                       char lines[8][21 + 1])
{
    const Menu_ParamDef_t *def = &G_param_defs[param_id];

    (void)snprintf(lines[0], 22, "%-21s", def->name);
    lines[1][0] = '\0';
    if (def->decimals == 1U) {
        int16_t int_part = edit_value / 10;
        uint8_t frac = (uint8_t)((edit_value >= 0) ? (edit_value % 10) :
                                                     ((-edit_value) % 10));
        char sign = (edit_value < 0 && int_part == 0) ? '-' : ' ';
        (void)snprintf(lines[2], 22, "    < %c%d.%1u  >    ",
                       sign, (int)(int_part >= 0 ? int_part : -int_part),
                       (unsigned)frac);
    } else {
        (void)snprintf(lines[2], 22, "    <  %5d  >    ", (int)edit_value);
    }
    lines[3][0] = '\0';
    if (G_param_save_error) {
        (void)snprintf(lines[4], 22, "Save failed; [X] back");
    } else {
        lines[4][0] = '\0';
    }
    if (def->decimals == 1U) {
        /* Manual fixed-point to avoid pulling in float printf */
        int16_t min_int = def->min_val / 10;
        uint8_t min_frac = (uint8_t)(def->min_val % 10);
        int16_t max_int = def->max_val / 10;
        uint8_t max_frac = (uint8_t)(def->max_val % 10);
        int16_t stp_int = def->step / 10;
        uint8_t stp_frac = (uint8_t)(def->step % 10);
        (void)snprintf(lines[5], 22, "%d.%1u-%d.%1u st:%d.%1u",
                       (int)min_int, (unsigned)min_frac,
                       (int)max_int, (unsigned)max_frac,
                       (int)stp_int, (unsigned)stp_frac);
    } else {
        (void)snprintf(lines[5], 22, "%d - %d  step:%d",
                       (int)def->min_val, (int)def->max_val, (int)def->step);
    }
    lines[6][0] = '\0';
    (void)snprintf(lines[7], 22, "[^+] [v-]  [OK]  [X]");
    return ERR_OK;
}

#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static const char *qd_state_name(AppQdControl_State_t state)
{
    switch (state) {
        case APP_QD_CONTROL_STATE_WAIT_READY:   return "WAIT";
        case APP_QD_CONTROL_STATE_ARM_DELAY:    return "ARM WAIT";
        case APP_QD_CONTROL_STATE_ZERO_CURRENT: return "ZERO I";
        case APP_QD_CONTROL_STATE_HOMING:       return "HOMING";
        case APP_QD_CONTROL_STATE_SETTLING:     return "SETTLE";
        case APP_QD_CONTROL_STATE_HANDOVER:     return "HANDOVER";
        case APP_QD_CONTROL_STATE_RUNNING:      return "RUNNING";
        case APP_QD_CONTROL_STATE_FAULT:        return "FAULT";
        default:                                return "UNKNOWN";
    }
}

static const char *qd_fault_name(AppQdControl_Fault_t fault)
{
    switch (fault) {
        case APP_QD_CONTROL_FAULT_NONE:              return "NONE";
        case APP_QD_CONTROL_FAULT_INITIAL_ANGLE:     return "INIT ANG";
        case APP_QD_CONTROL_FAULT_ENABLE_TIMEOUT:    return "ENABLE";
        case APP_QD_CONTROL_FAULT_WRONG_DIRECTION:   return "DIRECTION";
        case APP_QD_CONTROL_FAULT_NO_PROGRESS:       return "NO MOVE";
        case APP_QD_CONTROL_FAULT_HOMING_TIMEOUT:    return "HOME TO";
        case APP_QD_CONTROL_FAULT_SETTLE_TIMEOUT:    return "SETTLE TO";
        case APP_QD_CONTROL_FAULT_OVERCURRENT:       return "CURRENT";
        case APP_QD_CONTROL_FAULT_COMMAND:           return "COMMAND";
        case APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM: return "DISARM";
        case APP_QD_CONTROL_FAULT_ACTUATOR:          return "ACTUATOR";
        case APP_QD_CONTROL_FAULT_USER_STOP:         return "USER STOP";
        case APP_QD_CONTROL_FAULT_ACCEL_TIMEOUT:     return "ACCEL TO";
        default:                                     return "UNKNOWN";
    }
}

static const char *qd_mode_name(BSP_QD4310_Mode_t mode)
{
    switch (mode) {
        case BSP_QD4310_MODE_CURRENT:    return "CUR";
        case BSP_QD4310_MODE_SPEED:      return "SPD";
        case BSP_QD4310_MODE_ANGLE:      return "ANG";
        case BSP_QD4310_MODE_ANGLE_STEP: return "STEP";
        case BSP_QD4310_MODE_LOW_SPEED:  return "LOW";
        default:                         return "UNK";
    }
}

static const char *qd_stop_name(BSP_QD4310_StopReason_t reason)
{
    switch (reason) {
        case BSP_QD4310_STOP_NONE:             return "NONE";
        case BSP_QD4310_STOP_USER:             return "USER";
        case BSP_QD4310_STOP_COMMAND_TIMEOUT:  return "CMD TO";
        case BSP_QD4310_STOP_FEEDBACK_TIMEOUT: return "FB TO";
        case BSP_QD4310_STOP_MOTOR_FAULT:      return "MOTOR";
        case BSP_QD4310_STOP_CAN_FAULT:        return "CAN";
        default:                               return "UNKNOWN";
    }
}

static const char *can_error_name(uint8_t error_code)
{
    switch (error_code) {
        case 0U: return "NONE";
        case 1U: return "STUFF";
        case 2U: return "FORM";
        case 3U: return "ACK";
        case 4U: return "BIT1";
        case 5U: return "BIT0";
        case 6U: return "CRC";
        case 7U: return "N/C";
        default: return "UNK";
    }
}

static int render_qd_status(char lines[8][21 + 1])
{
    AppQdControl_Status_t app_status;
    BSP_QD4310_Status_t motor_status;
    BSP_CAN_Status_t can_status;
    uint8_t i;
    int ret;

    for (i = 0U; i < 8U; i++) lines[i][0] = '\0';

    if (G_qd_status_view != 0U) {
        (void)snprintf(lines[0], 22, "%-21s", "CAN/QD Diagnostics");
        ret = BSP_CAN_GetStatus(&can_status);
        if (ret == ERR_NOT_INIT) {
            (void)snprintf(lines[2], 22, "CAN not initialized");
        } else {
            (void)snprintf(lines[1], 22, "B:%u P:%u W:%u L:%s",
                           can_status.bus_off ? 1U : 0U,
                           can_status.error_passive ? 1U : 0U,
                           can_status.warning ? 1U : 0U,
                           can_error_name(can_status.last_error_code));
            (void)snprintf(lines[2], 22, "TEC:%u REC:%u A:%u",
                           (unsigned)can_status.tx_error_count,
                           (unsigned)can_status.rx_error_count,
                           (unsigned)can_status.activity);
            (void)snprintf(lines[3], 22, "TX:%lu RX:%lu",
                           (unsigned long)can_status.tx_count,
                           (unsigned long)can_status.rx_count);
            (void)snprintf(lines[4], 22, "Q:%u/%u OV:%lu/%lu",
                           (unsigned)can_status.tx_pending,
                           (unsigned)can_status.rx_pending,
                           (unsigned long)can_status.tx_overflow_count,
                           (unsigned long)can_status.rx_overflow_count);
        }

        ret = BSP_QD4310_GetStatus(&motor_status);
        if (ret == ERR_OK) {
            (void)snprintf(lines[5], 22, "QD:%02X Det:%u On:%u",
                           (unsigned)motor_status.node_id,
                           motor_status.node_id_detected ? 1U : 0U,
                           motor_status.online ? 1U : 0U);
            (void)snprintf(lines[6], 22, "Probe:%02X N:%lu",
                           (unsigned)motor_status.discovery_probe_id,
                           (unsigned long)motor_status.discovery_probe_count);
        } else {
            (void)snprintf(lines[5], 22, "QD status error:%d", ret);
        }
        (void)snprintf(lines[7], 22, "[UD]View [OK]RST [X]");
        return ERR_OK;
    }

    (void)snprintf(lines[0], 22, "%-21s", "QD4310 Status");
    (void)AppQdControl_GetStatus(&app_status);
    if (!app_status.available) {
        (void)snprintf(lines[2], 22, "Driver unavailable");
        (void)snprintf(lines[7], 22, "[UD]View [X]Back");
        return ERR_OK;
    }

    ret = BSP_QD4310_GetStatus(&motor_status);
    if (ret != ERR_OK) {
        (void)snprintf(lines[2], 22, "Status error:%d", ret);
        (void)snprintf(lines[7], 22, "[UD]View [X]Back");
        return ERR_OK;
    }

    (void)snprintf(lines[1], 22, "On:%u Age:%lums",
                   motor_status.online ? 1U : 0U,
                   (unsigned long)motor_status.feedback_age_ms);
    (void)snprintf(lines[2], 22, "ID:%02X D:%u S:%s",
                   (unsigned)motor_status.node_id,
                   motor_status.node_id_detected ? 1U : 0U,
                   qd_state_name(app_status.state));
    (void)snprintf(lines[3], 22, "A:%u E:%u Mode:%s",
                   motor_status.armed ? 1U : 0U,
                   motor_status.enabled ? 1U : 0U,
                   qd_mode_name(motor_status.mode));
    (void)snprintf(lines[4], 22, "Ang:%u Spd:%d",
                   (unsigned)BSP_QD4310_AngleRawToMilliRad(
                       motor_status.angle_raw),
                   (int)BSP_QD4310_SpeedRawToRpm(motor_status.speed_raw));
    (void)snprintf(lines[5], 22, "Cur:%ldmA Err:%02X",
                   (long)BSP_QD4310_CurrentRawToMilliamp(
                       motor_status.current_raw),
                   (unsigned)motor_status.error_flags);
    if (G_qd_action_result != ERR_OK) {
        (void)snprintf(lines[6], 22, "Action error:%d",
                       G_qd_action_result);
    } else {
        (void)snprintf(lines[6], 22, "F:%s S:%s",
                       qd_fault_name(app_status.fault),
                       qd_stop_name(motor_status.stop_reason));
    }
    (void)snprintf(lines[7], 22, "[UD]View [OK]RST [X]");
    return ERR_OK;
}
#endif

/* ---- Actions ---- */
static int action_start_q1(void)
{
    int ret;
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    AppQdControl_Status_t qd_status;

    ret = AppQdControl_GetStatus(&qd_status);
    if (ret != ERR_OK) {
        G_q1_running = false;
        G_qd_action_result = ret;
        return ret;
    }
    if (!qd_status.available || qd_status.restart_pending ||
        (qd_status.state != APP_QD_CONTROL_STATE_RUNNING) ||
        (qd_status.fault != APP_QD_CONTROL_FAULT_NONE)) {
        G_q1_running = false;
        G_qd_action_result = ERR_BUSY;
        return ERR_BUSY;
    }
    G_qd_action_result = ERR_OK;
#endif

    ret = LineFollower_Init();
    if (ret == ERR_BUSY) {
        (void)LineFollower_Stop();
        ret = LineFollower_Init();
    }
    G_q1_running = (ret == ERR_OK);
    return ret;
}

static int action_stop_q1(void)
{
    (void)LineFollower_Stop();
    G_q1_running = false;
    return ERR_OK;
}

#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static int action_show_qd_status(void)
{
    G_qd_action_result = ERR_OK;
    G_qd_status_view = 0U;
    G_menu_state = MENU_STATE_QD_STATUS;
    return ERR_OK;
}

static int action_restart_qd(void)
{
    G_qd_action_result = AppQdControl_RequestRestart();
    G_menu_state = MENU_STATE_QD_STATUS;
    return G_qd_action_result;
}

static int action_stop_qd(void)
{
    G_qd_action_result = AppQdControl_RequestStop();
    G_menu_state = MENU_STATE_QD_STATUS;
    return G_qd_action_result;
}
#endif

static int action_exit_menu(void)
{
    if (G_stack_depth > 0U) {
        G_stack_depth--;
        G_current_page = G_page_stack[G_stack_depth];
    } else {
        G_menu_active = false;
    }
    G_cursor = 0U;
    G_scroll_offset = 0U;
    return ERR_OK;
}

static int action_calibrate(void)
{
    int ret = LineSensor_StartInteractiveCalib();
    if (ret == ERR_OK) {
        G_menu_state = MENU_STATE_CALIBRATE;
        G_calib_save_error = false;
    }
    return ret;
}

static int render_calibrate(char lines[8][21 + 1])
{
    LineSensor_InteractiveCalibState_t state;
    uint8_t i;

    for (i = 0U; i < 8U; i++) lines[i][0] = '\0';

    state = LineSensor_GetInteractiveCalibState();
    switch (state) {
        case LINE_SENSOR_ICAL_STATE_AWAIT_WHITE:
            (void)snprintf(lines[0], 22, "%-21s", "Calibrate 1/2");
            (void)snprintf(lines[2], 22, "Place on WHITE");
            (void)snprintf(lines[4], 22, "Press [OK] to sample");
            (void)snprintf(lines[7], 22, "[OK]Start  [X]Cancel");
            break;
        case LINE_SENSOR_ICAL_STATE_SAMPLING_WHITE:
            (void)snprintf(lines[0], 22, "%-21s", "Calibrate 1/2");
            (void)snprintf(lines[2], 22, "Sampling WHITE...");
            (void)snprintf(lines[4], 22, "128 frames");
            (void)snprintf(lines[7], 22, "Please wait...");
            break;
        case LINE_SENSOR_ICAL_STATE_AWAIT_BLACK:
            (void)snprintf(lines[0], 22, "%-21s", "Calibrate 2/2");
            (void)snprintf(lines[2], 22, "Place on BLACK line");
            (void)snprintf(lines[4], 22, "Press [OK] to sample");
            (void)snprintf(lines[7], 22, "[OK]Start  [X]Cancel");
            break;
        case LINE_SENSOR_ICAL_STATE_SAMPLING_BLACK:
            (void)snprintf(lines[0], 22, "%-21s", "Calibrate 2/2");
            (void)snprintf(lines[2], 22, "Sampling BLACK...");
            (void)snprintf(lines[4], 22, "128 frames");
            (void)snprintf(lines[7], 22, "Please wait...");
            break;
        case LINE_SENSOR_ICAL_STATE_DONE: {
            LineSensor_InteractiveCalibResult_t result;
            if (LineSensor_GetInteractiveCalibResult(&result) == ERR_OK) {
                if (G_calib_save_error) {
                    (void)snprintf(lines[0], 22, "%-21s", "Save FAILED!");
                    (void)snprintf(lines[3], 22, "Flash write error");
                    (void)snprintf(lines[5], 22, "Retry calibration");
                } else {
                    (void)snprintf(lines[0], 22, "%-21s", "Calibration OK!");
                    (void)snprintf(lines[2], 22, "CH1 W:%u B:%u",
                        (unsigned)result.white_avg[0],
                        (unsigned)result.black_avg[0]);
                    (void)snprintf(lines[3], 22, "CH8 W:%u B:%u",
                        (unsigned)result.white_avg[7],
                        (unsigned)result.black_avg[7]);
                    (void)snprintf(lines[5], 22, "Press [OK] to exit");
                }
            }
            (void)snprintf(lines[7], 22, "[OK]=Exit");
            break;
        }
        case LINE_SENSOR_ICAL_STATE_FAULT:
            (void)snprintf(lines[0], 22, "%-21s", "Calibration FAILED");
            (void)snprintf(lines[3], 22, "Check sensor & wiring");
            (void)snprintf(lines[5], 22, "Press [OK] to exit");
            (void)snprintf(lines[7], 22, "[OK]=Exit");
            break;
        default:
            break;
    }
    return ERR_OK;
}

static int handle_calibrate(void)
{
    LineSensor_InteractiveCalibState_t state;
    static char lines[8][21 + 1];
    static const char *ptrs[8];
    uint8_t i;

    state = LineSensor_GetInteractiveCalibState();

    if (BSP_Button_GetEvent(BSP_BUTTON_EXIT) == BSP_BUTTON_EVENT_PRESS) {
        if ((state == LINE_SENSOR_ICAL_STATE_AWAIT_WHITE) ||
            (state == LINE_SENSOR_ICAL_STATE_AWAIT_BLACK)) {
            (void)LineSensor_InteractiveCalibCancel();
        }
        G_menu_state = MENU_STATE_NAVIGATE;
    }

    if (BSP_Button_GetEvent(BSP_BUTTON_ENTER) == BSP_BUTTON_EVENT_PRESS) {
        if ((state == LINE_SENSOR_ICAL_STATE_AWAIT_WHITE) ||
            (state == LINE_SENSOR_ICAL_STATE_AWAIT_BLACK)) {
            /* Show sampling message before blocking collection */
            for (i = 0U; i < 8U; i++) lines[i][0] = '\0';
            if (state == LINE_SENSOR_ICAL_STATE_AWAIT_WHITE) {
                (void)snprintf(lines[0], 22, "%-21s", "Calibrate 1/2");
            } else {
                (void)snprintf(lines[0], 22, "%-21s", "Calibrate 2/2");
            }
            (void)snprintf(lines[2], 22, "Sampling...");
            (void)snprintf(lines[4], 22, "128 frames");
            (void)snprintf(lines[7], 22, "Please wait...");
            for (i = 0U; i < 8U; i++) ptrs[i] = lines[i];
            (void)Oled_ShowMenu(ptrs);

            (void)LineSensor_InteractiveCalibConfirm();

            /* Save to flash after Confirm returns (shallower stack depth) */
            {
                LineSensor_InteractiveCalibResult_t calib_result;
                if (LineSensor_GetInteractiveCalibResult(&calib_result) == ERR_OK) {
                    if (NvStorage_SaveCalibration(&calib_result) != ERR_OK) {
                        G_calib_save_error = true;
                    }
                }
            }
        } else if ((state == LINE_SENSOR_ICAL_STATE_DONE) ||
                   (state == LINE_SENSOR_ICAL_STATE_FAULT)) {
            G_menu_state = MENU_STATE_NAVIGATE;
        }
    }
    return ERR_OK;
}

#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static int handle_qd_status(void)
{
    if (BSP_Button_GetEvent(BSP_BUTTON_UP) == BSP_BUTTON_EVENT_PRESS) {
        G_qd_status_view ^= 1U;
    }
    if (BSP_Button_GetEvent(BSP_BUTTON_DOWN) == BSP_BUTTON_EVENT_PRESS) {
        G_qd_status_view ^= 1U;
    }

    if (BSP_Button_GetEvent(BSP_BUTTON_EXIT) == BSP_BUTTON_EVENT_PRESS) {
        G_qd_action_result = ERR_OK;
        G_menu_state = MENU_STATE_NAVIGATE;
        return ERR_OK;
    }

    if (BSP_Button_GetEvent(BSP_BUTTON_ENTER) == BSP_BUTTON_EVENT_PRESS) {
        (void)action_restart_qd();
    }
    return ERR_OK;
}
#endif

static int push_page(const MenuPage_t *page)
{
    if (G_stack_depth >= 4U) return ERR_RANGE;
    G_page_stack[G_stack_depth] = G_current_page;
    G_stack_depth++;
    G_current_page = page;
    G_cursor = 0U;
    G_scroll_offset = 0U;
    return ERR_OK;
}

/* ---- Navigation ---- */
static int navigate(void)
{
    const MenuItem_t *item;

    if (BSP_Button_GetEvent(BSP_BUTTON_UP) == BSP_BUTTON_EVENT_PRESS) {
        if (G_cursor > 0U) {
            G_cursor--;
            if (G_cursor < G_scroll_offset) G_scroll_offset = G_cursor;
        }
    }
    if (BSP_Button_GetEvent(BSP_BUTTON_DOWN) == BSP_BUTTON_EVENT_PRESS) {
        if (G_cursor < (uint8_t)(G_current_page->item_count - 1U)) {
            G_cursor++;
            if (G_cursor >= (uint8_t)(G_scroll_offset + 6U)) {
                G_scroll_offset = (uint8_t)(G_cursor - 5U);
            }
        }
    }
    if (BSP_Button_GetEvent(BSP_BUTTON_ENTER) == BSP_BUTTON_EVENT_PRESS) {
        item = &G_current_page->items[G_cursor];
        switch (item->type) {
            case MENU_ITEM_SUBMENU:
                (void)push_page(item->target.submenu);
                break;
            case MENU_ITEM_ACTION:
                (void)item->target.action();
                break;
            case MENU_ITEM_PARAM:
                G_menu_state = MENU_STATE_EDIT;
                G_edit_param = item->target.param_id;
                G_edit_value = G_params[G_edit_param];
                G_param_save_error = false;
                break;
        }
    }
    if (BSP_Button_GetEvent(BSP_BUTTON_EXIT) == BSP_BUTTON_EVENT_PRESS) {
        (void)action_exit_menu();
    }
    return ERR_OK;
}

/* ---- Parameter editing ---- */
static int edit_param(void)
{
    const Menu_ParamDef_t *def = &G_param_defs[G_edit_param];
    int16_t new_value = G_edit_value;

    if (BSP_Button_GetEvent(BSP_BUTTON_UP) == BSP_BUTTON_EVENT_PRESS) {
        new_value += def->step;
        G_param_save_error = false;
    }
    if (BSP_Button_GetEvent(BSP_BUTTON_DOWN) == BSP_BUTTON_EVENT_PRESS) {
        new_value -= def->step;
        G_param_save_error = false;
    }
    if (new_value > def->max_val) new_value = def->max_val;
    if (new_value < def->min_val) new_value = def->min_val;
    G_edit_value = new_value;

    /* Cancel has priority and never touches Flash. */
    if (BSP_Button_GetEvent(BSP_BUTTON_EXIT) == BSP_BUTTON_EVENT_PRESS) {
        G_param_save_error = false;
        G_menu_state = MENU_STATE_NAVIGATE;
        return ERR_OK;
    }

    if (BSP_Button_GetEvent(BSP_BUTTON_ENTER) == BSP_BUTTON_EVENT_PRESS) {
        int16_t previous_value = G_params[G_edit_param];

        G_params[G_edit_param] = G_edit_value;
        if (Menu_SaveParams() == ERR_OK) {
            G_param_save_error = false;
            G_menu_state = MENU_STATE_NAVIGATE;
        } else {
            /* Keep runtime and persisted values consistent; allow retry/cancel. */
            G_params[G_edit_param] = previous_value;
            G_param_save_error = true;
        }
    }

    return ERR_OK;
}

/* ---- Public API ---- */
int Menu_Init(void)
{
    uint8_t i;

    if (G_initialized) return ERR_BUSY;

    for (i = 0U; i < MENU_PARAM_COUNT; i++) {
        G_params[i] = G_param_defs[i].default_val;
    }

    (void)Menu_LoadParams();

    G_current_page = &G_page_main;
    G_stack_depth = 0U;
    G_cursor = 0U;
    G_scroll_offset = 0U;
    G_menu_state = MENU_STATE_NAVIGATE;
    G_menu_active = true;
    G_q1_running = false;
    G_param_save_error = false;
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    G_qd_action_result = ERR_OK;
    G_qd_status_view = 0U;
#endif
    G_initialized = true;
    return ERR_OK;
}

int Menu_Service(void)
{
    static char lines[8][21 + 1];
    static const char *line_ptrs[8];
    uint8_t i;
    int ret;

    if (!G_initialized) return ERR_NOT_INIT;

    if (!G_menu_active) {
        bool activate =
            (BSP_Button_GetEvent(BSP_BUTTON_ENTER) == BSP_BUTTON_EVENT_PRESS);

        /* Drain inactive-screen events so they cannot replay after activation. */
        (void)BSP_Button_GetEvent(BSP_BUTTON_UP);
        (void)BSP_Button_GetEvent(BSP_BUTTON_DOWN);
        (void)BSP_Button_GetEvent(BSP_BUTTON_EXIT);

        if (!activate) return ERR_OK;

        G_current_page = &G_page_main;
        G_stack_depth = 0U;
        G_cursor = 0U;
        G_scroll_offset = 0U;
        G_menu_state = MENU_STATE_NAVIGATE;
        G_param_save_error = false;
        G_menu_active = true;
    }

    if (G_menu_state == MENU_STATE_NAVIGATE) {
        (void)navigate();
    } else if (G_menu_state == MENU_STATE_EDIT) {
        (void)edit_param();
    } else if (G_menu_state == MENU_STATE_CALIBRATE) {
        (void)handle_calibrate();
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    } else if (G_menu_state == MENU_STATE_QD_STATUS) {
        (void)handle_qd_status();
#endif
    } else {
        G_menu_state = MENU_STATE_NAVIGATE;
    }

    /* Root-level Exit Menu releases the display without rendering another frame. */
    if (!G_menu_active) return ERR_OK;

    if (G_menu_state == MENU_STATE_NAVIGATE) {
        ret = render_navigate(G_current_page, G_cursor, G_scroll_offset, lines);
    } else if (G_menu_state == MENU_STATE_EDIT) {
        ret = render_edit(G_edit_param, G_edit_value, lines);
    } else if (G_menu_state == MENU_STATE_CALIBRATE) {
        ret = render_calibrate(lines);
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    } else if (G_menu_state == MENU_STATE_QD_STATUS) {
        ret = render_qd_status(lines);
#endif
    } else {
        G_menu_state = MENU_STATE_NAVIGATE;
        ret = render_navigate(G_current_page, G_cursor, G_scroll_offset, lines);
    }
    if (ret != ERR_OK) return ret;

    for (i = 0U; i < 8U; i++) {
        line_ptrs[i] = lines[i];
    }
    return Oled_ShowMenu(line_ptrs);
}

int16_t Menu_GetParam(Menu_ParamId_t id)
{
    if (id >= MENU_PARAM_COUNT) return 0;
    return G_params[id];
}

const Menu_ParamDef_t *Menu_GetParamDefs(void)
{
    return G_param_defs;
}

bool Menu_OwnsDisplay(void)
{
    return G_menu_active;
}

int Menu_SaveParams(void)
{
    return NvStorage_SaveMenuParams(G_params, MENU_PARAM_COUNT);
}

int Menu_LoadParams(void)
{
    return NvStorage_LoadMenuParams(G_params, MENU_PARAM_COUNT);
}
