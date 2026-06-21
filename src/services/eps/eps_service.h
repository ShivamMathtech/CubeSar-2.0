/**
 * @file eps_service.h
 * @brief Electrical Power Subsystem Service
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef EPS_SERVICE_H
#define EPS_SERVICE_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  EPS CONSTANTS
 *===========================================================================*/
#define EPS_TASK_STACK_SIZE     2048
#define EPS_TASK_PRIORITY       TASK_PRIORITY_ABOVE_NORMAL
#define EPS_TASK_PERIOD_MS      500

#define BATTERY_CELL_COUNT      4
#define SOLAR_PANEL_COUNT       6
#define LOAD_CHANNEL_COUNT      12

#define BATTERY_CAPACITY_MAH    2600
#define BATTERY_NOMINAL_VOLTAGE 7400    /* 2S2P Li-Ion, 7.4V nominal */
#define BATTERY_MAX_VOLTAGE     8400
#define BATTERY_MIN_VOLTAGE     6000
#define BATTERY_CRITICAL_VOLTAGE 5500

#define SOLAR_PANEL_MAX_VOLTAGE 8000
#define SOLAR_PANEL_MAX_CURRENT 2000    /* mA per panel */

/*============================================================================
 *  BATTERY STATE OF CHARGE
 *===========================================================================*/
typedef enum {
    BATT_STATE_CHARGING     = 0x00,
    BATT_STATE_DISCHARGING  = 0x01,
    BATT_STATE_FULL         = 0x02,
    BATT_STATE_CRITICAL     = 0x03,
    BATT_STATE_FAULT        = 0x04
} BatteryState_t;

typedef struct {
    uint16_t voltage_mv;            /* Battery voltage in mV */
    int16_t current_ma;             /* Current in mA (positive=charging) */
    int16_t temperature_c;          /* Temperature in Celsius */
    uint8_t soc_percent;            /* State of charge 0-100% */
    uint8_t health_percent;         /* Battery health 0-100% */
    uint16_t cycle_count;           /* Charge/discharge cycles */
    uint32_t remaining_capacity_mah;
    BatteryState_t state;
    uint8_t cell_voltages[BATTERY_CELL_COUNT]; /* Per-cell voltages */
    uint8_t cell_balancing;         /* Active balancing flags */
} BatteryStatus_t;

/*============================================================================
 *  SOLAR PANEL STATUS
 *===========================================================================*/
typedef struct {
    uint16_t voltage_mv;
    int16_t current_ma;
    uint16_t power_mw;
    uint8_t panel_id;
    uint8_t enabled;
    uint8_t fault;
} SolarPanelStatus_t;

/*============================================================================
 *  POWER CHANNEL STATUS
 *===========================================================================*/
typedef struct {
    uint16_t voltage_mv;
    int16_t current_ma;
    uint16_t power_mw;
    uint8_t channel_id;
    uint8_t enabled;
    uint8_t priority;               /* Load shedding priority (0=highest) */
    uint8_t fault;
    uint32_t cumulative_energy_mwh;
} PowerChannelStatus_t;

/*============================================================================
 *  EPS POWER BUDGET
 *===========================================================================*/
typedef struct {
    uint32_t solar_generation_mw;
    uint32_t battery_discharge_mw;
    uint32_t total_consumption_mw;
    uint32_t available_power_mw;
    int32_t power_margin_mw;        /* Positive = surplus, Negative = deficit */
    uint32_t predicted_duration_min;
} PowerBudget_t;

/*============================================================================
 *  EPS API
 *===========================================================================*/

FSW_Result_t EPS_Init(void);
FSW_Result_t EPS_Task(void *param);
FSW_Result_t EPS_GetBatteryStatus(BatteryStatus_t *status);
FSW_Result_t EPS_GetSolarPanelStatus(uint8_t panel_id, SolarPanelStatus_t *status);
FSW_Result_t EPS_GetPowerChannelStatus(uint8_t channel_id, PowerChannelStatus_t *status);
FSW_Result_t EPS_GetPowerBudget(PowerBudget_t *budget);
FSW_Result_t EPS_SetPowerChannel(uint8_t channel_id, uint8_t enabled);
FSW_Result_t EPS_SetLoadShedding(uint8_t level);    /* 0=none, 1=low, 2=medium, 3=critical */
FSW_Result_t EPS_EstimateSOC(const BatteryStatus_t *status, uint8_t *soc);
FSW_Result_t EPS_EnableHeater(uint8_t heater_id, uint8_t enabled, uint8_t duty_cycle);
FSW_Result_t EPS_GetTelemetry(uint8_t *buffer, uint16_t *len);
FSW_Result_t EPS_EnterEmergencyPowerMode(void);
FSW_Result_t EPS_RecoverFromBrownout(void);

#ifdef __cplusplus
}
#endif

#endif /* EPS_SERVICE_H */
