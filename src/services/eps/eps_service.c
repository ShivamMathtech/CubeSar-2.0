/**
 * @file eps_service.c
 * @brief Electrical Power Subsystem Service Implementation
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#include "eps_service.h"
#include "fdir.h"
#include <math.h>
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static BatteryStatus_t g_battery;
static SolarPanelStatus_t g_solar_panels[SOLAR_PANEL_COUNT];
static PowerChannelStatus_t g_power_channels[LOAD_CHANNEL_COUNT];
static PowerBudget_t g_power_budget;
static uint8_t g_load_shedding_level = 0U;
static MutexHandle_t g_eps_mutex = NULL;

/*============================================================================
 *  LOAD SHEDDING PRIORITY TABLE
 *  Channel IDs and their priorities (0=highest, cannot be shed)
 *===========================================================================*/
static const uint8_t g_channel_priority[LOAD_CHANNEL_COUNT] = {
    0,  /* 0: OBC Core */
    0,  /* 1: FDIR/Watchdog */
    1,  /* 2: ADCS Sensors */
    1,  /* 3: ADCS Actuators */
    2,  /* 4: UHF Radio */
    2,  /* 5: S-Band Radio */
    3,  /* 6: Payload Camera */
    3,  /* 7: Payload Processor */
    4,  /* 8: Heaters */
    4,  /* 9: Secondary Heaters */
    5,  /* 10: Experiment Board */
    5   /* 11: Spare */
};

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

/**
 * @brief Estimate State of Charge using Coulomb Counting + OCV
 */
static void EPS_EstimateSOC_Internal(void)
{
    /* Open Circuit Voltage (OCV) estimation */
    float ocv = (float)g_battery.voltage_mv / 1000.0f;

    /* Simplified Li-Ion 2S OCV-SOC curve */
    float soc_ocv;
    if (ocv >= 8.2f) {
        soc_ocv = 100.0f;
    } else if (ocv >= 7.8f) {
        soc_ocv = 80.0f + (ocv - 7.8f) * 50.0f;
    } else if (ocv >= 7.4f) {
        soc_ocv = 40.0f + (ocv - 7.4f) * 100.0f;
    } else if (ocv >= 7.0f) {
        soc_ocv = 10.0f + (ocv - 7.0f) * 75.0f;
    } else {
        soc_ocv = 0.0f;
    }

    /* Coulomb counting correction */
    static float soc_coulomb = 50.0f;
    soc_coulomb += ((float)g_battery.current_ma * 0.5f) / (float)BATTERY_CAPACITY_MAH;

    if (soc_coulomb > 100.0f) soc_coulomb = 100.0f;
    if (soc_coulomb < 0.0f) soc_coulomb = 0.0f;

    /* Kalman-like fusion: weighted average */
    g_battery.soc_percent = (uint8_t)((0.7f * soc_ocv) + (0.3f * soc_coulomb));

    /* Determine battery state */
    if (g_battery.current_ma > 100) {
        g_battery.state = BATT_STATE_CHARGING;
    } else if (g_battery.soc_percent > 95) {
        g_battery.state = BATT_STATE_FULL;
    } else if (g_battery.soc_percent < 10) {
        g_battery.state = BATT_STATE_CRITICAL;
    } else {
        g_battery.state = BATT_STATE_DISCHARGING;
    }
}

/**
 * @brief Calculate power budget
 */
static void EPS_CalculatePowerBudget(void)
{
    uint32_t solar_total = 0U;
    uint32_t consumption = 0U;

    for (uint8_t i = 0U; i < SOLAR_PANEL_COUNT; i++) {
        if (g_solar_panels[i].enabled) {
            solar_total += g_solar_panels[i].power_mw;
        }
    }

    for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
        if (g_power_channels[i].enabled) {
            consumption += g_power_channels[i].power_mw;
        }
    }

    g_power_budget.solar_generation_mw = solar_total;
    g_power_budget.battery_discharge_mw = (g_battery.current_ma < 0) ? 
                                           (uint32_t)(-g_battery.current_ma * g_battery.voltage_mv / 1000) : 0U;
    g_power_budget.total_consumption_mw = consumption;
    g_power_budget.available_power_mw = solar_total + g_power_budget.battery_discharge_mw;
    g_power_budget.power_margin_mw = (int32_t)g_power_budget.available_power_mw - (int32_t)consumption;

    /* Predict duration at current consumption */
    if (consumption > 0U && g_battery.soc_percent > 0U) {
        float remaining_mwh = (float)g_battery.remaining_capacity_mah * (float)g_battery.voltage_mv / 1000.0f;
        g_power_budget.predicted_duration_min = (uint32_t)((remaining_mwh / (float)consumption) * 60.0f);
    }
}

/**
 * @brief Execute load shedding based on level
 */
static void EPS_ExecuteLoadShedding(void)
{
    uint8_t max_priority_to_disable;

    switch (g_load_shedding_level) {
        case 0: max_priority_to_disable = 255; break;  /* None */
        case 1: max_priority_to_disable = 5; break;    /* Low */
        case 2: max_priority_to_disable = 3; break;     /* Medium */
        case 3: max_priority_to_disable = 1; break;     /* Critical */
        default: max_priority_to_disable = 255; break;
    }

    for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
        if (g_channel_priority[i] >= max_priority_to_disable) {
            if (g_power_channels[i].enabled) {
                g_power_channels[i].enabled = 0U;
            }
        }
    }
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t EPS_Init(void)
{
    memset(&g_battery, 0, sizeof(BatteryStatus_t));
    memset(g_solar_panels, 0, sizeof(g_solar_panels));
    memset(g_power_channels, 0, sizeof(g_power_channels));
    memset(&g_power_budget, 0, sizeof(PowerBudget_t));

    /* Initialize battery defaults */
    g_battery.voltage_mv = 7400U;
    g_battery.soc_percent = 50U;
    g_battery.health_percent = 100U;
    g_battery.remaining_capacity_mah = BATTERY_CAPACITY_MAH;
    g_battery.state = BATT_STATE_DISCHARGING;

    /* Initialize solar panels */
    for (uint8_t i = 0U; i < SOLAR_PANEL_COUNT; i++) {
        g_solar_panels[i].panel_id = i;
        g_solar_panels[i].enabled = 1U;
    }

    /* Initialize power channels */
    for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
        g_power_channels[i].channel_id = i;
        g_power_channels[i].priority = g_channel_priority[i];
        g_power_channels[i].enabled = (g_channel_priority[i] <= 2U) ? 1U : 0U;
    }

    RTOS_CreateMutex(&g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, EPS_TASK_PERIOD_MS);

        RTOS_TakeMutex(g_eps_mutex, 1000);

        /* Read battery sensors (simulated) */
        /* In production: HAL_ADC_ReadChannel(BATT_VOLTAGE), etc. */

        /* Update SOC estimation */
        EPS_EstimateSOC_Internal();

        /* Calculate power budget */
        EPS_CalculatePowerBudget();

        /* Auto load shedding if power margin negative */
        if (g_power_budget.power_margin_mw < -500) {
            if (g_load_shedding_level < 3U) {
                g_load_shedding_level++;
                EPS_ExecuteLoadShedding();

                EventLogEntry_t event = {
                    .event_id = 0x0100,
                    .type = EVENT_TYPE_WARNING,
                    .source = SUBSYS_EPS,
                    .data = {g_load_shedding_level, g_power_budget.power_margin_mw, 0, 0},
                    .description = "Load shedding activated"
                };
                OBC_LogEvent(&event);
            }
        } else if (g_power_budget.power_margin_mw > 1000 && g_load_shedding_level > 0U) {
            g_load_shedding_level--;
            /* Re-enable lower priority channels */
            for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
                if (g_channel_priority[i] == g_load_shedding_level + 1) {
                    g_power_channels[i].enabled = 1U;
                }
            }
        }

        /* Check battery critical levels */
        if (g_battery.voltage_mv < BATTERY_CRITICAL_VOLTAGE) {
            uint32_t context = g_battery.voltage_mv;
            FDIR_ReportFault(FAULT_TYPE_EPS_UNDERVOLT, SUBSYS_EPS, &context, 1);
        }

        if (g_battery.soc_percent < 10U) {
            uint32_t context = g_battery.soc_percent;
            FDIR_ReportFault(FAULT_TYPE_EPS_LOW_BATTERY, SUBSYS_EPS, &context, 1);
        }

        /* Check for overcurrent */
        for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
            if (g_power_channels[i].current_ma > 2000) {  /* 2A limit */
                g_power_channels[i].fault = 1U;
                g_power_channels[i].enabled = 0U;
                uint32_t context = (i << 16) | g_power_channels[i].current_ma;
                FDIR_ReportFault(FAULT_TYPE_EPS_OVERCURRENT, SUBSYS_EPS, &context, 1);
            }
        }

        RTOS_ReleaseMutex(g_eps_mutex);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_EPS);
    }

    return FSW_OK;
}

FSW_Result_t EPS_GetBatteryStatus(BatteryStatus_t *status)
{
    if (status == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    memcpy(status, &g_battery, sizeof(BatteryStatus_t));
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_GetSolarPanelStatus(uint8_t panel_id, SolarPanelStatus_t *status)
{
    if ((status == NULL) || (panel_id >= SOLAR_PANEL_COUNT)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    memcpy(status, &g_solar_panels[panel_id], sizeof(SolarPanelStatus_t));
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_GetPowerChannelStatus(uint8_t channel_id, PowerChannelStatus_t *status)
{
    if ((status == NULL) || (channel_id >= LOAD_CHANNEL_COUNT)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    memcpy(status, &g_power_channels[channel_id], sizeof(PowerChannelStatus_t));
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_GetPowerBudget(PowerBudget_t *budget)
{
    if (budget == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    memcpy(budget, &g_power_budget, sizeof(PowerBudget_t));
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_SetPowerChannel(uint8_t channel_id, uint8_t enabled)
{
    if (channel_id >= LOAD_CHANNEL_COUNT) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    g_power_channels[channel_id].enabled = enabled;
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_SetLoadShedding(uint8_t level)
{
    if (level > 3U) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);
    g_load_shedding_level = level;
    EPS_ExecuteLoadShedding();
    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_EstimateSOC(const BatteryStatus_t *status, uint8_t *soc)
{
    if ((status == NULL) || (soc == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* Use voltage-based estimation for external queries */
    float ocv = (float)status->voltage_mv / 1000.0f;
    float soc_val;

    if (ocv >= 8.2f) {
        soc_val = 100.0f;
    } else if (ocv >= 7.8f) {
        soc_val = 80.0f + (ocv - 7.8f) * 50.0f;
    } else if (ocv >= 7.4f) {
        soc_val = 40.0f + (ocv - 7.4f) * 100.0f;
    } else if (ocv >= 7.0f) {
        soc_val = 10.0f + (ocv - 7.0f) * 75.0f;
    } else {
        soc_val = 0.0f;
    }

    *soc = (uint8_t)soc_val;
    return FSW_OK;
}

FSW_Result_t EPS_EnableHeater(uint8_t heater_id, uint8_t enabled, uint8_t duty_cycle)
{
    /* Control heater via PWM on GPIO */
    /* Simplified - would use HAL_TIM_PWM_SetDutyCycle in production */
    (void)heater_id;
    (void)enabled;
    (void)duty_cycle;
    return FSW_OK;
}

FSW_Result_t EPS_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_eps_mutex, 1000);

    uint16_t offset = 0U;
    buffer[offset++] = g_battery.soc_percent;
    buffer[offset++] = (uint8_t)(g_battery.voltage_mv >> 8);
    buffer[offset++] = (uint8_t)(g_battery.voltage_mv);
    buffer[offset++] = (uint8_t)(g_battery.current_ma >> 8);
    buffer[offset++] = (uint8_t)(g_battery.current_ma);
    buffer[offset++] = (uint8_t)g_battery.state;
    buffer[offset++] = g_battery.health_percent;
    buffer[offset++] = (uint8_t)(g_battery.temperature_c + 128);  /* Offset binary */
    buffer[offset++] = g_load_shedding_level;
    buffer[offset++] = (uint8_t)(g_power_budget.power_margin_mw >> 8);
    buffer[offset++] = (uint8_t)(g_power_budget.power_margin_mw);

    RTOS_ReleaseMutex(g_eps_mutex);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t EPS_EnterEmergencyPowerMode(void)
{
    RTOS_TakeMutex(g_eps_mutex, 1000);

    /* Disable all non-critical channels */
    for (uint8_t i = 0U; i < LOAD_CHANNEL_COUNT; i++) {
        if (g_channel_priority[i] > 0U) {
            g_power_channels[i].enabled = 0U;
        }
    }

    g_load_shedding_level = 3U;

    RTOS_ReleaseMutex(g_eps_mutex);

    return FSW_OK;
}

FSW_Result_t EPS_RecoverFromBrownout(void)
{
    /* Re-enable channels gradually */
    RTOS_TakeMutex(g_eps_mutex, 1000);
    g_load_shedding_level = 2U;
    EPS_ExecuteLoadShedding();
    RTOS_ReleaseMutex(g_eps_mutex);

    /* Log recovery */
    EventLogEntry_t event = {
        .event_id = 0x0101,
        .type = EVENT_TYPE_INFO,
        .source = SUBSYS_EPS,
        .data = {g_battery.voltage_mv, g_battery.soc_percent, 0, 0},
        .description = "Brownout recovery initiated"
    };
    OBC_LogEvent(&event);

    return FSW_OK;
}
