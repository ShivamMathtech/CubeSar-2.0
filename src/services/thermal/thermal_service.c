/**
 * @file thermal_service.c
 * @brief Thermal Control Subsystem Implementation
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#include "thermal_service.h"
#include "fdir.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static TempSensorStatus_t g_temp_sensors[MAX_TEMP_SENSORS];
static HeaterStatus_t g_heaters[MAX_HEATERS];
static ThermalMode_t g_thermal_mode = THERMAL_MODE_PASSIVE;
static float g_zone_targets[9] = {
    10.0f,   /* BATTERY */
    20.0f,   /* OBC */
    15.0f,   /* EPS */
    15.0f,   /* ADCS */
    15.0f,   /* PAYLOAD */
    10.0f,   /* COMMS_UHF */
    10.0f,   /* COMMS_S_BAND */
    -20.0f,  /* SOLAR_PANEL */
    -30.0f   /* STRUCTURE */
};
static float g_zone_limits[9][2] = {
    /* {min, max} in Celsius */
    {0.0f, 40.0f},    /* BATTERY */
    {-10.0f, 50.0f},  /* OBC */
    {-10.0f, 50.0f},  /* EPS */
    {-20.0f, 60.0f},  /* ADCS */
    {-10.0f, 45.0f},  /* PAYLOAD */
    {-20.0f, 60.0f},  /* COMMS_UHF */
    {-20.0f, 60.0f},  /* COMMS_S_BAND */
    {-100.0f, 80.0f}, /* SOLAR_PANEL */
    {-100.0f, 80.0f} /* STRUCTURE */
};
static MutexHandle_t g_thermal_mutex = NULL;

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

static void THERMAL_ControlHeaters_Internal(void)
{
    if (g_thermal_mode == THERMAL_MODE_OFF) {
        for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
            g_heaters[i].enabled = 0U;
            g_heaters[i].duty_cycle = 0U;
        }
        return;
    }

    for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
        if (g_heaters[i].fault) continue;

        ThermalZone_t zone = g_heaters[i].zone;
        float target = g_heaters[i].target_temp_c;
        float hysteresis = g_heaters[i].hysteresis_c;

        /* Find average temperature in zone */
        float zone_temp = 0.0f;
        uint8_t zone_sensors = 0U;

        for (uint8_t j = 0U; j < MAX_TEMP_SENSORS; j++) {
            if (g_temp_sensors[j].zone == zone && g_temp_sensors[j].valid) {
                zone_temp += g_temp_sensors[j].temperature_c;
                zone_sensors++;
            }
        }

        if (zone_sensors > 0U) {
            zone_temp /= (float)zone_sensors;
        } else {
            continue;
        }

        /* Bang-bang control with hysteresis */
        if (g_thermal_mode == THERMAL_MODE_ACTIVE) {
            /* PID control for active mode */
            float error = target - zone_temp;

            if (error > hysteresis) {
                g_heaters[i].enabled = 1U;
                g_heaters[i].duty_cycle = (uint8_t)(error * 10.0f);  /* Proportional */
                if (g_heaters[i].duty_cycle > 100U) g_heaters[i].duty_cycle = 100U;
            } else if (error < -hysteresis) {
                g_heaters[i].enabled = 0U;
                g_heaters[i].duty_cycle = 0U;
            }
        } else {
            /* Simple on/off for passive/emergency */
            if (zone_temp < (target - hysteresis)) {
                g_heaters[i].enabled = 1U;
                g_heaters[i].duty_cycle = 100U;
            } else if (zone_temp > (target + hysteresis)) {
                g_heaters[i].enabled = 0U;
                g_heaters[i].duty_cycle = 0U;
            }
        }

        /* Update cumulative on time */
        if (g_heaters[i].enabled) {
            g_heaters[i].cumulative_on_time_s += THERMAL_TASK_PERIOD_MS / 1000U;
        }
    }
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t THERMAL_Init(void)
{
    memset(g_temp_sensors, 0, sizeof(g_temp_sensors));
    memset(g_heaters, 0, sizeof(g_heaters));

    /* Initialize temperature sensors */
    for (uint8_t i = 0U; i < MAX_TEMP_SENSORS; i++) {
        g_temp_sensors[i].sensor_id = i;
        g_temp_sensors[i].temperature_c = 20.0f;  /* Default room temp */
        g_temp_sensors[i].valid = 1U;
    }

    /* Map sensors to zones */
    g_temp_sensors[0].zone = ZONE_BATTERY;
    g_temp_sensors[1].zone = ZONE_BATTERY;
    g_temp_sensors[2].zone = ZONE_OBC;
    g_temp_sensors[3].zone = ZONE_EPS;
    g_temp_sensors[4].zone = ZONE_ADCS;
    g_temp_sensors[5].zone = ZONE_PAYLOAD;
    g_temp_sensors[6].zone = ZONE_COMMS_UHF;
    g_temp_sensors[7].zone = ZONE_COMMS_S_BAND;
    g_temp_sensors[8].zone = ZONE_SOLAR_PANEL;
    g_temp_sensors[9].zone = ZONE_SOLAR_PANEL;
    g_temp_sensors[10].zone = ZONE_STRUCTURE;
    g_temp_sensors[11].zone = ZONE_STRUCTURE;

    /* Initialize heaters */
    for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
        g_heaters[i].heater_id = i;
        g_heaters[i].zone = (ThermalZone_t)(i % 9);
        g_heaters[i].target_temp_c = g_zone_targets[g_heaters[i].zone];
        g_heaters[i].hysteresis_c = 2.0f;
        g_heaters[i].power_mw = 500;  /* 0.5W per heater */
    }

    RTOS_CreateMutex(&g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, THERMAL_TASK_PERIOD_MS);

        RTOS_TakeMutex(g_thermal_mutex, 1000);

        /* Read all temperature sensors */
        for (uint8_t i = 0U; i < MAX_TEMP_SENSORS; i++) {
            if (g_temp_sensors[i].valid) {
                /* Read from ADC or I2C sensor */
                /* HAL_ADC_ReadChannel(ADC1, temp_sensor_channels[i]); */
                /* Convert to temperature */

                /* Simulated: slowly drift based on heater state */
                ThermalZone_t zone = g_temp_sensors[i].zone;
                float heater_effect = 0.0f;

                for (uint8_t j = 0U; j < MAX_HEATERS; j++) {
                    if (g_heaters[j].zone == zone && g_heaters[j].enabled) {
                        heater_effect += 0.5f;  /* 0.5C per second per active heater */
                    }
                }

                /* Simple thermal model: heat loss to space */
                float heat_loss = (g_temp_sensors[i].temperature_c - (-50.0f)) * 0.01f;
                g_temp_sensors[i].temperature_c += heater_effect - heat_loss;
                g_temp_sensors[i].last_reading_ms = RTOS_GetTickCount();
            }
        }

        /* Control heaters */
        THERMAL_ControlHeaters_Internal();

        /* Check temperature limits */
        THERMAL_CheckLimits();

        RTOS_ReleaseMutex(g_thermal_mutex);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_THERMAL);
    }

    return FSW_OK;
}

FSW_Result_t THERMAL_ReadSensor(uint8_t sensor_id, float *temperature)
{
    if ((temperature == NULL) || (sensor_id >= MAX_TEMP_SENSORS)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    *temperature = g_temp_sensors[sensor_id].temperature_c;
    RTOS_ReleaseMutex(g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_GetSensorStatus(uint8_t sensor_id, TempSensorStatus_t *status)
{
    if ((status == NULL) || (sensor_id >= MAX_TEMP_SENSORS)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    memcpy(status, &g_temp_sensors[sensor_id], sizeof(TempSensorStatus_t));
    RTOS_ReleaseMutex(g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_ControlHeater(uint8_t heater_id, uint8_t enabled, uint8_t duty_cycle)
{
    if (heater_id >= MAX_HEATERS) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    g_heaters[heater_id].enabled = enabled;
    g_heaters[heater_id].duty_cycle = (duty_cycle > 100U) ? 100U : duty_cycle;
    RTOS_ReleaseMutex(g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_GetHeaterStatus(uint8_t heater_id, HeaterStatus_t *status)
{
    if ((status == NULL) || (heater_id >= MAX_HEATERS)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    memcpy(status, &g_heaters[heater_id], sizeof(HeaterStatus_t));
    RTOS_ReleaseMutex(g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_SetTargetTemperature(ThermalZone_t zone, float target_c)
{
    if (zone > ZONE_STRUCTURE) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    g_zone_targets[zone] = target_c;

    for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
        if (g_heaters[i].zone == zone) {
            g_heaters[i].target_temp_c = target_c;
        }
    }

    RTOS_ReleaseMutex(g_thermal_mutex);
    return FSW_OK;
}

FSW_Result_t THERMAL_SetMode(ThermalMode_t mode)
{
    RTOS_TakeMutex(g_thermal_mutex, 1000);
    g_thermal_mode = mode;
    RTOS_ReleaseMutex(g_thermal_mutex);
    return FSW_OK;
}

FSW_Result_t THERMAL_GetMode(ThermalMode_t *mode)
{
    if (mode == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);
    *mode = g_thermal_mode;
    RTOS_ReleaseMutex(g_thermal_mutex);

    return FSW_OK;
}

FSW_Result_t THERMAL_GetZoneStatus(ThermalZone_t zone, float *avg_temp, float *min_temp, float *max_temp)
{
    if ((avg_temp == NULL) || (min_temp == NULL) || (max_temp == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);

    float sum = 0.0f;
    uint8_t count = 0U;
    *min_temp = 999.0f;
    *max_temp = -999.0f;

    for (uint8_t i = 0U; i < MAX_TEMP_SENSORS; i++) {
        if (g_temp_sensors[i].zone == zone && g_temp_sensors[i].valid) {
            float temp = g_temp_sensors[i].temperature_c;
            sum += temp;
            count++;
            if (temp < *min_temp) *min_temp = temp;
            if (temp > *max_temp) *max_temp = temp;
        }
    }

    *avg_temp = (count > 0U) ? (sum / (float)count) : 0.0f;

    RTOS_ReleaseMutex(g_thermal_mutex);
    return FSW_OK;
}

FSW_Result_t THERMAL_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_thermal_mutex, 1000);

    uint16_t offset = 0U;
    buffer[offset++] = (uint8_t)g_thermal_mode;

    /* Average temperatures for key zones */
    for (uint8_t z = 0U; z < 6U; z++) {
        float avg, min, max;
        THERMAL_GetZoneStatus((ThermalZone_t)z, &avg, &min, &max);
        buffer[offset++] = (uint8_t)(avg + 128);  /* Offset binary for signed */
    }

    /* Heater states */
    uint8_t heater_states = 0U;
    for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
        if (g_heaters[i].enabled) {
            heater_states |= (1U << i);
        }
    }
    buffer[offset++] = heater_states;

    RTOS_ReleaseMutex(g_thermal_mutex);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t THERMAL_CheckLimits(void)
{
    for (uint8_t i = 0U; i < MAX_TEMP_SENSORS; i++) {
        if (!g_temp_sensors[i].valid) continue;

        ThermalZone_t zone = g_temp_sensors[i].zone;
        float temp = g_temp_sensors[i].temperature_c;

        if (temp > g_zone_limits[zone][1]) {
            uint32_t context = (i << 16) | (uint16_t)(temp * 100);
            FDIR_ReportFault(FAULT_TYPE_THERMAL_OVERTEMP, SUBSYS_THERMAL, &context, 1);
        } else if (temp < g_zone_limits[zone][0]) {
            uint32_t context = (i << 16) | (uint16_t)(temp * 100);
            FDIR_ReportFault(FAULT_TYPE_THERMAL_UNDERTEMP, SUBSYS_THERMAL, &context, 1);
        }
    }

    return FSW_OK;
}

FSW_Result_t THERMAL_EnableSurvivalMode(void)
{
    RTOS_TakeMutex(g_thermal_mutex, 1000);
    g_thermal_mode = THERMAL_MODE_SAFE;

    /* Only enable heaters for battery and OBC */
    for (uint8_t i = 0U; i < MAX_HEATERS; i++) {
        if (g_heaters[i].zone == ZONE_BATTERY || g_heaters[i].zone == ZONE_OBC) {
            g_heaters[i].enabled = 1U;
            g_heaters[i].duty_cycle = 100U;
        } else {
            g_heaters[i].enabled = 0U;
        }
    }

    RTOS_ReleaseMutex(g_thermal_mutex);
    return FSW_OK;
}
