/**
 * @file thermal_service.h
 * @brief Thermal Control Subsystem Service
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef THERMAL_SERVICE_H
#define THERMAL_SERVICE_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  THERMAL CONSTANTS
 *===========================================================================*/
#define THERMAL_TASK_STACK_SIZE     2048
#define THERMAL_TASK_PRIORITY       TASK_PRIORITY_NORMAL
#define THERMAL_TASK_PERIOD_MS      1000

#define MAX_TEMP_SENSORS            16
#define MAX_HEATERS                 8

#define TEMP_SENSOR_INVALID         -999.0f

/*============================================================================
 *  TEMPERATURE ZONES
 *===========================================================================*/
typedef enum {
    ZONE_BATTERY        = 0x00,
    ZONE_OBC            = 0x01,
    ZONE_EPS            = 0x02,
    ZONE_ADCS           = 0x03,
    ZONE_PAYLOAD        = 0x04,
    ZONE_COMMS_UHF      = 0x05,
    ZONE_COMMS_S_BAND   = 0x06,
    ZONE_SOLAR_PANEL    = 0x07,
    ZONE_STRUCTURE      = 0x08
} ThermalZone_t;

/*============================================================================
 *  SENSOR STATUS
 *===========================================================================*/
typedef struct {
    uint8_t sensor_id;
    ThermalZone_t zone;
    float temperature_c;
    float temperature_k;
    uint8_t valid;
    uint8_t fault;
    uint32_t last_reading_ms;
} TempSensorStatus_t;

/*============================================================================
 *  HEATER CONTROL
 *===========================================================================*/
typedef struct {
    uint8_t heater_id;
    ThermalZone_t zone;
    uint8_t enabled;
    uint8_t duty_cycle;         /* 0-100% */
    float target_temp_c;
    float hysteresis_c;         /* +/- hysteresis around target */
    uint16_t power_mw;
    uint32_t cumulative_on_time_s;
    uint8_t fault;
} HeaterStatus_t;

/*============================================================================
 *  THERMAL CONTROL MODES
 *===========================================================================*/
typedef enum {
    THERMAL_MODE_OFF        = 0x00,
    THERMAL_MODE_PASSIVE    = 0x01,     /* No active control */
    THERMAL_MODE_ACTIVE     = 0x02,     /* PID control */
    THERMAL_MODE_EMERGENCY  = 0x03,     /* All heaters on max */
    THERMAL_MODE_SAFE       = 0x04      /* Minimal heating, survival mode */
} ThermalMode_t;

/*============================================================================
 *  THERMAL API
 *===========================================================================*/

FSW_Result_t THERMAL_Init(void);
FSW_Result_t THERMAL_Task(void *param);
FSW_Result_t THERMAL_ReadSensor(uint8_t sensor_id, float *temperature);
FSW_Result_t THERMAL_GetSensorStatus(uint8_t sensor_id, TempSensorStatus_t *status);
FSW_Result_t THERMAL_ControlHeater(uint8_t heater_id, uint8_t enabled, uint8_t duty_cycle);
FSW_Result_t THERMAL_GetHeaterStatus(uint8_t heater_id, HeaterStatus_t *status);
FSW_Result_t THERMAL_SetTargetTemperature(ThermalZone_t zone, float target_c);
FSW_Result_t THERMAL_SetMode(ThermalMode_t mode);
FSW_Result_t THERMAL_GetMode(ThermalMode_t *mode);
FSW_Result_t THERMAL_GetZoneStatus(ThermalZone_t zone, float *avg_temp, float *min_temp, float *max_temp);
FSW_Result_t THERMAL_GetTelemetry(uint8_t *buffer, uint16_t *len);
FSW_Result_t THERMAL_CheckLimits(void);     /* Check all zones against limits */
FSW_Result_t THERMAL_EnableSurvivalMode(void);

#ifdef __cplusplus
}
#endif

#endif /* THERMAL_SERVICE_H */
