/**
 * @file obc_service.c
 * @brief On-Board Computer Core Service Implementation
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#include "obc_service.h"
#include "fdir.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static FlightMode_t g_current_mode = FLIGHT_MODE_BOOT;
static FlightMode_t g_previous_mode = FLIGHT_MODE_BOOT;
static uint32_t g_uptime_seconds = 0U;
static FSW_Time_t g_system_time = {0};
static EventLogEntry_t g_event_log[MAX_EVENT_LOG_ENTRIES];
static uint32_t g_event_log_index = 0U;
static PersistentConfig_t g_config;
static MutexHandle_t g_obc_mutex = NULL;

/*============================================================================
 *  FLIGHT MODE TRANSITION MATRIX
 *  Rows: Current Mode, Columns: Target Mode
 *  1 = Allowed, 0 = Not Allowed
 *===========================================================================*/
static const uint8_t g_mode_transition_matrix[FLIGHT_MODE_COUNT][FLIGHT_MODE_COUNT] = {
    /* BOOT */       {0, 1, 0, 0, 0, 0, 0, 1, 0},
    /* SAFE */       {0, 0, 1, 1, 0, 0, 1, 1, 1},
    /* DETUMBLE */   {0, 1, 0, 1, 0, 0, 1, 1, 0},
    /* NOMINAL */    {0, 1, 1, 0, 1, 1, 1, 1, 1},
    /* PAYLOAD_OPS */{0, 1, 0, 1, 0, 1, 1, 1, 0},
    /* COMM */       {0, 1, 0, 1, 1, 0, 1, 1, 0},
    /* LOW_POWER */  {0, 1, 0, 1, 0, 0, 0, 1, 1},
    /* EMERGENCY */  {0, 1, 0, 0, 0, 0, 0, 0, 1},
    /* MISSION_END */{0, 0, 0, 0, 0, 0, 0, 0, 0}
};

/*============================================================================
 *  MODE ENTRY/EXIT HANDLERS
 *===========================================================================*/
static void OBC_OnEnterBoot(void)
{
    /* Initialize all subsystems */
    EPS_Init();
    ADCS_Init();
    COMMS_Init();
    PAYLOAD_Init();
    THERMAL_Init();
    FDIR_Init();

    /* Register heartbeats */
    FDIR_RegisterHeartbeat(SUBSYS_OBC, HEARTBEAT_TIMEOUT_MS);
    FDIR_RegisterHeartbeat(SUBSYS_EPS, HEARTBEAT_TIMEOUT_MS);
    FDIR_RegisterHeartbeat(SUBSYS_ADCS, HEARTBEAT_TIMEOUT_MS);
    FDIR_RegisterHeartbeat(SUBSYS_COMMS, HEARTBEAT_TIMEOUT_MS);
    FDIR_RegisterHeartbeat(SUBSYS_PAYLOAD, HEARTBEAT_TIMEOUT_MS);
    FDIR_RegisterHeartbeat(SUBSYS_THERMAL, HEARTBEAT_TIMEOUT_MS);

    /* Load configuration */
    OBC_LoadConfiguration(&g_config);

    /* Validate system health */
    SystemHealth_t health;
    FDIR_GetSystemHealth(&health);

    if (health.overall_health > 80U) {
        OBC_SetFlightMode(FLIGHT_MODE_DETUMBLE);
    } else {
        OBC_SetFlightMode(FLIGHT_MODE_SAFE);
    }
}

static void OBC_OnEnterSafe(void)
{
    /* Disable non-critical subsystems */
    PAYLOAD_StopCapture();
    COMMS_SetBeaconInterval(10000);  /* 10s beacon */

    /* Minimal power consumption */
    EPS_SetLoadShedding(3);  /* Critical level */

    /* ADCS to safe hold */
    ADCS_SetMode(ADCS_MODE_SAFE_HOLD);

    /* Thermal survival mode */
    THERMAL_EnableSurvivalMode();

    EventLogEntry_t event = {
        .event_id = 0x0001,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_SAFE, 0, 0, 0},
        .description = "Entered SAFE MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterDetumble(void)
{
    ADCS_SetMode(ADCS_MODE_DETUMBLE_BDOT);
    EPS_SetLoadShedding(1);  /* Low shedding */

    EventLogEntry_t event = {
        .event_id = 0x0002,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_DETUMBLE, 0, 0, 0},
        .description = "Entered DETUMBLE MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterNominal(void)
{
    ADCS_SetMode(ADCS_MODE_SUN_POINTING);
    EPS_SetLoadShedding(0);  /* No shedding */
    COMMS_SetBeaconInterval(60000);  /* 60s beacon */

    EventLogEntry_t event = {
        .event_id = 0x0003,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_NOMINAL, 0, 0, 0},
        .description = "Entered NOMINAL MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterPayloadOps(void)
{
    ADCS_SetMode(ADCS_MODE_NADIR_POINTING);

    EventLogEntry_t event = {
        .event_id = 0x0004,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_PAYLOAD_OPS, 0, 0, 0},
        .description = "Entered PAYLOAD OPERATIONS MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterCommunication(void)
{
    ADCS_SetMode(ADCS_MODE_SPIN_STABILIZED);

    EventLogEntry_t event = {
        .event_id = 0x0005,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_COMMUNICATION, 0, 0, 0},
        .description = "Entered COMMUNICATION MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterLowPower(void)
{
    PAYLOAD_StopCapture();
    COMMS_SetBeaconInterval(300000);  /* 5min beacon */
    EPS_SetLoadShedding(2);  /* Medium shedding */
    ADCS_SetMode(ADCS_MODE_SAFE_HOLD);

    EventLogEntry_t event = {
        .event_id = 0x0006,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_LOW_POWER, 0, 0, 0},
        .description = "Entered LOW POWER MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterEmergency(void)
{
    /* Critical survival - minimal systems */
    EPS_EnterEmergencyPowerMode();
    ADCS_SetMode(ADCS_MODE_SAFE_HOLD);
    THERMAL_EnableSurvivalMode();

    EventLogEntry_t event = {
        .event_id = 0x0007,
        .type = EVENT_TYPE_CRITICAL,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_EMERGENCY, 0, 0, 0},
        .description = "Entered EMERGENCY MODE"
    };
    OBC_LogEvent(&event);
}

static void OBC_OnEnterMissionEnd(void)
{
    PAYLOAD_StopCapture();
    ADCS_SetMode(ADCS_MODE_SAFE_HOLD);

    EventLogEntry_t event = {
        .event_id = 0x0008,
        .type = EVENT_TYPE_MODE_CHANGE,
        .source = SUBSYS_OBC,
        .timestamp = g_system_time,
        .data = {FLIGHT_MODE_MISSION_END, 0, 0, 0},
        .description = "Entered MISSION END MODE"
    };
    OBC_LogEvent(&event);
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t OBC_Init(void)
{
    g_current_mode = FLIGHT_MODE_BOOT;
    g_previous_mode = FLIGHT_MODE_BOOT;
    g_uptime_seconds = 0U;
    g_event_log_index = 0U;

    memset(&g_system_time, 0, sizeof(FSW_Time_t));
    memset(g_event_log, 0, sizeof(g_event_log));
    memset(&g_config, 0, sizeof(PersistentConfig_t));

    RTOS_CreateMutex(&g_obc_mutex);

    return FSW_OK;
}

FSW_Result_t OBC_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, OBC_TASK_PERIOD_MS);

        /* Update uptime */
        g_uptime_seconds += (OBC_TASK_PERIOD_MS / 1000U);

        /* Update system time */
        g_system_time.seconds += (OBC_TASK_PERIOD_MS / 1000U);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_OBC);

        /* Check other subsystems' heartbeats */
        FDIR_CheckHeartbeats();

        /* Process scheduled commands */
        OBC_ProcessScheduledCommands();

        /* Check mode-specific conditions */
        SystemHealth_t health;
        FDIR_GetSystemHealth(&health);

        switch (g_current_mode) {
            case FLIGHT_MODE_DETUMBLE:
                /* Check if detumbling complete */
                AngularVelocity_t omega;
                ADCS_GetAngularVelocity(&omega);
                float omega_mag = sqrtf(omega.wx * omega.wx + omega.wy * omega.wy + omega.wz * omega.wz);
                if (omega_mag < 0.05f) {  /* < 0.05 rad/s */
                    OBC_SetFlightMode(FLIGHT_MODE_NOMINAL);
                }
                break;

            case FLIGHT_MODE_NOMINAL:
                /* Check for autonomous payload ops trigger */
                if (g_config.autonomous_mode) {
                    /* Check if over target area */
                    OrbitState_t orbit;
                    ADCS_PropagateOrbit(&orbit, 0);
                    /* Simplified: trigger payload if over land in daylight */
                    if (orbit.latitude > -60.0f && orbit.latitude < 60.0f) {
                        /* OBC_SetFlightMode(FLIGHT_MODE_PAYLOAD_OPS); */
                    }
                }
                break;

            case FLIGHT_MODE_SAFE:
                /* Attempt recovery after timeout */
                if (g_uptime_seconds > g_config.safe_mode_threshold) {
                    OBC_SetFlightMode(FLIGHT_MODE_DETUMBLE);
                }
                break;

            default:
                break;
        }

        /* Check battery for low power transition */
        BatteryStatus_t batt;
        EPS_GetBatteryStatus(&batt);
        if (batt.soc_percent < 20U && g_current_mode != FLIGHT_MODE_LOW_POWER) {
            OBC_SetFlightMode(FLIGHT_MODE_LOW_POWER);
        } else if (batt.soc_percent > 40U && g_current_mode == FLIGHT_MODE_LOW_POWER) {
            OBC_SetFlightMode(FLIGHT_MODE_NOMINAL);
        }

        /* Check for mission end */
        if (g_uptime_seconds > g_config.mission_end_time && g_current_mode != FLIGHT_MODE_MISSION_END) {
            OBC_SetFlightMode(FLIGHT_MODE_MISSION_END);
        }
    }

    return FSW_OK;
}

FSW_Result_t OBC_SetFlightMode(FlightMode_t mode)
{
    if (mode >= FLIGHT_MODE_COUNT) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_obc_mutex, 1000);

    /* Check transition validity */
    if (!g_mode_transition_matrix[g_current_mode][mode]) {
        RTOS_ReleaseMutex(g_obc_mutex);
        return FSW_INVALID_STATE;
    }

    g_previous_mode = g_current_mode;
    g_current_mode = mode;

    RTOS_ReleaseMutex(g_obc_mutex);

    /* Execute mode entry handler */
    switch (mode) {
        case FLIGHT_MODE_BOOT:          OBC_OnEnterBoot(); break;
        case FLIGHT_MODE_SAFE:          OBC_OnEnterSafe(); break;
        case FLIGHT_MODE_DETUMBLE:      OBC_OnEnterDetumble(); break;
        case FLIGHT_MODE_NOMINAL:       OBC_OnEnterNominal(); break;
        case FLIGHT_MODE_PAYLOAD_OPS:   OBC_OnEnterPayloadOps(); break;
        case FLIGHT_MODE_COMMUNICATION: OBC_OnEnterCommunication(); break;
        case FLIGHT_MODE_LOW_POWER:     OBC_OnEnterLowPower(); break;
        case FLIGHT_MODE_EMERGENCY:     OBC_OnEnterEmergency(); break;
        case FLIGHT_MODE_MISSION_END:   OBC_OnEnterMissionEnd(); break;
        default: break;
    }

    return FSW_OK;
}

FSW_Result_t OBC_GetFlightMode(FlightMode_t *mode)
{
    if (mode == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_obc_mutex, 1000);
    *mode = g_current_mode;
    RTOS_ReleaseMutex(g_obc_mutex);

    return FSW_OK;
}

FSW_Result_t OBC_LogEvent(const EventLogEntry_t *event)
{
    if (event == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_obc_mutex, 1000);

    if (g_event_log_index >= MAX_EVENT_LOG_ENTRIES) {
        g_event_log_index = 0U;  /* Circular buffer */
    }

    memcpy(&g_event_log[g_event_log_index], event, sizeof(EventLogEntry_t));
    g_event_log[g_event_log_index].event_id = g_event_log_index;
    g_event_log_index++;

    RTOS_ReleaseMutex(g_obc_mutex);

    return FSW_OK;
}

FSW_Result_t OBC_GetEventLog(uint32_t start_idx, EventLogEntry_t *entries, uint32_t *count)
{
    if ((entries == NULL) || (count == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_obc_mutex, 1000);

    uint32_t available = (g_event_log_index > start_idx) ? 
                          (g_event_log_index - start_idx) : 0U;
    uint32_t to_copy = (*count < available) ? *count : available;

    for (uint32_t i = 0U; i < to_copy; i++) {
        memcpy(&entries[i], &g_event_log[start_idx + i], sizeof(EventLogEntry_t));
    }

    *count = to_copy;
    RTOS_ReleaseMutex(g_obc_mutex);

    return FSW_OK;
}

FSW_Result_t OBC_StoreConfiguration(const PersistentConfig_t *config)
{
    if (config == NULL) {
        return FSW_INVALID_PARAM;
    }

    /* Write to FRAM with CRC */
    memcpy(&g_config, config, sizeof(PersistentConfig_t));

    /* Calculate and store CRC */
    /* Simplified - would use HAL_FRAM_Write in production */

    return FSW_OK;
}

FSW_Result_t OBC_LoadConfiguration(PersistentConfig_t *config)
{
    if (config == NULL) {
        return FSW_INVALID_PARAM;
    }

    /* Read from FRAM */
    /* Simplified - would use HAL_FRAM_Read in production */

    /* Set defaults if invalid */
    if (g_config.magic != 0x4D4C5643U) {
        g_config.magic = 0x4D4C5643U;
        g_config.version = 1U;
        g_config.default_mode = FLIGHT_MODE_DETUMBLE;
        g_config.hk_period_ms = 1000U;
        g_config.beacon_period_ms = 60000U;
        g_config.encryption_enabled = 1U;
        g_config.beacon_enabled = 1U;
        g_config.autonomous_mode = 1U;
        g_config.safe_mode_threshold = 300U;  /* 5 minutes */
        g_config.low_power_threshold = 15U;   /* 15% battery */
        g_config.mission_end_time = 94608000U;  /* 3 years in seconds */
    }

    memcpy(config, &g_config, sizeof(PersistentConfig_t));
    return FSW_OK;
}

FSW_Result_t OBC_GetUptime(uint32_t *seconds)
{
    if (seconds == NULL) {
        return FSW_INVALID_PARAM;
    }
    *seconds = g_uptime_seconds;
    return FSW_OK;
}

FSW_Result_t OBC_GetSystemTime(FSW_Time_t *time)
{
    if (time == NULL) {
        return FSW_INVALID_PARAM;
    }
    memcpy(time, &g_system_time, sizeof(FSW_Time_t));
    return FSW_OK;
}

FSW_Result_t OBC_SetSystemTime(const FSW_Time_t *time)
{
    if (time == NULL) {
        return FSW_INVALID_PARAM;
    }
    memcpy(&g_system_time, time, sizeof(FSW_Time_t));
    g_system_time.valid = 1U;
    return FSW_OK;
}

FSW_Result_t OBC_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* Pack OBC telemetry into buffer */
    uint16_t offset = 0U;

    buffer[offset++] = (uint8_t)g_current_mode;
    buffer[offset++] = (uint8_t)g_previous_mode;

    /* Uptime */
    buffer[offset++] = (uint8_t)(g_uptime_seconds >> 24);
    buffer[offset++] = (uint8_t)(g_uptime_seconds >> 16);
    buffer[offset++] = (uint8_t)(g_uptime_seconds >> 8);
    buffer[offset++] = (uint8_t)(g_uptime_seconds);

    /* System time */
    buffer[offset++] = (uint8_t)(g_system_time.seconds >> 24);
    buffer[offset++] = (uint8_t)(g_system_time.seconds >> 16);
    buffer[offset++] = (uint8_t)(g_system_time.seconds >> 8);
    buffer[offset++] = (uint8_t)(g_system_time.seconds);

    /* Event log count */
    buffer[offset++] = (uint8_t)(g_event_log_index >> 8);
    buffer[offset++] = (uint8_t)(g_event_log_index);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t OBC_ScheduleCommand(uint32_t exec_time, const uint8_t *cmd, uint16_t len)
{
    /* Simplified - would store in FRAM-backed queue */
    (void)exec_time;
    (void)cmd;
    (void)len;
    return FSW_OK;
}

FSW_Result_t OBC_ProcessScheduledCommands(void)
{
    /* Simplified - would check FRAM queue and execute due commands */
    return FSW_OK;
}
