/**
 * @file fdir.c
 * @brief Fault Detection, Isolation, and Recovery Implementation
 * @standards ECSS-E-ST-40C, ECSS-Q-ST-70-11C
 */

#include "fdir.h"
#include "rtos_abstraction.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static FaultRecord_t g_fault_table[MAX_FAULT_TYPES];
static FaultRecord_t g_fault_history[MAX_FAULT_HISTORY];
static uint16_t g_fault_count = 0U;
static uint16_t g_history_index = 0U;
static HeartbeatMonitor_t g_heartbeats[MAX_SUBSYSTEMS];
static MutexHandle_t g_fdir_mutex = NULL;
static SystemHealth_t g_system_health;

/*============================================================================
 *  DEFAULT FAULT CONFIGURATIONS
 *===========================================================================*/
static const FaultConfig_t g_default_fault_configs[] = {
    { FAULT_TYPE_WATCHDOG,       FAULT_SEVERITY_CRITICAL, RECOVERY_POWER_CYCLE,    1, 0,    1 },
    { FAULT_TYPE_BROWNOUT,       FAULT_SEVERITY_CRITICAL, RECOVERY_SAFE_MODE,      2, 5000, 1 },
    { FAULT_TYPE_MEMORY_CORRUPT, FAULT_SEVERITY_HIGH,     RECOVERY_SUBSYSTEM_RESET,  3, 1000, 1 },
    { FAULT_TYPE_ECC_SINGLE,     FAULT_SEVERITY_LOW,      RECOVERY_NONE,           0, 0,    0 },
    { FAULT_TYPE_ECC_DOUBLE,     FAULT_SEVERITY_CRITICAL, RECOVERY_POWER_CYCLE,    1, 0,    1 },
    { FAULT_TYPE_STACK_OVERFLOW, FAULT_SEVERITY_HIGH,     RECOVERY_SUBSYSTEM_RESET,  2, 0,    1 },
    { FAULT_TYPE_OBC_HB_LOST,    FAULT_SEVERITY_CRITICAL, RECOVERY_SUBSYSTEM_RESET,  3, 5000, 1 },
    { FAULT_TYPE_EPS_HB_LOST,    FAULT_SEVERITY_HIGH,     RECOVERY_SUBSYSTEM_RESET,  3, 5000, 1 },
    { FAULT_TYPE_ADCS_HB_LOST,   FAULT_SEVERITY_HIGH,     RECOVERY_SUBSYSTEM_RESET,  3, 5000, 1 },
    { FAULT_TYPE_COMMS_HB_LOST,  FAULT_SEVERITY_MEDIUM,   RECOVERY_RETRY,          5, 10000, 0 },
    { FAULT_TYPE_EPS_LOW_BATTERY, FAULT_SEVERITY_HIGH,    RECOVERY_SAFE_MODE,      1, 0,    1 },
    { FAULT_TYPE_ADCS_DETUMBLE_FAIL, FAULT_SEVERITY_HIGH, RECOVERY_SAFE_MODE,      2, 30000, 1 },
    { FAULT_TYPE_COMMS_CMD_AUTH_FAIL, FAULT_SEVERITY_MEDIUM, RECOVERY_NONE,       0, 0,    0 },
    { FAULT_TYPE_PAYLOAD_CAM_FAIL, FAULT_SEVERITY_MEDIUM,  RECOVERY_RETRY,         3, 5000, 0 },
    { FAULT_TYPE_THERMAL_OVERTEMP, FAULT_SEVERITY_HIGH,    RECOVERY_SAFE_MODE,     1, 0,    1 },
};

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

static uint16_t FDIR_FindFaultSlot(FaultType_t type)
{
    for (uint16_t i = 0U; i < MAX_FAULT_TYPES; i++) {
        if (g_fault_table[i].type == type && g_fault_table[i].status == FAULT_STATUS_ACTIVE) {
            return i;
        }
    }
    return FAULT_ID_INVALID;
}

static uint16_t FDIR_AllocateFaultSlot(void)
{
    for (uint16_t i = 0U; i < MAX_FAULT_TYPES; i++) {
        if (g_fault_table[i].status == FAULT_STATUS_RECOVERED || 
            g_fault_table[i].status == FAULT_STATUS_MASKED) {
            return i;
        }
    }
    return FAULT_ID_INVALID;
}

static void FDIR_LogToHistory(const FaultRecord_t *record)
{
    if (g_history_index >= MAX_FAULT_HISTORY) {
        g_history_index = 0U;  /* Circular buffer wrap */
    }
    memcpy(&g_fault_history[g_history_index], record, sizeof(FaultRecord_t));
    g_history_index++;
}

static void FDIR_UpdateSystemHealth(void)
{
    uint16_t active_count = 0U;
    uint16_t critical_count = 0U;

    for (uint16_t i = 0U; i < MAX_FAULT_TYPES; i++) {
        if (g_fault_table[i].status == FAULT_STATUS_ACTIVE) {
            active_count++;
            if (g_fault_table[i].severity == FAULT_SEVERITY_CRITICAL) {
                critical_count++;
            }
        }
    }

    g_system_health.error_count = active_count;
    g_system_health.warning_count = g_fault_count - active_count;

    /* Calculate overall health */
    if (critical_count > 0U) {
        g_system_health.overall_health = 0U;
    } else if (active_count > 0U) {
        g_system_health.overall_health = (uint8_t)(100U - (active_count * 10U));
    } else {
        g_system_health.overall_health = 100U;
    }
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t FDIR_Init(void)
{
    memset(g_fault_table, 0, sizeof(g_fault_table));
    memset(g_fault_history, 0, sizeof(g_fault_history));
    memset(&g_system_health, 0, sizeof(g_system_health));
    memset(g_heartbeats, 0, sizeof(g_heartbeats));

    RTOS_CreateMutex(&g_fdir_mutex);

    /* Register default fault configurations */
    for (uint16_t i = 0U; i < (sizeof(g_default_fault_configs) / sizeof(FaultConfig_t)); i++) {
        FDIR_RegisterFault(&g_default_fault_configs[i]);
    }

    return FSW_OK;
}

FSW_Result_t FDIR_RegisterFault(const FaultConfig_t *config)
{
    if (config == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_fdir_mutex, 1000);

    uint16_t slot = FDIR_FindFaultSlot(config->type);
    if (slot == FAULT_ID_INVALID) {
        slot = FDIR_AllocateFaultSlot();
    }

    if (slot == FAULT_ID_INVALID) {
        RTOS_ReleaseMutex(g_fdir_mutex);
        return FSW_NO_MEMORY;
    }

    g_fault_table[slot].fault_id = slot;
    g_fault_table[slot].type = config->type;
    g_fault_table[slot].severity = config->severity;
    g_fault_table[slot].status = FAULT_STATUS_RECOVERED;
    g_fault_table[slot].recovery_action = config->default_recovery;
    g_fault_table[slot].max_recovery_attempts = config->max_attempts;

    RTOS_ReleaseMutex(g_fdir_mutex);
    return FSW_OK;
}

FSW_Result_t FDIR_ReportFault(FaultType_t type, SubsystemID_t subsystem, 
                               const uint32_t *context, uint8_t context_len)
{
    RTOS_TakeMutex(g_fdir_mutex, 1000);

    uint16_t slot = FDIR_FindFaultSlot(type);

    if (slot == FAULT_ID_INVALID) {
        slot = FDIR_AllocateFaultSlot();
        if (slot == FAULT_ID_INVALID) {
            RTOS_ReleaseMutex(g_fdir_mutex);
            return FSW_NO_MEMORY;
        }
        g_fault_table[slot].fault_id = slot;
        g_fault_table[slot].type = type;
        g_fault_table[slot].severity = FAULT_SEVERITY_MEDIUM;
        g_fault_table[slot].recovery_action = RECOVERY_RETRY;
        g_fault_table[slot].max_recovery_attempts = 3;
    }

    g_fault_table[slot].status = FAULT_STATUS_ACTIVE;
    g_fault_table[slot].subsystem = subsystem;
    g_fault_table[slot].occurrence_count++;
    g_fault_table[slot].last_occurrence = RTOS_GetTickCount();
    g_fault_table[slot].recovery_attempts = 0U;

    /* Copy context data */
    uint8_t copy_len = (context_len > 4U) ? 4U : context_len;
    for (uint8_t i = 0U; i < copy_len; i++) {
        g_fault_table[slot].context_data[i] = context[i];
    }

    g_fault_count++;
    FDIR_LogToHistory(&g_fault_table[slot]);
    FDIR_UpdateSystemHealth();

    RTOS_ReleaseMutex(g_fdir_mutex);

    /* Execute recovery if configured for immediate action */
    if (g_fault_table[slot].recovery_action != RECOVERY_NONE) {
        FDIR_ExecuteRecovery(slot);
    }

    return FSW_OK;
}

FSW_Result_t FDIR_ExecuteRecovery(uint16_t fault_id)
{
    if (fault_id >= MAX_FAULT_TYPES) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_fdir_mutex, 1000);

    FaultRecord_t *fault = &g_fault_table[fault_id];

    if (fault->status != FAULT_STATUS_ACTIVE) {
        RTOS_ReleaseMutex(g_fdir_mutex);
        return FSW_INVALID_STATE;
    }

    if (fault->recovery_attempts >= fault->max_recovery_attempts) {
        fault->status = FAULT_STATUS_ESCALATED;
        RTOS_ReleaseMutex(g_fdir_mutex);

        /* Escalate to safe mode if configured */
        if (fault->severity >= FAULT_SEVERITY_HIGH) {
            OBC_SetFlightMode(FLIGHT_MODE_SAFE);
        }
        return FSW_SAFE_MODE;
    }

    fault->recovery_attempts++;
    RecoveryAction_t action = fault->recovery_action;

    RTOS_ReleaseMutex(g_fdir_mutex);

    switch (action) {
        case RECOVERY_RETRY:
            /* Subsystem will retry on next cycle */
            break;

        case RECOVERY_SUBSYSTEM_RESET:
            /* Trigger subsystem-specific reset */
            switch (fault->subsystem) {
                case SUBSYS_ADCS:   ADCS_Init(); break;
                case SUBSYS_EPS:    EPS_Init(); break;
                case SUBSYS_COMMS:  COMMS_Init(); break;
                case SUBSYS_PAYLOAD: PAYLOAD_Init(); break;
                case SUBSYS_THERMAL: THERMAL_Init(); break;
                default: break;
            }
            break;

        case RECOVERY_SAFE_MODE:
            OBC_SetFlightMode(FLIGHT_MODE_SAFE);
            break;

        case RECOVERY_EMERGENCY:
            OBC_SetFlightMode(FLIGHT_MODE_EMERGENCY);
            break;

        case RECOVERY_POWER_CYCLE:
            HAL_NVIC_SystemReset();
            break;

        default:
            break;
    }

    return FSW_OK;
}

FSW_Result_t FDIR_RegisterHeartbeat(SubsystemID_t subsystem, uint32_t timeout_ms)
{
    if (subsystem >= MAX_SUBSYSTEMS) {
        return FSW_INVALID_PARAM;
    }

    g_heartbeats[subsystem].subsystem = subsystem;
    g_heartbeats[subsystem].timeout_ms = timeout_ms;
    g_heartbeats[subsystem].enabled = 1U;
    g_heartbeats[subsystem].last_beat_ms = RTOS_GetTickCount();
    g_heartbeats[subsystem].missed_count = 0U;

    return FSW_OK;
}

FSW_Result_t FDIR_UpdateHeartbeat(SubsystemID_t subsystem)
{
    if (subsystem >= MAX_SUBSYSTEMS) {
        return FSW_INVALID_PARAM;
    }

    g_heartbeats[subsystem].last_beat_ms = RTOS_GetTickCount();
    g_heartbeats[subsystem].missed_count = 0U;

    return FSW_OK;
}

FSW_Result_t FDIR_CheckHeartbeats(void)
{
    uint32_t current_time = RTOS_GetTickCount();

    for (uint8_t i = 0U; i < MAX_SUBSYSTEMS; i++) {
        if (!g_heartbeats[i].enabled) {
            continue;
        }

        uint32_t elapsed = current_time - g_heartbeats[i].last_beat_ms;

        if (elapsed > g_heartbeats[i].timeout_ms) {
            g_heartbeats[i].missed_count++;

            if (g_heartbeats[i].missed_count >= HEARTBEAT_MAX_MISSED) {
                /* Report heartbeat fault */
                uint32_t context = g_heartbeats[i].missed_count;
                FaultType_t fault_type;

                switch (g_heartbeats[i].subsystem) {
                    case SUBSYS_OBC:     fault_type = FAULT_TYPE_OBC_HB_LOST; break;
                    case SUBSYS_EPS:     fault_type = FAULT_TYPE_EPS_HB_LOST; break;
                    case SUBSYS_ADCS:    fault_type = FAULT_TYPE_ADCS_HB_LOST; break;
                    case SUBSYS_COMMS:   fault_type = FAULT_TYPE_COMMS_HB_LOST; break;
                    case SUBSYS_PAYLOAD: fault_type = FAULT_TYPE_PAYLOAD_HB_LOST; break;
                    case SUBSYS_THERMAL: fault_type = FAULT_TYPE_THERMAL_HB_LOST; break;
                    default: fault_type = FAULT_TYPE_OBC_HB_LOST; break;
                }

                FDIR_ReportFault(fault_type, g_heartbeats[i].subsystem, &context, 1);
                g_heartbeats[i].missed_count = 0U;
            }
        }
    }

    return FSW_OK;
}

FSW_Result_t FDIR_GetSystemHealth(SystemHealth_t *health)
{
    if (health == NULL) {
        return FSW_INVALID_PARAM;
    }

    memcpy(health, &g_system_health, sizeof(SystemHealth_t));
    return FSW_OK;
}

void FDIR_AssertHandler(const char *file, uint32_t line, const char *expr)
{
    (void)file;
    (void)line;
    (void)expr;

    uint32_t context[4] = { line, 0, 0, 0 };
    FDIR_ReportFault(FAULT_TYPE_ASSERT_FAIL, SUBSYS_OBC, context, 1);

    /* In debug builds, halt. In flight, attempt recovery. */
    #ifdef DEBUG_BUILD
    __BKPT(0);
    #else
    HAL_NVIC_SystemReset();
    #endif
}

void FDIR_HardFaultHandler(uint32_t *stack_frame)
{
    uint32_t context[4] = { stack_frame[0], stack_frame[1], stack_frame[2], stack_frame[3] };
    FDIR_ReportFault(FAULT_TYPE_HARD_FAULT, SUBSYS_OBC, context, 4);
    HAL_NVIC_SystemReset();
}

void FDIR_BusFaultHandler(uint32_t *stack_frame)
{
    uint32_t context[4] = { stack_frame[0], stack_frame[1], stack_frame[2], stack_frame[3] };
    FDIR_ReportFault(FAULT_TYPE_BUS_FAULT, SUBSYS_OBC, context, 4);
    HAL_NVIC_SystemReset();
}

void FDIR_UsageFaultHandler(uint32_t *stack_frame)
{
    uint32_t context[4] = { stack_frame[0], stack_frame[1], stack_frame[2], stack_frame[3] };
    FDIR_ReportFault(FAULT_TYPE_USAGE_FAULT, SUBSYS_OBC, context, 4);
    HAL_NVIC_SystemReset();
}

void FDIR_MemManageHandler(uint32_t *stack_frame)
{
    uint32_t context[4] = { stack_frame[0], stack_frame[1], stack_frame[2], stack_frame[3] };
    FDIR_ReportFault(FAULT_TYPE_MEMORY_CORRUPT, SUBSYS_OBC, context, 4);
    HAL_NVIC_SystemReset();
}
