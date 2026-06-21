/**
 * @file fdir.h
 * @brief Fault Detection, Isolation, and Recovery (FDIR) System
 * @standards ECSS-E-ST-40C, ECSS-Q-ST-70-11C, DO-178C Level B
 * 
 * Implements comprehensive fault management for all CubeSat subsystems
 * with automatic recovery strategies and safe mode transitions.
 */

#ifndef FDIR_H
#define FDIR_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  FAULT DEFINITIONS
 *===========================================================================*/
#define MAX_FAULT_TYPES         64
#define MAX_FAULT_HISTORY       256
#define FAULT_ID_INVALID        0xFFFF

typedef enum {
    FAULT_SEVERITY_INFO         = 0x00,   /* Informational only */
    FAULT_SEVERITY_LOW          = 0x01,   /* Low severity */
    FAULT_SEVERITY_MEDIUM       = 0x02,   /* Medium - degraded operation */
    FAULT_SEVERITY_HIGH         = 0x03,   /* High - subsystem failure */
    FAULT_SEVERITY_CRITICAL     = 0x04    /* Critical - mission threatening */
} FaultSeverity_t;

typedef enum {
    FAULT_TYPE_WATCHDOG         = 0x00,
    FAULT_TYPE_BROWNOUT         = 0x01,
    FAULT_TYPE_MEMORY_CORRUPT   = 0x02,
    FAULT_TYPE_ECC_SINGLE       = 0x03,
    FAULT_TYPE_ECC_DOUBLE       = 0x04,
    FAULT_TYPE_STACK_OVERFLOW   = 0x05,
    FAULT_TYPE_HEAP_CORRUPT     = 0x06,
    FAULT_TYPE_ASSERT_FAIL      = 0x07,
    FAULT_TYPE_DIV_ZERO         = 0x08,
    FAULT_TYPE_HARD_FAULT       = 0x09,
    FAULT_TYPE_BUS_FAULT        = 0x0A,
    FAULT_TYPE_USAGE_FAULT      = 0x0B,
    FAULT_TYPE_OBC_HB_LOST      = 0x10,
    FAULT_TYPE_EPS_HB_LOST      = 0x11,
    FAULT_TYPE_ADCS_HB_LOST     = 0x12,
    FAULT_TYPE_COMMS_HB_LOST    = 0x13,
    FAULT_TYPE_PAYLOAD_HB_LOST  = 0x14,
    FAULT_TYPE_THERMAL_HB_LOST  = 0x15,
    FAULT_TYPE_EPS_LOW_BATTERY  = 0x20,
    FAULT_TYPE_EPS_OVERCURRENT  = 0x21,
    FAULT_TYPE_EPS_UNDERVOLT    = 0x22,
    FAULT_TYPE_ADCS_GYRO_FAIL   = 0x30,
    FAULT_TYPE_ADCS_MAG_FAIL    = 0x31,
    FAULT_TYPE_ADCS_SUN_FAIL    = 0x32,
    FAULT_TYPE_ADCS_RW_FAIL     = 0x33,
    FAULT_TYPE_ADCS_MTQ_FAIL    = 0x34,
    FAULT_TYPE_ADCS_DETUMBLE_FAIL = 0x35,
    FAULT_TYPE_COMMS_UHF_FAIL   = 0x40,
    FAULT_TYPE_COMMS_S_BAND_FAIL = 0x41,
    FAULT_TYPE_COMMS_CMD_AUTH_FAIL = 0x42,
    FAULT_TYPE_COMMS_CRC_FAIL   = 0x43,
    FAULT_TYPE_PAYLOAD_CAM_FAIL = 0x50,
    FAULT_TYPE_PAYLOAD_STORAGE_FAIL = 0x51,
    FAULT_TYPE_PAYLOAD_COMPRESS_FAIL = 0x52,
    FAULT_TYPE_THERMAL_HEATER_FAIL = 0x60,
    FAULT_TYPE_THERMAL_OVERTEMP = 0x61,
    FAULT_TYPE_THERMAL_UNDERTEMP = 0x62,
} FaultType_t;

typedef enum {
    FAULT_STATUS_ACTIVE         = 0x00,
    FAULT_STATUS_RECOVERED      = 0x01,
    FAULT_STATUS_ESCALATED      = 0x02,
    FAULT_STATUS_MASKED         = 0x03
} FaultStatus_t;

typedef enum {
    RECOVERY_NONE               = 0x00,
    RECOVERY_RETRY              = 0x01,
    RECOVERY_SUBSYSTEM_RESET    = 0x02,
    RECOVERY_SAFE_MODE          = 0x03,
    RECOVERY_EMERGENCY          = 0x04,
    RECOVERY_POWER_CYCLE        = 0x05
} RecoveryAction_t;

typedef struct {
    uint16_t fault_id;
    FaultType_t type;
    FaultSeverity_t severity;
    FaultStatus_t status;
    SubsystemID_t subsystem;
    FSW_Time_t timestamp;
    uint32_t occurrence_count;
    uint32_t last_occurrence;
    RecoveryAction_t recovery_action;
    uint8_t recovery_attempts;
    uint8_t max_recovery_attempts;
    uint32_t context_data[4];   /* Subsystem-specific context */
} FaultRecord_t;

typedef struct {
    FaultType_t type;
    FaultSeverity_t severity;
    RecoveryAction_t default_recovery;
    uint8_t max_attempts;
    uint32_t timeout_ms;        /* Time before escalation */
    uint8_t escalate_to_safe;   /* Auto-safe mode on max attempts */
} FaultConfig_t;

/*============================================================================
 *  HEARTBEAT MONITORING
 *===========================================================================*/
#define HEARTBEAT_TIMEOUT_MS    5000
#define HEARTBEAT_MAX_MISSED    3

typedef struct {
    SubsystemID_t subsystem;
    uint32_t last_beat_ms;
    uint8_t missed_count;
    uint8_t enabled;
    uint32_t timeout_ms;
} HeartbeatMonitor_t;

/*============================================================================
 *  FDIR API
 *===========================================================================*/

FSW_Result_t FDIR_Init(void);
FSW_Result_t FDIR_RegisterFault(const FaultConfig_t *config);
FSW_Result_t FDIR_ReportFault(FaultType_t type, SubsystemID_t subsystem, 
                               const uint32_t *context, uint8_t context_len);
FSW_Result_t FDIR_ClearFault(uint16_t fault_id);
FSW_Result_t FDIR_GetFault(uint16_t fault_id, FaultRecord_t *record);
FSW_Result_t FDIR_GetFaultHistory(uint16_t start_idx, FaultRecord_t *records, uint16_t *count);
FSW_Result_t FDIR_ExecuteRecovery(uint16_t fault_id);
FSW_Result_t FDIR_RegisterHeartbeat(SubsystemID_t subsystem, uint32_t timeout_ms);
FSW_Result_t FDIR_UpdateHeartbeat(SubsystemID_t subsystem);
FSW_Result_t FDIR_CheckHeartbeats(void);
FSW_Result_t FDIR_GetSystemHealth(SystemHealth_t *health);
FSW_Result_t FDIR_MaskFault(FaultType_t type, uint8_t mask);
FSW_Result_t FDIR_GetFaultCount(uint16_t *active_count, uint16_t *total_count);

/*============================================================================
 *  ASSERT AND EXCEPTION HANDLERS
 *===========================================================================*/
void FDIR_AssertHandler(const char *file, uint32_t line, const char *expr);
void FDIR_HardFaultHandler(uint32_t *stack_frame);
void FDIR_BusFaultHandler(uint32_t *stack_frame);
void FDIR_UsageFaultHandler(uint32_t *stack_frame);
void FDIR_MemManageHandler(uint32_t *stack_frame);

#define FSW_ASSERT(expr)     do { if (!(expr)) { FDIR_AssertHandler(__FILE__, __LINE__, #expr); } } while(0)

#ifdef __cplusplus
}
#endif

#endif /* FDIR_H */
