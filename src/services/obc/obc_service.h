/**
 * @file obc_service.h
 * @brief On-Board Computer Core Service
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef OBC_SERVICE_H
#define OBC_SERVICE_H

#include "system_types.h"
#include "rtos_abstraction.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  OBC CONFIGURATION
 *===========================================================================*/
#define OBC_TASK_STACK_SIZE     4096
#define OBC_TASK_PRIORITY       TASK_PRIORITY_HIGH
#define OBC_TASK_PERIOD_MS      100

#define MAX_STORED_COMMANDS     64
#define MAX_EVENT_LOG_ENTRIES   1024
#define MAX_FAULT_LOG_ENTRIES   512

/*============================================================================
 *  EVENT LOG STRUCTURE
 *===========================================================================*/
typedef enum {
    EVENT_TYPE_INFO         = 0x00,
    EVENT_TYPE_WARNING      = 0x01,
    EVENT_TYPE_ERROR        = 0x02,
    EVENT_TYPE_CRITICAL     = 0x03,
    EVENT_TYPE_COMMAND      = 0x04,
    EVENT_TYPE_MODE_CHANGE  = 0x05
} EventType_t;

typedef struct {
    uint32_t event_id;
    EventType_t type;
    SubsystemID_t source;
    FSW_Time_t timestamp;
    uint32_t data[4];
    char description[64];
} EventLogEntry_t;

/*============================================================================
 *  PERSISTENT CONFIGURATION
 *===========================================================================*/
typedef struct __attribute__((packed)) {
    uint32_t magic;                     /* 0x4D4C5643 = "MLVC" */
    uint32_t version;
    FlightMode_t default_mode;
    uint32_t hk_period_ms;
    uint32_t beacon_period_ms;
    uint8_t  encryption_enabled;
    uint8_t  beacon_enabled;
    uint8_t  autonomous_mode;
    uint32_t safe_mode_threshold;
    uint32_t low_power_threshold;
    uint32_t mission_end_time;
    uint8_t  ground_key[32];            /* AES-256 key (encrypted at rest) */
    uint32_t crc;
} PersistentConfig_t;

/*============================================================================
 *  OBC SERVICE API
 *===========================================================================*/

FSW_Result_t OBC_Init(void);
FSW_Result_t OBC_Task(void *param);
FSW_Result_t OBC_SetFlightMode(FlightMode_t mode);
FSW_Result_t OBC_GetFlightMode(FlightMode_t *mode);
FSW_Result_t OBC_LogEvent(const EventLogEntry_t *event);
FSW_Result_t OBC_GetEventLog(uint32_t start_idx, EventLogEntry_t *entries, uint32_t *count);
FSW_Result_t OBC_StoreConfiguration(const PersistentConfig_t *config);
FSW_Result_t OBC_LoadConfiguration(PersistentConfig_t *config);
FSW_Result_t OBC_GetUptime(uint32_t *seconds);
FSW_Result_t OBC_GetSystemTime(FSW_Time_t *time);
FSW_Result_t OBC_SetSystemTime(const FSW_Time_t *time);
FSW_Result_t OBC_ScheduleCommand(uint32_t exec_time, const uint8_t *cmd, uint16_t len);
FSW_Result_t OBC_ProcessScheduledCommands(void);
FSW_Result_t OBC_GetTelemetry(uint8_t *buffer, uint16_t *len);

#ifdef __cplusplus
}
#endif

#endif /* OBC_SERVICE_H */
