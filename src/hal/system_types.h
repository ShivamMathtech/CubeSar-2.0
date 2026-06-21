/**
 * @file system_types.h
 * @brief Core type definitions and constants for MLVerse-1 CubeSat FSW
 * @author MLVerse Aerospace Division
 * @version 1.0.0
 * @date 2026-06-21
 * 
 * @copyright (c) 2026 MLVerse Education Cloud
 * @license NASA Open Source Agreement v1.3
 * 
 * Standards: ECSS-E-ST-40C, MISRA C:2012, DO-178C Level B
 */

#ifndef SYSTEM_TYPES_H
#define SYSTEM_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  VERSION AND BUILD INFO
 *===========================================================================*/
#define FSW_VERSION_MAJOR       1
#define FSW_VERSION_MINOR       0
#define FSW_VERSION_PATCH       0
#define FSW_VERSION_STRING      "v1.0.0-RC1"
#define FSW_BUILD_DATE          __DATE__
#define FSW_BUILD_TIME          __TIME__

/*============================================================================
 *  PLATFORM CONFIGURATION
 *===========================================================================*/
#define PLATFORM_STM32H743ZI    1
#define PLATFORM_FREERTOS       1
#define PLATFORM_ZEPHYR         0

#define CPU_CLOCK_HZ            480000000U      /* 480 MHz Cortex-M7 */
#define TICK_RATE_HZ            1000U           /* 1 ms tick */
#define SYSTICK_HZ              1000U

/*============================================================================
 *  CRITICAL CONSTANTS
 *===========================================================================*/
#define MAX_SUBSYSTEMS          8
#define MAX_TASKS               32
#define MAX_QUEUES              64
#define MAX_SEMAPHORES          32
#define MAX_MUTEXES             32
#define MAX_EVENTS              16

#define TELEMETRY_PACKET_SIZE   256
#define TELECOMMAND_SIZE        256
#define MAX_PAYLOAD_DATA_SIZE   4096
#define HK_BUFFER_SIZE          512

#define WATCHDOG_TIMEOUT_MS     5000
#define HEARTBEAT_PERIOD_MS     1000
#define SAFE_MODE_TIMEOUT_MS    30000

#define ECC_ENABLED             1
#define SECURE_BOOT_ENABLED     1
#define FDIR_ENABLED            1

/*============================================================================
 *  RETURN CODES (ECSS-E-ST-70-41C aligned)
 *===========================================================================*/
typedef enum {
    FSW_OK                  = 0x00,   /* Success */
    FSW_ERROR               = 0x01,   /* Generic error */
    FSW_TIMEOUT             = 0x02,   /* Operation timeout */
    FSW_BUSY                = 0x03,   /* Resource busy */
    FSW_INVALID_PARAM       = 0x04,   /* Invalid parameter */
    FSW_INVALID_STATE       = 0x05,   /* Invalid state for operation */
    FSW_NO_MEMORY           = 0x06,   /* Memory allocation failed */
    FSW_CRC_ERROR           = 0x07,   /* CRC verification failed */
    FSW_AUTH_ERROR          = 0x08,   /* Authentication failed */
    FSW_ECC_ERROR           = 0x09,   /* ECC single-bit error corrected */
    FSW_ECC_FATAL           = 0x0A,   /* ECC double-bit error (fatal) */
    FSW_WATCHDOG_RESET      = 0x0B,   /* Watchdog triggered reset */
    FSW_BROWNOUT            = 0x0C,   /* Brownout detected */
    FSW_SAFE_MODE           = 0x0D,   /* Entered safe mode */
    FSW_RECOVERY_OK         = 0x0E,   /* Recovery successful */
    FSW_NOT_IMPLEMENTED     = 0xFF    /* Feature not implemented */
} FSW_Result_t;

/*============================================================================
 *  FLIGHT MODES (DO-178C State Machine)
 *===========================================================================*/
typedef enum {
    FLIGHT_MODE_BOOT            = 0x00,
    FLIGHT_MODE_SAFE            = 0x01,
    FLIGHT_MODE_DETUMBLE        = 0x02,
    FLIGHT_MODE_NOMINAL         = 0x03,
    FLIGHT_MODE_PAYLOAD_OPS     = 0x04,
    FLIGHT_MODE_COMMUNICATION   = 0x05,
    FLIGHT_MODE_LOW_POWER       = 0x06,
    FLIGHT_MODE_EMERGENCY       = 0x07,
    FLIGHT_MODE_MISSION_END     = 0x08,
    FLIGHT_MODE_COUNT           = 0x09
} FlightMode_t;

/*============================================================================
 *  SUBSYSTEM IDENTIFIERS
 *===========================================================================*/
typedef enum {
    SUBSYS_OBC      = 0x00,
    SUBSYS_EPS      = 0x01,
    SUBSYS_ADCS     = 0x02,
    SUBSYS_COMMS    = 0x03,
    SUBSYS_PAYLOAD  = 0x04,
    SUBSYS_THERMAL  = 0x05,
    SUBSYS_FDIR     = 0x06,
    SUBSYS_GROUND   = 0x07
} SubsystemID_t;

/*============================================================================
 *  CRITICALITY LEVELS (DO-178C)
 *===========================================================================*/
typedef enum {
    CRITICALITY_LEVEL_A     = 0,    /* Catastrophic failure */
    CRITICALITY_LEVEL_B     = 1,    /* Hazardous/Severe */
    CRITICALITY_LEVEL_C     = 2,    /* Major failure */
    CRITICALITY_LEVEL_D     = 3,    /* Minor failure */
    CRITICALITY_LEVEL_E     = 4     /* No safety effect */
} CriticalityLevel_t;

/*============================================================================
 *  TIMESTAMP AND TIME MANAGEMENT
 *===========================================================================*/
typedef struct {
    uint32_t seconds;       /* Unix timestamp or mission elapsed time */
    uint32_t microseconds;  /* Sub-second precision */
    uint8_t  valid;         /* Time validity flag */
} FSW_Time_t;

/*============================================================================
 *  SYSTEM HEALTH STATUS
 *===========================================================================*/
typedef struct {
    uint8_t  overall_health;        /* 0-100% system health */
    uint8_t  subsystem_health[MAX_SUBSYSTEMS];
    uint32_t error_count;
    uint32_t warning_count;
    uint32_t uptime_seconds;
    FSW_Time_t last_reset_time;
    uint8_t  reset_count;
    uint8_t  watchdog_resets;
    uint8_t  brownout_count;
} SystemHealth_t;

/*============================================================================
 *  MEMORY MAP CONSTANTS (STM32H743ZI)
 *===========================================================================*/
#define FLASH_BASE_ADDR         0x08000000U
#define FLASH_SIZE              0x00200000U     /* 2 MB */
#define RAM_BASE_ADDR           0x20000000U
#define RAM_SIZE                0x00100000U     /* 1 MB */
#define DTCM_BASE_ADDR          0x20000000U     /* 128 KB DTCM */
#define ITCM_BASE_ADDR          0x00000000U     /* 64 KB ITCM */
#define SRAM1_BASE_ADDR         0x30000000U     /* 512 KB AXI SRAM */

#define BOOTLOADER_ADDR         0x08000000U     /* 256 KB Bootloader */
#define PRIMARY_IMAGE_ADDR      0x08040000U     /* 768 KB Primary */
#define SECONDARY_IMAGE_ADDR    0x08100000U     /* 768 KB Secondary */
#define RECOVERY_IMAGE_ADDR     0x081C0000U     /* 256 KB Recovery */

#define FRAM_BASE_ADDR          0x60000000U     /* External FRAM */
#define NOR_FLASH_BASE_ADDR     0x70000000U     /* External NOR Flash */

#ifdef __cplusplus
}
#endif

#endif /* SYSTEM_TYPES_H */
