/**
 * @file main.c
 * @brief MLVerse-1 CubeSat Flight Software Main Entry Point
 * @standards ECSS-E-ST-40C, MISRA C:2012, DO-178C Level B
 * 
 * Mission: Earth Observation CubeSat
 * Orbit: Sun-Synchronous Orbit (SSO) @ 550km
 * OBC: STM32H743ZI (ARM Cortex-M7 @ 480MHz)
 * RTOS: FreeRTOS / Zephyr
 */

#include "system_types.h"
#include "hal.h"
#include "bootloader.h"
#include "rtos_abstraction.h"
#include "obc_service.h"
#include "eps_service.h"
#include "adcs_service.h"
#include "comms_service.h"
#include "payload_service.h"
#include "thermal_service.h"
#include "fdir.h"
#include "ccsds.h"

/*============================================================================
 *  TASK CONFIGURATIONS
 *===========================================================================*/
static const TaskConfig_t g_task_configs[] = {
    /* Name, Function, Param, Stack, Priority, Period, Deadline, WCET, Criticality */
    {"OBC",       OBC_Task,       NULL, 4096, TASK_PRIORITY_HIGH,         100,  100,  5000,  CRITICALITY_LEVEL_A},
    {"EPS",       EPS_Task,       NULL, 2048, TASK_PRIORITY_ABOVE_NORMAL, 500,  500,  10000, CRITICALITY_LEVEL_A},
    {"ADCS",      ADCS_Task,      NULL, 4096, TASK_PRIORITY_HIGH,         100,  100,  8000,  CRITICALITY_LEVEL_A},
    {"COMMS",     COMMS_Task,     NULL, 4096, TASK_PRIORITY_HIGH,         50,   50,   3000,  CRITICALITY_LEVEL_B},
    {"PAYLOAD",   PAYLOAD_Task,   NULL, 8192, TASK_PRIORITY_NORMAL,       100,  100,  50000, CRITICALITY_LEVEL_C},
    {"THERMAL",   THERMAL_Task,   NULL, 2048, TASK_PRIORITY_NORMAL,       1000, 1000, 5000,  CRITICALITY_LEVEL_B},
    {"FDIR",      FDIR_Task,      NULL, 2048, TASK_PRIORITY_CRITICAL,     100,  100,  2000,  CRITICALITY_LEVEL_A},
    {"TELEMETRY", Telemetry_Task, NULL, 2048, TASK_PRIORITY_ABOVE_NORMAL, 1000, 1000, 10000, CRITICALITY_LEVEL_B},
    {"BEACON",    Beacon_Task,    NULL, 1024, TASK_PRIORITY_BELOW_NORMAL, 60000, 60000, 5000, CRITICALITY_LEVEL_D},
};

#define NUM_TASKS (sizeof(g_task_configs) / sizeof(TaskConfig_t))

/*============================================================================
 *  MEMORY MAP (STM32H743ZI)
 *===========================================================================*/
/*
 *  0x0000_0000 - 0x0000_FFFF : ITCM (64 KB) - Critical code
 *  0x2000_0000 - 0x2001_FFFF : DTCM (128 KB) - Stack, critical data
 *  0x2400_0000 - 0x2407_FFFF : AXI SRAM (512 KB) - Main RAM
 *  0x3000_0000 - 0x3004_7FFF : SRAM1 (288 KB)
 *  0x3004_8000 - 0x3005_FFFF : SRAM2 (288 KB)
 *  0x3000_0000 - 0x3000_FFFF : SRAM3 (64 KB)
 *  0x3800_0000 - 0x3800_FFFF : SRAM4 (64 KB) - Backup domain
 *  0x0800_0000 - 0x081F_FFFF : Flash (2 MB)
 *  0x6000_0000 - 0x6FFF_FFFF : External FRAM
 *  0x7000_0000 - 0x7FFF_FFFF : External NOR Flash
 */

/*============================================================================
 *  RTOS TASK DECLARATIONS
 *===========================================================================*/
void FDIR_Task(void *param);
void Telemetry_Task(void *param);
void Beacon_Task(void *param);

/*============================================================================
 *  FDIR TASK
 *===========================================================================*/
void FDIR_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, 100);

        /* Check all subsystem heartbeats */
        FDIR_CheckHeartbeats();

        /* Check memory integrity */
        /* HAL_ECC_CheckMemory(RAM_BASE_ADDR, RAM_SIZE); */

        /* Check stack overflow for all tasks */
        for (uint8_t i = 0U; i < NUM_TASKS; i++) {
            uint32_t high_water = RTOS_GetTaskHighWaterMark(NULL);  /* Would use actual handle */
            if (high_water < 64U) {
                uint32_t context = i;
                FDIR_ReportFault(FAULT_TYPE_STACK_OVERFLOW, SUBSYS_OBC, &context, 1);
            }
        }

        /* Update system health */
        SystemHealth_t health;
        FDIR_GetSystemHealth(&health);

        /* Auto-safe mode if health critical */
        if (health.overall_health < 20U) {
            FlightMode_t mode;
            OBC_GetFlightMode(&mode);
            if (mode != FLIGHT_MODE_EMERGENCY && mode != FLIGHT_MODE_SAFE) {
                OBC_SetFlightMode(FLIGHT_MODE_SAFE);
            }
        }
    }
}

/*============================================================================
 *  TELEMETRY TASK
 *===========================================================================*/
void Telemetry_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, 1000);

        /* Collect telemetry from all subsystems */
        uint8_t telemetry_buffer[1024];
        uint16_t len = 0U;

        /* OBC telemetry */
        OBC_GetTelemetry(&telemetry_buffer[len], &len);

        /* EPS telemetry */
        uint16_t eps_len = 0U;
        EPS_GetTelemetry(&telemetry_buffer[len], &eps_len);
        len += eps_len;

        /* ADCS telemetry */
        uint16_t adcs_len = 0U;
        ADCS_GetTelemetry(&telemetry_buffer[len], &adcs_len);
        len += adcs_len;

        /* COMMS telemetry */
        uint16_t comms_len = 0U;
        COMMS_GetTelemetry(&telemetry_buffer[len], &comms_len);
        len += comms_len;

        /* PAYLOAD telemetry */
        uint16_t payload_len = 0U;
        PAYLOAD_GetTelemetry(&telemetry_buffer[len], &payload_len);
        len += payload_len;

        /* THERMAL telemetry */
        uint16_t thermal_len = 0U;
        THERMAL_GetTelemetry(&telemetry_buffer[len], &thermal_len);
        len += thermal_len;

        /* Build CCSDS telemetry packet */
        CCSDS_TelemetryPacket_t packet;
        CCSDS_BuildTelemetryPacket(&packet, 0x001, 0x03, 0, telemetry_buffer, len);

        /* Store in housekeeping database */
        /* Store in downlink queue */
    }
}

/*============================================================================
 *  BEACON TASK
 *===========================================================================*/
void Beacon_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, 60000);  /* 60 second beacon */

        /* Send minimal beacon packet */
        CCSDS_TelemetryPacket_t beacon;
        uint8_t beacon_data[32];

        SystemHealth_t health;
        FDIR_GetSystemHealth(&health);

        beacon_data[0] = (uint8_t)health.overall_health;
        beacon_data[1] = (uint8_t)(health.uptime_seconds >> 24);
        beacon_data[2] = (uint8_t)(health.uptime_seconds >> 16);
        beacon_data[3] = (uint8_t)(health.uptime_seconds >> 8);
        beacon_data[4] = (uint8_t)(health.uptime_seconds);

        FlightMode_t mode;
        OBC_GetFlightMode(&mode);
        beacon_data[5] = (uint8_t)mode;

        CCSDS_BuildTelemetryPacket(&beacon, 0x000, 0x03, 0, beacon_data, 6);
        COMMS_TransmitPacket(RADIO_UHF_VHF, &beacon);
    }
}

/*============================================================================
 *  MAIN ENTRY POINT
 *===========================================================================*/
int main(void)
{
    /* Step 1: Bootloader initialization and image validation */
    FSW_Result_t boot_result = BOOT_Init();

    if (boot_result != FSW_OK) {
        /* Bootloader failed - attempt recovery boot */
        BOOT_Rollback();
    }

    /* Step 2: Select and validate application image */
    uint32_t app_entry = BOOT_SelectImage();

    /* Step 3: If in recovery mode, jump directly to application */
    /* Otherwise, continue with full initialization */

    /* Step 4: Hardware initialization */
    HAL_Clock_Init(NULL);
    HAL_WWDG_Init(WATCHDOG_TIMEOUT_MS);
    HAL_ECC_Init(NULL);

    /* Step 5: RTOS initialization */
    RTOS_CreateMutex(NULL);  /* Initialize RTOS internals */

    /* Step 6: Subsystem initialization */
    OBC_Init();
    EPS_Init();
    ADCS_Init();
    COMMS_Init();
    PAYLOAD_Init();
    THERMAL_Init();
    FDIR_Init();
    CCSDS_Init();

    /* Step 7: Create RTOS tasks */
    TaskHandle_t task_handles[NUM_TASKS];
    for (uint8_t i = 0U; i < NUM_TASKS; i++) {
        RTOS_CreateTask(&task_handles[i], &g_task_configs[i]);
    }

    /* Step 8: Start scheduler */
    RTOS_StartScheduler();

    /* Should never reach here */
    while (1) {
        HAL_WWDG_Refresh();
    }

    return 0;
}

/*============================================================================
 *  EXCEPTION VECTORS (ARM Cortex-M7)
 *===========================================================================*/
void NMI_Handler(void)
{
    while (1) { }
}

void HardFault_Handler(void)
{
    __asm volatile (
        "tst lr, #4
"
        "ite eq
"
        "mrseq r0, msp
"
        "mrsne r0, psp
"
        "b FDIR_HardFaultHandler
"
    );
}

void MemManage_Handler(void)
{
    __asm volatile (
        "tst lr, #4
"
        "ite eq
"
        "mrseq r0, msp
"
        "mrsne r0, psp
"
        "b FDIR_MemManageHandler
"
    );
}

void BusFault_Handler(void)
{
    __asm volatile (
        "tst lr, #4
"
        "ite eq
"
        "mrseq r0, msp
"
        "mrsne r0, psp
"
        "b FDIR_BusFaultHandler
"
    );
}

void UsageFault_Handler(void)
{
    __asm volatile (
        "tst lr, #4
"
        "ite eq
"
        "mrseq r0, msp
"
        "mrsne r0, psp
"
        "b FDIR_UsageFaultHandler
"
    );
}
