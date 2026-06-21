/**
 * @file rtos_abstraction.h
 * @brief RTOS Abstraction Layer - FreeRTOS/Zephyr Portability
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef RTOS_ABSTRACTION_H
#define RTOS_ABSTRACTION_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  TASK CONFIGURATION
 *===========================================================================*/
#define TASK_PRIORITY_IDLE          1
#define TASK_PRIORITY_LOW           2
#define TASK_PRIORITY_BELOW_NORMAL  3
#define TASK_PRIORITY_NORMAL        4
#define TASK_PRIORITY_ABOVE_NORMAL  5
#define TASK_PRIORITY_HIGH          6
#define TASK_PRIORITY_CRITICAL      7
#define TASK_PRIORITY_ISR           8

typedef void* TaskHandle_t;
typedef void* QueueHandle_t;
typedef void* SemaphoreHandle_t;
typedef void* MutexHandle_t;
typedef void* EventGroupHandle_t;
typedef void* TimerHandle_t;

/*============================================================================
 *  TASK MANAGEMENT
 *===========================================================================*/
typedef struct {
    const char *name;
    void (*task_func)(void *param);
    void *param;
    uint32_t stack_size;
    uint32_t priority;
    uint32_t period_ms;         /* For periodic tasks */
    uint32_t deadline_ms;       /* Deadline for schedulability analysis */
    uint32_t wcet_us;           /* Worst-case execution time */
    CriticalityLevel_t criticality;
} TaskConfig_t;

FSW_Result_t RTOS_CreateTask(TaskHandle_t *handle, const TaskConfig_t *config);
FSW_Result_t RTOS_DeleteTask(TaskHandle_t handle);
FSW_Result_t RTOS_SuspendTask(TaskHandle_t handle);
FSW_Result_t RTOS_ResumeTask(TaskHandle_t handle);
FSW_Result_t RTOS_Delay(uint32_t ms);
FSW_Result_t RTOS_DelayUntil(uint32_t *prev_wake_time, uint32_t ms);
TaskHandle_t RTOS_GetCurrentTaskHandle(void);
uint32_t RTOS_GetTaskHighWaterMark(TaskHandle_t handle);

/*============================================================================
 *  INTER-PROCESS COMMUNICATION
 *===========================================================================*/
FSW_Result_t RTOS_CreateQueue(QueueHandle_t *handle, uint32_t length, uint32_t item_size);
FSW_Result_t RTOS_DeleteQueue(QueueHandle_t handle);
FSW_Result_t RTOS_SendToQueue(QueueHandle_t handle, const void *item, uint32_t timeout_ms);
FSW_Result_t RTOS_ReceiveFromQueue(QueueHandle_t handle, void *buffer, uint32_t timeout_ms);
FSW_Result_t RTOS_SendToQueueFromISR(QueueHandle_t handle, const void *item);
FSW_Result_t RTOS_ReceiveFromQueueFromISR(QueueHandle_t handle, void *buffer);

FSW_Result_t RTOS_CreateMutex(MutexHandle_t *handle);
FSW_Result_t RTOS_DeleteMutex(MutexHandle_t handle);
FSW_Result_t RTOS_TakeMutex(MutexHandle_t handle, uint32_t timeout_ms);
FSW_Result_t RTOS_ReleaseMutex(MutexHandle_t handle);

FSW_Result_t RTOS_CreateSemaphore(SemaphoreHandle_t *handle, uint32_t initial_count, uint32_t max_count);
FSW_Result_t RTOS_DeleteSemaphore(SemaphoreHandle_t handle);
FSW_Result_t RTOS_TakeSemaphore(SemaphoreHandle_t handle, uint32_t timeout_ms);
FSW_Result_t RTOS_ReleaseSemaphore(SemaphoreHandle_t handle);
FSW_Result_t RTOS_ReleaseSemaphoreFromISR(SemaphoreHandle_t handle);

FSW_Result_t RTOS_CreateEventGroup(EventGroupHandle_t *handle);
FSW_Result_t RTOS_DeleteEventGroup(EventGroupHandle_t handle);
FSW_Result_t RTOS_SetEventBits(EventGroupHandle_t handle, uint32_t bits);
FSW_Result_t RTOS_WaitEventBits(EventGroupHandle_t handle, uint32_t bits, uint32_t timeout_ms, uint32_t *result);

/*============================================================================
 *  MEMORY MANAGEMENT
 *===========================================================================*/
void* RTOS_Malloc(uint32_t size);
void RTOS_Free(void *ptr);
void* RTOS_Calloc(uint32_t num, uint32_t size);
uint32_t RTOS_GetFreeHeapSize(void);
uint32_t RTOS_GetMinimumEverFreeHeapSize(void);

/*============================================================================
 *  CRITICAL SECTIONS
 *===========================================================================*/
void RTOS_EnterCritical(void);
void RTOS_ExitCritical(void);

/*============================================================================
 *  SCHEDULER CONTROL
 *===========================================================================*/
void RTOS_StartScheduler(void);
void RTOS_StopScheduler(void);
uint32_t RTOS_GetTickCount(void);
void RTOS_Yield(void);

/*============================================================================
 *  CPU UTILIZATION
 *===========================================================================*/
typedef struct {
    uint32_t total_runtime;
    uint32_t idle_runtime;
    uint32_t cpu_utilization_percent;   /* 0-10000 (0.01% resolution) */
} CPU_Utilization_t;

FSW_Result_t RTOS_GetCPUUtilization(CPU_Utilization_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* RTOS_ABSTRACTION_H */
