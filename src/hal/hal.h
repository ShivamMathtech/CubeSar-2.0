/**
 * @file hal.h
 * @brief Hardware Abstraction Layer - STM32H743ZI
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef HAL_H
#define HAL_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  HAL RETURN CODES
 *===========================================================================*/
typedef enum {
    HAL_OK          = 0x00,
    HAL_ERROR       = 0x01,
    HAL_BUSY        = 0x02,
    HAL_TIMEOUT     = 0x03
} HAL_Status_t;

/*============================================================================
 *  CLOCK MANAGEMENT
 *===========================================================================*/
typedef struct {
    uint32_t sysclk_hz;
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
    uint32_t pclk2_hz;
    uint32_t pclk3_hz;
} HAL_ClockConfig_t;

HAL_Status_t HAL_Clock_Init(const HAL_ClockConfig_t *config);
HAL_Status_t HAL_Clock_DeInit(void);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

/*============================================================================
 *  GPIO INTERFACE
 *===========================================================================*/
typedef enum {
    GPIO_MODE_INPUT     = 0x00,
    GPIO_MODE_OUTPUT    = 0x01,
    GPIO_MODE_AF        = 0x02,
    GPIO_MODE_ANALOG    = 0x03
} GPIO_Mode_t;

typedef enum {
    GPIO_SPEED_LOW      = 0x00,
    GPIO_SPEED_MEDIUM   = 0x01,
    GPIO_SPEED_HIGH     = 0x02,
    GPIO_SPEED_VERY_HIGH = 0x03
} GPIO_Speed_t;

typedef struct {
    uint16_t pin;
    GPIO_Mode_t mode;
    GPIO_Speed_t speed;
    uint8_t pull;
    uint8_t alternate;
} GPIO_Config_t;

HAL_Status_t HAL_GPIO_Init(uint16_t port, const GPIO_Config_t *config);
HAL_Status_t HAL_GPIO_DeInit(uint16_t port, uint16_t pin);
void HAL_GPIO_WritePin(uint16_t port, uint16_t pin, uint8_t value);
uint8_t HAL_GPIO_ReadPin(uint16_t port, uint16_t pin);
void HAL_GPIO_TogglePin(uint16_t port, uint16_t pin);

/*============================================================================
 *  DMA INTERFACE
 *===========================================================================*/
typedef void (*DMA_Callback_t)(void *user_data);

HAL_Status_t HAL_DMA_Init(uint8_t channel, DMA_Callback_t callback, void *user_data);
HAL_Status_t HAL_DMA_Start(uint8_t channel, uint32_t src, uint32_t dst, uint32_t size);
HAL_Status_t HAL_DMA_Stop(uint8_t channel);

/*============================================================================
 *  NVIC INTERFACE
 *===========================================================================*/
HAL_Status_t HAL_NVIC_SetPriority(uint8_t irq, uint32_t preempt, uint32_t sub);
HAL_Status_t HAL_NVIC_EnableIRQ(uint8_t irq);
HAL_Status_t HAL_NVIC_DisableIRQ(uint8_t irq);
void HAL_NVIC_SystemReset(void);

/*============================================================================
 *  LOW POWER MODES
 *===========================================================================*/
typedef enum {
    LP_MODE_SLEEP       = 0x00,
    LP_MODE_STOP        = 0x01,
    LP_MODE_STANDBY     = 0x02
} LP_Mode_t;

HAL_Status_t HAL_EnterLowPower(LP_Mode_t mode);
HAL_Status_t HAL_ExitLowPower(void);

/*============================================================================
 *  WATCHDOG INTERFACE
 *===========================================================================*/
HAL_Status_t HAL_WWDG_Init(uint32_t timeout_ms);
HAL_Status_t HAL_WWDG_Refresh(void);
HAL_Status_t HAL_IWDG_Init(uint32_t timeout_ms);
HAL_Status_t HAL_IWDG_Refresh(void);

/*============================================================================
 *  SYSTEM RESET REASON
 *===========================================================================*/
typedef enum {
    RESET_REASON_POWER_ON       = 0x00,
    RESET_REASON_BROWNOUT       = 0x01,
    RESET_REASON_WATCHDOG       = 0x02,
    RESET_REASON_SOFTWARE       = 0x03,
    RESET_REASON_EXTERNAL       = 0x04,
    RESET_REASON_UNKNOWN        = 0xFF
} ResetReason_t;

ResetReason_t HAL_GetResetReason(void);
void HAL_ClearResetReason(void);

/*============================================================================
 *  ECC HANDLER
 *===========================================================================*/
typedef void (*ECC_ErrorCallback_t)(uint32_t address, uint8_t is_fatal);
HAL_Status_t HAL_ECC_Init(ECC_ErrorCallback_t callback);
HAL_Status_t HAL_ECC_CheckMemory(uint32_t addr, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* HAL_H */
