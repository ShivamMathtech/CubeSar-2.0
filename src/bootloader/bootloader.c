/**
 * @file bootloader.c
 * @brief Secure Dual-Image Bootloader Implementation
 * @standards ECSS-E-ST-40C, DO-178C Level B
 */

#include "bootloader.h"
#include "hal.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DEFINITIONS
 *===========================================================================*/
#define BOOT_CONFIG_ADDR        (FRAM_BASE_ADDR + 0x0000)
#define BOOT_MAGIC_VALID        0x4D4C5643U
#define BOOT_MAX_ATTEMPTS       3

static BootConfig_t g_boot_config;
static ImageHeader_t g_image_headers[3];    /* Primary, Secondary, Recovery */

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

/**
 * @brief Calculate CRC32 using IEEE 802.3 polynomial
 */
static uint32_t BOOT_CalculateCRC32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    const uint32_t polynomial = 0xEDB88320U;

    for (uint32_t i = 0U; i < length; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t j = 0U; j < 8U; j++) {
            crc = (crc & 1U) ? ((crc >> 1U) ^ polynomial) : (crc >> 1U);
        }
    }
    return ~crc;
}

/**
 * @brief Read boot configuration from FRAM
 */
static FSW_Result_t BOOT_ReadConfig(void)
{
    /* Read from FRAM (simulated) */
    memcpy(&g_boot_config, (void *)BOOT_CONFIG_ADDR, sizeof(BootConfig_t));

    uint32_t calc_crc = BOOT_CalculateCRC32((uint8_t *)&g_boot_config, 
                                             sizeof(BootConfig_t) - sizeof(uint32_t));

    if (calc_crc != g_boot_config.crc) {
        /* Invalid config - initialize defaults */
        g_boot_config.boot_counter = 0U;
        g_boot_config.active_image = 0U;       /* Primary */
        g_boot_config.fallback_image = 2U;       /* Recovery */
        g_boot_config.boot_reason = 0U;
        g_boot_config.rollback_triggered = 0U;
        g_boot_config.update_pending = 0U;
        g_boot_config.update_validated = 0U;
        return FSW_ERROR;
    }
    return FSW_OK;
}

/**
 * @brief Write boot configuration to FRAM
 */
static FSW_Result_t BOOT_WriteConfig(void)
{
    g_boot_config.crc = BOOT_CalculateCRC32((uint8_t *)&g_boot_config,
                                             sizeof(BootConfig_t) - sizeof(uint32_t));

    /* Write to FRAM (simulated) */
    memcpy((void *)BOOT_CONFIG_ADDR, &g_boot_config, sizeof(BootConfig_t));

    /* Verify write */
    BootConfig_t verify;
    memcpy(&verify, (void *)BOOT_CONFIG_ADDR, sizeof(BootConfig_t));

    if (memcmp(&g_boot_config, &verify, sizeof(BootConfig_t)) != 0) {
        return FSW_ERROR;
    }
    return FSW_OK;
}

/**
 * @brief Read image header from flash
 */
static FSW_Result_t BOOT_ReadImageHeader(uint32_t image_addr, ImageHeader_t *header)
{
    if (header == NULL) {
        return FSW_INVALID_PARAM;
    }

    /* Read header from flash */
    memcpy(header, (void *)image_addr, sizeof(ImageHeader_t));

    /* Validate magic number */
    if (header->magic != IMAGE_MAGIC) {
        return FSW_ERROR;
    }

    /* Validate header CRC */
    uint32_t calc_crc = BOOT_CalculateCRC32((uint8_t *)header, 
                                               sizeof(ImageHeader_t) - sizeof(uint32_t) - IMAGE_SIGNATURE_SIZE - 32U);
    if (calc_crc != header->header_crc) {
        return FSW_CRC_ERROR;
    }

    return FSW_OK;
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t BOOT_Init(void)
{
    FSW_Result_t result;

    /* Initialize HAL */
    HAL_Clock_Init(NULL);
    HAL_WWDG_Init(WATCHDOG_TIMEOUT_MS);

    /* Read boot configuration */
    result = BOOT_ReadConfig();
    if (result != FSW_OK) {
        /* Use default config and write it */
        BOOT_WriteConfig();
    }

    g_boot_config.boot_counter++;

    /* Read all image headers */
    BOOT_ReadImageHeader(PRIMARY_IMAGE_ADDR, &g_image_headers[0]);
    BOOT_ReadImageHeader(SECONDARY_IMAGE_ADDR, &g_image_headers[1]);
    BOOT_ReadImageHeader(RECOVERY_IMAGE_ADDR, &g_image_headers[2]);

    /* Check if previous boot was successful */
    if (g_boot_config.update_pending && !g_boot_config.update_validated) {
        /* New image didn't validate - rollback */
        BOOT_Rollback();
    }

    BOOT_WriteConfig();

    return FSW_OK;
}

FSW_Result_t BOOT_ValidateImage(const ImageHeader_t *header)
{
    if (header == NULL) {
        return FSW_INVALID_PARAM;
    }

    /* Check magic */
    if (header->magic != IMAGE_MAGIC) {
        return FSW_ERROR;
    }

    /* Check version compatibility */
    if (header->version_major != FSW_VERSION_MAJOR) {
        return FSW_INVALID_PARAM;
    }

    /* Check size limits */
    if (header->image_size > (FLASH_SIZE / 3U)) {
        return FSW_INVALID_PARAM;
    }

    /* Check address alignment */
    if ((header->entry_point & 0x3U) != 0U) {
        return FSW_INVALID_PARAM;
    }

    return FSW_OK;
}

FSW_Result_t BOOT_VerifyImageHash(const ImageHeader_t *header, const uint8_t *image_data)
{
    if ((header == NULL) || (image_data == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* SHA-256 verification (hardware accelerated via STM32H7 HASH peripheral) */
    /* Simplified - would use HAL_HASH_SHA256_Start in production */
    uint8_t computed_hash[IMAGE_HASH_SIZE];

    /* Compute SHA-256 */
    HAL_Status_t hal_status = HAL_HASH_SHA256_Start(&computed_hash[0], image_data, header->image_size);
    if (hal_status != HAL_OK) {
        return FSW_ERROR;
    }

    if (memcmp(computed_hash, header->image_hash, IMAGE_HASH_SIZE) != 0) {
        return FSW_AUTH_ERROR;
    }

    return FSW_OK;
}

FSW_Result_t BOOT_AuthenticateImage(const ImageHeader_t *header, const uint8_t *public_key)
{
    if ((header == NULL) || (public_key == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* ECDSA P-256 signature verification using STM32H7 CRYP peripheral */
    /* Verify signature over image hash */

    uint8_t hash_to_verify[IMAGE_HASH_SIZE];
    memcpy(hash_to_verify, header->image_hash, IMAGE_HASH_SIZE);

    HAL_Status_t hal_status = HAL_CRYP_ECDSA_Verify(public_key, 
                                                       header->signature,
                                                       hash_to_verify,
                                                       IMAGE_HASH_SIZE);
    if (hal_status != HAL_OK) {
        return FSW_AUTH_ERROR;
    }

    return FSW_OK;
}

uint32_t BOOT_SelectImage(void)
{
    uint32_t selected = RECOVERY_IMAGE_ADDR;
    uint32_t active = g_boot_config.active_image;

    /* Try active image first */
    if (active < 3U) {
        if (BOOT_ValidateImage(&g_image_headers[active]) == FSW_OK) {
            selected = (active == 0U) ? PRIMARY_IMAGE_ADDR :
                       (active == 1U) ? SECONDARY_IMAGE_ADDR : RECOVERY_IMAGE_ADDR;
        }
    }

    /* If active invalid, try fallback */
    if (selected == RECOVERY_IMAGE_ADDR) {
        uint32_t fallback = g_boot_config.fallback_image;
        if (fallback < 3U && fallback != active) {
            if (BOOT_ValidateImage(&g_image_headers[fallback]) == FSW_OK) {
                selected = (fallback == 0U) ? PRIMARY_IMAGE_ADDR :
                           (fallback == 1U) ? SECONDARY_IMAGE_ADDR : RECOVERY_IMAGE_ADDR;
            }
        }
    }

    /* Always have recovery as last resort */
    return selected;
}

void BOOT_JumpToApplication(uint32_t entry_point)
{
    /* Validate entry point is in valid flash range */
    if ((entry_point < FLASH_BASE_ADDR) || 
        (entry_point >= (FLASH_BASE_ADDR + FLASH_SIZE))) {
        return;
    }

    /* Disable interrupts */
    __disable_irq();

    /* Deinitialize peripherals */
    HAL_Clock_DeInit();

    /* Set vector table offset */
    SCB->VTOR = entry_point & 0xFF000000U;

    /* Read stack pointer and reset handler from vector table */
    uint32_t stack_ptr = *(volatile uint32_t *)entry_point;
    uint32_t reset_handler = *(volatile uint32_t *)(entry_point + 4U);

    /* Set stack pointer */
    __set_MSP(stack_ptr);
    __set_PSP(stack_ptr);

    /* Jump to application */
    void (*app_reset_handler)(void) = (void (*)(void))reset_handler;
    app_reset_handler();

    /* Should never reach here */
    while (1) { }
}

FSW_Result_t BOOT_Rollback(void)
{
    /* Switch to fallback image */
    uint32_t temp = g_boot_config.active_image;
    g_boot_config.active_image = g_boot_config.fallback_image;
    g_boot_config.fallback_image = temp;
    g_boot_config.rollback_triggered = 1U;
    g_boot_config.update_pending = 0U;
    g_boot_config.update_validated = 0U;

    return BOOT_WriteConfig();
}

void BOOT_MarkImageValid(void)
{
    g_boot_config.update_validated = 1U;
    g_boot_config.update_pending = 0U;
    g_boot_config.boot_counter = 0U;
    BOOT_WriteConfig();
}

const BootConfig_t* BOOT_GetConfig(void)
{
    return &g_boot_config;
}

FSW_Result_t BOOT_UpdateConfig(const BootConfig_t *config)
{
    if (config == NULL) {
        return FSW_INVALID_PARAM;
    }

    memcpy(&g_boot_config, config, sizeof(BootConfig_t));
    return BOOT_WriteConfig();
}
