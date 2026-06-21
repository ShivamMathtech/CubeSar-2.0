/**
 * @file bootloader.h
 * @brief Secure Dual-Image Bootloader for STM32H743ZI
 * @standards ECSS-E-ST-40C, DO-178C Level B
 * 
 * Implements secure boot, firmware authentication, and dual-image
 * rollback capability with recovery partition.
 */

#ifndef BOOTLOADER_H
#define BOOTLOADER_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  IMAGE METADATA STRUCTURE
 *===========================================================================*/
#define IMAGE_MAGIC             0x4D4C5653U     /* "MLVS" */
#define IMAGE_VERSION_MAX_LEN   32
#define IMAGE_SIGNATURE_SIZE    64              /* ECDSA P-256 signature */
#define IMAGE_HASH_SIZE         32              /* SHA-256 */

typedef struct __attribute__((packed)) {
    uint32_t magic;                         /* Magic number */
    uint32_t version_major;                 /* Major version */
    uint32_t version_minor;                 /* Minor version */
    uint32_t version_patch;                 /* Patch version */
    char     version_string[IMAGE_VERSION_MAX_LEN];
    uint32_t image_size;                    /* Size of firmware image */
    uint32_t image_addr;                    /* Load address */
    uint32_t entry_point;                   /* Entry point address */
    uint32_t header_crc;                    /* CRC32 of header */
    uint32_t image_crc;                     /* CRC32 of image */
    uint8_t  image_hash[IMAGE_HASH_SIZE];   /* SHA-256 of image */
    uint8_t  signature[IMAGE_SIGNATURE_SIZE]; /* ECDSA signature */
    uint32_t build_timestamp;               /* Unix build time */
    uint32_t git_commit_hash;               /* Git commit hash */
    uint8_t  reserved[32];                  /* Reserved for future */
} ImageHeader_t;

/*============================================================================
 *  BOOT CONFIGURATION (Stored in FRAM)
 *===========================================================================*/
typedef struct __attribute__((packed)) {
    uint32_t boot_counter;                  /* Number of boot attempts */
    uint32_t active_image;                  /* 0=Primary, 1=Secondary, 2=Recovery */
    uint32_t fallback_image;                /* Fallback image on failure */
    uint32_t boot_reason;                   /* Reason for this boot */
    uint8_t  rollback_triggered;            /* Rollback occurred */
    uint8_t  update_pending;                /* OTA update pending */
    uint8_t  update_validated;              /* Update validated after boot */
    uint32_t crc;                           /* CRC of this struct */
} BootConfig_t;

/*============================================================================
 *  BOOTLOADER FUNCTIONS
 *===========================================================================*/

/**
 * @brief Initialize bootloader hardware and validate images
 * @return FSW_Result_t FSW_OK if valid image found, FSW_ERROR otherwise
 */
FSW_Result_t BOOT_Init(void);

/**
 * @brief Validate image header and cryptographic signature
 * @param header Pointer to image header
 * @return FSW_Result_t FSW_OK if valid
 */
FSW_Result_t BOOT_ValidateImage(const ImageHeader_t *header);

/**
 * @brief Verify image integrity using SHA-256 hash
 * @param header Image header
 * @param image_data Pointer to image data
 * @return FSW_Result_t FSW_OK if hash matches
 */
FSW_Result_t BOOT_VerifyImageHash(const ImageHeader_t *header, const uint8_t *image_data);

/**
 * @brief Authenticate image using ECDSA P-256 signature
 * @param header Image header
 * @param public_key Ground station public key
 * @return FSW_Result_t FSW_OK if signature valid
 */
FSW_Result_t BOOT_AuthenticateImage(const ImageHeader_t *header, const uint8_t *public_key);

/**
 * @brief Select boot image based on configuration and validation
 * @return uint32_t Address of selected image
 */
uint32_t BOOT_SelectImage(void);

/**
 * @brief Jump to application firmware
 * @param entry_point Application entry point address
 */
void BOOT_JumpToApplication(uint32_t entry_point);

/**
 * @brief Trigger rollback to previous valid image
 * @return FSW_Result_t FSW_OK if rollback successful
 */
FSW_Result_t BOOT_Rollback(void);

/**
 * @brief Mark current image as validated after successful boot
 */
void BOOT_MarkImageValid(void);

/**
 * @brief Get current boot configuration
 * @return const BootConfig_t* Pointer to boot config
 */
const BootConfig_t* BOOT_GetConfig(void);

/**
 * @brief Update boot configuration in FRAM
 * @param config New boot configuration
 * @return FSW_Result_t FSW_OK if written successfully
 */
FSW_Result_t BOOT_UpdateConfig(const BootConfig_t *config);

#ifdef __cplusplus
}
#endif

#endif /* BOOTLOADER_H */
