/**
 * @file payload_service.c
 * @brief Payload Subsystem Implementation
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#include "payload_service.h"
#include "fdir.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static CameraConfig_t g_camera_config;
static CameraStatus_t g_camera_status;
static ImageMetadata_t g_image_metadata[MAX_STORED_IMAGES];
static uint8_t g_image_data[MAX_STORED_IMAGES][CAMERA_FRAME_SIZE_BYTES];  /* Simplified */
static uint32_t g_image_count = 0U;
static uint32_t g_next_image_id = 1U;
static StorageStatus_t g_storage;
static uint8_t g_burst_active = 0U;
static uint8_t g_burst_count = 0U;
static uint8_t g_burst_remaining = 0U;
static uint32_t g_burst_interval_ms = 0U;
static uint32_t g_last_burst_time = 0U;
static MutexHandle_t g_payload_mutex = NULL;

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

static FSW_Result_t PAYLOAD_CaptureFrame(uint8_t *buffer, uint32_t *size)
{
    /* Trigger camera capture via SPI/I2C */
    /* HAL_GPIO_WritePin(CAM_TRIGGER_PORT, CAM_TRIGGER_PIN, GPIO_PIN_SET); */
    /* Wait for capture complete interrupt */
    /* Read image data via SPI DMA */

    /* Simplified: generate test pattern */
    for (uint32_t i = 0U; i < CAMERA_FRAME_SIZE_BYTES; i++) {
        buffer[i] = (uint8_t)(i & 0xFFU);
    }

    *size = CAMERA_FRAME_SIZE_BYTES;
    g_camera_status.frames_captured++;
    g_camera_status.last_capture_time = RTOS_GetTickCount();

    return FSW_OK;
}

static FSW_Result_t PAYLOAD_CompressJPEG(const uint8_t *raw, uint32_t raw_size, 
                                          uint8_t *compressed, uint32_t *compressed_size,
                                          uint8_t quality)
{
    /* JPEG compression using hardware accelerator or software library */
    /* Simplified - would use libjpeg or hardware JPEG codec in production */

    (void)raw;
    (void)raw_size;
    (void)quality;

    *compressed_size = raw_size / 10;  /* Assume 10:1 compression */
    memset(compressed, 0xFF, *compressed_size);

    return FSW_OK;
}

static FSW_Result_t PAYLOAD_CompressCCSDS123(const uint8_t *raw, uint32_t raw_size,
                                              uint8_t *compressed, uint32_t *compressed_size)
{
    /* CCSDS 123.0-B-2 Lossless compression */
    /* Simplified - would use dedicated CCSDS123 library in production */

    (void)raw;

    *compressed_size = raw_size * 0.7f;  /* Assume 30% reduction */
    memset(compressed, 0xAA, *compressed_size);

    return FSW_OK;
}

static FSW_Result_t PAYLOAD_StoreImage_Internal(const uint8_t *data, uint32_t size, 
                                                 const ImageMetadata_t *metadata)
{
    if (g_image_count >= MAX_STORED_IMAGES) {
        /* Find oldest image to overwrite */
        uint32_t oldest_idx = 0U;
        FSW_Time_t oldest_time = g_image_metadata[0].capture_time;

        for (uint32_t i = 1U; i < MAX_STORED_IMAGES; i++) {
            if (g_image_metadata[i].capture_time.seconds < oldest_time.seconds) {
                oldest_time = g_image_metadata[i].capture_time;
                oldest_idx = i;
            }
        }

        /* Overwrite oldest */
        memcpy(g_image_data[oldest_idx], data, size);
        memcpy(&g_image_metadata[oldest_idx], metadata, sizeof(ImageMetadata_t));
    } else {
        /* Store in next slot */
        memcpy(g_image_data[g_image_count], data, size);
        memcpy(&g_image_metadata[g_image_count], metadata, sizeof(ImageMetadata_t));
        g_image_count++;
    }

    g_storage.image_count = g_image_count;
    g_storage.used_space_mb += (size / (1024U * 1024U));
    g_storage.free_space_mb = g_storage.total_capacity_mb - g_storage.used_space_mb;

    return FSW_OK;
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t PAYLOAD_Init(void)
{
    memset(&g_camera_config, 0, sizeof(CameraConfig_t));
    memset(&g_camera_status, 0, sizeof(CameraStatus_t));
    memset(g_image_metadata, 0, sizeof(g_image_metadata));
    memset(&g_storage, 0, sizeof(StorageStatus_t));

    /* Default camera configuration */
    g_camera_config.resolution_x = CAMERA_RESOLUTION_X;
    g_camera_config.resolution_y = CAMERA_RESOLUTION_Y;
    g_camera_config.bits_per_pixel = CAMERA_BITS_PER_PIXEL;
    g_camera_config.exposure_mode = CAM_EXPOSURE_AUTO;
    g_camera_config.exposure_us = 10000;
    g_camera_config.gain_db = 0;
    g_camera_config.frame_rate = 1;
    g_camera_config.auto_white_balance = 1;
    g_camera_config.compression_quality = 85;

    /* Storage configuration */
    g_storage.total_capacity_mb = 8192;  /* 8 GB SD card */
    g_storage.free_space_mb = 8192;
    g_storage.write_speed_kbps = 50000;  /* 50 MB/s */
    g_storage.read_speed_kbps = 50000;
    g_storage.wear_level_percent = 0;

    RTOS_CreateMutex(&g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, PAYLOAD_TASK_PERIOD_MS);

        RTOS_TakeMutex(g_payload_mutex, 1000);

        /* Handle burst capture */
        if (g_burst_active && g_burst_remaining > 0U) {
            uint32_t current_time = RTOS_GetTickCount();
            if (current_time - g_last_burst_time >= g_burst_interval_ms) {
                uint8_t *buffer = RTOS_Malloc(CAMERA_FRAME_SIZE_BYTES);
                uint32_t size = 0U;

                if (buffer != NULL) {
                    PAYLOAD_CaptureFrame(buffer, &size);

                    ImageMetadata_t metadata = {
                        .image_id = g_next_image_id++,
                        .capture_time = {0},
                        .file_size = size,
                        .resolution_x = g_camera_config.resolution_x,
                        .resolution_y = g_camera_config.resolution_y,
                        .compression_type = 0,
                        .quality = g_camera_config.compression_quality,
                        .latitude = 0.0f,
                        .longitude = 0.0f,
                        .altitude_km = 550.0f,
                        .crc32 = 0,
                        .downloaded = 0,
                        .priority = 5
                    };

                    OBC_GetSystemTime(&metadata.capture_time);
                    ADCS_GetAttitudeQuaternion(&metadata.attitude);

                    PAYLOAD_StoreImage_Internal(buffer, size, &metadata);
                    RTOS_Free(buffer);

                    g_burst_remaining--;
                    g_last_burst_time = current_time;
                }
            }

            if (g_burst_remaining == 0U) {
                g_burst_active = 0U;
            }
        }

        /* Check camera temperature */
        if (g_camera_status.sensor_temperature > 70) {
            uint32_t context = g_camera_status.sensor_temperature;
            FDIR_ReportFault(FAULT_TYPE_PAYLOAD_CAM_FAIL, SUBSYS_PAYLOAD, &context, 1);
        }

        /* Check storage health */
        if (g_storage.wear_level_percent > 80) {
            uint32_t context = g_storage.wear_level_percent;
            FDIR_ReportFault(FAULT_TYPE_PAYLOAD_STORAGE_FAIL, SUBSYS_PAYLOAD, &context, 1);
        }

        RTOS_ReleaseMutex(g_payload_mutex);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_PAYLOAD);
    }

    return FSW_OK;
}

FSW_Result_t PAYLOAD_ConfigureCamera(const CameraConfig_t *config)
{
    if (config == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);
    memcpy(&g_camera_config, config, sizeof(CameraConfig_t));
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_GetCameraStatus(CameraStatus_t *status)
{
    if (status == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);
    memcpy(status, &g_camera_status, sizeof(CameraStatus_t));
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_CaptureImage(uint8_t *buffer, uint32_t *size)
{
    if ((buffer == NULL) || (size == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);
    FSW_Result_t result = PAYLOAD_CaptureFrame(buffer, size);
    RTOS_ReleaseMutex(g_payload_mutex);

    return result;
}

FSW_Result_t PAYLOAD_StartBurstCapture(uint8_t count, uint32_t interval_ms)
{
    RTOS_TakeMutex(g_payload_mutex, 1000);
    g_burst_active = 1U;
    g_burst_count = count;
    g_burst_remaining = count;
    g_burst_interval_ms = interval_ms;
    g_last_burst_time = RTOS_GetTickCount();
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_StopCapture(void)
{
    RTOS_TakeMutex(g_payload_mutex, 1000);
    g_burst_active = 0U;
    g_burst_remaining = 0U;
    g_camera_status.mode = CAM_MODE_IDLE;
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_CompressImage(const uint8_t *raw, uint32_t raw_size, 
                                     uint8_t *compressed, uint32_t *compressed_size,
                                     const CompressionResult_t *params)
{
    if ((raw == NULL) || (compressed == NULL) || (compressed_size == NULL) || (params == NULL)) {
        return FSW_INVALID_PARAM;
    }

    FSW_Result_t result;

    switch (params->type) {
        case COMPRESS_JPEG:
            result = PAYLOAD_CompressJPEG(raw, raw_size, compressed, compressed_size, params->quality);
            break;

        case COMPRESS_CCSDS123:
            result = PAYLOAD_CompressCCSDS123(raw, raw_size, compressed, compressed_size);
            break;

        case COMPRESS_NONE:
            memcpy(compressed, raw, raw_size);
            *compressed_size = raw_size;
            result = FSW_OK;
            break;

        default:
            result = FSW_NOT_IMPLEMENTED;
            break;
    }

    return result;
}

FSW_Result_t PAYLOAD_StoreImage(const uint8_t *data, uint32_t size, const ImageMetadata_t *metadata)
{
    if ((data == NULL) || (metadata == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);
    FSW_Result_t result = PAYLOAD_StoreImage_Internal(data, size, metadata);
    RTOS_ReleaseMutex(g_payload_mutex);

    return result;
}

FSW_Result_t PAYLOAD_RetrieveImage(uint32_t image_id, uint8_t *buffer, uint32_t *size, ImageMetadata_t *metadata)
{
    if ((buffer == NULL) || (size == NULL) || (metadata == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);

    FSW_Result_t result = FSW_ERROR;
    for (uint32_t i = 0U; i < g_image_count; i++) {
        if (g_image_metadata[i].image_id == image_id) {
            memcpy(buffer, g_image_data[i], g_image_metadata[i].file_size);
            *size = g_image_metadata[i].file_size;
            memcpy(metadata, &g_image_metadata[i], sizeof(ImageMetadata_t));
            result = FSW_OK;
            break;
        }
    }

    RTOS_ReleaseMutex(g_payload_mutex);
    return result;
}

FSW_Result_t PAYLOAD_DeleteImage(uint32_t image_id)
{
    RTOS_TakeMutex(g_payload_mutex, 1000);

    for (uint32_t i = 0U; i < g_image_count; i++) {
        if (g_image_metadata[i].image_id == image_id) {
            g_storage.used_space_mb -= (g_image_metadata[i].file_size / (1024U * 1024U));
            g_image_metadata[i].image_id = 0U;  /* Mark as deleted */
            g_storage.image_count--;
            break;
        }
    }

    RTOS_ReleaseMutex(g_payload_mutex);
    return FSW_OK;
}

FSW_Result_t PAYLOAD_GetStorageStatus(StorageStatus_t *status)
{
    if (status == NULL) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);
    memcpy(status, &g_storage, sizeof(StorageStatus_t));
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_FormatStorage(void)
{
    RTOS_TakeMutex(g_payload_mutex, 1000);
    memset(g_image_metadata, 0, sizeof(g_image_metadata));
    g_image_count = 0U;
    g_storage.used_space_mb = 0U;
    g_storage.free_space_mb = g_storage.total_capacity_mb;
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}

FSW_Result_t PAYLOAD_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);

    uint16_t offset = 0U;
    buffer[offset++] = (uint8_t)g_camera_status.mode;
    buffer[offset++] = (uint8_t)(g_camera_status.frames_captured >> 8);
    buffer[offset++] = (uint8_t)(g_camera_status.frames_captured);
    buffer[offset++] = (uint8_t)(g_camera_status.frames_dropped >> 8);
    buffer[offset++] = (uint8_t)(g_camera_status.frames_dropped);
    buffer[offset++] = g_camera_status.sensor_temperature;
    buffer[offset++] = (uint8_t)(g_storage.image_count >> 8);
    buffer[offset++] = (uint8_t)(g_storage.image_count);
    buffer[offset++] = (uint8_t)(g_storage.free_space_mb >> 24);
    buffer[offset++] = (uint8_t)(g_storage.free_space_mb >> 16);
    buffer[offset++] = (uint8_t)(g_storage.free_space_mb >> 8);
    buffer[offset++] = (uint8_t)(g_storage.free_space_mb);

    RTOS_ReleaseMutex(g_payload_mutex);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t PAYLOAD_GetImageList(uint32_t *image_ids, uint32_t *count)
{
    if ((image_ids == NULL) || (count == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_payload_mutex, 1000);

    uint32_t copied = 0U;
    for (uint32_t i = 0U; i < g_image_count && copied < *count; i++) {
        if (g_image_metadata[i].image_id != 0U) {
            image_ids[copied++] = g_image_metadata[i].image_id;
        }
    }

    *count = copied;
    RTOS_ReleaseMutex(g_payload_mutex);

    return FSW_OK;
}
