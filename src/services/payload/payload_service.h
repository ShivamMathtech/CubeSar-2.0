/**
 * @file payload_service.h
 * @brief Payload Subsystem Service (Camera + Compression + Storage)
 * @standards ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef PAYLOAD_SERVICE_H
#define PAYLOAD_SERVICE_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  PAYLOAD CONSTANTS
 *===========================================================================*/
#define PAYLOAD_TASK_STACK_SIZE       8192
#define PAYLOAD_TASK_PRIORITY         TASK_PRIORITY_NORMAL
#define PAYLOAD_TASK_PERIOD_MS        100

#define CAMERA_RESOLUTION_X           2048
#define CAMERA_RESOLUTION_Y           1536
#define CAMERA_BITS_PER_PIXEL         12
#define CAMERA_FRAME_SIZE_BYTES       (CAMERA_RESOLUTION_X * CAMERA_RESOLUTION_Y * 2)  /* 12-bit packed to 16 */
#define MAX_STORED_IMAGES             256
#define MAX_IMAGE_BATCH_SIZE          10

/*============================================================================
 *  CAMERA CONFIGURATION
 *===========================================================================*/
typedef enum {
    CAM_MODE_IDLE           = 0x00,
    CAM_MODE_PREVIEW        = 0x01,
    CAM_MODE_SINGLE_CAPTURE = 0x02,
    CAM_MODE_BURST_CAPTURE  = 0x03,
    CAM_MODE_TIMELAPSE      = 0x04,
    CAM_MODE_CALIBRATION    = 0x05
} CameraMode_t;

typedef enum {
    CAM_EXPOSURE_AUTO       = 0x00,
    CAM_EXPOSURE_MANUAL     = 0x01
} ExposureMode_t;

typedef struct {
    uint16_t resolution_x;
    uint16_t resolution_y;
    uint8_t bits_per_pixel;
    ExposureMode_t exposure_mode;
    uint32_t exposure_us;
    uint32_t gain_db;
    uint32_t frame_rate;
    uint8_t auto_white_balance;
    uint8_t compression_quality;    /* 0-100, 0=lossless */
} CameraConfig_t;

typedef struct {
    CameraMode_t mode;
    uint32_t frames_captured;
    uint32_t frames_dropped;
    uint32_t last_capture_time;
    uint8_t sensor_temperature;
    uint8_t fault;
    uint32_t buffer_usage_percent;
} CameraStatus_t;

/*============================================================================
 *  IMAGE METADATA
 *===========================================================================*/
typedef struct __attribute__((packed)) {
    uint32_t image_id;
    FSW_Time_t capture_time;
    uint32_t file_size;
    uint16_t resolution_x;
    uint16_t resolution_y;
    uint8_t compression_type;       /* 0=RAW, 1=JPEG, 2=PNG, 3=CCSDS123 */
    uint8_t quality;
    float latitude;                 /* GPS/Orbit derived */
    float longitude;
    float altitude_km;
    Quaternion_t attitude;
    uint32_t crc32;
    uint8_t downloaded;             /* 0=pending, 1=downloaded */
    uint8_t priority;               /* 0=highest */
} ImageMetadata_t;

/*============================================================================
 *  COMPRESSION
 *===========================================================================*/
typedef enum {
    COMPRESS_NONE           = 0x00,
    COMPRESS_JPEG           = 0x01,
    COMPRESS_CCSDS123       = 0x02,     /* CCSDS 123.0-B-2 Lossless */
    COMPRESS_RICE           = 0x03
} CompressionType_t;

typedef struct {
    CompressionType_t type;
    uint8_t quality;                /* 0-100 */
    uint32_t original_size;
    uint32_t compressed_size;
    float compression_ratio;
    uint32_t processing_time_ms;
    uint8_t success;
} CompressionResult_t;

/*============================================================================
 *  STORAGE MANAGEMENT
 *===========================================================================*/
typedef struct {
    uint32_t total_capacity_mb;
    uint32_t used_space_mb;
    uint32_t free_space_mb;
    uint32_t image_count;
    uint32_t write_speed_kbps;
    uint32_t read_speed_kbps;
    uint8_t wear_level_percent;
    uint8_t fault;
} StorageStatus_t;

/*============================================================================
 *  PAYLOAD API
 *===========================================================================*/

FSW_Result_t PAYLOAD_Init(void);
FSW_Result_t PAYLOAD_Task(void *param);
FSW_Result_t PAYLOAD_ConfigureCamera(const CameraConfig_t *config);
FSW_Result_t PAYLOAD_GetCameraStatus(CameraStatus_t *status);
FSW_Result_t PAYLOAD_CaptureImage(uint8_t *buffer, uint32_t *size);
FSW_Result_t PAYLOAD_StartBurstCapture(uint8_t count, uint32_t interval_ms);
FSW_Result_t PAYLOAD_StopCapture(void);
FSW_Result_t PAYLOAD_CompressImage(const uint8_t *raw, uint32_t raw_size, 
                                     uint8_t *compressed, uint32_t *compressed_size,
                                     const CompressionResult_t *params);
FSW_Result_t PAYLOAD_StoreImage(const uint8_t *data, uint32_t size, const ImageMetadata_t *metadata);
FSW_Result_t PAYLOAD_RetrieveImage(uint32_t image_id, uint8_t *buffer, uint32_t *size, ImageMetadata_t *metadata);
FSW_Result_t PAYLOAD_DeleteImage(uint32_t image_id);
FSW_Result_t PAYLOAD_GetStorageStatus(StorageStatus_t *status);
FSW_Result_t PAYLOAD_FormatStorage(void);
FSW_Result_t PAYLOAD_GetTelemetry(uint8_t *buffer, uint16_t *len);
FSW_Result_t PAYLOAD_GetImageList(uint32_t *image_ids, uint32_t *count);

#ifdef __cplusplus
}
#endif

#endif /* PAYLOAD_SERVICE_H */
