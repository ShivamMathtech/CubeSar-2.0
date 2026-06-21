/**
 * @file ccsds.h
 * @brief CCSDS 133.0-B-2 (Space Packet Protocol) Implementation
 * @standards CCSDS 133.0-B-2, CCSDS 232.0-B-3, ECSS-E-ST-70-41C
 */

#ifndef CCSDS_H
#define CCSDS_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  CCSDS PRIMARY HEADER (48 bits)
 *===========================================================================*/
#define CCSDS_VERSION_NUMBER        0x00    /* CCSDS Version 1 */
#define CCSDS_PACKET_TYPE_TM        0x00    /* Telemetry */
#define CCSDS_PACKET_TYPE_TC        0x01    /* Telecommand */
#define CCSDS_SEC_HDR_FLAG_PRESENT  0x01
#define CCSDS_SEC_HDR_FLAG_ABSENT   0x00
#define CCSDS_APID_MASK             0x07FF
#define CCSDS_SEQ_FLAG_CONT         0x00    /* Continuation segment */
#define CCSDS_SEQ_FLAG_FIRST        0x01    /* First segment */
#define CCSDS_SEQ_FLAG_LAST         0x02    /* Last segment */
#define CCSDS_SEQ_FLAG_UNSEG        0x03    /* Unsegmented */

typedef struct __attribute__((packed)) {
    uint16_t packet_id;         /* Version(3) | Type(1) | SecHdrFlag(1) | APID(11) */
    uint16_t packet_seq_ctrl;     /* SeqFlags(2) | SeqCount(14) */
    uint16_t packet_length;       /* Total packet length - 7 */
} CCSDS_PrimaryHeader_t;

/*============================================================================
 *  CCSDS SECONDARY HEADER (Telemetry)
 *===========================================================================*/
typedef struct __attribute__((packed)) {
    uint32_t coarse_time;       /* TAI seconds since epoch */
    uint16_t fine_time;         /* 1/2^16 seconds */
    uint8_t  time_quality;      /* Time quality indicator */
    uint8_t  reserved;
} CCSDS_TimeSecondaryHeader_t;

/*============================================================================
 *  CCSDS SECONDARY HEADER (Telecommand)
 *===========================================================================*/
typedef struct __attribute__((packed)) {
    uint8_t  pus_version;       /* PUS version (2 = ECSS-E-ST-70-41C) */
    uint8_t  service_type;      /* PUS Service Type */
    uint8_t  service_subtype;   /* PUS Service Subtype */
    uint8_t  source_id;         /* Ground station source ID */
    uint32_t ack_flags;         /* Acknowledgement flags */
    uint32_t execution_time;    /* Absolute execution time */
} CCSDS_TC_SecondaryHeader_t;

/*============================================================================
 *  PUS SERVICE TYPES (ECSS-E-ST-70-41C)
 *===========================================================================*/
#define PUS_ST_VERIFICATION         1       /* Telecommand verification */
#define PUS_ST_HOUSEKEEPING         3       /* Housekeeping */
#define PUS_ST_EVENT_REPORT         5       /* Event reporting */
#define PUS_ST_MEMORY_MANAGEMENT    6       /* Memory management */
#define PUS_ST_FUNCTION_MANAGEMENT  8       /* Function management */
#define PUS_ST_TIME_MANAGEMENT      9       /* Time management */
#define PUS_ST_ONBOARD_OPS          12      /* Onboard operations */
#define PUS_ST_PARAM_STATS          13      /* Parameter statistics */
#define PUS_ST_STORAGE              15      /* Packet storage */
#define PUS_ST_TEST                 17      /* Test */
#define PUS_ST_OBSW_MGMT            18      /* Onboard software management */
#define PUS_ST_EVENT_ACTION         19      /* Event-action */
#define PUS_ST_ADCS                 200     /* ADCS specific (custom) */
#define PUS_ST_PAYLOAD              201     /* Payload specific (custom) */
#define PUS_ST_EPS                  202     /* EPS specific (custom) */

/*============================================================================
 *  PUS SUBTYPES
 *===========================================================================*/
/* Service 1: Verification */
#define PUS_ST1_ACCEPTANCE_SUCCESS  1
#define PUS_ST1_ACCEPTANCE_FAILURE  2
#define PUS_ST1_START_SUCCESS       3
#define PUS_ST1_START_FAILURE       4
#define PUS_ST1_PROGRESS_SUCCESS    5
#define PUS_ST1_PROGRESS_FAILURE    6
#define PUS_ST1_COMPLETION_SUCCESS  7
#define PUS_ST1_COMPLETION_FAILURE  8

/* Service 3: Housekeeping */
#define PUS_ST3_PERIODIC_HK         25
#define PUS_ST3_PERIODIC_HK_STOP  26
#define PUS_ST3_GENERATE_HK       27
#define PUS_ST3_MODIFY_PERIOD     28

/* Service 5: Event Reporting */
#define PUS_ST5_NORMAL_EVENT        1
#define PUS_ST5_NORMAL_EVENT_1      2
#define PUS_ST5_NORMAL_EVENT_2      3
#define PUS_ST5_LOW_SEVERITY        4
#define PUS_ST5_MEDIUM_SEVERITY     5
#define PUS_ST5_HIGH_SEVERITY       6

/* Service 6: Memory Management */
#define PUS_ST6_LOAD_ABS            2
#define PUS_ST6_DUMP_ABS            6
#define PUS_ST6_CHECK_MEM           9

/* Service 17: Test */
#define PUS_ST17_ARE_YOU_ALIVE      1
#define PUS_ST17_I_AM_ALIVE         2
#define PUS_ST17_ONBOARD_CONN_TEST  3

/*============================================================================
 *  COMPLETE CCSDS PACKET STRUCTURES
 *===========================================================================*/
#define CCSDS_MAX_PACKET_SIZE       4096
#define CCSDS_MAX_DATA_SIZE         (CCSDS_MAX_PACKET_SIZE - sizeof(CCSDS_PrimaryHeader_t) - sizeof(CCSDS_TimeSecondaryHeader_t) - 4)

typedef struct __attribute__((packed)) {
    CCSDS_PrimaryHeader_t primary;
    CCSDS_TimeSecondaryHeader_t secondary;
    uint8_t data[CCSDS_MAX_DATA_SIZE];
    uint32_t crc32;             /* CRC32 of entire packet excluding CRC field */
} CCSDS_TelemetryPacket_t;

typedef struct __attribute__((packed)) {
    CCSDS_PrimaryHeader_t primary;
    CCSDS_TC_SecondaryHeader_t secondary;
    uint8_t data[CCSDS_MAX_DATA_SIZE];
    uint32_t crc32;
} CCSDS_TelecommandPacket_t;

/*============================================================================
 *  PACKET QUEUE AND ROUTING
 *===========================================================================*/
typedef struct {
    uint8_t buffer[CCSDS_MAX_PACKET_SIZE];
    uint16_t length;
    uint8_t priority;           /* 0-15, 0=highest */
    SubsystemID_t source;
    SubsystemID_t destination;
    FSW_Time_t timestamp;
} CCSDS_PacketBuffer_t;

/*============================================================================
 *  API FUNCTIONS
 *===========================================================================*/

FSW_Result_t CCSDS_Init(void);
FSW_Result_t CCSDS_BuildTelemetryPacket(CCSDS_TelemetryPacket_t *packet, 
                                         uint16_t apid, 
                                         uint8_t seq_flags,
                                         uint16_t seq_count,
                                         const uint8_t *data, 
                                         uint16_t data_len);
FSW_Result_t CCSDS_BuildTelecommandPacket(CCSDS_TelecommandPacket_t *packet,
                                           uint16_t apid,
                                           uint8_t service_type,
                                           uint8_t service_subtype,
                                           const uint8_t *data,
                                           uint16_t data_len);
FSW_Result_t CCSDS_ParsePrimaryHeader(const uint8_t *raw, CCSDS_PrimaryHeader_t *header);
FSW_Result_t CCSDS_VerifyCRC(const uint8_t *packet, uint16_t length);
FSW_Result_t CCSDS_CalculateCRC(const uint8_t *data, uint16_t length, uint32_t *crc);
FSW_Result_t CCSDS_RoutePacket(const CCSDS_PacketBuffer_t *packet);
FSW_Result_t CCSDS_EncryptPacket(uint8_t *packet, uint16_t *length, const uint8_t *key);
FSW_Result_t CCSDS_DecryptPacket(uint8_t *packet, uint16_t *length, const uint8_t *key);

#ifdef __cplusplus
}
#endif

#endif /* CCSDS_H */
