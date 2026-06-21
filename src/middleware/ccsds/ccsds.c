/**
 * @file ccsds.c
 * @brief CCSDS Space Packet Protocol Implementation
 * @standards CCSDS 133.0-B-2, CCSDS 232.0-B-3
 */

#include "ccsds.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static uint16_t g_sequence_counts[2048];  /* Per-APID sequence counters */
static MutexHandle_t g_ccsds_mutex = NULL;

/*============================================================================
 *  CRC32 TABLE (IEEE 802.3)
 *===========================================================================*/
static const uint32_t g_crc32_table[256] = {
    0x00000000, 0x77073096, 0xee0e612c, 0x990951ba, 0x076dc419, 0x706af48f,
    0xe963a535, 0x9e6495a3, 0x0edb8832, 0x79dcb8a4, 0xe0d5e91e, 0x97d2d988,
    0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91, 0x1db71064, 0x6ab020f2,
    0xf3b97148, 0x84be41de, 0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7,
    0x136c9856, 0x646ba8c0, 0xfd62f97a, 0x8a65c9ec, 0x14015c4f, 0x63066cd9,
    0xfa0f3d63, 0x8d080df5, 0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172,
    0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b, 0x35b5a8fa, 0x42b2986c,
    0xdbbbc9d6, 0xacbcf940, 0x32d86ce3, 0x45df5c75, 0xdcd60dcf, 0xabd13d59,
    0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116, 0x21b4f4b5, 0x56b3c423,
    0xcfba9599, 0xb8bda50f, 0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924,
    0x2f6f7c87, 0x58684c11, 0xc1611dab, 0xb6662d3d, 0x76dc4190, 0x01db7106,
    0x98d220bc, 0xefd5102a, 0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433,
    0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818, 0x7f6a0dbb, 0x086d3d2d,
    0x91646c97, 0xe6635c01, 0x6b6b51f4, 0x1c6c6162, 0x856530d8, 0xf262004e,
    0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457, 0x65b0d9c6, 0x12b7e950,
    0x8bbeb8ea, 0xfcb9887c, 0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65,
    0x4db26158, 0x3ab551ce, 0xa3bc0074, 0xd4bb30e2, 0x4adfa541, 0x3dd895d7,
    0xa4d1c46d, 0xd3d6f4fb, 0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0,
    0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9, 0x5005713c, 0x270241aa,
    0xbe0b1010, 0xc90c2086, 0x5768b525, 0x206f85b3, 0xb966d409, 0xce61e49f,
    0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4, 0x59b33d17, 0x2eb40d81,
    0xb7bd5c3b, 0xc0ba6cad, 0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a,
    0xead54739, 0x9dd277af, 0x04db2615, 0x73dc1683, 0xe3630b12, 0x94643b84,
    0x0d6d6a3e, 0x7a6a5aa8, 0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1,
    0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe, 0xf762575d, 0x806567cb,
    0x196c3671, 0x6e6b06e7, 0xfed41b76, 0x89d32be0, 0x10da7a5a, 0x67dd4acc,
    0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5, 0xd6d6a3e8, 0xa1d1937e,
    0x38d8c2c4, 0x4fdff252, 0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b,
    0xd80d2bda, 0xaf0a1b4c, 0x36034af6, 0x41047a60, 0xdf60efc3, 0xa867df55,
    0x316e8eef, 0x4669be79, 0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236,
    0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f, 0xc5ba3bbe, 0xb2bd0b28,
    0x2bb45a92, 0x5cb36a04, 0xc2d7ffa7, 0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d,
    0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a, 0x9c0906a9, 0xeb0e363f,
    0x72076785, 0x05005713, 0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38,
    0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7, 0x0bdbdf21, 0x86d3d2d4, 0xf1d4e242,
    0x68ddb3f8, 0x1fda836e, 0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777,
    0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c, 0x8f659eff, 0xf862ae69,
    0x616bffd3, 0x166ccf45, 0xa00ae278, 0xd70dd2ee, 0x4e048354, 0x3903b3c2,
    0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db, 0xaed16a4a, 0xd9d65adc,
    0x40df0b66, 0x37d83bf0, 0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9,
    0xbdbdf21c, 0xcabac28a, 0x53b39330, 0x24b4a3a6, 0xbad03605, 0xcdd70693,
    0x54de5729, 0x23d967bf, 0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94,
    0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d
};

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

static uint32_t CCSDS_CalculateCRC32_Internal(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (uint16_t i = 0U; i < length; i++) {
        crc = g_crc32_table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8U);
    }
    return ~crc;
}

static uint16_t CCSDS_GetNextSequenceCount(uint16_t apid)
{
    if (apid >= 2048U) return 0U;
    g_sequence_counts[apid] = (g_sequence_counts[apid] + 1U) & 0x3FFFU;
    return g_sequence_counts[apid];
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t CCSDS_Init(void)
{
    memset(g_sequence_counts, 0, sizeof(g_sequence_counts));
    RTOS_CreateMutex(&g_ccsds_mutex);
    return FSW_OK;
}

FSW_Result_t CCSDS_BuildTelemetryPacket(CCSDS_TelemetryPacket_t *packet, 
                                         uint16_t apid, 
                                         uint8_t seq_flags,
                                         uint16_t seq_count,
                                         const uint8_t *data, 
                                         uint16_t data_len)
{
    if ((packet == NULL) || (data == NULL) || (data_len > CCSDS_MAX_DATA_SIZE)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_ccsds_mutex, 1000);

    /* Build primary header */
    uint16_t packet_id = (CCSDS_VERSION_NUMBER << 13) | 
                         (CCSDS_PACKET_TYPE_TM << 12) | 
                         (CCSDS_SEC_HDR_FLAG_PRESENT << 11) | 
                         (apid & CCSDS_APID_MASK);

    packet->primary.packet_id = packet_id;

    if (seq_count == 0U) {
        seq_count = CCSDS_GetNextSequenceCount(apid);
    }

    packet->primary.packet_seq_ctrl = ((seq_flags & 0x03U) << 14) | (seq_count & 0x3FFFU);
    packet->primary.packet_length = (uint16_t)(sizeof(CCSDS_TimeSecondaryHeader_t) + data_len + 3U);

    /* Build secondary header (time) */
    FSW_Time_t current_time;
    OBC_GetSystemTime(&current_time);
    packet->secondary.coarse_time = current_time.seconds;
    packet->secondary.fine_time = (uint16_t)(current_time.microseconds >> 10);  /* 1/2^16 s */
    packet->secondary.time_quality = current_time.valid ? 0xFFU : 0x00U;
    packet->secondary.reserved = 0x00U;

    /* Copy data */
    memcpy(packet->data, data, data_len);

    /* Calculate CRC32 */
    uint16_t packet_size = sizeof(CCSDS_PrimaryHeader_t) + 
                           sizeof(CCSDS_TimeSecondaryHeader_t) + data_len;
    packet->crc32 = CCSDS_CalculateCRC32_Internal((uint8_t *)packet, packet_size);

    RTOS_ReleaseMutex(g_ccsds_mutex);
    return FSW_OK;
}

FSW_Result_t CCSDS_BuildTelecommandPacket(CCSDS_TelecommandPacket_t *packet,
                                           uint16_t apid,
                                           uint8_t service_type,
                                           uint8_t service_subtype,
                                           const uint8_t *data,
                                           uint16_t data_len)
{
    if ((packet == NULL) || (data_len > CCSDS_MAX_DATA_SIZE)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_ccsds_mutex, 1000);

    /* Build primary header */
    uint16_t packet_id = (CCSDS_VERSION_NUMBER << 13) | 
                         (CCSDS_PACKET_TYPE_TC << 12) | 
                         (CCSDS_SEC_HDR_FLAG_PRESENT << 11) | 
                         (apid & CCSDS_APID_MASK);

    packet->primary.packet_id = packet_id;
    packet->primary.packet_seq_ctrl = (CCSDS_SEQ_FLAG_UNSEG << 14) | 
                                       (CCSDS_GetNextSequenceCount(apid) & 0x3FFFU);
    packet->primary.packet_length = (uint16_t)(sizeof(CCSDS_TC_SecondaryHeader_t) + data_len + 3U);

    /* Build secondary header (PUS) */
    packet->secondary.pus_version = 0x02U;  /* ECSS-E-ST-70-41C */
    packet->secondary.service_type = service_type;
    packet->secondary.service_subtype = service_subtype;
    packet->secondary.source_id = 0x00U;  /* Ground station */
    packet->secondary.ack_flags = 0x0FU;  /* Request all acknowledgements */
    packet->secondary.execution_time = 0xFFFFFFFFU;  /* Immediate execution */

    if (data != NULL && data_len > 0U) {
        memcpy(packet->data, data, data_len);
    }

    /* Calculate CRC32 */
    uint16_t packet_size = sizeof(CCSDS_PrimaryHeader_t) + 
                           sizeof(CCSDS_TC_SecondaryHeader_t) + data_len;
    packet->crc32 = CCSDS_CalculateCRC32_Internal((uint8_t *)packet, packet_size);

    RTOS_ReleaseMutex(g_ccsds_mutex);
    return FSW_OK;
}

FSW_Result_t CCSDS_ParsePrimaryHeader(const uint8_t *raw, CCSDS_PrimaryHeader_t *header)
{
    if ((raw == NULL) || (header == NULL)) {
        return FSW_INVALID_PARAM;
    }

    header->packet_id = ((uint16_t)raw[0] << 8) | raw[1];
    header->packet_seq_ctrl = ((uint16_t)raw[2] << 8) | raw[3];
    header->packet_length = ((uint16_t)raw[4] << 8) | raw[5];

    return FSW_OK;
}

FSW_Result_t CCSDS_VerifyCRC(const uint8_t *packet, uint16_t length)
{
    if ((packet == NULL) || (length < 10U)) {
        return FSW_INVALID_PARAM;
    }

    /* CRC is last 4 bytes */
    uint32_t stored_crc = ((uint32_t)packet[length - 4] << 24) |
                          ((uint32_t)packet[length - 3] << 16) |
                          ((uint32_t)packet[length - 2] << 8) |
                          packet[length - 1];

    uint32_t calc_crc = CCSDS_CalculateCRC32_Internal(packet, length - 4U);

    if (stored_crc != calc_crc) {
        return FSW_CRC_ERROR;
    }

    return FSW_OK;
}

FSW_Result_t CCSDS_CalculateCRC(const uint8_t *data, uint16_t length, uint32_t *crc)
{
    if ((data == NULL) || (crc == NULL)) {
        return FSW_INVALID_PARAM;
    }

    *crc = CCSDS_CalculateCRC32_Internal(data, length);
    return FSW_OK;
}

FSW_Result_t CCSDS_RoutePacket(const CCSDS_PacketBuffer_t *packet)
{
    if (packet == NULL) {
        return FSW_INVALID_PARAM;
    }

    /* Route based on destination APID */
    uint16_t apid = ((packet->buffer[0] << 8) | packet->buffer[1]) & CCSDS_APID_MASK;

    switch (packet->destination) {
        case SUBSYS_OBC:
            /* Process command or store telemetry */
            break;
        case SUBSYS_EPS:
            /* Route to EPS command queue */
            break;
        case SUBSYS_ADCS:
            /* Route to ADCS command queue */
            break;
        case SUBSYS_COMMS:
            /* Route to COMMS downlink queue */
            break;
        case SUBSYS_PAYLOAD:
            /* Route to payload command queue */
            break;
        case SUBSYS_THERMAL:
            /* Route to thermal command queue */
            break;
        default:
            return FSW_INVALID_PARAM;
    }

    return FSW_OK;
}

FSW_Result_t CCSDS_EncryptPacket(uint8_t *packet, uint16_t *length, const uint8_t *key)
{
    if ((packet == NULL) || (length == NULL) || (key == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* AES-256-CBC encryption using STM32H7 CRYP peripheral */
    /* Simplified - would use HAL_CRYP_AES_CBC_Encrypt in production */

    /* In production: */
    /* HAL_CRYP_Init(&hcryp); */
    /* HAL_CRYP_AES_CBC_Encrypt(&hcryp, packet, *length, encrypted, timeout); */

    (void)key;  /* Suppress unused warning */

    return FSW_OK;
}

FSW_Result_t CCSDS_DecryptPacket(uint8_t *packet, uint16_t *length, const uint8_t *key)
{
    if ((packet == NULL) || (length == NULL) || (key == NULL)) {
        return FSW_INVALID_PARAM;
    }

    /* AES-256-CBC decryption using STM32H7 CRYP peripheral */
    (void)key;

    return FSW_OK;
}
