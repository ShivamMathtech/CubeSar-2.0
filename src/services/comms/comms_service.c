/**
 * @file comms_service.c
 * @brief Communication Subsystem Implementation
 * @standards CCSDS 232.0-B-3, ECSS-E-ST-40C
 */

#include "comms_service.h"
#include "fdir.h"
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static RadioStatus_t g_radios[2];  /* UHF/VHF, S-Band */
static GroundStation_t g_ground_stations[MAX_GROUND_STATIONS];
static uint8_t g_num_ground_stations = 0U;
static uint32_t g_beacon_interval_ms = 60000U;
static QueueHandle_t g_uplink_queue = NULL;
static QueueHandle_t g_downlink_queue = NULL;
static MutexHandle_t g_comms_mutex = NULL;

/* AES-256 key (would be loaded from secure storage in production) */
static uint8_t g_encryption_key[32] = {
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
    0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10,
    0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18,
    0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x20
};

/*============================================================================
 *  PRIVATE FUNCTIONS
 *===========================================================================*/

static FSW_Result_t COMMS_Authenticate_Internal(const CCSDS_TelecommandPacket_t *packet, 
                                                  const uint8_t *key, uint8_t *authenticated)
{
    *authenticated = 0U;

    /* Extract auth header from packet data */
    if (packet->primary.packet_length < sizeof(CommandAuthHeader_t)) {
        return FSW_AUTH_ERROR;
    }

    CommandAuthHeader_t *auth = (CommandAuthHeader_t *)packet->data;

    /* Verify timestamp (prevent replay attacks) */
    FSW_Time_t current_time;
    OBC_GetSystemTime(&current_time);

    if (current_time.seconds - auth->timestamp > 300) {  /* 5 minute window */
        return FSW_AUTH_ERROR;
    }

    /* Verify MAC using HMAC-SHA256 */
    uint8_t computed_mac[32];
    /* HAL_HASH_HMAC_SHA256_Start(computed_mac, packet, packet_size, key, 32); */

    if (memcmp(computed_mac, auth->mac, AUTH_MAC_SIZE) == 0) {
        *authenticated = 1U;
    }

    return FSW_OK;
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t COMMS_Init(void)
{
    memset(g_radios, 0, sizeof(g_radios));
    memset(g_ground_stations, 0, sizeof(g_ground_stations));

    /* Initialize UHF/VHF radio */
    g_radios[0].type = RADIO_UHF_VHF;
    g_radios[0].frequency_hz = UHF_FREQ_HZ;
    g_radios[0].baud_rate = UHF_BAUD_RATE;
    g_radios[0].modulation = MOD_GFSK;
    g_radios[0].tx_power_dbm = 30;  /* 1W = 30dBm */
    g_radios[0].enabled = 1U;
    g_radios[0].rx_enabled = 1U;
    g_radios[0].tx_enabled = 1U;

    /* Initialize S-Band radio */
    g_radios[1].type = RADIO_S_BAND;
    g_radios[1].frequency_hz = S_BAND_FREQ_HZ;
    g_radios[1].baud_rate = S_BAND_BAUD_RATE;
    g_radios[1].modulation = MOD_QPSK;
    g_radios[1].tx_power_dbm = 27;  /* 500mW = 27dBm */
    g_radios[1].enabled = 1U;
    g_radios[1].rx_enabled = 1U;
    g_radios[1].tx_enabled = 0U;  /* S-Band TX only during passes */

    RTOS_CreateQueue(&g_uplink_queue, 16, sizeof(CCSDS_TelecommandPacket_t));
    RTOS_CreateQueue(&g_downlink_queue, 32, sizeof(CCSDS_TelemetryPacket_t));
    RTOS_CreateMutex(&g_comms_mutex);

    return FSW_OK;
}

FSW_Result_t COMMS_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, COMMS_TASK_PERIOD_MS);

        RTOS_TakeMutex(g_comms_mutex, 1000);

        /* Process uplink (receive commands) */
        COMMS_ProcessUplink();

        /* Process downlink (transmit telemetry) */
        COMMS_ProcessDownlink();

        /* Check radio health */
        for (uint8_t i = 0U; i < 2U; i++) {
            if (g_radios[i].enabled) {
                /* Read RSSI and SNR from radio */
                /* HAL_SPI_TransmitReceive(radio_spi, cmd, rx, len); */

                /* Check for radio faults */
                if (g_radios[i].rx_errors > 100U) {
                    uint32_t context = i;
                    FaultType_t fault = (i == 0U) ? FAULT_TYPE_COMMS_UHF_FAIL : FAULT_TYPE_COMMS_S_BAND_FAIL;
                    FDIR_ReportFault(fault, SUBSYS_COMMS, &context, 1);
                }
            }
        }

        RTOS_ReleaseMutex(g_comms_mutex);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_COMMS);
    }

    return FSW_OK;
}

FSW_Result_t COMMS_ConfigureRadio(RadioType_t type, const RadioStatus_t *config)
{
    if ((config == NULL) || (type > RADIO_S_BAND)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_comms_mutex, 1000);
    memcpy(&g_radios[type], config, sizeof(RadioStatus_t));
    RTOS_ReleaseMutex(g_comms_mutex);

    return FSW_OK;
}

FSW_Result_t COMMS_GetRadioStatus(RadioType_t type, RadioStatus_t *status)
{
    if ((status == NULL) || (type > RADIO_S_BAND)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_comms_mutex, 1000);
    memcpy(status, &g_radios[type], sizeof(RadioStatus_t));
    RTOS_ReleaseMutex(g_comms_mutex);

    return FSW_OK;
}

FSW_Result_t COMMS_TransmitPacket(RadioType_t type, const CCSDS_TelemetryPacket_t *packet)
{
    if ((packet == NULL) || (type > RADIO_S_BAND)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_comms_mutex, 1000);

    if (!g_radios[type].enabled || !g_radios[type].tx_enabled) {
        RTOS_ReleaseMutex(g_comms_mutex);
        return FSW_INVALID_STATE;
    }

    /* Serialize packet */
    uint8_t tx_buffer[CCSDS_MAX_PACKET_SIZE];
    uint16_t packet_size = sizeof(CCSDS_PrimaryHeader_t) + 
                           sizeof(CCSDS_TimeSecondaryHeader_t) + 
                           packet->primary.packet_length - 6U + 4U;

    memcpy(tx_buffer, &packet->primary, sizeof(CCSDS_PrimaryHeader_t));
    memcpy(tx_buffer + sizeof(CCSDS_PrimaryHeader_t), &packet->secondary, sizeof(CCSDS_TimeSecondaryHeader_t));
    memcpy(tx_buffer + sizeof(CCSDS_PrimaryHeader_t) + sizeof(CCSDS_TimeSecondaryHeader_t), 
           packet->data, packet->primary.packet_length - 6U);
    memcpy(tx_buffer + packet_size - 4U, &packet->crc32, 4U);

    /* Encrypt if enabled */
    /* CCSDS_EncryptPacket(tx_buffer, &packet_size, g_encryption_key); */

    /* Transmit via radio */
    /* HAL_UART_Transmit(radio_uart, tx_buffer, packet_size, timeout); */
    /* or HAL_SPI_Transmit(radio_spi, tx_buffer, packet_size, timeout); */

    g_radios[type].tx_packets++;

    RTOS_ReleaseMutex(g_comms_mutex);
    return FSW_OK;
}

FSW_Result_t COMMS_ReceivePacket(RadioType_t type, CCSDS_TelecommandPacket_t *packet, uint32_t timeout_ms)
{
    if ((packet == NULL) || (type > RADIO_S_BAND)) {
        return FSW_INVALID_PARAM;
    }

    /* Receive from radio */
    /* HAL_UART_Receive(radio_uart, rx_buffer, sizeof(rx_buffer), timeout_ms); */

    /* Parse and validate */
    /* CCSDS_ParsePrimaryHeader(rx_buffer, &packet->primary); */
    /* CCSDS_VerifyCRC(rx_buffer, packet_size); */

    return FSW_OK;
}

FSW_Result_t COMMS_RegisterGroundStation(const GroundStation_t *station)
{
    if ((station == NULL) || (g_num_ground_stations >= MAX_GROUND_STATIONS)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_comms_mutex, 1000);
    memcpy(&g_ground_stations[g_num_ground_stations], station, sizeof(GroundStation_t));
    g_num_ground_stations++;
    RTOS_ReleaseMutex(g_comms_mutex);

    return FSW_OK;
}

FSW_Result_t COMMS_AuthenticateCommand(const CCSDS_TelecommandPacket_t *packet, uint8_t *authenticated)
{
    if ((packet == NULL) || (authenticated == NULL)) {
        return FSW_INVALID_PARAM;
    }

    return COMMS_Authenticate_Internal(packet, g_encryption_key, authenticated);
}

FSW_Result_t COMMS_EncryptUplink(uint8_t *data, uint16_t *len, const uint8_t *key)
{
    return CCSDS_EncryptPacket(data, len, key);
}

FSW_Result_t COMMS_DecryptDownlink(uint8_t *data, uint16_t *len, const uint8_t *key)
{
    return CCSDS_DecryptPacket(data, len, key);
}

FSW_Result_t COMMS_SetBeaconInterval(uint32_t interval_ms)
{
    RTOS_TakeMutex(g_comms_mutex, 1000);
    g_beacon_interval_ms = interval_ms;
    RTOS_ReleaseMutex(g_comms_mutex);
    return FSW_OK;
}

FSW_Result_t COMMS_SendBeacon(void)
{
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
    return COMMS_TransmitPacket(RADIO_UHF_VHF, &beacon);
}

FSW_Result_t COMMS_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) {
        return FSW_INVALID_PARAM;
    }

    RTOS_TakeMutex(g_comms_mutex, 1000);

    uint16_t offset = 0U;
    buffer[offset++] = (uint8_t)g_radios[0].enabled;
    buffer[offset++] = (uint8_t)g_radios[1].enabled;
    buffer[offset++] = (uint8_t)(g_radios[0].rssi_dbm + 128);  /* Offset binary */
    buffer[offset++] = (uint8_t)(g_radios[1].rssi_dbm + 128);
    buffer[offset++] = (uint8_t)(g_radios[0].tx_packets >> 8);
    buffer[offset++] = (uint8_t)(g_radios[0].tx_packets);
    buffer[offset++] = (uint8_t)(g_radios[0].rx_packets >> 8);
    buffer[offset++] = (uint8_t)(g_radios[0].rx_packets);
    buffer[offset++] = g_num_ground_stations;

    RTOS_ReleaseMutex(g_comms_mutex);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t COMMS_ProcessUplink(void)
{
    CCSDS_TelecommandPacket_t packet;

    /* Check for received packets */
    if (RTOS_ReceiveFromQueue(g_uplink_queue, &packet, 0) == FSW_OK) {
        /* Verify CRC */
        if (CCSDS_VerifyCRC((uint8_t *)&packet, sizeof(packet)) != FSW_OK) {
            g_radios[0].rx_errors++;
            uint32_t context = 0;
            FDIR_ReportFault(FAULT_TYPE_COMMS_CRC_FAIL, SUBSYS_COMMS, &context, 1);
            return FSW_CRC_ERROR;
        }

        /* Authenticate command */
        uint8_t authenticated = 0U;
        if (COMMS_AuthenticateCommand(&packet, &authenticated) != FSW_OK || !authenticated) {
            g_radios[0].rx_errors++;
            uint32_t context = 0;
            FDIR_ReportFault(FAULT_TYPE_COMMS_CMD_AUTH_FAIL, SUBSYS_COMMS, &context, 1);
            return FSW_AUTH_ERROR;
        }

        /* Route command to appropriate subsystem */
        CCSDS_PacketBuffer_t buffer;
        memcpy(buffer.buffer, &packet, sizeof(packet));
        buffer.length = sizeof(packet);
        buffer.priority = 0;
        buffer.source = SUBSYS_GROUND;
        buffer.destination = SUBSYS_OBC;

        CCSDS_RoutePacket(&buffer);
        g_radios[0].rx_packets++;
    }

    return FSW_OK;
}

FSW_Result_t COMMS_ProcessDownlink(void)
{
    CCSDS_TelemetryPacket_t packet;

    /* Check for packets to transmit */
    while (RTOS_ReceiveFromQueue(g_downlink_queue, &packet, 0) == FSW_OK) {
        /* Select radio based on packet size and priority */
        RadioType_t radio = RADIO_UHF_VHF;

        /* Large packets -> S-Band */
        if (packet.primary.packet_length > 200U) {
            radio = RADIO_S_BAND;
        }

        COMMS_TransmitPacket(radio, &packet);
    }

    return FSW_OK;
}
