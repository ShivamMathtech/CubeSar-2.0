/**
 * @file comms_service.h
 * @brief Communication Subsystem Service (UHF/VHF + S-Band)
 * @standards CCSDS 232.0-B-3, ECSS-E-ST-40C, MISRA C:2012
 */

#ifndef COMMS_SERVICE_H
#define COMMS_SERVICE_H

#include "system_types.h"
#include "ccsds.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  COMMS CONSTANTS
 *===========================================================================*/
#define COMMS_TASK_STACK_SIZE       4096
#define COMMS_TASK_PRIORITY         TASK_PRIORITY_HIGH
#define COMMS_TASK_PERIOD_MS        50

#define UHF_FREQ_HZ                 437500000U      /* 437.5 MHz */
#define VHF_FREQ_HZ                 145900000U      /* 145.9 MHz */
#define S_BAND_FREQ_HZ              2270000000U     /* 2.27 GHz */

#define UHF_BAUD_RATE               9600
#define S_BAND_BAUD_RATE           1152000

#define MAX_UPLINK_BUFFER_SIZE      4096
#define MAX_DOWNLINK_BUFFER_SIZE    65536
#define MAX_GROUND_STATIONS         16

/*============================================================================
 *  RADIO CONFIGURATION
 *===========================================================================*/
typedef enum {
    RADIO_UHF_VHF   = 0x00,
    RADIO_S_BAND    = 0x01
} RadioType_t;

typedef enum {
    MOD_GMSK      = 0x00,
    MOD_GFSK      = 0x01,
    MOD_BPSK      = 0x02,
    MOD_QPSK      = 0x03,
    MOD_8PSK      = 0x04
} ModulationType_t;

typedef struct {
    RadioType_t type;
    uint32_t frequency_hz;
    uint32_t baud_rate;
    ModulationType_t modulation;
    int8_t tx_power_dbm;
    uint8_t enabled;
    uint8_t rx_enabled;
    uint8_t tx_enabled;
    uint32_t rx_packets;
    uint32_t tx_packets;
    uint32_t rx_errors;
    uint32_t tx_errors;
    float rssi_dbm;
    float snr_db;
} RadioStatus_t;

/*============================================================================
 *  GROUND STATION INTERFACE
 *===========================================================================*/
typedef struct {
    uint8_t station_id;
    char name[32];
    float latitude;
    float longitude;
    float altitude_m;
    uint32_t last_contact;
    uint32_t pass_count;
    uint8_t authorized;
    uint8_t public_key[32];     /* For command authentication */
} GroundStation_t;

/*============================================================================
 *  COMMAND AUTHENTICATION
 *===========================================================================*/
#define AUTH_KEY_SIZE           32
#define AUTH_NONCE_SIZE         16
#define AUTH_MAC_SIZE           32

typedef struct __attribute__((packed)) {
    uint8_t station_id;
    uint8_t nonce[AUTH_NONCE_SIZE];
    uint32_t timestamp;
    uint8_t mac[AUTH_MAC_SIZE];
} CommandAuthHeader_t;

/*============================================================================
 *  COMMS API
 *===========================================================================*/

FSW_Result_t COMMS_Init(void);
FSW_Result_t COMMS_Task(void *param);
FSW_Result_t COMMS_ConfigureRadio(RadioType_t type, const RadioStatus_t *config);
FSW_Result_t COMMS_GetRadioStatus(RadioType_t type, RadioStatus_t *status);
FSW_Result_t COMMS_TransmitPacket(RadioType_t type, const CCSDS_TelemetryPacket_t *packet);
FSW_Result_t COMMS_ReceivePacket(RadioType_t type, CCSDS_TelecommandPacket_t *packet, uint32_t timeout_ms);
FSW_Result_t COMMS_RegisterGroundStation(const GroundStation_t *station);
FSW_Result_t COMMS_AuthenticateCommand(const CCSDS_TelecommandPacket_t *packet, uint8_t *authenticated);
FSW_Result_t COMMS_EncryptUplink(uint8_t *data, uint16_t *len, const uint8_t *key);
FSW_Result_t COMMS_DecryptDownlink(uint8_t *data, uint16_t *len, const uint8_t *key);
FSW_Result_t COMMS_SetBeaconInterval(uint32_t interval_ms);
FSW_Result_t COMMS_SendBeacon(void);
FSW_Result_t COMMS_GetTelemetry(uint8_t *buffer, uint16_t *len);
FSW_Result_t COMMS_ProcessUplink(void);
FSW_Result_t COMMS_ProcessDownlink(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMS_SERVICE_H */
