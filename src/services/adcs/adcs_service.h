/**
 * @file adcs_service.h
 * @brief Attitude Determination and Control System Service
 * @standards ECSS-E-ST-40C, MISRA C:2012
 * 
 * Implements sensor fusion, EKF, detumbling, and 3-axis attitude control.
 */

#ifndef ADCS_SERVICE_H
#define ADCS_SERVICE_H

#include "system_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 *  ADCS CONSTANTS
 *===========================================================================*/
#define ADCS_TASK_STACK_SIZE    4096
#define ADCS_TASK_PRIORITY      TASK_PRIORITY_HIGH
#define ADCS_TASK_PERIOD_MS     100

#define NUM_GYRO_AXES           3
#define NUM_MAG_AXES            3
#define NUM_SUN_SENSORS         6
#define NUM_REACTION_WHEELS     3
#define NUM_MAGNETORQUERS       3

#define DEG_TO_RAD              0.01745329252f
#define RAD_TO_DEG              57.2957795131f
#define EARTH_MAG_FIELD_NT      50000.0f    /* Approximate Earth field in nT */

/*============================================================================
 *  SENSOR DATA STRUCTURES
 *===========================================================================*/
typedef struct {
    float x;                    /* rad/s */
    float y;
    float z;
    float temperature;          /* Celsius */
    uint8_t valid;
    uint32_t timestamp;
    float noise_std;            /* rad/s */
} GyroData_t;

typedef struct {
    float x;                    /* nT */
    float y;
    float z;
    float temperature;
    uint8_t valid;
    uint32_t timestamp;
    float noise_std;            /* nT */
} MagData_t;

typedef struct {
    float alpha;                /* Sun angle in sensor frame (rad) */
    float beta;
    float intensity;            /* Relative intensity 0.0-1.0 */
    uint8_t sun_detected;
    uint8_t valid;
    uint32_t timestamp;
} SunSensorData_t;

/*============================================================================
 *  ACTUATOR DATA
 *===========================================================================*/
typedef struct {
    float rpm;                  /* Current RPM */
    float target_rpm;
    float torque_nm;            /* Applied torque */
    float momentum_nms;         /* Angular momentum */
    uint8_t enabled;
    uint8_t fault;
    uint16_t current_ma;
} ReactionWheel_t;

typedef struct {
    float dipole_moment;        /* Am^2 */
    float current_a;          /* Applied current */
    uint8_t enabled;
    uint8_t fault;
    uint32_t pwm_duty;          /* 0-1000 (0.1% resolution) */
} Magnetorquer_t;

/*============================================================================
 *  ATTITUDE REPRESENTATIONS
 *===========================================================================*/
typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quaternion_t;

typedef struct {
    float roll;                 /* rad */
    float pitch;
    float yaw;
} EulerAngles_t;

typedef struct {
    float wx;                   /* rad/s */
    float wy;
    float wz;
} AngularVelocity_t;

typedef struct {
    float Ixx;                  /* kg*m^2 */
    float Iyy;
    float Izz;
    float Ixy;
    float Ixz;
    float Iyz;
} InertiaMatrix_t;

/*============================================================================
 *  EKF STATE VECTOR
 *===========================================================================*/
#define EKF_STATE_DIM           7       /* 4 quaternion + 3 gyro bias */
#define EKF_MEAS_DIM            6       /* 3 mag + 3 sun (or 3 gyro) */

typedef struct {
    float state[EKF_STATE_DIM];         /* [q0, q1, q2, q3, bx, by, bz] */
    float covariance[EKF_STATE_DIM * EKF_STATE_DIM];
    float process_noise[EKF_STATE_DIM * EKF_STATE_DIM];
    float measurement_noise[EKF_MEAS_DIM * EKF_MEAS_DIM];
    InertiaMatrix_t inertia;
    uint8_t initialized;
    uint32_t update_count;
} EKF_State_t;

/*============================================================================
 *  ORBIT PROPAGATION
 *===========================================================================*/
typedef struct {
    float position_eci[3];      /* km */
    float velocity_eci[3];      /* km/s */
    float latitude;             /* rad */
    float longitude;            /* rad */
    float altitude;             /* km */
    float local_sideral_time;   /* rad */
    uint32_t epoch_seconds;
    uint8_t valid;
} OrbitState_t;

/*============================================================================
 *  ADCS MODES
 *===========================================================================*/
typedef enum {
    ADCS_MODE_IDLE              = 0x00,
    ADCS_MODE_DETUMBLE_BDOT   = 0x01,
    ADCS_MODE_SUN_POINTING    = 0x02,
    ADCS_MODE_NADIR_POINTING  = 0x03,
    ADCS_MODE_TARGET_TRACKING = 0x04,
    ADCS_MODE_SPIN_STABILIZED = 0x05,
    ADCS_MODE_SAFE_HOLD       = 0x06
} ADCS_Mode_t;

/*============================================================================
 *  ADCS API
 *===========================================================================*/

FSW_Result_t ADCS_Init(void);
FSW_Result_t ADCS_Task(void *param);
FSW_Result_t ADCS_SetMode(ADCS_Mode_t mode);
FSW_Result_t ADCS_GetMode(ADCS_Mode_t *mode);
FSW_Result_t ADCS_UpdateGyro(const GyroData_t *data);
FSW_Result_t ADCS_UpdateMagnetometer(const MagData_t *data);
FSW_Result_t ADCS_UpdateSunSensor(uint8_t sensor_id, const SunSensorData_t *data);
FSW_Result_t ADCS_RunEKF(void);
FSW_Result_t ADCS_GetAttitudeQuaternion(Quaternion_t *q);
FSW_Result_t ADCS_GetAttitudeEuler(EulerAngles_t *euler);
FSW_Result_t ADCS_GetAngularVelocity(AngularVelocity_t *omega);
FSW_Result_t ADCS_ControlDetumble(void);
FSW_Result_t ADCS_ControlReactionWheels(const Quaternion_t *target_attitude);
FSW_Result_t ADCS_ControlMagnetorquers(const float *dipole_target);
FSW_Result_t ADCS_PropagateOrbit(OrbitState_t *orbit, uint32_t delta_t);
FSW_Result_t ADCS_GetTelemetry(uint8_t *buffer, uint16_t *len);
FSW_Result_t ADCS_CalibrateSensors(void);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_SERVICE_H */
