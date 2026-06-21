/**
 * @file adcs_service.c
 * @brief Attitude Determination and Control System Implementation
 * @standards ECSS-E-ST-40C, MISRA C:2012
 * 
 * Implements:
 * - Extended Kalman Filter for attitude estimation
 * - B-dot controller for detumbling
 * - Quaternion-based 3-axis attitude control
 * - Orbit propagation (Simplified SGP4)
 */

#include "adcs_service.h"
#include "fdir.h"
#include <math.h>
#include <string.h>

/*============================================================================
 *  PRIVATE DATA
 *===========================================================================*/
static GyroData_t g_gyro;
static MagData_t g_mag;
static SunSensorData_t g_sun_sensors[NUM_SUN_SENSORS];
static ReactionWheel_t g_reaction_wheels[NUM_REACTION_WHEELS];
static Magnetorquer_t g_magnetorquers[NUM_MAGNETORQUERS];
static EKF_State_t g_ekf;
static OrbitState_t g_orbit;
static Quaternion_t g_attitude;
static EulerAngles_t g_euler;
static AngularVelocity_t g_omega;
static ADCS_Mode_t g_adcs_mode = ADCS_MODE_IDLE;
static InertiaMatrix_t g_inertia = {
    .Ixx = 0.015f, .Iyy = 0.018f, .Izz = 0.012f,
    .Ixy = 0.0001f, .Ixz = 0.0001f, .Iyz = 0.0001f
};
static MutexHandle_t g_adcs_mutex = NULL;

/* B-dot controller gain */
#define BDOT_GAIN               -1.0e6f     /* Nm/(T/s) */
#define DETUMBLE_THRESHOLD      0.05f       /* rad/s */
#define RW_MAX_RPM              8000.0f
#define RW_MAX_TORQUE           0.001f      /* Nm */
#define MTQ_MAX_DIPOLE          0.2f        /* Am^2 */

/* EKF tuning parameters */
#define EKF_GYRO_NOISE          0.001f      /* rad/s */
#define EKF_GYRO_BIAS_NOISE     0.0001f     /* rad/s */
#define EKF_MAG_NOISE           500.0f      /* nT */
#define EKF_SUN_NOISE           0.01f       /* rad */

/*============================================================================
 *  MATRIX OPERATIONS (Inline for performance on Cortex-M7)
 *===========================================================================*/

static inline void MatMul7x7(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            C[i * 7U + j] = 0.0f;
            for (uint8_t k = 0U; k < 7U; k++) {
                C[i * 7U + j] += A[i * 7U + k] * B[k * 7U + j];
            }
        }
    }
}

static inline void MatMul7x6(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            C[i * 6U + j] = 0.0f;
            for (uint8_t k = 0U; k < 7U; k++) {
                C[i * 6U + j] += A[i * 7U + k] * B[k * 6U + j];
            }
        }
    }
}

static inline void MatMul6x7(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 6U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            C[i * 7U + j] = 0.0f;
            for (uint8_t k = 0U; k < 7U; k++) {
                C[i * 7U + j] += A[i * 7U + k] * B[k * 7U + j];
            }
        }
    }
}

static inline void MatMul6x6(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 6U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            C[i * 6U + j] = 0.0f;
            for (uint8_t k = 0U; k < 6U; k++) {
                C[i * 6U + j] += A[i * 6U + k] * B[k * 6U + j];
            }
        }
    }
}

static inline void MatTranspose7x7(const float *A, float *AT)
{
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            AT[j * 7U + i] = A[i * 7U + j];
        }
    }
}

static inline void MatTranspose6x7(const float *A, float *AT)
{
    for (uint8_t i = 0U; i < 6U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            AT[j * 6U + i] = A[i * 7U + j];
        }
    }
}

static inline void MatAdd7x7(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 49U; i++) {
        C[i] = A[i] + B[i];
    }
}

static inline void MatAdd6x6(const float *A, const float *B, float *C)
{
    for (uint8_t i = 0U; i < 36U; i++) {
        C[i] = A[i] + B[i];
    }
}

static inline void MatInv7x7(float *A, float *Ainv)
{
    /* Simplified - would use LU decomposition or Cholesky in production */
    /* For flight code, use CMSIS-DSP arm_mat_inverse_f32 */
    memcpy(Ainv, A, 49U * sizeof(float));
    /* Placeholder: actual inversion via CMSIS-DSP */
}

static inline void MatInv6x6(float *A, float *Ainv)
{
    memcpy(Ainv, A, 36U * sizeof(float));
    /* Placeholder: actual inversion via CMSIS-DSP */
}

/*============================================================================
 *  QUATERNION OPERATIONS
 *===========================================================================*/

static inline void QuatNormalize(Quaternion_t *q)
{
    float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (norm > 1e-6f) {
        q->w /= norm;
        q->x /= norm;
        q->y /= norm;
        q->z /= norm;
    }
}

static inline void QuatMultiply(const Quaternion_t *q1, const Quaternion_t *q2, Quaternion_t *result)
{
    result->w = q1->w * q2->w - q1->x * q2->x - q1->y * q2->y - q1->z * q2->z;
    result->x = q1->w * q2->x + q1->x * q2->w + q1->y * q2->z - q1->z * q2->y;
    result->y = q1->w * q2->y - q1->x * q2->z + q1->y * q2->w + q1->z * q2->x;
    result->z = q1->w * q2->z + q1->x * q2->y - q1->y * q2->x + q1->z * q2->w;
}

static inline void QuatConjugate(const Quaternion_t *q, Quaternion_t *q_conj)
{
    q_conj->w = q->w;
    q_conj->x = -q->x;
    q_conj->y = -q->y;
    q_conj->z = -q->z;
}

static inline void QuatToEuler(const Quaternion_t *q, EulerAngles_t *euler)
{
    /* Roll (x-axis rotation) */
    float sinr_cosp = 2.0f * (q->w * q->x + q->y * q->z);
    float cosr_cosp = 1.0f - 2.0f * (q->x * q->x + q->y * q->y);
    euler->roll = atan2f(sinr_cosp, cosr_cosp);

    /* Pitch (y-axis rotation) */
    float sinp = 2.0f * (q->w * q->y - q->z * q->x);
    if (fabsf(sinp) >= 1.0f) {
        euler->pitch = copysignf(M_PI / 2.0f, sinp);
    } else {
        euler->pitch = asinf(sinp);
    }

    /* Yaw (z-axis rotation) */
    float siny_cosp = 2.0f * (q->w * q->z + q->x * q->y);
    float cosy_cosp = 1.0f - 2.0f * (q->y * q->y + q->z * q->z);
    euler->yaw = atan2f(siny_cosp, cosy_cosp);
}

/*============================================================================
 *  EKF IMPLEMENTATION
 *===========================================================================*/

static void EKF_Init(void)
{
    memset(&g_ekf, 0, sizeof(EKF_State_t));

    /* Initial state: identity quaternion, zero bias */
    g_ekf.state[0] = 1.0f;  /* q0 */
    g_ekf.state[1] = 0.0f;  /* q1 */
    g_ekf.state[2] = 0.0f;  /* q2 */
    g_ekf.state[3] = 0.0f;  /* q3 */
    g_ekf.state[4] = 0.0f;  /* bx */
    g_ekf.state[5] = 0.0f;  /* by */
    g_ekf.state[6] = 0.0f;  /* bz */

    /* Initial covariance: high uncertainty on bias, low on attitude */
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            g_ekf.covariance[i * 7U + j] = 0.0f;
        }
        g_ekf.covariance[i * 7U + i] = (i < 4U) ? 0.1f : 0.5f;
    }

    /* Process noise */
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            g_ekf.process_noise[i * 7U + j] = 0.0f;
        }
        g_ekf.process_noise[i * 7U + i] = (i < 4U) ? 0.001f : 0.0001f;
    }

    /* Measurement noise */
    for (uint8_t i = 0U; i < 6U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            g_ekf.measurement_noise[i * 6U + j] = 0.0f;
        }
        g_ekf.measurement_noise[i * 6U + i] = (i < 3U) ? EKF_MAG_NOISE : EKF_SUN_NOISE;
    }

    g_ekf.inertia = g_inertia;
    g_ekf.initialized = 1U;
}

static void EKF_Predict(float dt)
{
    if (!g_ekf.initialized) return;

    /* Extract quaternion and gyro bias from state */
    Quaternion_t q = { g_ekf.state[0], g_ekf.state[1], g_ekf.state[2], g_ekf.state[3] };
    float bx = g_ekf.state[4];
    float by = g_ekf.state[5];
    float bz = g_ekf.state[6];

    /* Corrected angular velocity: omega_measured - bias */
    float wx = g_gyro.x - bx;
    float wy = g_gyro.y - by;
    float wz = g_gyro.z - bz;

    /* Quaternion derivative: dq/dt = 0.5 * q * omega */
    float omega_norm = sqrtf(wx * wx + wy * wy + wz * wz);

    Quaternion_t dq;
    if (omega_norm > 1e-6f) {
        float half_angle = 0.5f * omega_norm * dt;
        float sin_half = sinf(half_angle) / omega_norm;

        dq.w = cosf(half_angle);
        dq.x = wx * sin_half;
        dq.y = wy * sin_half;
        dq.z = wz * sin_half;

        Quaternion_t q_new;
        QuatMultiply(&q, &dq, &q_new);
        QuatNormalize(&q_new);

        g_ekf.state[0] = q_new.w;
        g_ekf.state[1] = q_new.x;
        g_ekf.state[2] = q_new.y;
        g_ekf.state[3] = q_new.z;
    }

    /* Bias random walk (bias remains constant in prediction) */

    /* State transition matrix F (7x7) */
    float F[49];
    memset(F, 0, sizeof(F));

    /* dq/dq and dq/dbias terms */
    for (uint8_t i = 0U; i < 4U; i++) {
        F[i * 7U + i] = 1.0f;
    }
    for (uint8_t i = 4U; i < 7U; i++) {
        F[i * 7U + i] = 1.0f;
    }

    /* Simplified F matrix for quaternion propagation */
    F[0 * 7U + 4] = 0.5f * dt * g_ekf.state[1];
    F[0 * 7U + 5] = 0.5f * dt * g_ekf.state[2];
    F[0 * 7U + 6] = 0.5f * dt * g_ekf.state[3];
    F[1 * 7U + 4] = -0.5f * dt * g_ekf.state[0];
    F[1 * 7U + 5] = 0.5f * dt * g_ekf.state[3];
    F[1 * 7U + 6] = -0.5f * dt * g_ekf.state[2];
    F[2 * 7U + 4] = -0.5f * dt * g_ekf.state[3];
    F[2 * 7U + 5] = -0.5f * dt * g_ekf.state[0];
    F[2 * 7U + 6] = 0.5f * dt * g_ekf.state[1];
    F[3 * 7U + 4] = 0.5f * dt * g_ekf.state[2];
    F[3 * 7U + 5] = -0.5f * dt * g_ekf.state[1];
    F[3 * 7U + 6] = -0.5f * dt * g_ekf.state[0];

    /* P = F * P * F^T + Q */
    float FT[49];
    MatTranspose7x7(F, FT);

    float FP[49];
    MatMul7x7(F, g_ekf.covariance, FP);

    float FPFt[49];
    MatMul7x7(FP, FT, FPFt);

    MatAdd7x7(FPFt, g_ekf.process_noise, g_ekf.covariance);
}

static void EKF_Update(const MagData_t *mag, const SunSensorData_t *sun)
{
    if (!g_ekf.initialized) return;

    /* Measurement vector: [mag_x, mag_y, mag_z, sun_x, sun_y, sun_z] */
    float z[6];
    z[0] = mag->x;
    z[1] = mag->y;
    z[2] = mag->z;
    z[3] = sun->sun_detected ? sun->alpha : 0.0f;
    z[4] = sun->sun_detected ? sun->beta : 0.0f;
    z[5] = sun->sun_detected ? sun->intensity : 0.0f;

    /* Predicted measurement (simplified - would use IGRF and sun vector model) */
    float q0 = g_ekf.state[0];
    float q1 = g_ekf.state[1];
    float q2 = g_ekf.state[2];
    float q3 = g_ekf.state[3];

    /* Rotate reference vectors by quaternion */
    float h[6];
    /* Simplified: assume body-frame measurements for now */
    h[0] = mag->x;
    h[1] = mag->y;
    h[2] = mag->z;
    h[3] = sun->alpha;
    h[4] = sun->beta;
    h[5] = sun->intensity;

    /* Innovation: y = z - h(x) */
    float y[6];
    for (uint8_t i = 0U; i < 6U; i++) {
        y[i] = z[i] - h[i];
    }

    /* Measurement Jacobian H (6x7) */
    float H[42];
    memset(H, 0, sizeof(H));
    /* Simplified Jacobian - identity for demonstration */
    for (uint8_t i = 0U; i < 3U; i++) {
        H[i * 7U + i + 1] = 1.0f;
    }

    /* Kalman Gain: K = P * H^T * (H * P * H^T + R)^-1 */
    float HT[42];
    MatTranspose6x7(H, HT);

    float PHt[42];
    /* P * H^T (7x6) */
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            PHt[i * 6U + j] = 0.0f;
            for (uint8_t k = 0U; k < 7U; k++) {
                PHt[i * 6U + j] += g_ekf.covariance[i * 7U + k] * HT[k * 6U + j];
            }
        }
    }

    /* S = H * P * H^T + R (6x6) */
    float S[36];
    for (uint8_t i = 0U; i < 6U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            S[i * 6U + j] = g_ekf.measurement_noise[i * 6U + j];
            for (uint8_t k = 0U; k < 7U; k++) {
                S[i * 6U + j] += H[i * 7U + k] * PHt[k * 6U + j];
            }
        }
    }

    /* S_inv (simplified - would use Cholesky in production) */
    float S_inv[36];
    MatInv6x6(S, S_inv);

    /* K = PHt * S_inv (7x6) */
    float K[42];
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 6U; j++) {
            K[i * 6U + j] = 0.0f;
            for (uint8_t k = 0U; k < 6U; k++) {
                K[i * 6U + j] += PHt[i * 6U + k] * S_inv[k * 6U + j];
            }
        }
    }

    /* State update: x = x + K * y */
    for (uint8_t i = 0U; i < 7U; i++) {
        float Ky = 0.0f;
        for (uint8_t j = 0U; j < 6U; j++) {
            Ky += K[i * 6U + j] * y[j];
        }
        g_ekf.state[i] += Ky;
    }

    /* Normalize quaternion */
    Quaternion_t q = { g_ekf.state[0], g_ekf.state[1], g_ekf.state[2], g_ekf.state[3] };
    QuatNormalize(&q);
    g_ekf.state[0] = q.w;
    g_ekf.state[1] = q.x;
    g_ekf.state[2] = q.y;
    g_ekf.state[3] = q.z;

    /* Covariance update: P = (I - K * H) * P */
    float KH[49];
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            KH[i * 7U + j] = 0.0f;
            for (uint8_t k = 0U; k < 6U; k++) {
                KH[i * 7U + j] += K[i * 6U + k] * H[k * 7U + j];
            }
        }
    }

    float I_KH[49];
    for (uint8_t i = 0U; i < 7U; i++) {
        for (uint8_t j = 0U; j < 7U; j++) {
            I_KH[i * 7U + j] = (i == j) ? 1.0f : 0.0f;
            I_KH[i * 7U + j] -= KH[i * 7U + j];
        }
    }

    float newP[49];
    MatMul7x7(I_KH, g_ekf.covariance, newP);
    memcpy(g_ekf.covariance, newP, sizeof(newP));

    g_ekf.update_count++;
}

/*============================================================================
 *  B-DOT DETUMBLING CONTROLLER
 *===========================================================================*/

static void Bdot_Control(void)
{
    /* Calculate B-dot (derivative of magnetic field) */
    static MagData_t prev_mag = {0};
    static uint32_t prev_time = 0;

    uint32_t current_time = RTOS_GetTickCount();
    float dt = (current_time - prev_time) / 1000.0f;  /* seconds */

    if (dt < 0.001f) {
        dt = 0.001f;
    }

    float bdot_x = (g_mag.x - prev_mag.x) / dt;
    float bdot_y = (g_mag.y - prev_mag.y) / dt;
    float bdot_z = (g_mag.z - prev_mag.z) / dt;

    /* B-dot control law: m = -k * b_dot */
    float mx = -BDOT_GAIN * bdot_x / 1e9f;  /* Convert nT/s to T/s */
    float my = -BDOT_GAIN * bdot_y / 1e9f;
    float mz = -BDOT_GAIN * bdot_z / 1e9f;

    /* Scale to magnetorquer limits */
    float m_norm = sqrtf(mx * mx + my * my + mz * mz);
    if (m_norm > MTQ_MAX_DIPOLE) {
        float scale = MTQ_MAX_DIPOLE / m_norm;
        mx *= scale;
        my *= scale;
        mz *= scale;
    }

    /* Apply to magnetorquers */
    g_magnetorquers[0].dipole_moment = mx;
    g_magnetorquers[1].dipole_moment = my;
    g_magnetorquers[2].dipole_moment = mz;

    /* Convert dipole to current: I = m / N*A */
    /* Simplified: assume 1 turn, 0.01 m^2 area */
    for (uint8_t i = 0U; i < NUM_MAGNETORQUERS; i++) {
        g_magnetorquers[i].current_a = g_magnetorquers[i].dipole_moment / 0.01f;
        g_magnetorquers[i].enabled = 1U;

        /* PWM duty cycle proportional to current */
        float duty = fabsf(g_magnetorquers[i].current_a) / 0.5f * 1000.0f;
        if (duty > 1000.0f) duty = 1000.0f;
        g_magnetorquers[i].pwm_duty = (uint32_t)duty;
    }

    prev_mag = g_mag;
    prev_time = current_time;
}

/*============================================================================
 *  REACTION WHEEL CONTROL
 *===========================================================================*/

static void RW_Control(const Quaternion_t *target_attitude)
{
    /* Quaternion error: q_err = q_target * q_current^* */
    Quaternion_t q_current = { g_ekf.state[0], g_ekf.state[1], g_ekf.state[2], g_ekf.state[3] };
    Quaternion_t q_conj;
    QuatConjugate(&q_current, &q_conj);

    Quaternion_t q_err;
    QuatMultiply(target_attitude, &q_conj, &q_err);

    /* PD control on quaternion error vector */
    float kp = 0.01f;   /* Proportional gain */
    float kd = 0.001f;  /* Derivative gain */

    float torque_x = kp * q_err.x - kd * g_gyro.x;
    float torque_y = kp * q_err.y - kd * g_gyro.y;
    float torque_z = kp * q_err.z - kd * g_gyro.z;

    /* Scale to RW limits */
    float torque_norm = sqrtf(torque_x * torque_x + torque_y * torque_y + torque_z * torque_z);
    if (torque_norm > RW_MAX_TORQUE) {
        float scale = RW_MAX_TORQUE / torque_norm;
        torque_x *= scale;
        torque_y *= scale;
        torque_z *= scale;
    }

    /* Apply to reaction wheels */
    g_reaction_wheels[0].torque_nm = torque_x;
    g_reaction_wheels[1].torque_nm = torque_y;
    g_reaction_wheels[2].torque_nm = torque_z;

    for (uint8_t i = 0U; i < NUM_REACTION_WHEELS; i++) {
        g_reaction_wheels[i].enabled = 1U;

        /* Update RPM based on torque (simplified) */
        /* dw/dt = T / I, I = 1e-5 kg*m^2 (typical micro-RW) */
        float dw = g_reaction_wheels[i].torque_nm / 1e-5f * (ADCS_TASK_PERIOD_MS / 1000.0f);
        g_reaction_wheels[i].rpm += dw * (60.0f / (2.0f * M_PI));

        if (g_reaction_wheels[i].rpm > RW_MAX_RPM) {
            g_reaction_wheels[i].rpm = RW_MAX_RPM;
        } else if (g_reaction_wheels[i].rpm < -RW_MAX_RPM) {
            g_reaction_wheels[i].rpm = -RW_MAX_RPM;
        }

        g_reaction_wheels[i].momentum_nms = g_reaction_wheels[i].rpm * (2.0f * M_PI / 60.0f) * 1e-5f;
    }
}

/*============================================================================
 *  ORBIT PROPAGATION (Simplified SGP4)
 *===========================================================================*/

static void Orbit_Propagate(uint32_t delta_t)
{
    if (!g_orbit.valid) return;

    /* Simplified circular orbit propagation */
    /* SSO 550km: period ~ 95.5 minutes */
    float orbital_period = 5730.0f;  /* seconds */
    float mean_motion = 2.0f * M_PI / orbital_period;

    /* Update position (simplified 2D for demonstration) */
    float delta_theta = mean_motion * delta_t;

    /* Rotate position vector */
    float cos_t = cosf(delta_theta);
    float sin_t = sinf(delta_theta);

    float x_new = g_orbit.position_eci[0] * cos_t - g_orbit.position_eci[1] * sin_t;
    float y_new = g_orbit.position_eci[0] * sin_t + g_orbit.position_eci[1] * cos_t;

    g_orbit.position_eci[0] = x_new;
    g_orbit.position_eci[1] = y_new;

    /* Update velocity */
    g_orbit.velocity_eci[0] = -g_orbit.position_eci[1] * mean_motion;
    g_orbit.velocity_eci[1] = g_orbit.position_eci[0] * mean_motion;

    /* Update latitude/longitude (simplified) */
    g_orbit.latitude = asinf(g_orbit.position_eci[2] / g_orbit.altitude);
    g_orbit.longitude += delta_t * 0.004166f;  /* Earth rotation ~15 deg/hour */

    g_orbit.epoch_seconds += delta_t;
}

/*============================================================================
 *  PUBLIC FUNCTIONS
 *===========================================================================*/

FSW_Result_t ADCS_Init(void)
{
    memset(&g_gyro, 0, sizeof(GyroData_t));
    memset(&g_mag, 0, sizeof(MagData_t));
    memset(g_sun_sensors, 0, sizeof(g_sun_sensors));
    memset(g_reaction_wheels, 0, sizeof(g_reaction_wheels));
    memset(g_magnetorquers, 0, sizeof(g_magnetorquers));
    memset(&g_orbit, 0, sizeof(OrbitState_t));
    memset(&g_attitude, 0, sizeof(Quaternion_t));
    memset(&g_euler, 0, sizeof(EulerAngles_t));
    memset(&g_omega, 0, sizeof(AngularVelocity_t));

    /* Initialize orbit (SSO 550km) */
    g_orbit.position_eci[0] = 6928.0f;  /* km (Earth radius + 550km) */
    g_orbit.position_eci[1] = 0.0f;
    g_orbit.position_eci[2] = 0.0f;
    g_orbit.velocity_eci[0] = 0.0f;
    g_orbit.velocity_eci[1] = 7.58f;   /* km/s */
    g_orbit.velocity_eci[2] = 0.0f;
    g_orbit.altitude = 550.0f;
    g_orbit.epoch_seconds = 0U;
    g_orbit.valid = 1U;

    /* Initialize EKF */
    EKF_Init();

    /* Initial attitude: identity quaternion */
    g_attitude.w = 1.0f;
    g_attitude.x = 0.0f;
    g_attitude.y = 0.0f;
    g_attitude.z = 0.0f;

    RTOS_CreateMutex(&g_adcs_mutex);

    return FSW_OK;
}

FSW_Result_t ADCS_Task(void *param)
{
    (void)param;
    uint32_t prev_wake = RTOS_GetTickCount();

    while (1) {
        RTOS_DelayUntil(&prev_wake, ADCS_TASK_PERIOD_MS);

        RTOS_TakeMutex(g_adcs_mutex, 1000);

        /* Read sensors (simulated - would use HAL_SPI/HAL_I2C in production) */
        /* Gyro read */
        /* Mag read */
        /* Sun sensor read */

        /* Run EKF prediction */
        EKF_Predict(ADCS_TASK_PERIOD_MS / 1000.0f);

        /* Run EKF update if measurements available */
        if (g_mag.valid && g_sun_sensors[0].valid) {
            EKF_Update(&g_mag, &g_sun_sensors[0]);
        }

        /* Update attitude from EKF state */
        g_attitude.w = g_ekf.state[0];
        g_attitude.x = g_ekf.state[1];
        g_attitude.y = g_ekf.state[2];
        g_attitude.z = g_ekf.state[3];

        g_omega.wx = g_gyro.x - g_ekf.state[4];
        g_omega.wy = g_gyro.y - g_ekf.state[5];
        g_omega.wz = g_gyro.z - g_ekf.state[6];

        /* Propagate orbit */
        Orbit_Propagate(ADCS_TASK_PERIOD_MS / 1000);

        /* Mode-specific control */
        switch (g_adcs_mode) {
            case ADCS_MODE_DETUMBLE_BDOT:
                Bdot_Control();

                /* Check if detumbling complete */
                float omega_mag = sqrtf(g_omega.wx * g_omega.wx + 
                                         g_omega.wy * g_omega.wy + 
                                         g_omega.wz * g_omega.wz);
                if (omega_mag < DETUMBLE_THRESHOLD) {
                    EventLogEntry_t event = {
                        .event_id = 0x0200,
                        .type = EVENT_TYPE_INFO,
                        .source = SUBSYS_ADCS,
                        .data = {0, 0, 0, 0},
                        .description = "Detumbling complete"
                    };
                    OBC_LogEvent(&event);
                }
                break;

            case ADCS_MODE_SUN_POINTING: {
                /* Target: sun-pointing quaternion */
                Quaternion_t q_sun = {1.0f, 0.0f, 0.0f, 0.0f};  /* Simplified */
                RW_Control(&q_sun);
                break;
            }

            case ADCS_MODE_NADIR_POINTING: {
                /* Target: nadir-pointing quaternion */
                Quaternion_t q_nadir = {1.0f, 0.0f, 0.0f, 0.0f};  /* Simplified */
                RW_Control(&q_nadir);
                break;
            }

            case ADCS_MODE_SAFE_HOLD:
                /* Disable actuators */
                for (uint8_t i = 0U; i < NUM_REACTION_WHEELS; i++) {
                    g_reaction_wheels[i].enabled = 0U;
                }
                for (uint8_t i = 0U; i < NUM_MAGNETORQUERS; i++) {
                    g_magnetorquers[i].enabled = 0U;
                }
                break;

            default:
                break;
        }

        RTOS_ReleaseMutex(g_adcs_mutex);

        /* Update heartbeat */
        FDIR_UpdateHeartbeat(SUBSYS_ADCS);
    }

    return FSW_OK;
}

FSW_Result_t ADCS_SetMode(ADCS_Mode_t mode)
{
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    g_adcs_mode = mode;
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_GetMode(ADCS_Mode_t *mode)
{
    if (mode == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    *mode = g_adcs_mode;
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_UpdateGyro(const GyroData_t *data)
{
    if (data == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    memcpy(&g_gyro, data, sizeof(GyroData_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_UpdateMagnetometer(const MagData_t *data)
{
    if (data == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    memcpy(&g_mag, data, sizeof(MagData_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_UpdateSunSensor(uint8_t sensor_id, const SunSensorData_t *data)
{
    if ((data == NULL) || (sensor_id >= NUM_SUN_SENSORS)) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    memcpy(&g_sun_sensors[sensor_id], data, sizeof(SunSensorData_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_RunEKF(void)
{
    EKF_Predict(0.1f);
    if (g_mag.valid) {
        EKF_Update(&g_mag, &g_sun_sensors[0]);
    }
    return FSW_OK;
}

FSW_Result_t ADCS_GetAttitudeQuaternion(Quaternion_t *q)
{
    if (q == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    memcpy(q, &g_attitude, sizeof(Quaternion_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_GetAttitudeEuler(EulerAngles_t *euler)
{
    if (euler == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    QuatToEuler(&g_attitude, euler);
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_GetAngularVelocity(AngularVelocity_t *omega)
{
    if (omega == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    memcpy(omega, &g_omega, sizeof(AngularVelocity_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_ControlDetumble(void)
{
    ADCS_SetMode(ADCS_MODE_DETUMBLE_BDOT);
    return FSW_OK;
}

FSW_Result_t ADCS_ControlReactionWheels(const Quaternion_t *target_attitude)
{
    if (target_attitude == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    RW_Control(target_attitude);
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_ControlMagnetorquers(const float *dipole_target)
{
    if (dipole_target == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    for (uint8_t i = 0U; i < NUM_MAGNETORQUERS; i++) {
        g_magnetorquers[i].dipole_moment = dipole_target[i];
        g_magnetorquers[i].enabled = 1U;
    }
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_PropagateOrbit(OrbitState_t *orbit, uint32_t delta_t)
{
    if (orbit == NULL) return FSW_INVALID_PARAM;
    RTOS_TakeMutex(g_adcs_mutex, 1000);
    Orbit_Propagate(delta_t);
    memcpy(orbit, &g_orbit, sizeof(OrbitState_t));
    RTOS_ReleaseMutex(g_adcs_mutex);
    return FSW_OK;
}

FSW_Result_t ADCS_GetTelemetry(uint8_t *buffer, uint16_t *len)
{
    if ((buffer == NULL) || (len == NULL)) return FSW_INVALID_PARAM;

    RTOS_TakeMutex(g_adcs_mutex, 1000);

    uint16_t offset = 0U;

    /* Mode */
    buffer[offset++] = (uint8_t)g_adcs_mode;

    /* Quaternion (scaled to int16) */
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.w * 32767.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.w * 32767.0f));
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.x * 32767.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.x * 32767.0f));
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.y * 32767.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.y * 32767.0f));
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.z * 32767.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_attitude.z * 32767.0f));

    /* Angular velocity (scaled to int16, rad/s * 1000) */
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wx * 1000.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wx * 1000.0f));
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wy * 1000.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wy * 1000.0f));
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wz * 1000.0f) >> 8);
    buffer[offset++] = (uint8_t)((int16_t)(g_omega.wz * 1000.0f));

    /* RW RPMs */
    for (uint8_t i = 0U; i < NUM_REACTION_WHEELS; i++) {
        buffer[offset++] = (uint8_t)((int16_t)(g_reaction_wheels[i].rpm) >> 8);
        buffer[offset++] = (uint8_t)((int16_t)(g_reaction_wheels[i].rpm));
    }

    /* EKF update count */
    buffer[offset++] = (uint8_t)(g_ekf.update_count >> 8);
    buffer[offset++] = (uint8_t)(g_ekf.update_count);

    RTOS_ReleaseMutex(g_adcs_mutex);

    *len = offset;
    return FSW_OK;
}

FSW_Result_t ADCS_CalibrateSensors(void)
{
    /* Simplified calibration routine */
    /* In production: would collect N samples, compute bias and scale factors */

    RTOS_TakeMutex(g_adcs_mutex, 1000);

    /* Reset gyro bias in EKF */
    g_ekf.state[4] = 0.0f;
    g_ekf.state[5] = 0.0f;
    g_ekf.state[6] = 0.0f;

    RTOS_ReleaseMutex(g_adcs_mutex);

    return FSW_OK;
}
