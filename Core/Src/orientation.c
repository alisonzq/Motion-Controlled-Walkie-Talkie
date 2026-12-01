/*
 * orientation.c
 *
 *  Created on: Nov 18, 2026
 *      Author: Muntasir
 */

#include "orientation.h"

#include "stm32l4s5i_iot01_accelero.h"
#include "stm32l4s5i_iot01_gyro.h"
#include "stm32l4s5i_iot01_magneto.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <float.h>

#include "arm_math.h"
#include <math.h>

#define EKF_PI			3.14159265358979323846f
#define EKF_DEG2RAD		(EKF_PI / 180.0f)
#define EKF_RAD2DEG		(180.0f / EKF_PI)
#define EKF_N 			6

// Initial tuning values
#define EKF_GYRO_NOISE	(0.5f * EKF_DEG2RAD)
#define EKF_BIAS_NOISE	(0.005f * EKF_DEG2RAD)
#define EKF_ACCEL_NOISE	0.05f
#define EKF_MAG_NOISE	0.10f

#define EKF_ACCEL_MIN	800.0f
#define EKF_ACCEL_MAX	1200.0f

#define IDX(r,c) ((r)*EKF_N + (c))

#define MAG_CAL_DELAY_MS    20U
#define MAG_CAL_MIN_SAMPLES 100U

//--------------- Main IMU Functions ---------------//

uint8_t IMU_Init(void)
{
    if (BSP_ACCELERO_Init() != 0) {
    	return 1;
    }

    if (BSP_GYRO_Init() != 0) {
    	return 2;
    }

    if (BSP_MAGNETO_Init() != 0) {
    	return 3;
    }

    return 0;
}


void IMU_Read(IMUData_t *data)
{
    // Input validation
	if (data == NULL) {
    	return;
    }

	// Read sensor data
    BSP_ACCELERO_AccGetXYZ(data->accelerometer);
    BSP_GYRO_GetXYZ(data->gyroscope);
    BSP_MAGNETO_GetXYZ(data->magnetometer);

    // Align magnetometer axes with accelerometer and gyroscope axes
	data->magnetometer[0] = -data->magnetometer[0];
	data->magnetometer[1] = -data->magnetometer[1];
}


void IMU_Print(UART_HandleTypeDef *huart, const IMUData_t *data)
{
    char buffer[128];

    int length = snprintf(
        buffer, sizeof(buffer),
        "acc: x = %d, y = %d, z = %d\r\n"
        "gyr: x = %.2f, y = %.2f, z = %.2f\r\n"
        "mag: x = %d, y = %d, z = %d\r\n",
        data->accelerometer[0], data->accelerometer[1], data->accelerometer[2],
        data->gyroscope[0],     data->gyroscope[1],     data->gyroscope[2],
        data->magnetometer[0],  data->magnetometer[1],  data->magnetometer[2]
    );

    // Skip transmission if there's nothing to transmit
    if (length <= 0) {
    	return;
    }

    // Prevent transmissions larger than the buffer size
    if (length >= (int)sizeof(buffer)) {
        length = sizeof(buffer) - 1;
    }

    HAL_UART_Transmit(huart, (uint8_t *)buffer, (uint16_t)length, 100);
}


void IMU_CalibrateGyro(IMUCalibration_t *cal, uint16_t samples)
{
    // Input validation
	if (cal == NULL || samples == 0) {
        return;
    }

    IMUData_t data;
    float sum[3] = {0};

    for (uint16_t i = 0; i < samples; i++)
    {
        IMU_Read(&data);

        sum[0] += data.gyroscope[0];
        sum[1] += data.gyroscope[1];
        sum[2] += data.gyroscope[2];

        HAL_Delay(10);
    }

    cal->gyroscope_bias[0] = sum[0] / samples;
    cal->gyroscope_bias[1] = sum[1] / samples;
    cal->gyroscope_bias[2] = sum[2] / samples;
}


void IMU_ApplyGyroCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal)
{
    // Input validation
	if (data_raw == NULL || cal == NULL || data_cal == NULL) {
        return;
    }

	*data_cal = *data_raw;

	data_cal->gyroscope[0] -= cal->gyroscope_bias[0];
	data_cal->gyroscope[1] -= cal->gyroscope_bias[1];
	data_cal->gyroscope[2] -= cal->gyroscope_bias[2];
}


void IMU_CalibrateAccel(IMUCalibration_t *cal, uint16_t samples)
{
    // Input validation
	if (cal == NULL || samples == 0) {
        return;
    }

    IMUData_t data;
    float sum[3] = {0};

    for (uint16_t i = 0; i < samples; i++)
    {
        IMU_Read(&data);

        sum[0] += data.accelerometer[0];
        sum[1] += data.accelerometer[1];
        sum[2] += data.accelerometer[2];

        // Remove acceleration due to gravity
        sum[2] -= 1000.0f;

        HAL_Delay(10);
    }

    cal->accelerometer_bias[0] = sum[0] / samples;
    cal->accelerometer_bias[1] = sum[1] / samples;
    cal->accelerometer_bias[2] = sum[2] / samples;
}


void IMU_ApplyAccelCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal)
{
    // Input validation
	if (data_raw == NULL || cal == NULL || data_cal == NULL) {
        return;
    }

	*data_cal = *data_raw;

	data_cal->accelerometer[0] -= cal->accelerometer_bias[0];
	data_cal->accelerometer[1] -= cal->accelerometer_bias[1];
	data_cal->accelerometer[2] -= cal->accelerometer_bias[2];
}


bool IMU_CalibrateMag(IMUCalibration_t *cal, uint16_t samples)
{
    // Input validation
    if (cal == NULL || samples < MAG_CAL_MIN_SAMPLES) {
        return false;
    }

    IMUData_t data;

    float mag_min[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
    float mag_max[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};

    float radius[3];
    float bias[3];
    float scale[3];

    // Collect magnetometer measurements
    // Rotate the IMU continuously during this loop
    for (uint16_t i = 0; i < samples; i++) {
        IMU_Read(&data);

        for (uint8_t axis = 0; axis < 3; axis++) {
            float mag = data.magnetometer[axis];

            // Reject invalid measurements
            if (!isfinite(mag)) {
                return false;
            }

            // Update minimum
            if (mag < mag_min[axis]) {
                mag_min[axis] = mag;
            }

            // Update maximum
            if (mag > mag_max[axis]) {
                mag_max[axis] = mag;
            }
        }

        HAL_Delay(MAG_CAL_DELAY_MS);
    }

    // Calculate hard-iron biases and radii
    for (uint8_t axis = 0; axis < 3; axis++) {
        bias[axis] = (mag_max[axis] + mag_min[axis]) / 2.0f;
        radius[axis] = (mag_max[axis] - mag_min[axis]) / 2.0f;

        // Prevent division by zero
        if (radius[axis] <= 0.0f) {
            return false;
        }
    }

    // Calculate average magnetic field radius
    float avg_radius = (radius[0] + radius[1] + radius[2]) / 3.0f;

    // Calculate soft-iron scale factors
    for (uint8_t axis = 0; axis < 3; axis++) {
        scale[axis] = avg_radius / radius[axis];

        // Basic sanity check
        if (!isfinite(scale[axis]) || scale[axis] < 0.5f || scale[axis] > 2.0f) {
            return false;
        }
    }

    // Save only after all checks have passed
    for (uint8_t axis = 0; axis < 3; axis++) {
        cal->magnetometer_bias[axis] = bias[axis];
        cal->magnetometer_scale[axis] = scale[axis];
    }

    return true;
}


void IMU_ApplyCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal)
{
    // Input validation
    if (data_raw == NULL || cal == NULL || data_cal == NULL) {
        return;
    }

    *data_cal = *data_raw;

    for (uint8_t axis = 0; axis < 3; axis++) {
        data_cal->gyroscope[axis] -= cal->gyroscope_bias[axis];
        data_cal->accelerometer[axis] -= cal->accelerometer_bias[axis];
        data_cal->magnetometer[axis] = (data_cal->magnetometer[axis] - cal->magnetometer_bias[axis]) * cal->magnetometer_scale[axis];
    }
}


static float Vector_Norm(const float v[3])
{
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}


static void Quaternion_Normalize(float q[4])
{
    float norm = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);

    if (norm < 1e-9f) {
    	return;
    }

    for (int i = 0; i < 4; i++) {
    	q[i] /= norm;
    }
}

static void Quaternion_Multiply(const float a[4], const float b[4], float out[4])
{
    float q[4];

    q[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    q[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    q[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    q[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];

    memcpy(out, q, sizeof(q));
}

// Apply a small rotation in the body frame
static void Quaternion_ApplyRotation(float q[4], const float dtheta[3])
{
    float angle = Vector_Norm(dtheta);
    float dq[4];

    if (angle < 1e-6f) {
        dq[0] = 1.0f;
        dq[1] = 0.5f*dtheta[0];
        dq[2] = 0.5f*dtheta[1];
        dq[3] = 0.5f*dtheta[2];
    }
    else {
        float half = angle*0.5f;
        float s = sinf(half)/angle;

        dq[0] = cosf(half);
        dq[1] = s*dtheta[0];
        dq[2] = s*dtheta[1];
        dq[3] = s*dtheta[2];
    }

    Quaternion_Multiply(q, dq, q);
    Quaternion_Normalize(q);
}

// Rotate a body-frame vector into the world frame
static void BodyToWorld(const float q[4], const float v[3], float out[3])
{
    float t[3];

    t[0] = 2.0f*(q[2]*v[2] - q[3]*v[1]);
    t[1] = 2.0f*(q[3]*v[0] - q[1]*v[2]);
    t[2] = 2.0f*(q[1]*v[1] - q[2]*v[0]);

    out[0] = v[0] + q[0]*t[0] + q[2]*t[2] - q[3]*t[1];
    out[1] = v[1] + q[0]*t[1] + q[3]*t[0] - q[1]*t[2];
    out[2] = v[2] + q[0]*t[2] + q[1]*t[1] - q[2]*t[0];
}

static void WorldToBody(const float q[4], const float v[3], float out[3])
{
    float conjugate[4] = {q[0], -q[1], -q[2], -q[3]};

    BodyToWorld(conjugate, v, out);
}


uint8_t OrientationEKF_Init(OrientationEKF_t *ekf, const IMUData_t *data)
{
    if (ekf == NULL || data == NULL) {
    	return 1;
    }

    memset(ekf, 0, sizeof(*ekf));

    float ax = (float)data->accelerometer[0];
    float ay = (float)data->accelerometer[1];
    float az = (float)data->accelerometer[2];

    float anorm = sqrtf(ax*ax + ay*ay + az*az);

    if (!isfinite(anorm) || anorm < 100.0f) {
    	return 2;
    }

    float roll = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

    float cr = cosf(roll*0.5f);
    float sr = sinf(roll*0.5f);
    float cp = cosf(pitch*0.5f);
    float sp = sinf(pitch*0.5f);

    ekf->q[0] = cr*cp;
    ekf->q[1] = sr*cp;
    ekf->q[2] = cr*sp;
    ekf->q[3] = -sr*sp;

    Quaternion_Normalize(ekf->q);

    // Establish magnetic reference
    float mag[3] = {(float)data->magnetometer[0], (float)data->magnetometer[1], (float)data->magnetometer[2]};

    ekf->mag_norm = Vector_Norm(mag);

    if (isfinite(ekf->mag_norm) && ekf->mag_norm > 1e-6f) {
        for (int i = 0; i < 3; i++) {
        	mag[i] /= ekf->mag_norm;
        }

        BodyToWorld(ekf->q, mag, ekf->mag_ref);
    }
    else {
        ekf->mag_norm = 0.0f;
    }

    // Initial covariance
    for (int i = 0; i < 3; i++) {
        ekf->P[i][i] = 0.1f;
        ekf->P[i+3][i+3] = 0.001f;
    }

    ekf->initialized = 1;
    return 0;
}


static uint8_t EKF_Predict(OrientationEKF_t *ekf, const float gyro[3], float dt)
{
    float w[3];

    for (int i = 0; i < 3; i++) {
    	w[i] = gyro[i] - ekf->gyro_bias[i];
    }

    // Quaternion prediction
    float dtheta[3] = {w[0]*dt, w[1]*dt, w[2]*dt};

    Quaternion_ApplyRotation(ekf->q, dtheta);

    // State-transition matrix F
    float F[36] = {0};

    for (int i = 0; i < 6; i++) {
    	F[IDX(i,i)] = 1.0f;
    }

    F[IDX(0,1)] =  w[2]*dt;
    F[IDX(0,2)] = -w[1]*dt;

    F[IDX(1,0)] = -w[2]*dt;
    F[IDX(1,2)] =  w[0]*dt;

    F[IDX(2,0)] =  w[1]*dt;
    F[IDX(2,1)] = -w[0]*dt;

    for (int i = 0; i < 3; i++) {
    	F[IDX(i,i+3)] = -dt;
    }

    // Process-noise covariance
    float Q[36] = {0};

    for (int i = 0; i < 3; i++) {
        Q[IDX(i,i)] = EKF_GYRO_NOISE*EKF_GYRO_NOISE*dt*dt;
        Q[IDX(i+3,i+3)] = EKF_BIAS_NOISE*EKF_BIAS_NOISE*dt;
    }

    float FP[36];
    float FT[36];
    float FPFt[36];

    arm_matrix_instance_f32 mF, mP, mQ;
    arm_matrix_instance_f32 mFP, mFT, mFPFt;

    arm_mat_init_f32(&mF, 6, 6, F);
    arm_mat_init_f32(&mP, 6, 6, &ekf->P[0][0]);
    arm_mat_init_f32(&mQ, 6, 6, Q);

    arm_mat_init_f32(&mFP, 6, 6, FP);
    arm_mat_init_f32(&mFT, 6, 6, FT);
    arm_mat_init_f32(&mFPFt, 6, 6, FPFt);

    if (arm_mat_mult_f32(&mF, &mP, &mFP) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_trans_f32(&mF, &mFT) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_mult_f32(&mFP, &mFT, &mFPFt) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_add_f32(&mFPFt, &mQ, &mP) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    return 0;
}


static uint8_t EKF_ScalarUpdate(OrientationEKF_t *ekf, const float H[6], float residual, float R, float dx[6])
{
    float PH[6] = {0};
    float S = R;

    // PH = P * H^T
    for (int i = 0; i < 6; i++) {
    	for (int j = 0; j < 6; j++) {
    		PH[i] += ekf->P[i][j] * H[j];
    	}
    }

    // Innovation variance
    for (int i = 0; i < 6; i++) {
    	S += H[i]*PH[i];
    }

    if (!isfinite(S) || S <= 1e-12f) {
    	return 1;
    }

    float K[6];

    for (int i = 0; i < 6; i++) {
    	K[i] = PH[i]/S;
    }

    // Accumulate state correction
    for (int i = 0; i < 6; i++) {
    	dx[i] += K[i]*residual;
    }

    // A = I - K*H
    float A[36] = {0};

    for (int i = 0; i < 6; i++) {
        A[IDX(i,i)] = 1.0f;

        for (int j = 0; j < 6; j++) {
        	A[IDX(i,j)] -= K[i]*H[j];
        }
    }

    float AP[36];
    float AT[36];
    float APA[36];
    float KRK[36];

    for (int i = 0; i < 6; i++) {
    	for (int j = 0; j < 6; j++) {
    		KRK[IDX(i,j)] = K[i]*R*K[j];
    	}
    }

    arm_matrix_instance_f32 mA, mP;
    arm_matrix_instance_f32 mAP, mAT;
    arm_matrix_instance_f32 mAPA, mKRK;

    arm_mat_init_f32(&mA, 6, 6, A);
    arm_mat_init_f32(&mP, 6, 6, &ekf->P[0][0]);

    arm_mat_init_f32(&mAP, 6, 6, AP);
    arm_mat_init_f32(&mAT, 6, 6, AT);
    arm_mat_init_f32(&mAPA, 6, 6, APA);
    arm_mat_init_f32(&mKRK, 6, 6, KRK);

    if (arm_mat_mult_f32(&mA, &mP, &mAP) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_trans_f32(&mA, &mAT) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_mult_f32(&mAP, &mAT, &mAPA) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_add_f32(&mAPA, &mKRK, &mP) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    return 0;
}

// Correct orientation using one 3-axis vector
static uint8_t EKF_VectorUpdate(OrientationEKF_t *ekf, const float measured[3], const float reference[3], float noise)
{
    float predicted[3];

    WorldToBody(ekf->q, reference, predicted);

    // Jacobian H = [skew(predicted), 0]
    float H[3][6] = {
        {0, -predicted[2], predicted[1], 0, 0, 0},
        {predicted[2], 0, -predicted[0], 0, 0, 0},
        {-predicted[1], predicted[0], 0, 0, 0, 0}
    };

    float residual[3];
    float dx[6] = {0};

    for (int i = 0; i < 3; i++) {
        residual[i] = measured[i] - predicted[i];
    }

    // Sequential scalar Kalman corrections
    for (int i = 0; i < 3; i++) {
        float adjusted = residual[i];

        for (int j = 0; j < 6; j++) {
        	adjusted -= H[i][j]*dx[j];
        }

        if (EKF_ScalarUpdate(ekf, H[i], adjusted, noise*noise, dx) != 0) {
        	return 1;
        }
    }

    float correction[3] = {dx[0], dx[1], dx[2]};

    // Inject estimated orientation error
    Quaternion_ApplyRotation(ekf->q, correction);

    // Update residual gyroscope bias
    for (int i = 0; i < 3; i++) {
    	ekf->gyro_bias[i] += dx[i+3];
    }

    // First-order MEKF covariance reset
    float G[36] = {0};
    float GP[36];
    float GT[36];
    float Pnew[36];

    for (int i = 0; i < 6; i++) {
    	G[IDX(i,i)] = 1.0f;
    }

    G[IDX(0,1)] =  0.5f*correction[2];
    G[IDX(0,2)] = -0.5f*correction[1];
    G[IDX(1,0)] = -0.5f*correction[2];
    G[IDX(1,2)] =  0.5f*correction[0];
    G[IDX(2,0)] =  0.5f*correction[1];
    G[IDX(2,1)] = -0.5f*correction[0];

    arm_matrix_instance_f32 mG, mP, mGP, mGT, mNew;

    arm_mat_init_f32(&mG, 6, 6, G);
    arm_mat_init_f32(&mP, 6, 6, &ekf->P[0][0]);
    arm_mat_init_f32(&mGP, 6, 6, GP);
    arm_mat_init_f32(&mGT, 6, 6, GT);
    arm_mat_init_f32(&mNew, 6, 6, Pnew);

    if (arm_mat_mult_f32(&mG, &mP, &mGP) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_trans_f32(&mG, &mGT) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    if (arm_mat_mult_f32(&mGP, &mGT, &mNew) != ARM_MATH_SUCCESS) {
    	return 1;
    }

    memcpy(ekf->P, Pnew, sizeof(Pnew));

    return 0;
}


uint8_t OrientationEKF_Update(
    OrientationEKF_t *ekf,
    const IMUData_t *data,
    float dt)
{
    if (ekf == NULL || data == NULL || !ekf->initialized) {
    	return 1;
    }

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.1f) {
    	return 2;
    }

    // Gyroscope: mdps -> rad/s
    float gyro[3];

    for (int i = 0; i < 3; i++) {
    	gyro[i] = data->gyroscope[i] * (EKF_DEG2RAD / 1000.0f);
    }

    // 1. Prediction
    if (EKF_Predict(ekf, gyro, dt) != 0) {
    	return 3;
    }

    // 2. Accelerometer correction
    float accel[3] = {(float)data->accelerometer[0], (float)data->accelerometer[1], (float)data->accelerometer[2]};

    float anorm = Vector_Norm(accel);

    // Ignore acceleration far from 1 g
    if (isfinite(anorm) && anorm >= EKF_ACCEL_MIN && anorm <= EKF_ACCEL_MAX) {
        for (int i = 0; i < 3; i++) {
        	accel[i] /= anorm;
        }

        const float gravity_ref[3] = {0, 0, 1};

        if (EKF_VectorUpdate(ekf, accel, gravity_ref, EKF_ACCEL_NOISE) != 0) {
        	return 4;
        }
    }

    // 3. Magnetometer correction
    float mag[3] = {(float)data->magnetometer[0], (float)data->magnetometer[1], (float)data->magnetometer[2]};

    float mnorm = Vector_Norm(mag);

    if (ekf->mag_norm > 1e-6f && isfinite(mnorm) && mnorm >= 0.75f*ekf->mag_norm && mnorm <= 1.25f*ekf->mag_norm) {
        for (int i = 0; i < 3; i++) {
        	mag[i] /= mnorm;
        }

        if (EKF_VectorUpdate(ekf, mag, ekf->mag_ref, EKF_MAG_NOISE) != 0) {
        	return 5;
        }
    }

    return 0;
}


EulerAngles_t OrientationEKF_GetEuler(const OrientationEKF_t *ekf)
{
    EulerAngles_t e = {0};

    if (ekf == NULL || !ekf->initialized) {
    	return e;
    }

    float w = ekf->q[0];
    float x = ekf->q[1];
    float y = ekf->q[2];
    float z = ekf->q[3];

    e.roll = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y)) * EKF_RAD2DEG;

    float sinp = 2.0f*(w*y - z*x);

    if (sinp > 1.0f) {
    	sinp = 1.0f;
    }

    if (sinp < -1.0f) {
    	sinp = -1.0f;
    }

    e.pitch = asinf(sinp) * EKF_RAD2DEG;

    e.yaw = atan2f(2.0f*(w*z + x*y), 1.0f - 2.0f*(y*y + z*z)) * EKF_RAD2DEG;

    return e;
}
