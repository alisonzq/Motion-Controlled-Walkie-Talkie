/*
 * orientation.h
 *
 *  Created on: Nov 18, 2026
 *      Author: Muntasir
 */

#ifndef INC_ORIENTATION_H_
#define INC_ORIENTATION_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>


// Raw sensor data
typedef struct {
    int16_t accelerometer[3];
    float gyroscope[3];
    int16_t magnetometer[3];
} IMUData_t;

// Calibrated sensor data
typedef struct {
    float accelerometer[3];
    float gyroscope[3];
    float magnetometer[3];
} IMUCalibratedData_t;

// Values used for sensor calibration
typedef struct {
    float gyroscope_bias[3];

    float accelerometer_bias[3];
    float accelerometer_scale[3];

    float magnetometer_bias[3];
    float magnetometer_scale[3];
} IMUCalibration_t;

// Final output
typedef struct {
    float roll;
    float pitch;
    float yaw;
} EulerAngles_t;

// Extended Kalman Filter (EKF)
typedef struct {
    float q[4];				// Quaternion: w, x, y, z
    float gyro_bias[3];		// rad/s
    float P[6][6];			// 6x6 error covariance
    float mag_ref[3];		// Magnetic reference in world frame
    float mag_norm;			// Initial magnetic magnitude
    uint8_t initialized;
} OrientationEKF_t;


uint8_t IMU_Init(void);
void IMU_Read(IMUData_t *data);
void IMU_Print(UART_HandleTypeDef *huart, const IMUData_t *data);

void IMU_CalibrateGyro(IMUCalibration_t *cal, uint16_t samples);
void IMU_ApplyGyroCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal);

void IMU_CalibrateAccel(IMUCalibration_t *cal, uint16_t samples);
void IMU_ApplyAccelCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal);

bool IMU_CalibrateMag(IMUCalibration_t *cal, uint16_t samples);

void IMU_ApplyCalibration(const IMUData_t *data_raw, const IMUCalibration_t *cal, IMUData_t *data_cal);

uint8_t OrientationEKF_Init(OrientationEKF_t *ekf, const IMUData_t *data);
uint8_t OrientationEKF_Update(OrientationEKF_t *ekf, const IMUData_t *data, float dt);
EulerAngles_t OrientationEKF_GetEuler(const OrientationEKF_t *ekf);

#endif /* INC_ORIENTATION_H_ */
