#include "main.h"
#include "mpu6050.h"
#include "stm32f4xx_hal.h"

extern I2C_HandleTypeDef hi2c1;

void MPU_Init(void){
	uint8_t check;
	uint8_t data;

	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, REG_WHO_AM_I, 1, &check, 1, 1000);

	if(check == 0x68){
		data = 0;
		HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, REG_PWR_MGMT_1, 1, &data, 1, 1000);

		data = 0x07;
		HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, REG_SMPLRT_DIV, 1, &data, 1, 1000);

		data = 0x00;
		HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, REG_ACCEL_CONFIG, 1, &data, 1, 1000);

		data = 0x00;
		HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, REG_GYRO_CONFIG, 1, &data, 1, 1000);
	}
}

void MPU_Accel_Read(MPU_ACCEL_t *Mpu_Accel){

	uint8_t readData[6];

	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, REG_ACCEL_XOUT_H, 1, readData, 6, 1000);

	int16_t Accel_X_RAW  = (int16_t)(readData[0] << 8 | readData [1]);
	int16_t Accel_Y_RAW  = (int16_t)(readData[2] << 8 | readData [3]);
	int16_t Accel_Z_RAW  = (int16_t)(readData[4] << 8 | readData [5]);

	Mpu_Accel -> Accel_X = (Accel_X_RAW) / 16384.0;
	Mpu_Accel -> Accel_Y = (Accel_Y_RAW) / 16384.0;
	Mpu_Accel -> Accel_Z = (Accel_Z_RAW) / 16384.0;

}

void MPU_Gyro_Read(MPU_GYRO_t *Mpu_Gyro){

	uint8_t readData[6];

	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, REG_GYRO_XOUT_H, 1, readData, 6, 1000);

	int16_t Gyro_X_RAW  = (int16_t)(readData[0] << 8 | readData [1]);
	int16_t Gyro_Y_RAW  = (int16_t)(readData[2] << 8 | readData [3]);
	int16_t Gyro_Z_RAW  = (int16_t)(readData[4] << 8 | readData [5]);

	Mpu_Gyro -> Gyro_X = (Gyro_X_RAW) / 131.0;
	Mpu_Gyro -> Gyro_Y = (Gyro_Y_RAW) / 131.0;
	Mpu_Gyro -> Gyro_Z = (Gyro_Z_RAW) / 131.0;

}
