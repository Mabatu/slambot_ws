#ifndef MPU6050_H_
#define MPU6050_H

#define MPU6050_ADDR 0xD0
#define REG_SMPLRT_DIV 0x19
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_TEMP_OUT_H 0x41
#define REG_GYRO_XOUT_H 0x43
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I 0x75

typedef struct
{
	float Accel_X;
	float Accel_Y;
	float Accel_Z;
}MPU_ACCEL_t;

typedef struct
{
	float Gyro_X;
	float Gyro_Y;
	float Gyro_Z;
}MPU_GYRO_t;

void MPU_Init(void);
void MPU_Accel_Read(MPU_ACCEL_t *Mpu_Accel);
void MPU_Gyro_Read(MPU_GYRO_t *Mpu_Gyro);

#endif
