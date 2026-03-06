/* icm20948_regs.h */
#ifndef ICM20948_REGS_H
#define ICM20948_REGS_H

/* Bank Selesction Register */
#define REG_REG_BANK_SEL        0x007F

/* Bank 0 Registers */
#define REG_WHO_AM_I            0x0000

#define REG_USER_CTRL           0x0003
#define REG_LP_CONFIG           0x0005
#define REG_PWR_MGNT_1          0x0006
#define REG_PWR_MGNT_2          0x0007

#define REG_INT_PIN_CFG         0x000F
#define REG_INT_ENABLE_1        0x0011
#define REG_INT_STATUS_1        0x0020

#define REG_ACCEL_XOUT_H        0x002D
#define REG_ACCEL_XOUT_L        0x002E
#define REG_ACCEL_YOUT_H        0x002F
#define REG_ACCEL_YOUT_L        0x0030
#define REG_ACCEL_ZOUT_H        0x0031
#define REG_ACCEL_ZOUT_L        0x0032
#define REG_GYRO_XOUT_H         0x0033
#define REG_GYRO_XOUT_L         0x0034
#define REG_GYRO_YOUT_H         0x0035
#define REG_GYRO_YOUT_L         0x0036
#define REG_GYRO_ZOUT_H         0x0037
#define REG_GYRO_ZOUT_L         0x0038

/* Bank 2 Registers (Accel/Gyro Config) */
#define REG_GYRO_SMPLRT_DIV     0x0200
#define REG_GYRO_CONFIG_1       0x0201
#define REG_GYRO_CONFIG_2       0x0202
#define REG_ODR_ALIGN_EN        0x0209
#define REG_ACCEL_SMPLRT_DIV_1  0x0210
#define REG_ACCEL_SMPLRT_DIV_2  0x0211
#define REG_ACCEL_CONFIG        0x0214
#define REG_ACCEL_CONFIG_2      0x0215

#endif // ICM20948_REGS_H