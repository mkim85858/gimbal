/**
 * @file icm20948_bus.h
 * @brief Bus header for ICM20948 IMU
 */

#ifndef ICM20948_BUS_H
#define ICM20948_BUS_H


#include <zephyr/device.h>
#include <stddef.h>
#include <stdint.h>

/* --- Public Constants & Macros --- */

/* --- Public Types --- */

/* --- Public Function Prototypes --- */
int icm20948_read_reg(const struct device* dev, uint16_t reg, uint8_t* val, size_t len);
int icm20948_write_reg(const struct device *dev, uint16_t reg, const uint8_t *val);
int icm20948_update_bits(const struct device *dev, uint16_t reg, uint8_t mask, uint8_t value);

#endif // ICM20948_BUS_H