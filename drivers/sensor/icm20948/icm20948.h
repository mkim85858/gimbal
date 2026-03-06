/**
 * @file icm20948.h
 * @brief Base header for ICM20948 IMU
 */

#ifndef ICM20948_H
#define ICM20948_H

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>
#include <math.h>
#include <string.h>
#include <errno.h>

/* --- Public Constants & Macros --- */

/* --- Public Types --- */
struct icm20948_config {
    struct spi_dt_spec spi;
    struct gpio_dt_spec int_gpio;
};

/* Cached data with converted units */
struct icm20948_cached_data {
    struct sensor_value accel[3];
    struct sensor_value gyro[3];
    uint64_t timestamp;  /* Timestamp when sample was read */
};

struct icm20948_data {
    const struct device *dev;
    uint8_t current_bank;

    /* Latest cached sample */
    struct icm20948_cached_data cached_data;
    
    float accel_sensitivity;
    float gyro_sensitivity;

    struct gpio_callback int_cb;
    struct k_sem data_ready_sem;
};

struct icm_reg_cfg {
    uint8_t reg;
    uint8_t value;
};

/* --- Public Function Prototypes --- */
int icm20948_init(const struct device *dev);
int icm20948_fetch_latest(const struct device *dev, struct icm20948_cached_data *out);
int icm20948_wait_and_fetch(const struct device *dev, struct icm20948_cached_data *out);

#endif // ICM20948_H