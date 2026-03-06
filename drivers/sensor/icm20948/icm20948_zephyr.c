/**
 * @file icm20948_zephyr.c
 * @brief Zephyr sensor driver API implementation for ICM20948
 */

#include "icm20948.h"
#include "icm20948_bus.h"

/* --- Private Macros & Constants --- */
#define DT_DRV_COMPAT invensense_icm20948

/* --- Private Variables (File Scope) --- */

/* --- Private Function Prototypes (Forward Declarations) --- */

/**
 * @brief Fetch a sample from the device
 * @remark Reads accel and gyro registers and caches the result.
 */
static int icm20948_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
    if (chan != SENSOR_CHAN_ALL) {
        return -ENOTSUP;
    }

    return icm20948_fetch_latest(dev, NULL);
}

/**
 * @brief Get sensor data from a channel
 * @remark Returns the latest cached sample in Zephyr sensor_value format.
 */
static int icm20948_channel_get(const struct device *dev, enum sensor_channel chan, struct sensor_value *val)
{
    const struct icm20948_data *data = dev->data;

    if (!val) {
        return -EINVAL;
    }

    switch (chan)
    {
        case SENSOR_CHAN_ACCEL_XYZ:
            val[0] = data->cached_data.accel[0];
            val[1] = data->cached_data.accel[1];
            val[2] = data->cached_data.accel[2];
            break;

        case SENSOR_CHAN_ACCEL_X:
            val[0] = data->cached_data.accel[0];
            break;

        case SENSOR_CHAN_ACCEL_Y:
            val[0] = data->cached_data.accel[1];
            break;

        case SENSOR_CHAN_ACCEL_Z:
            val[0] = data->cached_data.accel[2];
            break;

        case SENSOR_CHAN_GYRO_XYZ:
            val[0] = data->cached_data.gyro[0];
            val[1] = data->cached_data.gyro[1];
            val[2] = data->cached_data.gyro[2];
            break;

        case SENSOR_CHAN_GYRO_X:
            val[0] = data->cached_data.gyro[0];
            break;

        case SENSOR_CHAN_GYRO_Y:
            val[0] = data->cached_data.gyro[1];
            break;

        case SENSOR_CHAN_GYRO_Z:
            val[0] = data->cached_data.gyro[2];
            break;

        default:
            return -ENOTSUP;
    }

    return 0;
}

/* Define the API structure.
 * trigger_set is NULL: this driver uses polling via sample_fetch.
 * Callers will receive -ENOSYS from the Zephyr framework if they
 * attempt to register a trigger.
 */
static const struct sensor_driver_api icm20948_driver_api = {
    .sample_fetch = icm20948_sample_fetch,
    .channel_get  = icm20948_channel_get,
    .trigger_set  = NULL,
};

/* --- The Macros that 'Birth' the Driver Instance --- */

#define ICM20948_INIT(inst)                                                     \
    static struct icm20948_data icm20948_data_##inst;                           \
                                                                                \
    static const struct icm20948_config icm20948_config_##inst = {              \
        .spi = SPI_DT_SPEC_INST_GET(                                            \
            inst,                                                               \
            SPI_OP_MODE_MASTER | SPI_WORD_SET(8)),                              \
        .int_gpio   = GPIO_DT_SPEC_INST_GET(inst, int_gpios),                   \
    };                                                                          \
                                                                                \
    DEVICE_DT_INST_DEFINE(inst,                                                 \
                          icm20948_init,                                        \
                          NULL,                                                 \
                          &icm20948_data_##inst,                                \
                          &icm20948_config_##inst,                              \
                          POST_KERNEL,                                          \
                          CONFIG_SENSOR_INIT_PRIORITY,                          \
                          &icm20948_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ICM20948_INIT)