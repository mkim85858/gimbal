#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/printk.h>

#define IMU_NODE DT_NODELABEL(icm20948)

int main(void)
{
    const struct device *imu = DEVICE_DT_GET(IMU_NODE);

    if (!device_is_ready(imu)) {
        printk("ICM20948 not ready\n");
        return -ENODEV;
    }

    printk("ICM20948 ready\n");

    while (1) {
        struct sensor_value accel[3], gyro[3];

        int ret = sensor_sample_fetch(imu);
        if (ret < 0) {
            printk("Fetch error: %d\n", ret);
            k_msleep(1000);
            continue;
        }

        sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, accel);
        sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, gyro);

        printk("Accel (m/s^2): X=%d.%06d  Y=%d.%06d  Z=%d.%06d\n",
               accel[0].val1, abs(accel[0].val2),
               accel[1].val1, abs(accel[1].val2),
               accel[2].val1, abs(accel[2].val2));

        printk("Gyro  (rad/s): X=%d.%06d  Y=%d.%06d  Z=%d.%06d\n",
               gyro[0].val1, abs(gyro[0].val2),
               gyro[1].val1, abs(gyro[1].val2),
               gyro[2].val1, abs(gyro[2].val2));

		printk("-----------------------------------------------------\n");

        k_msleep(1000);
    }

    return 0;
}