/**
 * @file icm20948_core.c
 * @brief Core ICM20948 driver for low-latency IMU applications
 */

#include "icm20948.h"
#include "icm20948_bus.h"
#include "icm20948_regs.h"

/* --- Private Macros & Constants --- */
#define M_PI 3.14159265358979323846

/* --- Private Variables (File Scope) --- */

/* --- Private Function Prototypes (Forward Declarations) --- */
static int icm20948_set_fs_range(const struct device *dev, uint8_t gyro_fs, uint8_t accel_fs);
static int icm20948_set_odr(const struct device *dev, uint8_t divider);
static int icm20948_set_dlp_filters(const struct device *dev, uint8_t gyro_dlpf, uint8_t accel_dlpf);
static int icm20948_configure_interrupt(const struct device *dev);
static int icm20948_read_sample(const struct device *dev);

static void icm20948_int_isr(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins);

static inline void sensor_value_from_float_safe(struct sensor_value *out, float x);
static inline uint64_t icm20948_get_timestamp(void);

static void icm20948_dump_state(const struct device *dev)
{
    uint8_t val;

    icm20948_read_reg(dev, REG_INT_STATUS_1, &val, 1);
    printk("INT_STATUS_1:  0x%02X\n", val);

    icm20948_read_reg(dev, REG_PWR_MGNT_1, &val, 1);
    printk("PWR_MGMT_1:    0x%02X\n", val);  /* should be 0x01 */

    icm20948_read_reg(dev, REG_PWR_MGNT_2, &val, 1);
    printk("PWR_MGMT_2:    0x%02X\n", val);  /* should be 0x00 */

    icm20948_read_reg(dev, REG_USER_CTRL, &val, 1);
    printk("USER_CTRL:     0x%02X\n", val);  /* should be 0x10 */

    icm20948_read_reg(dev, REG_REG_BANK_SEL, &val, 1);
    printk("BANK_SEL:      0x%02X\n", val);  /* should be 0x00 */
}


/* --- Exported (Public) Functions --- */

/**
 * @brief Init
 * @remark Initializes IMU with FS range, DLPF, ODR, and INT
 */
int icm20948_init(const struct device *dev)
{
    struct icm20948_data *data = dev->data;
    uint8_t val;
    int ret;

    /* Force first bank select */
    data->current_bank = 0xFF;

    /* Initializing semaphore; given by ISR and taken by fetch*/
    k_sem_init(&data->data_ready_sem, 0, 1);

    /* Device reset */
    val = 0x80;
    ret = icm20948_write_reg(dev, REG_PWR_MGNT_1, &val);
    if (ret < 0) return ret;
    k_msleep(100);

    /* Wake up, select clock */
    val = 0x01;
    ret = icm20948_write_reg(dev, REG_PWR_MGNT_1, &val);
    if (ret < 0) return ret;
    k_msleep(5);

    /* Lock SPI mode / disable I2C */
    val = 0x10;
    ret = icm20948_write_reg(dev, REG_USER_CTRL, &val);
    if (ret < 0) return ret;
    k_msleep(20);

    /* Set FS range */
    ret = icm20948_set_fs_range(dev, 2, 1);
    if (ret < 0) return ret;

    /* Set DLP filter */
    ret = icm20948_set_dlp_filters(dev, 6, 6);
    if (ret < 0) return ret;

    /* Set ODR */
    ret = icm20948_set_odr(dev, 0x0001);
    if (ret < 0) return ret;

    /* Configure INT pin */
    ret = icm20948_configure_interrupt(dev);
    if (ret < 0) return ret;

    return 0;
}

/**
 * @brief Fetch Latest
 * @remark Bypasses ISR and reads latest sample from IMU, returns and caches.
 */
int icm20948_fetch_latest(const struct device *dev, struct icm20948_cached_data *out)
{
    struct icm20948_data *data = dev->data;
    int ret;

    if (!dev || !data) return -EINVAL;

    ret = icm20948_read_sample(dev);
    if (ret < 0) return ret;

    if (out) {
        *out = data->cached_data;
    }
    return 0;
}

int icm20948_wait_and_fetch(const struct device *dev, struct icm20948_cached_data *out)
{
    struct icm20948_data *data = dev->data;
    int ret;

    if (!dev || !data) return -EINVAL;

    ret = k_sem_take(&data->data_ready_sem, K_MSEC(50));
    if (ret < 0) {
        return -ETIMEDOUT;
    }

    ret = icm20948_read_sample(dev);
    if (ret < 0) return ret;

    if (data->cached_data.accel[0].val1 == 0 && data->cached_data.accel[1].val1 == 0 && data->cached_data.accel[2].val1 == 0) {
        icm20948_dump_state(dev);
    }

    if (out) {
        *out = data->cached_data;
    }
    return 0;
}


/* --- Internal (Private) Functions --- */  

/**
 * @brief Read Sample
 * @remark Reads a sample by directly reading from registers
 */
static int icm20948_read_sample(const struct device *dev)
{
    struct icm20948_data *data = dev->data;
    uint8_t buf[12];
    int ret;

    /* Read accel/gyro XYZ (6 + 6 bytes) */
    ret = icm20948_read_reg(dev, REG_ACCEL_XOUT_H, &buf[0], 12);
    if (ret < 0) return ret;

    int16_t ax = (int16_t)sys_get_be16(&buf[0]);
    int16_t ay = (int16_t)sys_get_be16(&buf[2]);
    int16_t az = (int16_t)sys_get_be16(&buf[4]);

    int16_t gx = (int16_t)sys_get_be16(&buf[6]);
    int16_t gy = (int16_t)sys_get_be16(&buf[8]);
    int16_t gz = (int16_t)sys_get_be16(&buf[10]);

    float a_ms2[3] = {
        ((float)ax / data->accel_sensitivity) * 9.80665f,
        ((float)ay / data->accel_sensitivity) * 9.80665f,
        ((float)az / data->accel_sensitivity) * 9.80665f,
    };

    float g_rads[3] = {
        ((float)gx / data->gyro_sensitivity) * ((float)M_PI / 180.0f),
        ((float)gy / data->gyro_sensitivity) * ((float)M_PI / 180.0f),
        ((float)gz / data->gyro_sensitivity) * ((float)M_PI / 180.0f),
    };

    for (int i = 0; i < 3; i++) {
        sensor_value_from_float_safe(&data->cached_data.accel[i], a_ms2[i]);
        sensor_value_from_float_safe(&data->cached_data.gyro[i],  g_rads[i]);
    }

    data->cached_data.timestamp = icm20948_get_timestamp();
    return 0;
}

/**
 * @brief Set FS Range
 * @remark Sets FS range depending on args
 */
static int icm20948_set_fs_range(const struct device *dev, uint8_t gyro_fs, uint8_t accel_fs)
{
    struct icm20948_data *data = dev->data;
    int ret;

    if (gyro_fs > 3 || accel_fs > 3) {
        return -EINVAL;
    }

    ret = icm20948_update_bits(dev, REG_GYRO_CONFIG_1, (0x03 << 1), (gyro_fs << 1));
    if (ret < 0) return ret;

    ret = icm20948_update_bits(dev, REG_ACCEL_CONFIG, (0x03 << 1), (accel_fs << 1));
    if (ret < 0) return ret;

    switch (gyro_fs) {
        case 0: data->gyro_sensitivity = 131.0f; break;
        case 1: data->gyro_sensitivity = 65.5f;  break;
        case 2: data->gyro_sensitivity = 32.8f;  break;
        case 3: data->gyro_sensitivity = 16.4f;  break;
    }

    switch (accel_fs) {
        case 0: data->accel_sensitivity = 16384.0f; break;
        case 1: data->accel_sensitivity = 8192.0f;  break;
        case 2: data->accel_sensitivity = 4096.0f;  break;
        case 3: data->accel_sensitivity = 2048.0f;  break;
    }

    return 0;
}

/**
 * @brief Set ODR
 * @remark Sets ODR depending on args
 */
static int icm20948_set_odr(const struct device *dev, uint8_t divider)
{
    int ret;
    uint8_t val;

    val = (uint8_t)(divider & 0xFF);
    ret = icm20948_write_reg(dev, REG_GYRO_SMPLRT_DIV, &val);
    if (ret < 0) return ret;

    uint8_t accel_msb = 0;
    uint8_t accel_lsb = divider;
    uint8_t one = 1;

    ret = icm20948_write_reg(dev, REG_ACCEL_SMPLRT_DIV_1, &accel_msb);
    if (ret < 0) return ret;

    ret = icm20948_write_reg(dev, REG_ACCEL_SMPLRT_DIV_2, &accel_lsb);
    if (ret < 0) return ret;

    ret = icm20948_write_reg(dev, REG_ODR_ALIGN_EN, &one);
    if (ret < 0) return ret;

    return 0;
}

/**
 * @brief Set DLP Filters
 * @remark Sets DLP filters depending on args
 */
static int icm20948_set_dlp_filters(const struct device *dev, uint8_t gyro_dlpf, uint8_t accel_dlpf)
{
    int ret;

    ret = icm20948_update_bits(dev, REG_GYRO_CONFIG_1, 0x39,
                               (uint8_t)(((gyro_dlpf & 0x07) << 3) | 1));
    if (ret < 0) return ret;

    ret = icm20948_update_bits(dev, REG_ACCEL_CONFIG, 0x39,
                               (uint8_t)(((accel_dlpf & 0x07) << 3) | 1));
    if (ret < 0) return ret;

    return 0;
}

/**
 * @brief Configure Interrupt
 * @remark Configures Interrupt to active-high push-pull
 */
static int icm20948_configure_interrupt(const struct device *dev)
{
    const struct icm20948_config *cfg = dev->config;
    struct icm20948_data *data = dev->data;
    uint8_t val;
    int ret;

    if (!gpio_is_ready_dt(&cfg->int_gpio)) {
        return -ENODEV;
    }

    val = 0x01;
    ret = icm20948_write_reg(dev, REG_INT_ENABLE_1, &val);
    if (ret < 0) return ret;

    /* Configure MCU GPIO as input, rising-edge triggered */
    ret = gpio_pin_configure_dt(&cfg->int_gpio, GPIO_INPUT);
    if (ret < 0) return ret;

    ret = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, GPIO_INT_EDGE_RISING);
    if (ret < 0) return ret;

    /* Register ISR callback — CONTAINER_OF in the ISR recovers data ptr */
    gpio_init_callback(&data->int_cb, icm20948_int_isr, BIT(cfg->int_gpio.pin));
    ret = gpio_add_callback(cfg->int_gpio.port, &data->int_cb);
    if (ret < 0) return ret;

    return 0;
}

/**
 * @brief Interrupt Service Routine
 * @remark Gives semaphore to unblock icm20948_wait_and_fetch
 */
static void icm20948_int_isr(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(pins);

    struct icm20948_data *data =
        CONTAINER_OF(cb, struct icm20948_data, int_cb);

    k_sem_give(&data->data_ready_sem);
}

/* --- Inline Helpers --- */

static inline void sensor_value_from_float_safe(struct sensor_value *out, float x)
{
    /* Zephyr convention: val1 is integer part, val2 is fractional in 1e-6 */
    int32_t val1 = (int32_t)x;
    float frac = x - (float)val1;

    int32_t val2 = (int32_t)lrintf(frac * 1000000.0f);

    /* Normalize in case rounding pushed us to +/- 1e6 */
    if (val2 >= 1000000) { val1 += 1; val2 -= 1000000; }
    if (val2 <= -1000000) { val1 -= 1; val2 += 1000000; }

    out->val1 = val1;
    out->val2 = val2;
}

static inline uint64_t icm20948_get_timestamp(void)
{
    return k_uptime_get();
}