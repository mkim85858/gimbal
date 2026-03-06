/**
 * @file icm20948_bus.c
 * @brief Core SPI driver for ICM20948
 */

#include "icm20948.h"
#include "icm20948_bus.h"
#include "icm20948_regs.h"

#include <string.h>
#include <errno.h>

/* --- Private Macros & Constants --- */
#define SPI_READ_BIT 0x80
#define ICM20948_RD_CHUNK 64

/* --- Private Variables (File Scope) --- */

/* --- Private Function Prototypes (Forward Declarations) --- */
static int icm20948_switch_bank(const struct device* dev, uint8_t bank);

/* --- Exported (Public) Functions --- */

/**
 * @brief Read Register
 * @remark Reads from register(s) in the ICM20948
 */
int icm20948_read_reg(const struct device* dev, uint16_t reg, uint8_t* val, size_t len) 
{
    if (!dev || !val) {
        return -EINVAL;
    }
    if (len == 0) {
        return 0;
    }

    const struct icm20948_config *cfg = dev->config;

    uint8_t bank = (uint8_t)(reg >> 8);
    int ret = icm20948_switch_bank(dev, bank);
    if (ret < 0) {
        return ret;
    }

    const uint8_t reg_low = (uint8_t)(reg & 0xFF);
    if ((size_t)reg_low + len - 1U > 0xFFU) {
        return -EINVAL;
    }

    uint8_t dummy[ICM20948_RD_CHUNK];
    memset(dummy, 0x00, sizeof(dummy));

    size_t offset = 0;
    while (offset < len) {
        size_t remaining = len - offset;
        size_t chunk = (remaining > ICM20948_RD_CHUNK) ? ICM20948_RD_CHUNK : remaining;

        uint8_t addr = (uint8_t)(reg_low + offset) | SPI_READ_BIT;

        struct spi_buf tx_buf[2] = {
            {.buf = &addr, .len = 1},
            {.buf = dummy, .len = chunk},
        };
        struct spi_buf_set tx = {.buffers = tx_buf, .count = 2};

        uint8_t discard = 0;
        struct spi_buf rx_buf[2] = {
            {.buf = &discard, .len = 1},
            {.buf = val + offset, .len = chunk},
        };
        struct spi_buf_set rx = {.buffers = rx_buf, .count = 2};

        ret = spi_transceive_dt(&cfg->spi, &tx, &rx);
        if (ret < 0) {
            return ret;
        }
        offset += chunk;
    }
    return 0;
}

/**
 * @brief Write Register
 * @remark Writes a single specified register in the ICM20948
 */
int icm20948_write_reg(const struct device *dev, uint16_t reg, const uint8_t *val)
{
    if (!dev || !val) {
        return -EINVAL;
    }

    const struct icm20948_config *cfg = dev->config;

    uint8_t bank = (uint8_t)(reg >> 8);
    int ret = icm20948_switch_bank(dev, bank);
    if (ret < 0) {
        return ret;
    }

    uint8_t reg_low = (uint8_t)(reg & 0xFF) & ~SPI_READ_BIT;

    struct spi_buf tx_buf[2] = {
        {.buf = &reg_low, .len = 1},
        {.buf = (void*)val, .len = 1}
    };
    struct spi_buf_set tx = {.buffers = tx_buf, .count = 2};

    ret = spi_write_dt(&cfg->spi, &tx);
    return ret;
}

/**
 * @brief Update Register Bits
 * @remark Updates specific bits in a register using read-modify-write
 */
int icm20948_update_bits(const struct device *dev, uint16_t reg, uint8_t mask, uint8_t value)
{
    uint8_t buf;
    int ret;

    ret = icm20948_read_reg(dev, reg, &buf, 1);
    if (ret < 0) {
        return ret;
    }

    buf = (buf & ~mask) | (value & mask);
    return icm20948_write_reg(dev, reg, &buf);
}

/* --- Internal (Private) Functions --- */  

/**
 * @brief Switch Banks
 * @remark Switches to designated register bank
 */
static int icm20948_switch_bank(const struct device* dev, uint8_t bank) 
{
    const struct icm20948_config *cfg = dev->config;
    struct icm20948_data *data = dev->data;

    bank &= 0x03;
    if (bank == data->current_bank) {
        return 0;
    }
    uint8_t buffer[2] = {REG_REG_BANK_SEL, (uint8_t)(bank << 4)};
    struct spi_buf tx_buf = {.buf = buffer, .len = sizeof(buffer)};
    struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
    
    int ret = spi_write_dt(&cfg->spi, &tx);
    if (ret == 0) {
        data->current_bank = bank;
    }
    else {
        data->current_bank = 0xFF;
    }
    return ret;
}