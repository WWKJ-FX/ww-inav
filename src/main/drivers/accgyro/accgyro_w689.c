/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * INAV is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with INAV.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if defined(USE_IMU_W689)

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/bus.h"

#include "drivers/sensor.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_w689.h"

typedef enum {
    W689_REG_WHO_AM_I        = 0x01,
    W689_REG_COM_CONF        = 0x04,
    W689_REG_INT1_OUT_SEL1   = 0x05,
    W689_REG_INT1_OUT_SEL2   = 0x06,
    W689_REG_INT2_OUT_SEL1   = 0x07,
    W689_REG_INT2_OUT_SEL2   = 0x08,
    W689_REG_DATA_STAT       = 0x0B,
    W689_REG_ACC_XH          = 0x0C,
    W689_REG_FIFO_CFG0       = 0x1C,
    W689_REG_FIFO_CFG1       = 0x1D,
    W689_REG_AOI1_CFG        = 0x30,
    W689_REG_AOI1_THS        = 0x32,
    W689_REG_AOI1_DURATION   = 0x33,
    W689_REG_ACC_CONF        = 0x40,
    W689_REG_ACC_RANGE       = 0x41,
    W689_REG_GYR_CONF        = 0x42,
    W689_REG_GYR_RANGE       = 0x43,
    W689_REG_SOFT_RST        = 0x4A,
    W689_REG_I2C_UN          = 0x6F,
    W689_REG_PWR_CTRL        = 0x7D,
    W689_REG_SEG_SEL         = 0x7F,
} w689Register_e;

typedef enum {
    W689_ACC_RANGE_16G       = 0x03,
} w689AccRange_e;

typedef enum {
    W689_GYR_RANGE_2000DPS   = 0x00,
} w689GyroRange_e;

#define W689_CHIP_MAGIC                    0x0689
#define W689_WHO_AM_I_VALUE                0x6A

#define W689_COM_CONF_BDU                  (1U << 6)
#define W689_COM_CONF_ADDR_AUTO            (1U << 4)
#define W689_COM_CONF_BOOT                 (1U << 7)

#define W689_DATA_STAT_GYR_CONF_ERR        (1U << 5)
#define W689_DATA_STAT_ACC_CONF_ERR        (1U << 4)
#define W689_DATA_STAT_GYR_DRDY            (1U << 1)

#define W689_PWR_CTRL_TEMP_ENABLE          (1U << 3)
#define W689_PWR_CTRL_ACC_ENABLE           (1U << 2)
#define W689_PWR_CTRL_GYR_ENABLE           (1U << 1)
#define W689_PWR_CTRL_DISABLE_ALL          0x00
#define W689_PWR_CTRL_ACCGYR_ENABLE        (W689_PWR_CTRL_TEMP_ENABLE | W689_PWR_CTRL_ACC_ENABLE | W689_PWR_CTRL_GYR_ENABLE)

#define W689_SEG_MAIN                      0x00
#define W689_SEG_I2C_SPI                   0x83
#define W689_SEG_DIG_CTRL                  0x8C
#define W689_I2C_DISABLE                   0xB4

#define W689_SOFT_RESET_CMD                0xA5
#define W689_SPI_PREPARE_CMD               0x66
#define W689_SPI_PREPARE_CLEAR             0x00

#define W689_ACC_FILTER_PERF               (1U << 7)
#define W689_ACC_BWP_NORM_AVG4             (2U << 4)
#define W689_ACC_ODR_1600HZ                0x0C
#define W689_GYR_FILTER_PERF               (1U << 7)
#define W689_GYR_BWP_OSR4_AVG1             (0U << 4)
#define W689_GYR_ODR_3200HZ                0x0D

#define W689_DEFAULT_COM_CONF              (W689_COM_CONF_BDU | W689_COM_CONF_ADDR_AUTO)
#define W689_DEFAULT_ACC_CONF              (W689_ACC_FILTER_PERF | W689_ACC_BWP_NORM_AVG4 | W689_ACC_ODR_1600HZ)
#define W689_DEFAULT_GYR_CONF              (W689_GYR_FILTER_PERF | W689_GYR_BWP_OSR4_AVG1 | W689_GYR_ODR_3200HZ)
#define W689_FIFO_DISABLED                 0x00
#define W689_FIFO_BYPASS                   0x00

#define W689_ACCEL_SSVT_16G                2048
#define W689_GYRO_SSVT_2000DPS             16.4f
#define W689_GYRO_RATE_HZ                  3200U
#define W689_IMU_BURST_LENGTH              12U

#define W689_POWERUP_DELAY_MS              20U
#define W689_RESET_DELAY_MS                200U
#define W689_CONFIG_SETTLE_MS              2U
#define W689_ENABLE_SETTLE_MS              250U

typedef struct __attribute__ ((__packed__)) w689ContextData_s {
    uint16_t chipMagicNumber;
    uint8_t lastReadStatus;
    uint8_t accCacheValid;
    uint8_t accRaw[6];
    uint8_t gyroRaw[6];
} w689ContextData_t;

STATIC_ASSERT(sizeof(w689ContextData_t) < BUS_SCRATCHPAD_MEMORY_SIZE, busDevice_scratchpad_memory_too_small);

static void w689WriteRegisterBlind(const busDevice_t *busDev, uint8_t reg, uint8_t value)
{
    busWrite(busDev, reg, value);
    delayMicroseconds(50);
}

static bool w689WriteRegisterVerified(const busDevice_t *busDev, uint8_t reg, uint8_t value)
{
    uint8_t readback;

    for (unsigned i = 0; i < 5; i++) {
        if (!busWrite(busDev, reg, value)) {
            continue;
        }
        if (busRead(busDev, reg, &readback) && readback == value) {
            return true;
        }
    }

    return false;
}

static void w689SelectSegment(const busDevice_t *busDev, uint8_t segment)
{
    w689WriteRegisterBlind(busDev, W689_REG_SEG_SEL, segment);
    delay(W689_CONFIG_SETTLE_MS);
}

static void w689PrepareSpiMode(const busDevice_t *busDev)
{
    w689SelectSegment(busDev, W689_SEG_MAIN);
    w689WriteRegisterBlind(busDev, W689_REG_SOFT_RST, W689_SPI_PREPARE_CMD);
    delay(W689_CONFIG_SETTLE_MS);

    w689SelectSegment(busDev, W689_SEG_I2C_SPI);
    w689WriteRegisterBlind(busDev, W689_REG_I2C_UN, W689_I2C_DISABLE);
    w689WriteRegisterBlind(busDev, W689_REG_I2C_UN, W689_I2C_DISABLE);
    delay(W689_CONFIG_SETTLE_MS);

    w689SelectSegment(busDev, W689_SEG_MAIN);
    w689WriteRegisterBlind(busDev, W689_REG_SOFT_RST, W689_SPI_PREPARE_CLEAR);
    delay(W689_CONFIG_SETTLE_MS);
}

static bool w689PowerDown(const busDevice_t *busDev)
{
    w689SelectSegment(busDev, W689_SEG_MAIN);

    if (!w689WriteRegisterVerified(busDev, W689_REG_PWR_CTRL, W689_PWR_CTRL_DISABLE_ALL)) {
        return false;
    }

    delay(W689_CONFIG_SETTLE_MS);
    return true;
}

static bool w689SoftReset(const busDevice_t *busDev)
{
    uint8_t id = 0;

    w689SelectSegment(busDev, W689_SEG_MAIN);
    w689WriteRegisterBlind(busDev, W689_REG_COM_CONF, W689_COM_CONF_BOOT);
    w689WriteRegisterBlind(busDev, W689_REG_SOFT_RST, W689_SOFT_RESET_CMD);
    w689WriteRegisterBlind(busDev, W689_REG_SOFT_RST, W689_SOFT_RESET_CMD);
    delay(W689_RESET_DELAY_MS);

    w689PrepareSpiMode(busDev);

    return busRead(busDev, W689_REG_WHO_AM_I, &id) && id == W689_WHO_AM_I_VALUE;
}

static bool w689HardwareInit(busDevice_t *busDev)
{
    uint8_t id = 0;

    delay(W689_POWERUP_DELAY_MS);
    w689PrepareSpiMode(busDev);

    if (!busRead(busDev, W689_REG_WHO_AM_I, &id) || id != W689_WHO_AM_I_VALUE) {
        return false;
    }

    if (!w689PowerDown(busDev)) {
        return false;
    }

    return w689SoftReset(busDev);
}

static bool w689DeviceDetect(busDevice_t *busDev)
{
    uint8_t id = 0;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    for (unsigned i = 0; i < 5; i++) {
        w689PrepareSpiMode(busDev);
        if (busRead(busDev, W689_REG_WHO_AM_I, &id) && id == W689_WHO_AM_I_VALUE) {
            return true;
        }
        delay(10);
    }

    return false;
}

static bool w689Configure(busDevice_t *busDev)
{
    w689SelectSegment(busDev, W689_SEG_MAIN);

    w689WriteRegisterBlind(busDev, W689_REG_PWR_CTRL, W689_PWR_CTRL_ACCGYR_ENABLE);
    delay(5);
    w689WriteRegisterBlind(busDev, W689_REG_PWR_CTRL, W689_PWR_CTRL_ACCGYR_ENABLE);
    delay(W689_ENABLE_SETTLE_MS);

    w689WriteRegisterBlind(busDev, W689_REG_AOI1_CFG, 0x00);
    w689WriteRegisterBlind(busDev, W689_REG_AOI1_THS, 0xFF);
    w689WriteRegisterBlind(busDev, W689_REG_AOI1_DURATION, 0xFF);
    w689WriteRegisterBlind(busDev, W689_REG_INT1_OUT_SEL1, 0x00);
    w689WriteRegisterBlind(busDev, W689_REG_INT1_OUT_SEL2, 0x00);
    w689WriteRegisterBlind(busDev, W689_REG_INT2_OUT_SEL1, 0x00);
    w689WriteRegisterBlind(busDev, W689_REG_INT2_OUT_SEL2, 0x00);
    w689WriteRegisterBlind(busDev, W689_REG_FIFO_CFG0, W689_FIFO_DISABLED);
    w689WriteRegisterBlind(busDev, W689_REG_FIFO_CFG1, W689_FIFO_BYPASS);

    w689WriteRegisterBlind(busDev, W689_REG_ACC_CONF, W689_DEFAULT_ACC_CONF);
    delay(W689_CONFIG_SETTLE_MS);
    w689WriteRegisterBlind(busDev, W689_REG_ACC_RANGE, W689_ACC_RANGE_16G);

    w689WriteRegisterBlind(busDev, W689_REG_GYR_CONF, W689_DEFAULT_GYR_CONF);
    delay(W689_CONFIG_SETTLE_MS);
    w689WriteRegisterBlind(busDev, W689_REG_GYR_RANGE, W689_GYR_RANGE_2000DPS);
    w689WriteRegisterBlind(busDev, W689_REG_GYR_RANGE, W689_GYR_RANGE_2000DPS);

    w689WriteRegisterBlind(busDev, W689_REG_COM_CONF, W689_DEFAULT_COM_CONF);
    delay(W689_CONFIG_SETTLE_MS);

    w689SelectSegment(busDev, W689_SEG_DIG_CTRL);
    uint8_t digCtrl = 0;
    if (busRead(busDev, 0x30, &digCtrl)) {
        digCtrl &= ~0x03;
        w689WriteRegisterBlind(busDev, 0x30, digCtrl);
    }

    w689SelectSegment(busDev, W689_SEG_MAIN);
    return true;
}

static bool w689ReadBurstToScratchpad(busDevice_t *busDev)
{
    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);
    uint8_t status = 0;

    ctx->accCacheValid = false;
    ctx->lastReadStatus = false;

    if (!busRead(busDev, W689_REG_DATA_STAT, &status)) {
        return false;
    }

    if (status & (W689_DATA_STAT_GYR_CONF_ERR | W689_DATA_STAT_ACC_CONF_ERR)) {
        return false;
    }

    if (!(status & W689_DATA_STAT_GYR_DRDY)) {
        return false;
    }

    uint8_t frame[W689_IMU_BURST_LENGTH];
    ctx->lastReadStatus = busReadBuf(busDev, W689_REG_ACC_XH, frame, sizeof(frame));
    if (ctx->lastReadStatus) {
        memcpy(ctx->accRaw, &frame[0], sizeof(ctx->accRaw));
        memcpy(ctx->gyroRaw, &frame[6], sizeof(ctx->gyroRaw));
    }
    ctx->accCacheValid = ctx->lastReadStatus;

    return ctx->lastReadStatus;
}

static void w689AccAndGyroInit(gyroDev_t *gyro)
{
    busDevice_t *busDev = gyro->busDev;
    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);

    gyro->sampleRateIntervalUs = 1000000U / W689_GYRO_RATE_HZ;

    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    if (!w689HardwareInit(busDev)) {
        return;
    }

    if (!w689Configure(busDev)) {
        return;
    }

    busSetSpeed(busDev, BUS_SPEED_STANDARD);
}

static void w689AccInit(accDev_t *acc)
{
    acc->acc_1G = W689_ACCEL_SSVT_16G;
}

static bool w689GyroRead(gyroDev_t *gyro)
{
    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);

    if (!w689ReadBurstToScratchpad(gyro->busDev)) {
        return false;
    }

    gyro->gyroADCRaw[X] = (float) int16_val_big_endian(ctx->gyroRaw, 0);
    gyro->gyroADCRaw[Y] = (float) int16_val_big_endian(ctx->gyroRaw, 1);
    gyro->gyroADCRaw[Z] = (float) int16_val_big_endian(ctx->gyroRaw, 2);

    return true;
}

static bool w689AccRead(accDev_t *acc)
{
    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);

    if (!ctx->accCacheValid) {
        if (!w689ReadBurstToScratchpad(acc->busDev)) {
            return false;
        }
    }

    acc->ADCRaw[X] = (float) int16_val_big_endian(ctx->accRaw, 0);
    acc->ADCRaw[Y] = (float) int16_val_big_endian(ctx->accRaw, 1);
    acc->ADCRaw[Z] = (float) int16_val_big_endian(ctx->accRaw, 2);

    return true;
}

bool w689AccDetect(accDev_t *acc)
{
    acc->busDev = busDeviceOpen(BUSTYPE_SPI, DEVHW_W689, acc->imuSensorToUse);
    if (acc->busDev == NULL) {
        return false;
    }

    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);
    if (ctx->chipMagicNumber != W689_CHIP_MAGIC) {
        return false;
    }

    acc->initFn = w689AccInit;
    acc->readFn = w689AccRead;
    acc->accAlign = acc->busDev->param;

    return true;
}

bool w689GyroDetect(gyroDev_t *gyro)
{
    gyro->busDev = busDeviceInit(BUSTYPE_SPI, DEVHW_W689, gyro->imuSensorToUse, OWNER_MPU);
    if (gyro->busDev == NULL) {
        return false;
    }

    if (!w689DeviceDetect(gyro->busDev)) {
        busDeviceDeInit(gyro->busDev);
        return false;
    }

    w689ContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);
    ctx->chipMagicNumber = W689_CHIP_MAGIC;
    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    gyro->initFn = w689AccAndGyroInit;
    gyro->readFn = w689GyroRead;
    gyro->intStatusFn = gyroCheckDataReady;
    gyro->scale = 1.0f / W689_GYRO_SSVT_2000DPS;
    gyro->gyroAlign = gyro->busDev->param;

    return true;
}

#endif
