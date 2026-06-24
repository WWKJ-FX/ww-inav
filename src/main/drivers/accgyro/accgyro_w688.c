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

#include "platform.h"

#if defined(USE_IMU_W688)

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/bus.h"

#include "drivers/sensor.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_w688.h"

typedef enum {
    W688_REG_WHO_AM_I      = 0x00,
    W688_REG_CTRL1         = 0x02,
    W688_REG_CTRL2         = 0x03,
    W688_REG_CTRL3         = 0x04,
    W688_REG_CTRL5         = 0x06,
    W688_REG_CTRL7         = 0x08,
    W688_REG_CTRL9         = 0x0A,
    W688_REG_STATUS0       = 0x2E,
    W688_REG_AX_L          = 0x35,
    W688_REG_COD_STATUS    = 0x46,
    W688_REG_RESET_DONE    = 0x4D,
    W688_REG_RESET         = 0x60,
} w688Register_e;

typedef enum {
    W688_DISABLE_ALL       = 0x00,
    W688_ACC_ENABLE        = 0x01,
    W688_GYR_ENABLE        = 0x02,
    W688_ACCGYR_ENABLE     = W688_ACC_ENABLE | W688_GYR_ENABLE,
} w688SensorEnable_e;

typedef enum {
    W688_ACC_RANGE_16G     = 0x03 << 4,
} w688AccRange_e;

typedef enum {
    W688_ACC_ODR_3587HZ    = 0x01,
    W688_ACC_ODR_1793HZ    = 0x02,
    W688_ACC_ODR_896HZ     = 0x03,
    W688_ACC_ODR_448HZ     = 0x04,
    W688_ACC_ODR_224HZ     = 0x05,
    W688_ACC_ODR_112HZ     = 0x06,
} w688AccOdr_e;

typedef enum {
    W688_GYR_RANGE_2048DPS = 0x07 << 4,
} w688GyroRange_e;

typedef enum {
    W688_GYR_ODR_3587HZ    = 0x01,
    W688_GYR_ODR_1793HZ    = 0x02,
    W688_GYR_ODR_896HZ     = 0x03,
    W688_GYR_ODR_448HZ     = 0x04,
    W688_GYR_ODR_224HZ     = 0x05,
    W688_GYR_ODR_112HZ     = 0x06,
} w688GyroOdr_e;

#define W688_CHIP_MAGIC                    0x0688
#define W688_WHO_AM_I_VALUE                0x05
#define W688_RESET_DONE_VALUE              0x80
#define W688_SOFT_RESET_CMD                0xB0

#define W688_CTRL1_ADDR_AI_EN              (1U << 6)
#define W688_CTRL1_BE                      (1U << 5)
#define W688_CTRL5_ACC_LPF_ENABLE          (1U << 0)
#define W688_CTRL5_ACC_LPF_MODE_3          (0x03U << 1)
#define W688_CTRL5_GYR_LPF_ENABLE          (1U << 4)
#define W688_CTRL5_GYR_LPF_MODE_3          (0x03U << 5)

#define W688_CTRL9_CMD_ACK                 0x00
#define W688_CTRL9_CMD_ON_DEMAND_CALI      0xA2
#define W688_COD_STATUS_OK                 0x00

#define W688_GYRO_AVAIL_FLAG               (1U << 0)

#define W688_POWERUP_DELAY_MS              20U
#define W688_RESET_DELAY_MS                20U
#define W688_MAX_RESET_RETRIES             5U
#define W688_RESET_POLL_COUNT              200U
#define W688_CTRL9_ACK_DELAY_MS            10U
#define W688_ON_DEMAND_CALI_DELAY_MS       2000U
#define W688_IMU_BURST_LENGTH              12U

#define W688_DEFAULT_CTRL1                 (W688_CTRL1_ADDR_AI_EN | W688_CTRL1_BE)
#define W688_DEFAULT_CTRL5                 (W688_CTRL5_ACC_LPF_ENABLE | W688_CTRL5_ACC_LPF_MODE_3 | W688_CTRL5_GYR_LPF_ENABLE | W688_CTRL5_GYR_LPF_MODE_3)

#define W688_ACCEL_SSVT_16G                2048
#define W688_GYRO_SSVT_2048DPS             16.0f

typedef struct __attribute__ ((__packed__)) w688ContextData_s {
    uint16_t chipMagicNumber;
    uint8_t lastReadStatus;
    uint8_t accCacheValid;
    uint8_t accRaw[6];
    uint8_t gyroRaw[6];
} w688ContextData_t;

STATIC_ASSERT(sizeof(w688ContextData_t) < BUS_SCRATCHPAD_MEMORY_SIZE, busDevice_scratchpad_memory_too_small);

static const gyroFilterAndRateConfig_t w688GyroConfigs[] = {
    { GYRO_LPF_256HZ,   3587,   { W688_GYR_ODR_3587HZ, W688_ACC_ODR_3587HZ } },
    { GYRO_LPF_256HZ,   1793,   { W688_GYR_ODR_1793HZ, W688_ACC_ODR_1793HZ } },
    { GYRO_LPF_256HZ,    896,   { W688_GYR_ODR_896HZ,  W688_ACC_ODR_896HZ } },
    { GYRO_LPF_256HZ,    448,   { W688_GYR_ODR_448HZ,  W688_ACC_ODR_448HZ } },
    { GYRO_LPF_256HZ,    224,   { W688_GYR_ODR_224HZ,  W688_ACC_ODR_224HZ } },
    { GYRO_LPF_256HZ,    112,   { W688_GYR_ODR_112HZ,  W688_ACC_ODR_112HZ } },
};

static void w688WriteRegisterBlind(const busDevice_t *busDev, uint8_t reg, uint8_t value)
{
    busWrite(busDev, reg, value);
    delayMicroseconds(50);
}

static bool w688WriteRegisterVerified(const busDevice_t *busDev, uint8_t reg, uint8_t value)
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

static bool w688DeviceDetect(busDevice_t *busDev)
{
    uint8_t id = 0;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    for (unsigned i = 0; i < 5; i++) {
        if (busRead(busDev, W688_REG_WHO_AM_I, &id) && id == W688_WHO_AM_I_VALUE) {
            return true;
        }
        delay(10);
    }

    return false;
}

static bool w688ResetAndWait(busDevice_t *busDev)
{
    uint8_t status = 0;
    uint8_t id = 0;

    delay(W688_POWERUP_DELAY_MS);

    for (unsigned attempt = 0; attempt < W688_MAX_RESET_RETRIES; attempt++) {
        w688WriteRegisterBlind(busDev, W688_REG_RESET, W688_SOFT_RESET_CMD);
        delay(W688_RESET_DELAY_MS);

        for (unsigned poll = 0; poll < W688_RESET_POLL_COUNT; poll++) {
            if (busRead(busDev, W688_REG_RESET_DONE, &status) && status == W688_RESET_DONE_VALUE) {
                return true;
            }
            delay(1);
        }

        if (busRead(busDev, W688_REG_WHO_AM_I, &id) && id == W688_WHO_AM_I_VALUE) {
            return true;
        }
    }

    return false;
}

static bool w688OnDemandGyroGainCalibration(busDevice_t *busDev)
{
    uint8_t codStatus = 0xFF;

    w688WriteRegisterBlind(busDev, W688_REG_CTRL7, W688_DISABLE_ALL);
    delay(2);

    w688WriteRegisterBlind(busDev, W688_REG_CTRL9, W688_CTRL9_CMD_ON_DEMAND_CALI);
    delay(W688_ON_DEMAND_CALI_DELAY_MS);

    w688WriteRegisterBlind(busDev, W688_REG_CTRL9, W688_CTRL9_CMD_ACK);
    delay(W688_CTRL9_ACK_DELAY_MS);

    return busRead(busDev, W688_REG_COD_STATUS, &codStatus) && codStatus == W688_COD_STATUS_OK;
}

static bool w688Configure(busDevice_t *busDev, const gyroFilterAndRateConfig_t *config)
{
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL7, W688_DISABLE_ALL)) {
        return false;
    }
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL1, W688_DEFAULT_CTRL1)) {
        return false;
    }
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL2, W688_ACC_RANGE_16G | config->gyroConfigValues[1])) {
        return false;
    }
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL3, W688_GYR_RANGE_2048DPS | config->gyroConfigValues[0])) {
        return false;
    }
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL5, W688_DEFAULT_CTRL5)) {
        return false;
    }
    if (!w688WriteRegisterVerified(busDev, W688_REG_CTRL7, W688_ACCGYR_ENABLE)) {
        return false;
    }

    delay(2);
    return true;
}

static bool w688ReadBurstToScratchpad(busDevice_t *busDev)
{
    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);
    uint8_t status = 0;

    ctx->accCacheValid = false;
    ctx->lastReadStatus = false;

    if (!busRead(busDev, W688_REG_STATUS0, &status)) {
        return false;
    }

    if (!(status & W688_GYRO_AVAIL_FLAG)) {
        return false;
    }

    ctx->lastReadStatus = busReadBuf(busDev, W688_REG_AX_L, ctx->accRaw, W688_IMU_BURST_LENGTH);
    ctx->accCacheValid = ctx->lastReadStatus;

    return ctx->lastReadStatus;
}

static void w688AccAndGyroInit(gyroDev_t *gyro)
{
    busDevice_t *busDev = gyro->busDev;
    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);
    const gyroFilterAndRateConfig_t *config = chooseGyroConfig(gyro->lpf, 1000000 / gyro->requestedSampleIntervalUs,
        &w688GyroConfigs[0], ARRAYLEN(w688GyroConfigs));

    gyro->sampleRateIntervalUs = (1000000U + (config->gyroRateHz / 2U)) / config->gyroRateHz;

    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    if (!w688ResetAndWait(busDev)) {
        return;
    }

    (void)w688OnDemandGyroGainCalibration(busDev);

    if (!w688Configure(busDev, config)) {
        return;
    }

    busSetSpeed(busDev, BUS_SPEED_STANDARD);
}

static void w688AccInit(accDev_t *acc)
{
    acc->acc_1G = W688_ACCEL_SSVT_16G;
}

static bool w688GyroRead(gyroDev_t *gyro)
{
    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);

    if (!w688ReadBurstToScratchpad(gyro->busDev)) {
        return false;
    }

    gyro->gyroADCRaw[X] = (float) int16_val_little_endian(ctx->gyroRaw, 0);
    gyro->gyroADCRaw[Y] = (float) int16_val_little_endian(ctx->gyroRaw, 1);
    gyro->gyroADCRaw[Z] = (float) int16_val_little_endian(ctx->gyroRaw, 2);

    return true;
}

static bool w688AccRead(accDev_t *acc)
{
    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);

    if (!ctx->accCacheValid) {
        if (!w688ReadBurstToScratchpad(acc->busDev)) {
            return false;
        }
    }

    acc->ADCRaw[X] = (float) int16_val_little_endian(ctx->accRaw, 0);
    acc->ADCRaw[Y] = (float) int16_val_little_endian(ctx->accRaw, 1);
    acc->ADCRaw[Z] = (float) int16_val_little_endian(ctx->accRaw, 2);

    return true;
}

bool w688AccDetect(accDev_t *acc)
{
    acc->busDev = busDeviceOpen(BUSTYPE_SPI, DEVHW_W688, acc->imuSensorToUse);
    if (acc->busDev == NULL) {
        return false;
    }

    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);
    if (ctx->chipMagicNumber != W688_CHIP_MAGIC) {
        return false;
    }

    acc->initFn = w688AccInit;
    acc->readFn = w688AccRead;
    acc->accAlign = acc->busDev->param;

    return true;
}

bool w688GyroDetect(gyroDev_t *gyro)
{
    gyro->busDev = busDeviceInit(BUSTYPE_SPI, DEVHW_W688, gyro->imuSensorToUse, OWNER_MPU);
    if (gyro->busDev == NULL) {
        return false;
    }

    if (!w688DeviceDetect(gyro->busDev)) {
        busDeviceDeInit(gyro->busDev);
        return false;
    }

    w688ContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);
    ctx->chipMagicNumber = W688_CHIP_MAGIC;
    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    gyro->initFn = w688AccAndGyroInit;
    gyro->readFn = w688GyroRead;
    gyro->intStatusFn = gyroCheckDataReady;
    gyro->scale = 1.0f / W688_GYRO_SSVT_2048DPS;
    gyro->gyroAlign = gyro->busDev->param;

    return true;
}

#endif
