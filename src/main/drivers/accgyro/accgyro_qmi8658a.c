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

#if defined(USE_IMU_QMI8658A)

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/bus.h"

#include "drivers/sensor.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_qmi8658a.h"

typedef enum {
    QMI8658A_REG_WHO_AM_I      = 0x00,
    QMI8658A_REG_CTRL1         = 0x02,
    QMI8658A_REG_CTRL2         = 0x03,
    QMI8658A_REG_CTRL3         = 0x04,
    QMI8658A_REG_CTRL5         = 0x06,
    QMI8658A_REG_CTRL7         = 0x08,
    QMI8658A_REG_STATUSINT     = 0x2D,
    QMI8658A_REG_AX_L          = 0x35,
    QMI8658A_REG_RESET_DONE    = 0x4D,
    QMI8658A_REG_RESET         = 0x60,
} qmi8658aRegister_e;

typedef enum {
    QMI8658A_ACC_RANGE_16G     = 0x03 << 4,
} qmi8658aAccRange_e;

typedef enum {
    QMI8658A_ACC_ODR_896HZ     = 0x03,
    QMI8658A_ACC_ODR_448HZ     = 0x04,
    QMI8658A_ACC_ODR_224HZ     = 0x05,
    QMI8658A_ACC_ODR_112HZ     = 0x06,
} qmi8658aAccOdr_e;

typedef enum {
    QMI8658A_GYR_RANGE_2048DPS = 0x07 << 4,
} qmi8658aGyroRange_e;

typedef enum {
    QMI8658A_GYR_ODR_7174HZ    = 0x00,
    QMI8658A_GYR_ODR_3587HZ    = 0x01,
    QMI8658A_GYR_ODR_1793HZ    = 0x02,
    QMI8658A_GYR_ODR_896HZ     = 0x03,
    QMI8658A_GYR_ODR_448HZ     = 0x04,
    QMI8658A_GYR_ODR_224HZ     = 0x05,
    QMI8658A_GYR_ODR_112HZ     = 0x06,
} qmi8658aGyroOdr_e;

#define QMI8658A_CHIP_MAGIC                0x8658
#define QMI8658A_WHO_AM_I_VALUE            0x05
#define QMI8658A_RESET_DONE_VALUE          0x80
#define QMI8658A_SOFT_RESET_CMD            0xB0

#define QMI8658A_CTRL1_ADDR_AI_EN          (1U << 6)
#define QMI8658A_CTRL1_BE                  (1U << 5)
#define QMI8658A_CTRL5_ACC_LPF_ENABLE      (1U << 0)
#define QMI8658A_CTRL5_ACC_LPF_MODE_3      (0x03U << 1)
#define QMI8658A_CTRL5_GYR_LPF_ENABLE      (1U << 4)
#define QMI8658A_CTRL5_GYR_LPF_MODE_3      (0x03U << 5)
#define QMI8658A_CTRL7_ACC_ENABLE          (1U << 0)
#define QMI8658A_CTRL7_GYR_ENABLE          (1U << 1)
#define QMI8658A_CTRL7_SYNCSAMPLE          (1U << 7)

#define QMI8658A_STATUSINT_LOCKED          (1U << 1)
#define QMI8658A_STATUSINT_AVAIL           (1U << 0)

#define QMI8658A_POWERUP_DELAY_MS          20U
#define QMI8658A_RESET_DELAY_MS            20U
#define QMI8658A_MAX_RESET_RETRIES         5U
#define QMI8658A_RESET_POLL_COUNT          200U
#define QMI8658A_DATA_LOCK_DELAY_US        2U
#define QMI8658A_IMU_BURST_LENGTH          12U

#define QMI8658A_DEFAULT_CTRL1             (QMI8658A_CTRL1_ADDR_AI_EN | QMI8658A_CTRL1_BE)
#define QMI8658A_DEFAULT_CTRL5             (QMI8658A_CTRL5_ACC_LPF_ENABLE | QMI8658A_CTRL5_ACC_LPF_MODE_3 | QMI8658A_CTRL5_GYR_LPF_ENABLE | QMI8658A_CTRL5_GYR_LPF_MODE_3)
#define QMI8658A_DEFAULT_ENABLE            (QMI8658A_CTRL7_SYNCSAMPLE | QMI8658A_CTRL7_ACC_ENABLE | QMI8658A_CTRL7_GYR_ENABLE)

typedef struct __attribute__ ((__packed__)) qmi8658aContextData_s {
    uint16_t chipMagicNumber;
    uint8_t lastReadStatus;
    uint8_t accCacheValid;
    uint8_t accRaw[6];
    uint8_t gyroRaw[6];
} qmi8658aContextData_t;

STATIC_ASSERT(sizeof(qmi8658aContextData_t) < BUS_SCRATCHPAD_MEMORY_SIZE, busDevice_scratchpad_memory_too_small);

static const gyroFilterAndRateConfig_t qmi8658aGyroConfigs[] = {
    { GYRO_LPF_256HZ,   7174,   { QMI8658A_GYR_ODR_7174HZ, QMI8658A_ACC_ODR_896HZ } },
    { GYRO_LPF_256HZ,   3587,   { QMI8658A_GYR_ODR_3587HZ, QMI8658A_ACC_ODR_896HZ } },
    { GYRO_LPF_256HZ,   1793,   { QMI8658A_GYR_ODR_1793HZ, QMI8658A_ACC_ODR_896HZ } },
    { GYRO_LPF_256HZ,    896,   { QMI8658A_GYR_ODR_896HZ,  QMI8658A_ACC_ODR_896HZ } },
    { GYRO_LPF_256HZ,    448,   { QMI8658A_GYR_ODR_448HZ,  QMI8658A_ACC_ODR_448HZ } },
    { GYRO_LPF_256HZ,    224,   { QMI8658A_GYR_ODR_224HZ,  QMI8658A_ACC_ODR_224HZ } },
    { GYRO_LPF_256HZ,    112,   { QMI8658A_GYR_ODR_112HZ,  QMI8658A_ACC_ODR_112HZ } },
};

static bool qmi8658aWriteRegisterVerified(const busDevice_t *busDev, uint8_t reg, uint8_t value)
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

static bool qmi8658aDeviceDetect(busDevice_t *busDev)
{
    uint8_t id = 0;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    for (unsigned i = 0; i < 5; i++) {
        if (busRead(busDev, QMI8658A_REG_WHO_AM_I, &id) && id == QMI8658A_WHO_AM_I_VALUE) {
            return true;
        }
        delay(10);
    }

    return false;
}

static bool qmi8658aResetAndWait(busDevice_t *busDev)
{
    uint8_t status = 0;
    uint8_t id = 0;

    delay(QMI8658A_POWERUP_DELAY_MS);

    for (unsigned attempt = 0; attempt < QMI8658A_MAX_RESET_RETRIES; attempt++) {
        if (!busWrite(busDev, QMI8658A_REG_RESET, QMI8658A_SOFT_RESET_CMD)) {
            continue;
        }

        delay(QMI8658A_RESET_DELAY_MS);

        for (unsigned poll = 0; poll < QMI8658A_RESET_POLL_COUNT; poll++) {
            if (busRead(busDev, QMI8658A_REG_RESET_DONE, &status) && status == QMI8658A_RESET_DONE_VALUE) {
                return true;
            }
            delay(1);
        }

        if (busRead(busDev, QMI8658A_REG_WHO_AM_I, &id) && id == QMI8658A_WHO_AM_I_VALUE) {
            return true;
        }
    }

    return false;
}

static bool qmi8658aConfigure(busDevice_t *busDev, const gyroFilterAndRateConfig_t *config)
{
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL7, 0x00)) {
        return false;
    }
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL1, QMI8658A_DEFAULT_CTRL1)) {
        return false;
    }
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL2, QMI8658A_ACC_RANGE_16G | config->gyroConfigValues[1])) {
        return false;
    }
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL3, QMI8658A_GYR_RANGE_2048DPS | config->gyroConfigValues[0])) {
        return false;
    }
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL5, QMI8658A_DEFAULT_CTRL5)) {
        return false;
    }
    if (!qmi8658aWriteRegisterVerified(busDev, QMI8658A_REG_CTRL7, QMI8658A_DEFAULT_ENABLE)) {
        return false;
    }

    delay(2);
    return true;
}

static bool qmi8658aReadBurstToScratchpad(busDevice_t *busDev)
{
    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);
    uint8_t status = 0;

    ctx->accCacheValid = false;
    ctx->lastReadStatus = false;

    if (!busRead(busDev, QMI8658A_REG_STATUSINT, &status)) {
        return false;
    }

    if (!(status & QMI8658A_STATUSINT_AVAIL)) {
        return false;
    }

    if (!(status & QMI8658A_STATUSINT_LOCKED)) {
        delayMicroseconds(QMI8658A_DATA_LOCK_DELAY_US);
    }

    ctx->lastReadStatus = busReadBuf(busDev, QMI8658A_REG_AX_L, ctx->accRaw, QMI8658A_IMU_BURST_LENGTH);
    ctx->accCacheValid = ctx->lastReadStatus;

    return ctx->lastReadStatus;
}

static void qmi8658aAccAndGyroInit(gyroDev_t *gyro)
{
    busDevice_t *busDev = gyro->busDev;
    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(busDev);
    const gyroFilterAndRateConfig_t *config = chooseGyroConfig(gyro->lpf, 1000000 / gyro->requestedSampleIntervalUs,
        &qmi8658aGyroConfigs[0], ARRAYLEN(qmi8658aGyroConfigs));

    gyro->sampleRateIntervalUs = (1000000U + (config->gyroRateHz / 2U)) / config->gyroRateHz;

    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    busSetSpeed(busDev, BUS_SPEED_INITIALIZATION);

    if (!qmi8658aResetAndWait(busDev)) {
        return;
    }

    if (!qmi8658aConfigure(busDev, config)) {
        return;
    }

    // QMI8658A is validated locally at about 10 MHz max.
    busSetSpeed(busDev, BUS_SPEED_STANDARD);
}

static void qmi8658aAccInit(accDev_t *acc)
{
    acc->acc_1G = 2048;
}

static bool qmi8658aGyroRead(gyroDev_t *gyro)
{
    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);

    if (!qmi8658aReadBurstToScratchpad(gyro->busDev)) {
        return false;
    }

    gyro->gyroADCRaw[X] = (float) int16_val_little_endian(ctx->gyroRaw, 0);
    gyro->gyroADCRaw[Y] = (float) int16_val_little_endian(ctx->gyroRaw, 1);
    gyro->gyroADCRaw[Z] = (float) int16_val_little_endian(ctx->gyroRaw, 2);

    return true;
}

static bool qmi8658aAccRead(accDev_t *acc)
{
    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);

    if (!ctx->accCacheValid) {
        if (!qmi8658aReadBurstToScratchpad(acc->busDev)) {
            return false;
        }
    }

    acc->ADCRaw[X] = (float) int16_val_little_endian(ctx->accRaw, 0);
    acc->ADCRaw[Y] = (float) int16_val_little_endian(ctx->accRaw, 1);
    acc->ADCRaw[Z] = (float) int16_val_little_endian(ctx->accRaw, 2);

    return true;
}

bool qmi8658aAccDetect(accDev_t *acc)
{
    acc->busDev = busDeviceOpen(BUSTYPE_SPI, DEVHW_QMI8658A, acc->imuSensorToUse);
    if (acc->busDev == NULL) {
        return false;
    }

    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);
    if (ctx->chipMagicNumber != QMI8658A_CHIP_MAGIC) {
        return false;
    }

    acc->initFn = qmi8658aAccInit;
    acc->readFn = qmi8658aAccRead;
    acc->accAlign = acc->busDev->param;

    return true;
}

bool qmi8658aGyroDetect(gyroDev_t *gyro)
{
    gyro->busDev = busDeviceInit(BUSTYPE_SPI, DEVHW_QMI8658A, gyro->imuSensorToUse, OWNER_MPU);
    if (gyro->busDev == NULL) {
        return false;
    }

    if (!qmi8658aDeviceDetect(gyro->busDev)) {
        busDeviceDeInit(gyro->busDev);
        return false;
    }

    qmi8658aContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);
    ctx->chipMagicNumber = QMI8658A_CHIP_MAGIC;
    ctx->lastReadStatus = false;
    ctx->accCacheValid = false;

    gyro->initFn = qmi8658aAccAndGyroInit;
    gyro->readFn = qmi8658aGyroRead;
    gyro->intStatusFn = gyroCheckDataReady;
    gyro->scale = 1.0f / 16.0f;
    gyro->gyroAlign = gyro->busDev->param;

    return true;
}

#endif
