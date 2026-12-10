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

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/time.h"

#include "drivers/sensor.h"
#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_mpu.h"
#include "drivers/accgyro/accgyro_icm42670.h"

#if defined(USE_IMU_ICM42670)

/* ICM-42670-P register map, TDK DS-000451 Rev 1.0, User Bank 0 */
#define ICM42670_RA_DEVICE_CONFIG                   0x01
#define ICM42670_RA_SIGNAL_PATH_RESET               0x02
#define ICM42670_RA_INT_CONFIG                      0x06
#define ICM42670_RA_TEMP_DATA1                      0x09
#define ICM42670_RA_ACCEL_DATA_X1                   0x0B
#define ICM42670_RA_GYRO_DATA_X1                    0x11
#define ICM42670_RA_PWR_MGMT0                       0x1F
#define ICM42670_RA_GYRO_CONFIG0                    0x20
#define ICM42670_RA_ACCEL_CONFIG0                   0x21
#define ICM42670_RA_INT_SOURCE0                     0x2B
#define ICM42670_RA_INTF_CONFIG0                    0x35
#define ICM42670_RA_WHO_AM_I                        0x75
#define ICM42670_RA_BLK_SEL_W                       0x79
#define ICM42670_RA_BLK_SEL_R                       0x7C

#define ICM42670_WHO_AM_I_CONST                     0x67

#define ICM42670_DEVICE_CONFIG_SPI_4WIRE            (1 << 2)
#define ICM42670_DEVICE_CONFIG_SPI_MODE_0_3         (0 << 0)

#define ICM42670_SIGNAL_PATH_RESET_SOFT_RESET       (1 << 4)

#define ICM42670_INT1_MODE_PULSED                   (0 << 2)
#define ICM42670_INT1_DRIVE_CIRCUIT_PP              (1 << 1)
#define ICM42670_INT1_POLARITY_ACTIVE_HIGH          (1 << 0)

#define ICM42670_PWR_MGMT0_ACCEL_MODE_LN            0x03
#define ICM42670_PWR_MGMT0_GYRO_MODE_LN             (0x03 << 2)

#define ICM42670_INT_SOURCE0_DRDY_INT1_EN           (1 << 3)

#define ICM42670_INTF_CONFIG0_SHARED_SPI_BUS        0x03

#define ICM42670_ACCEL_FS_16G                       (0x00 << 5)
#define ICM42670_GYRO_FS_2000DPS                    (0x00 << 5)

static bool icm42670SelectBank0(const busDevice_t *dev)
{
    return busWrite(dev, ICM42670_RA_BLK_SEL_R, 0) &&
           busWrite(dev, ICM42670_RA_BLK_SEL_W, 0);
}

static bool icm42670EnableSpi4Wire(const busDevice_t *dev)
{
    uint8_t intfConfig0;

    if (!icm42670SelectBank0(dev) ||
        !busWrite(dev, ICM42670_RA_DEVICE_CONFIG,
                  ICM42670_DEVICE_CONFIG_SPI_4WIRE | ICM42670_DEVICE_CONFIG_SPI_MODE_0_3) ||
        !busRead(dev, ICM42670_RA_INTF_CONFIG0, &intfConfig0)) {
        return false;
    }

    intfConfig0 |= ICM42670_INTF_CONFIG0_SHARED_SPI_BUS;
    return busWrite(dev, ICM42670_RA_INTF_CONFIG0, intfConfig0);
}

static bool icm42670Reset(busDevice_t *dev)
{
    if (!icm42670EnableSpi4Wire(dev) ||
        !busWrite(dev, ICM42670_RA_SIGNAL_PATH_RESET, ICM42670_SIGNAL_PATH_RESET_SOFT_RESET)) {
        return false;
    }

    delay(1);
    return icm42670EnableSpi4Wire(dev);
}

static void icm42670AccInit(accDev_t *acc)
{
    acc->acc_1G = 512 * 4;
}

static bool icm42670AccRead(accDev_t *acc)
{
    uint8_t data[6];

    if (!busReadBuf(acc->busDev, ICM42670_RA_ACCEL_DATA_X1, data, sizeof(data))) {
        return false;
    }

    acc->ADCRaw[X] = (float)int16_val_big_endian(data, 0);
    acc->ADCRaw[Y] = (float)int16_val_big_endian(data, 1);
    acc->ADCRaw[Z] = (float)int16_val_big_endian(data, 2);
    return true;
}

bool icm42670AccDetect(accDev_t *acc)
{
    acc->busDev = busDeviceOpen(BUSTYPE_ANY, DEVHW_ICM42670, acc->imuSensorToUse);
    if (acc->busDev == NULL) {
        return false;
    }

    mpuContextData_t *ctx = busDeviceGetScratchpadMemory(acc->busDev);
    if (ctx->chipMagicNumber != 0x4270) {
        return false;
    }

    acc->initFn = icm42670AccInit;
    acc->readFn = icm42670AccRead;
    acc->accAlign = acc->busDev->param;
    return true;
}

static const gyroFilterAndRateConfig_t icm42670GyroConfigs[] = {
    /*                            DLPF  ODR    GYRO / ACCEL ODR CODE */
    { GYRO_LPF_256HZ, 1600, { 5, 5 } },
    { GYRO_LPF_256HZ,  800, { 6, 6 } },
    { GYRO_LPF_256HZ,  400, { 7, 7 } },
    { GYRO_LPF_256HZ,  200, { 8, 8 } },
};

static void icm42670AccAndGyroInit(gyroDev_t *gyro)
{
    busDevice_t *dev = gyro->busDev;
    const gyroFilterAndRateConfig_t *config = chooseGyroConfig(
        gyro->lpf,
        1000000 / gyro->requestedSampleIntervalUs,
        &icm42670GyroConfigs[0],
        ARRAYLEN(icm42670GyroConfigs));

    gyro->sampleRateIntervalUs = 1000000 / config->gyroRateHz;

    busSetSpeed(dev, BUS_SPEED_INITIALIZATION);
    icm42670SelectBank0(dev);

    busWrite(dev, ICM42670_RA_GYRO_CONFIG0,
             ICM42670_GYRO_FS_2000DPS | (config->gyroConfigValues[0] & 0x0F));
    busWrite(dev, ICM42670_RA_ACCEL_CONFIG0,
             ICM42670_ACCEL_FS_16G | (config->gyroConfigValues[1] & 0x0F));

    uint8_t intConfig;
    if (busRead(dev, ICM42670_RA_INT_CONFIG, &intConfig)) {
        intConfig &= ~0x07;
        intConfig |= ICM42670_INT1_MODE_PULSED |
                     ICM42670_INT1_DRIVE_CIRCUIT_PP |
                     ICM42670_INT1_POLARITY_ACTIVE_HIGH;
        busWrite(dev, ICM42670_RA_INT_CONFIG, intConfig);
    }
    busWrite(dev, ICM42670_RA_INT_SOURCE0, ICM42670_INT_SOURCE0_DRDY_INT1_EN);

    busWrite(dev, ICM42670_RA_PWR_MGMT0,
             ICM42670_PWR_MGMT0_ACCEL_MODE_LN | ICM42670_PWR_MGMT0_GYRO_MODE_LN);

    /* Gyro must remain enabled for at least 45 ms after entering LN mode. */
    delay(50);
    busSetSpeed(dev, BUS_SPEED_FAST);
}

static bool icm42670DeviceDetect(busDevice_t *dev)
{
    uint8_t whoAmI;

    busSetSpeed(dev, BUS_SPEED_INITIALIZATION);

    /* Supply ramp time is 3 ms maximum. */
    delay(3);
    if (!icm42670Reset(dev)) {
        return false;
    }

    for (int attempt = 0; attempt < 5; attempt++) {
        if (busRead(dev, ICM42670_RA_WHO_AM_I, &whoAmI) &&
            whoAmI == ICM42670_WHO_AM_I_CONST) {
            return true;
        }
        delay(10);
    }

    return false;
}

static bool icm42670GyroRead(gyroDev_t *gyro)
{
    uint8_t data[6];

    if (!busReadBuf(gyro->busDev, ICM42670_RA_GYRO_DATA_X1, data, sizeof(data))) {
        return false;
    }

    gyro->gyroADCRaw[X] = (float)int16_val_big_endian(data, 0);
    gyro->gyroADCRaw[Y] = (float)int16_val_big_endian(data, 1);
    gyro->gyroADCRaw[Z] = (float)int16_val_big_endian(data, 2);
    return true;
}

static bool icm42670ReadTemperature(gyroDev_t *gyro, int16_t *temperature)
{
    uint8_t data[2];

    if (!busReadBuf(gyro->busDev, ICM42670_RA_TEMP_DATA1, data, sizeof(data))) {
        return false;
    }

    *temperature = (int16_val_big_endian(data, 0) / 13.248f) + 250;
    return true;
}

bool icm42670GyroDetect(gyroDev_t *gyro)
{
    gyro->busDev = busDeviceInit(BUSTYPE_ANY, DEVHW_ICM42670, gyro->imuSensorToUse, OWNER_MPU);
    if (gyro->busDev == NULL) {
        return false;
    }

    if (!icm42670DeviceDetect(gyro->busDev)) {
        busDeviceDeInit(gyro->busDev);
        return false;
    }

    mpuContextData_t *ctx = busDeviceGetScratchpadMemory(gyro->busDev);
    ctx->chipMagicNumber = 0x4270;

    gyro->initFn = icm42670AccAndGyroInit;
    gyro->readFn = icm42670GyroRead;
    gyro->intStatusFn = gyroCheckDataReady;
    gyro->temperatureFn = icm42670ReadTemperature;
    gyro->scale = 1.0f / 16.4f;
    gyro->gyroAlign = gyro->busDev->param;
    return true;
}

#endif
