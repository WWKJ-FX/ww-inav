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

#include <stdint.h>

#include "platform.h"

#include "config/config_master.h"
#include "fc/config.h"
#include "fc/fc_msp_box.h"
#include "flight/mixer_profile.h"
#include "io/piniobox.h"
#include "io/serial.h"
#include "sensors/compass.h"
#include "sensors/sensors.h"

void targetConfiguration(void)
{
    mixerConfigMutable()->platformType = PLATFORM_AIRPLANE;

    /*
     * On-board compass orientation for the current (V4) hardware.
     *
     * The sensor X/Y axes are rotated 180 degrees relative to what the
     * previous CW270 setting assumed (real heading -> reported heading was
     * off by ~180 deg, e.g. 155 deg showed as 345 deg). CW90 = CW270 + 180.
     * Compass heading must be verified/calibrated after changing this.
     *
     * V2 hardware uses a different IMU and compass mounting, see
     * targetAdjustMagAlignment() below.
     */
    compassConfigMutable()->mag_align = CW90_DEG;

    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART2)].functionMask = FUNCTION_MSP;
    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART2)].msp_baudrateIndex = BAUD_115200;
    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART3)].functionMask = FUNCTION_GPS;
    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART6)].functionMask = FUNCTION_RX_SERIAL;

    pinioBoxConfigMutable()->permanentId[0] = BOX_PERMANENT_ID_USER1;
    pinioBoxConfigMutable()->permanentId[1] = BOX_PERMANENT_ID_USER2;
    beeperConfigMutable()->pwmMode = true;
}

/*
 * WFG100 is shipped in three hardware revisions that share this target:
 *
 *  - V2: two ICM42688P IMUs, IST8310 compass.
 *  - V3: ICM42605 + BMI270 IMUs, QMC5883P compass.
 *  - V4: two W689 IMUs, QMC5883P compass.
 *
 * The compass mounting depends on the fitted compass type: the IST8310 of the
 * V2 revision and the QMC5883P of the V3/V4 revisions are rotated against
 * each other, so the alignment is selected from the detected magnetometer.
 */
void targetAdjustMagAlignment(void)
{
    const uint8_t mag = detectedSensors[SENSOR_INDEX_MAG];

    if (mag == MAG_IST8310) {
        /* V2 revision: IST8310 compass */
        compassConfigMutable()->mag_align = CW0_DEG;
    } else {
        /* V3/V4 revisions: QMC5883P compass */
        compassConfigMutable()->mag_align = CW90_DEG;
    }
}

/*
 * Older firmware (without the IST8310 driver) could auto-detect "no compass"
 * on a V2 board and persist MAG_NONE to the EEPROM. That would prevent the
 * compass from ever being detected again after upgrading, so fall back to
 * autodetection when no compass hardware is configured.
 */
void validateAndFixTargetConfig(void)
{
    if (compassConfig()->mag_hardware == MAG_NONE) {
        compassConfigMutable()->mag_hardware = MAG_AUTODETECT;
    }
}
