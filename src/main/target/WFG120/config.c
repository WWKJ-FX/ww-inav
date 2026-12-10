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
    compassConfigMutable()->mag_align = CW90_DEG_FLIP;

    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART3)].functionMask = FUNCTION_GPS;
    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART6)].functionMask = FUNCTION_RX_SERIAL;

    pinioBoxConfigMutable()->permanentId[0] = BOX_PERMANENT_ID_USER1;
    pinioBoxConfigMutable()->permanentId[1] = BOX_PERMANENT_ID_USER2;
}

void targetAdjustMagAlignment(void)
{
    const uint8_t mag = detectedSensors[SENSOR_INDEX_MAG];

    if (mag == MAG_IST8310) {
        /* V2 revision: IST8310 compass */
        compassConfigMutable()->mag_align = CW0_DEG_FLIP;
    } else {
        /* V3/V4 revisions: QMC5883P compass */
        compassConfigMutable()->mag_align = CW90_DEG_FLIP;
    }
}

/*
 * Older WFG120 firmware did not include the QMC5883P driver. Autodetection
 * therefore persisted MAG_NONE, which prevents a QMC5883P from being detected
 * after upgrading. Restore autodetection when no compass hardware is selected
 * so the onboard sensor can be found on the next boot.
 */
void validateAndFixTargetConfig(void)
{
    if (compassConfig()->mag_hardware == MAG_NONE) {
        compassConfigMutable()->mag_hardware = MAG_AUTODETECT;
    }
}
