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
    compassConfigMutable()->mag_align = CW270_DEG;

    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART3)].functionMask = FUNCTION_GPS;
    serialConfigMutable()->portConfigs[findSerialPortIndexByIdentifier(SERIAL_PORT_USART6)].functionMask = FUNCTION_RX_SERIAL;

    pinioBoxConfigMutable()->permanentId[0] = BOX_PERMANENT_ID_USER1;
    pinioBoxConfigMutable()->permanentId[1] = BOX_PERMANENT_ID_USER2;
}

/*
 * WFG120 mounts the QMC5883P in the same orientation as WFG100, while the
 * legacy QMC5883L orientation remains CW270_DEG. Apply the QMC5883P alignment
 * after detection so an existing saved config does not retain the old heading.
 */
void targetAdjustMagAlignment(void)
{
    if (detectedSensors[SENSOR_INDEX_MAG] == MAG_QMC5883P) {
        compassConfigMutable()->mag_align = CW90_DEG;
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
