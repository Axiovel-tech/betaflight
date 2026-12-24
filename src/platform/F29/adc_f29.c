/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#ifdef USE_ADC

#include "common/utils.h"

#include "drivers/adc.h"

#include "pg/adc.h"

#include "adc.h"

// CPU1 owns the converters and starts the conversions, for example with a timer.
// CPU3 only reads the result registers. The board configuration names the result
// base and the conversion number of each input, for example
//     #define F29_ADC_VBAT { ADCARESULT_BASE, ADC_SOC_NUMBER0 }
typedef struct adcResult_s {
    uint32_t base;
    ADC_SOCNumber soc;
} adcResult_t;

static const adcResult_t adcResults[ADC_SOURCE_COUNT] = {
#ifdef F29_ADC_VBAT
    [ADC_BATTERY] = F29_ADC_VBAT,
#endif
#ifdef F29_ADC_CURRENT
    [ADC_CURRENT] = F29_ADC_CURRENT,
#endif
#ifdef F29_ADC_EXTERNAL1
    [ADC_EXTERNAL1] = F29_ADC_EXTERNAL1,
#endif
#ifdef F29_ADC_RSSI
    [ADC_RSSI] = F29_ADC_RSSI,
#endif
};

void adcInit(const adcConfig_t *config)
{
    UNUSED(config);
}

// An input that the board does not name reads as 0
uint16_t adcGetValue(adcSource_e source)
{
    if (source >= ADC_SOURCE_COUNT || !adcResults[source].base) {
        return 0;
    }
    return ADC_readResult(adcResults[source].base, adcResults[source].soc);
}

#endif // USE_ADC
