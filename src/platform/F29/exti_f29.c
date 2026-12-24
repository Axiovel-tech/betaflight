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

#ifdef USE_EXTI

#include "common/utils.h"

#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/io_impl.h"

#include "gpio.h"
#include "interrupt.h"

// Each CPU has five external interrupts. The input crossbar connects a pin to
// each of them and CPU1 owns that crossbar (TRM SPRUJ79C 2.4.1). The board
// configuration therefore names the pin that CPU1 connected to each input.
#ifndef F29_XINT1_PIN
#define F29_XINT1_PIN NONE
#endif
#ifndef F29_XINT2_PIN
#define F29_XINT2_PIN NONE
#endif
#ifndef F29_XINT3_PIN
#define F29_XINT3_PIN NONE
#endif
#ifndef F29_XINT4_PIN
#define F29_XINT4_PIN NONE
#endif
#ifndef F29_XINT5_PIN
#define F29_XINT5_PIN NONE
#endif

#define EXTI_LINE_COUNT 5

typedef struct extiLine_s {
    ioTag_t pin;
    GPIO_ExternalIntNum xint;
    uint32_t intNum;
    f29InterruptHandler_t *irq;
} extiLine_t;

static extiCallbackRec_t *extiCallbacks[EXTI_LINE_COUNT];

#define DEFINE_EXTI_IRQ(n)                          \
    F29_INTERRUPT static void xint ## n ## Irq(void) \
    {                                               \
        extiCallbackRec_t *cb = extiCallbacks[n - 1]; \
        if (cb && cb->fn) {                         \
            cb->fn(cb);                             \
        }                                           \
    }                                               \
    struct dummy_s

DEFINE_EXTI_IRQ(1);
DEFINE_EXTI_IRQ(2);
DEFINE_EXTI_IRQ(3);
DEFINE_EXTI_IRQ(4);
DEFINE_EXTI_IRQ(5);

#define EXTI_LINE(n) { DEFIO_TAG(F29_XINT ## n ## _PIN), GPIO_INT_XINT ## n, INT_XINT ## n, xint ## n ## Irq }

static const extiLine_t extiLines[EXTI_LINE_COUNT] = {
    EXTI_LINE(1),
    EXTI_LINE(2),
    EXTI_LINE(3),
    EXTI_LINE(4),
    EXTI_LINE(5),
};

static int extiLineIndex(IO_t io)
{
    for (int i = 0; io && i < EXTI_LINE_COUNT; i++) {
        if (extiLines[i].pin && IOGetByTag(extiLines[i].pin) == io) {
            return i;
        }
    }
    return -1;
}

void EXTIInit(void)
{
    for (int i = 0; i < EXTI_LINE_COUNT; i++) {
        GPIO_disableInterrupt(extiLines[i].xint);
        extiCallbacks[i] = NULL;
    }
}

void EXTIHandlerInit(extiCallbackRec_t *cb, extiHandlerCallback *fn)
{
    cb->fn = fn;
}

// A pin that no crossbar input selects gets no interrupt. The gyro driver sees
// that no interrupt comes and falls back to polling.
void EXTIConfig(IO_t io, extiCallbackRec_t *cb, int irqPriority, ioConfig_t config, extiTrigger_t trigger)
{
    UNUSED(config);

    const int index = extiLineIndex(io);
    if (index < 0) {
        return;
    }
    const extiLine_t *line = &extiLines[index];

    GPIO_IntType type;
    switch (trigger) {
    case BETAFLIGHT_EXTI_TRIGGER_FALLING:
        type = GPIO_INT_TYPE_FALLING_EDGE;
        break;
    case BETAFLIGHT_EXTI_TRIGGER_BOTH:
        type = GPIO_INT_TYPE_BOTH_EDGES;
        break;
    case BETAFLIGHT_EXTI_TRIGGER_RISING:
    default:
        type = GPIO_INT_TYPE_RISING_EDGE;
        break;
    }

    GPIO_disableInterrupt(line->xint);
    extiCallbacks[index] = cb;
    GPIO_setInterruptType(line->xint, type);
    f29InterruptAttach(line->intNum, line->irq, irqPriority);
}

void EXTIRelease(IO_t io)
{
    const int index = extiLineIndex(io);
    if (index >= 0) {
        EXTIDisable(io);
        extiCallbacks[index] = NULL;
    }
}

void EXTIEnable(IO_t io)
{
    const int index = extiLineIndex(io);
    if (index >= 0) {
        Interrupt_clearFlag(extiLines[index].intNum);
        GPIO_enableInterrupt(extiLines[index].xint);
    }
}

void EXTIDisable(IO_t io)
{
    const int index = extiLineIndex(io);
    if (index >= 0) {
        GPIO_disableInterrupt(extiLines[index].xint);
    }
}

#endif // USE_EXTI
