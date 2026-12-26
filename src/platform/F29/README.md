# TI F29H85x platform (CPU3)

Betaflight runs on CPU3 of the F29H85x. Another program on CPU1 starts the device, owns the pins and
drives the motors. This directory has no code of that program. Both sides share only
`av32_if.h`. The link to it and the motor driver are in `platform/common/motor_link`, because SITL uses them too.

**State: this port builds and links, and its drivers pass tests with a model of the chip on a PC. It has not run
on hardware.**

Document names: TRM = SPRUJ79C, datasheet = SPRSP93E, CPU guide = SPRUIY2A, errata = SPRZ569F.

## Build

1. Install the TI C29 compiler (tested: 2.2.2.LTS) from <https://www.ti.com/tool/C29-CGT>. TI's licence
   must be accepted by the user, so there is no automatic install.
2. `make f29_sdk` gets TI's F29H85x SDK as a submodule. Only its BSD-3-Clause driverlib is used.
3. `make TARGET=F29H85X C29_CGT_PATH=<compiler directory>`

A board uses the normal Betaflight method: `make CONFIG=<board> CONFIG_DIR=<directory>`. The target is not
in the CI list, because the CI machines do not have the compiler.

## Board configuration

Set these in `config.h`, next to the usual Betaflight definitions:

| Name | Meaning |
|---|---|
| `SYSTEM_HSE_MHZ` | Crystal that CPU1 uses for the PLL |
| `F29_LINK_COMMAND_ADDRESS`, `F29_LINK_STATUS_ADDRESS` | Addresses of the two message boxes. Without them there is no motor output |
| `MOTOR_LINK_RELEASE` | Number of the tested pair of programs, default 0 (development build). A motor side with a release number arms only with the same number |
| `F29_XINT1_PIN` to `F29_XINT5_PIN` | Pin that CPU1 connects to each external interrupt of CPU3 |
| `F29_ADC_VBAT`, `F29_ADC_CURRENT`, `F29_ADC_RSSI`, `F29_ADC_EXTERNAL1` | `{ result base, conversion number }` of each input |
| `F29_DMA_CONTROLLER` | RTDMA controller that CPU1 gives to CPU3: 1 or 2 (default) |
| `F29_LED_STRIP_SPI_DEVICE` | SPI port whose data output drives the LED strip, for example `SPIDEV_4` for SPID. Also set `LED_STRIP_PIN`, and give this port no clock pin |
| `F29_SPI_MAX_CLOCK_HZ` | Highest SPI clock, default 25 MHz |

Pins: `PA0` is GPIO0, `PB0` is GPIO32, `PG31` is GPIO223. GPIO224 and above have no Betaflight name.
`SPI1` is SPIA, `UART1` is UARTA, `I2C1` is I2CA, and so on.

## What CPU1 must do before it starts CPU3

- Set flash bank mode 2, the boot address `0x10401000` and the NMI vector `0x10401040` of CPU3.
- Set the PLL, and let CPU3 read its registers.
- Set `CPUSEL` of the peripherals that CPU3 uses (SPI, UART, RTDMA) to CPU3. CPU3 starts their clocks itself:
  each CPU has its own clock gates (TRM 2.6.3.3). Do this before each start of CPU3, and leave its `PCLKCR`
  registers unlocked.
- Set direction, multiplexer, pull-up, qualification and inversion of all pins. Let CPU3 write its outputs.
  CPU3 writes the direction of its outputs again, because the manual does not say clearly to which CPU that
  register belongs. So CPU1 must not change a direction after it has started CPU3.
- Connect the pins of the external interrupts with the input crossbar.
- Give CPU3 one RTDMA controller, with access to CDA RAM and to the SPI ports. For RTDMA2, first switch off the
  lockstep of the two controllers, which is on after a reset (TRM 12.9.1.1).
- Set the wait states of CPU3's flash interface (3 at 200 MHz, datasheet table 6-6), and switch on its prefetch
  and caches.
- Switch off the prefetch of CPU3's flash interface before a reset of CPU3 alone. With the prefetch on, such a
  reset can cause an NMI (errata), and the NMI handler here resets again.
- Give LINK2 of CPU3 read, write and execute rights on CPA RAM, and read and write rights on CDA RAM.
- Clear the data line buffer bits of CPU1 and CPU3 in `MEM_DLB_CONFIG`. With the buffer on, a CPU can read
  old data from shared RAM (errata, MEMSS advisory).
- Start the ADC conversions, and let CPU3 read the results.
- Reset CPU3 when a message has the request `AV32_IF_REQ_RESTART_FC`.

The last 4 KB of CDA RAM (`0x2014F000`) are free for the message boxes. The linker puts nothing there.

## Fast code

Almost the whole path from the gyro interrupt to the motor link runs from CPA RAM, so the flash hardly delays it.
`FAST_CODE` and `FAST_CODE_NOINLINE` go there. Common code without such an attribute has its names in
`link/f29h85x_cpu3.ld`. A new function in this path needs an entry there, or it runs from flash. About 11 KB
of the 64 KB are free. Constant tables stay in flash.

## Tests with a model of the chip

    make -C src/test test-f29

compiles the drivers of this directory and TI's driverlib with GCC for a PC (x86-64), against a model of the
peripherals in `src/test/f29h85x`. The model follows the TRM and stops at an unknown address or a step that the
TRM does not allow. An interrupt can come at each access to memory or a register. The tests need the SDK submodule,
but not TI's compiler. The model does not show the CPU load, electrical effects, errors of the chip, or an error in
the TRM. It covers the drivers only: not the start-up code, the memory barrier or the settings of CPU1.

The gyro shares its SPI bus with the log flash if the board does so. A page of 256 bytes at 25 MHz then delays a
gyro read by up to 88 us (in the model). No sample is lost at 8 kHz.

## Open questions for the hardware

The TRM does not answer these. The tests run with each answer to the first five questions. For the last one, the
model has an estimate.

| Question | Shortest test |
|---|---|
| Is the DMA trigger of the SPI FIFO a level or an edge? Does a level also set `PERINTFLG`? | Clear the flag and start a transmit channel while the FIFO is already below its level. Does it start, and is the flag set after the first burst? |
| Does the transmit trigger come at the level, or below it? | Level 1 and exactly one word in the FIFO, at a slow SPI clock. Does the DMA run before this word leaves the FIFO? |
| Does a UART event from before the clear of `UART_GLB_INT_FLG` give an interrupt? | Loop-back: let a receive event come in the handler of a transmit event, clear only the flag, and return |
| Does a reset of CPU3 alone reset its SPI, UART and RTDMA? | Reset CPU3 in a long transfer and read `SPIBRR` before the first setup |
| Do wrong check bits in `WDCR` reset while the watchdog is off? | Write 0 with `WDDIS` set |
| Is `RUNSTS` 0 when the handler of the SPI receive DMA reads it? It must be, or the bus stops. TRM figure 12-2 clears it after the interrupt | Count the handler calls that read 1, in 100,000 transfers without an abort |

## Memory barrier

The C29x has no fence instruction, and c29clang 2.2.2.LTS stops with an internal error on each fence
built-in. `f29MemoryBarrierAt()` reads the last written word back in an `ATOMIC.MEM` section. There, reads
go to the memory and not to a buffer (TRM 2.11.4.5). TI does not say in words that this completes earlier
writes, so a test on hardware must confirm it.

## LED strip

An SPI port sends the WS2812 signal by DMA, with one short interrupt at the end of each frame. Each LED bit is
four SPI bits of 330 ns. This fits the WS2812B and the WS2812C-2020. The first LED can be a status light:
the board sets `LED_STRIP_DEFAULT_LED0` and the feature `FEATURE_LED_STRIP`.

## Heat and power limit

CPU1 limits the power when the board is hot, and reports this in its status. The OSD shows it if the warning
`ESC_FAIL` is on, which is the default:

| Text | Meaning |
|---|---|
| `HEAT 85%` | `AV32_IF_WARN_HEAT`: the power will fall soon, at 100 % |
| `POWER 72%` | The present limit of the collective throttle |
| `HOT LAND NOW` | `AV32_IF_WARN_LAND`: last resort |
| `GYRO HOT`, `TEMP SENSOR`, `NO GYRO TEMP` | Only if there is no other warning |

`HEAT` and `POWER` start at once and then take turns with other warnings, one second each. The warning comes
before the power falls only if CPU1 sets the bit early enough. `debug_mode = MOTOR_POWER` puts the limit, the
heat, the warnings, the cause and the gyro temperature in the blackbox log. The log format does not change.

## Motor direction and crash flip

Each command has one direction bit for each motor. Two things set it:

- `motor_link_reversed`, a bit mask with motor 1 in bit 0. The direction page of the Configurator changes it:
  the DShot commands "spin direction 1 / 2" and "save" act on this setting.
- Crash flip, which turns all motors the other way. The DShot commands "normal" and "reversed" are not needed
  for it and have no effect.

The motor side changes the direction of a motor only while its value is 0. The driver therefore sends zeros for
10 ms at each change.

## Simulation

Target `SITL_MOTOR_LINK` runs this motor driver on a PC, against a motor control program in another process:

    make TARGET=SITL_MOTOR_LINK
    betaflight_SITL_MOTOR_LINK.elf --lockstep --motor-link <file>

The file must exist before SITL starts and have 4096 bytes: command box at 0, status box at 1024. The time in the
messages is the timestamp of the simulator's state packet, in 1/200 us. The motor side works between SITL's
answer and the next state packet, and must be silent while SITL starts. The motor values in the UDP answers are 0.
`src/test/sitl/sitl_motor_link_test.py` has a small motor side as an example. Arm at 3.5 s or later: with DShot,
Betaflight does not arm in the first 3 s, and an arm switch that is on too early blocks arming.

## Versions, requests and the reason why it does not arm

The CLI command `motor_link` shows the interface version, release number and commit of both programs, the state and
the faults of the motor side, and the last request. The OSD menu has the version of the motor side in "FC&FIRMWARE":
interface, release, commit.

- `motor_link save` asks the motor side to save its settings. The DShot command "save" of the Configurator does the
  same. `motor_link restart` asks for a restart of Betaflight, as each normal restart does.
- A request is possible only while the craft is disarmed. It leaves the messages after the answer or after 1 s, so
  that a motor side that restarts later does not find an old one. The CLI then shows "no answer".

While the motor side is not ready, the OSD and the CLI command `status` show the reason in the place of
`DSHOT_TELEM`:

| Text | Meaning |
|---|---|
| `NO ESC FIRMWARE` | No motor control program. Its boot stage reports it, or there is no answer at all |
| `ESC FW OLD`, `FC FW OLD` | The interface versions differ. This program is the older one |
| `NO ESC LINK` | No good message for 2 ms, or `motor_pwm_protocol` is not a DShot protocol, or more than 4 motors |
| `ESC UPDATE`, `ESC RESTART` | It is being updated, or it restarts |
| `ESC SELF TEST` | Its start or its test at the start failed. `motor_link` also shows the step and the row, if it knows them |
| `ESC HUNG: REPOWER` | It stopped responding, and all motors stay off until the next power cycle |
| `ESC DRIVER` | A gate driver reports a fault |
| `ESC RELEASE` | The programs are not a tested pair |
| `ESC NO 3D` | The feature 3D is on |
| `ESC WAITING` | Not ready for another reason, for example the first 100 ms after a start |

Betaflight does not arm while there is a reason, whatever the settings are. MSP, OSD and CLI go on.

## Test stand

"TEST STAND" in the OSD menu "FC&FIRMWARE" sends `AV32_IF_STAND`. The motor side reads it when the craft arms, and then
uses the limits for a test stand, which can stop the motors. **Never fly with it.**

- It is never saved. Each restart ends it. It does not change while the craft is armed.
- It is only in the menu, because Betaflight does not arm between a use of the CLI and the next restart.
- The OSD shows `TEST STAND` all the time, in turns with other warnings. This does not depend on the warning settings
  or on the visibility of the warnings element. `status` and `motor_link` show it too.

## Not implemented

| Function | What happens | Does a pilot miss it? |
|---|---|---|
| Beacon tones of the motors | No effect | **Yes**, to find a lost craft. The motor side and the interface need it first. Until then use a beeper |
| Update request | Never sent | **Yes**, for an update without a programmer. It needs a boot loader on CPU1 first |
| I2C | Stub. Each transfer fails, so the sensor is "not found" | **Yes**, if the board or the GPS module has a compass or a barometer on I2C. The next one to build |
| Single-wire UART | The port does not open | Only with an analog video transmitter (SmartAudio, Tramp) or SmartPort. Digital video and CRSF use two wires |
| Pin inversion of a UART | Does nothing: CPU1 owns the pins | Only with an SBUS receiver. CPU1 can invert the pin |
| 3D mode | The motor side refuses to arm while the feature is on. The OSD says so | Few: normal flight, acro and crash flip do not use it |
| Servos, camera control | Compiled out in `target.h` | No, not on a quadcopter with a fixed camera |
| Timers, soft serial, PPM and PWM receivers, SPI receivers, transponder, 4-way interface, HC-SR04, RTC6705 | Compiled out in `target.h` | No: old hardware, or made for separate ESCs |
| PWM, OneShot, Multishot, brushed motors | Stub. Betaflight uses its null motor device | No: no motor signal leaves the chip |
| Pin configuration, unused pins, debug pins | Only the direction of outputs is written: CPU1 owns the pins | No: the board is fixed |
| Unique device ID | Reads as 0 | No: only the Configurator shows it |
| Reset to the boot loader | Normal reset: CPU1 selects the boot mode | No, as long as an update needs a programmer |
| UART DMA | UARTs use interrupts | No: it only costs CPU time |
| Watchdog | Off. Only `systemReset()` uses it | No: CPU1 sees that the messages stop, and acts |
| Settings in the internal flash | Not possible with TI's flash API: its licence is not compatible with the GPL. Settings need an external flash chip | No, with that chip |
| USB | The device has none | No, if the board has a USB to serial converter |

## Safety behaviour

- An NMI or an unexpected interrupt resets CPU3. The messages stop, and CPU1 then stops the motors.
- `systemReset()` first asks CPU1. If nothing happens in 100 ms, the watchdog resets CPU3 only.
- While the craft is disarmed and CPU1 is absent, has another interface version or is not ready, all motor
  values are 0. A motor test does not run either. After that, and after a flight, a test value that is still
  set stays without effect until the user has set all values to 0.
- An armed craft does not answer a new challenge of CPU1. After a failsafe or a restart of CPU1 that did not keep
  its state, the pilot must disarm and arm again.
- The telemetry is always on. The driver sets `dshot_bidir`, because without it Betaflight shows 0 rpm.
- Betaflight does not arm until CPU1 reports that it is ready: before that, the motors have no telemetry.
- The gyro temperature is sent as "unknown" if the gyro driver has no reading.
  Its count stops when the data-ready interrupts of the gyro stop.

## Licences

- `platform/common/motor_link/av32_if.h`: MIT.
- `start_f29h85x.S`: derived from TI's SDK, BSD-3-Clause; the notice is in the file.
- driverlib (submodule): BSD-3-Clause.
- The linker adds TI's C runtime library from the compiler installation. It is not in this repository.
