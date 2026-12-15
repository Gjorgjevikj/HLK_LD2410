# ![HLK-LD2410libLogoSmall](extras/logo.png) HLK_LD2410

[![CI](https://github.com/Gjorgjevikj/HLK_LD2410/actions/workflows/ci.yml/badge.svg)](https://github.com/Gjorgjevikj/HLK_LD2410/actions/workflows/ci.yml)

An Arduino library for the **Hi-Link HLK-LD2410B** and **HLK-LD2410C** 24 GHz human presence radar modules, and for the **Ai-Thinker RD-01**, which speaks the same protocol. It is made for and tested on the **ESP32**.

The modules are FMCW (Frequency Modulated Continuous Wave) radars. Unlike a PIR sensor, they detect not only people who move but also people who stand, sit or lie still, and they report how far away they are. The detection range and the sensitivity at each distance can be configured.

The library covers both sides of the serial protocol:

- **Reading:** target state, distance and signal energy of the moving and of the stationary target; in engineering mode also the energy in every distance gate, the light level and the state of the OUT pin.
- **Configuring:** detection range, sensitivity per gate, no-person delay, distance resolution, engineering mode, light-assisted OUT pin, baud rate, Bluetooth, factory reset and restart.

The [`radar_web`](#web-interface) example does both in the browser: it shows the live data and changes the settings on a web page hosted on the ESP32 itself.

| HLK-LD2410B | HLK-LD2410C | Ai-Thinker RD-01 |
|:---:|:---:|:---:|
| ![HLK-LD2410B module](extras/HLK-LD2410-006.jpg) | ![HLK-LD2410C module](extras/HLK-LD2410-C-001.jpg) | ![Ai-Thinker RD-01 module](extras/pp_4516630_1200x1200.webp) |
| 7 x 35 mm, 1.27 mm pin spacing, light sensor | 16 x 22 mm, 2.54 mm pin spacing | 35 x 18 mm, radar with a BL602 Wi-Fi / Bluetooth chip |

### A bit of history

This library was developed from scratch, based on the manufacturer datasheet(s). It was initially tested and documented during the winter of 2024, using only natural intelligence at that time 🙂

It was used for data collection in research projects on human activity recognition (HAR) with the ESP32, only for setting up the radar parameters and reading the response in engineering mode. Version 1.0 has a more robust frame parser, the few remaining commands of the protocol, a web interface, more examples and automated tests.

### Protocol documents

- [HLK-LD2410C documents, including the serial communication protocol](https://drive.google.com/drive/folders/1ypOlacBmmFXY6lDQ0f1hEJFmczNe-0WG) (Hi-Link, Google Drive)
- [HLK-LD2410 / LD2410B documents](https://drive.google.com/drive/folders/1p4dhbEJA3YubyIjIIC7wwVsSo8x29Fq-) (Hi-Link, Google Drive)
- [Ai-Thinker RD-01 product page](https://www.ai-thinker.com/pro_view-125.html)

*I am a hobbyist. I have no affiliation with any manufacturer developing or selling radar modules.*

<a name="contents"></a>
## Contents

- [What is new in 1.1.0](#whats-new)
- [Installation](#installation)
- [Wiring](#wiring)
- [Quick start](#quick-start)
- [How it works](#how-it-works)
- [API summary](#api-summary)
- [History of changes](#history-of-changes)
- [License](#license)

<a name="whats-new"></a>
## What is new in 1.1.0

Version 1.1.0 is a **major refactoring** of the library. If you installed it with the Library Manager, the IDE offers it as an update. Most sketches work without changes; read the list below if yours uses the time of the frames, the frame type or the low-level functions.

- **Reading:** the frames are read in blocks through a circular buffer. The last data frame and the last ACK frame are kept in separate buffers, so the getters keep returning the target data while a configuration command runs. After `restart()` there is no old target data until the first new frame.
- **New:** `newData()` tells when a new data frame has arrived. `reqParameters(p)`, `reqFirmwareVersion(v)` and `reqMacAddress(m)` return `true` on success. `baudValue()` and `baudCode()` convert between baud rates and their codes. `ackMillis()` is the time of the last ACK. Version macros `HLK_LD2410_VERSION`, `HLK_LD2410_VERSION_MAJOR`, `_MINOR` and `_PATCH`.
- **Renamed:** `frameStartMillis()` is now `dataMillis()`, the time the last data frame was completed. The old name still works, but the compiler warns that it is deprecated.
- **Changed:** `frameType()` and `dataMillis()` have no parameter (`CURRENT_FRAME` is removed), and `frameType()` describes the last data frame, never an ACK. All configuration commands go through one function and every read checks that the ACK carries its data.
- **Low level:** `write()` is renamed to `sendRaw()`. `sendCommand()`, `commandAccknowledged()` and `setParameters()` are no longer public; use the configuration functions, or `sendRaw()` with `lastAckReply()` and `lastAckStatus()`. `dumpFrame(Print&)` and `dumpAckFrame(Print&)` replace the `_dump...` functions. `readAckFrame()` and `RECEIVE_BUFFER_SIZE` are removed.
- **Timing:** measured with the `ack_timing` example, the default ACK timeout of **50 ms is a safe choice for the LD2410**, and **100 ms for the RD-01**. A pause between the commands (`setInterCommandDelay()`, `INTER_COMMAND_DELAY_MS` in the examples) is probably not needed: it is kept, with the value 0. See [Timing and the RD-01](#timing).
- **Tested:** all the examples were run on real hardware, an ESP32 with LD2410 modules and with an RD-01. The 85 automated tests run on a PC with a simulated radar.

The complete list is in the [History of changes](#history-of-changes).

<a name="installation"></a>
## Installation

The library needs the [ESP32 board package](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) and no other libraries. Only the `radar_web` example needs two more, see [Examples](#examples).

**Arduino IDE, Library Manager:** open *Tools > Manage Libraries...*, search for `HLK_LD2410` and click *Install*. An installed older version is updated there too (*Update*). If it is not listed, use the ZIP file.

**Arduino IDE, ZIP file:** on the GitHub page choose *Code > Download ZIP*, then in the IDE *Sketch > Include Library > Add .ZIP Library...*

**Git:** clone it into the `libraries` folder of your sketchbook:

```
git clone https://github.com/Gjorgjevikj/HLK_LD2410.git
```

**PlatformIO:** add it to `platformio.ini`:

```
lib_deps = https://github.com/Gjorgjevikj/HLK_LD2410.git
```

After the installation the examples are in *File > Examples > HLK_LD2410*.

<a name="wiring"></a>
## Wiring

TX and RX are crossed: the TX of the radar goes to the RX of the ESP32 and the other way around. The examples use `Serial1` on these pins:

| Radar | ESP32 | Note |
|---|---|---|
| TX | GPIO 26 (`RADAR_RX_PIN`) | data from the radar |
| RX | GPIO 27 (`RADAR_TX_PIN`) | commands to the radar |
| VCC | 5V (LD2410B / C) or 3.3V (RD-01) | see below |
| GND | GND | |
| OUT | any input pin, optional | high when a person is present (LD2410B / C) |

Any free pins can be used. Change them for boards where 26 and 27 are not available, such as the ESP32-C3 and the ESP32-S3.

**The modules do not have the same pin order or the same supply voltage.** Check the pictures before connecting the power.

### HLK-LD2410B

![HLK-LD2410B pinout: VCC, GND, UART RX, UART TX, OUT](extras/HLK-LD2410-006.jpg)

### HLK-LD2410C

![HLK-LD2410C pinout: TX, RX, OUT, GND, VCC](extras/LD2410C-Pinout.jpg)

Power the LD2410B and LD2410C with 5 V from a supply that can deliver more than 200 mA. The signal pins work at 3.3 V, so they connect to the ESP32 directly.

### Ai-Thinker RD-01

![Ai-Thinker RD-01 pinout](extras/RD-01pinout.jpg)

The RD-01 is a **3.3 V** module, do not connect it to 5 V. The manufacturer recommends a supply of at least 500 mA. Connect `GPIO16_TX` to the RX pin and `GPIO7_RX` to the TX pin of the ESP32. The other pins can stay unconnected: the module is enabled by default.

<a name="quick-start"></a>
## Quick start

This sketch prints the state whenever it changes:

```cpp
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

HLK_LD2410 radar;
uint8_t lastState = 0xff;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // 256000 is the default baud rate of the radar
    radar.begin(Serial1);
}

void loop()
{
    radar.read(); // call it often, it never blocks

    if (radar.newData()) // a new data frame
    {
        if (radar.target() != lastState)
        {
            lastState = radar.target();
            Serial.printf("moving: %s  stationary: %s  distance: %u cm\n",
                radar.movingTarget() ? "yes" : "no",
                radar.stationaryTarget() ? "yes" : "no",
                radar.detectionDistance());
        }
    }
}
```

Open the serial monitor at 115200 baud and move in front of the radar. If nothing is printed, check that TX and RX are crossed and that the baud rate is right. The `radar_menu` example finds the baud rate by itself.

### Engineering mode

In engineering mode the radar also reports the energy in each of the 9 distance gates. This is the mode to use for data collection and for choosing the sensitivity:

```cpp
#include <HLK_LD2410.h>

HLK_LD2410 radar;

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(1024); // before Serial1.begin()
    Serial1.begin(256000, SERIAL_8N1, 26, 27);
    radar.begin(Serial1);
    delay(500);
    if (!radar.enableEngineeringMode())
        Serial.println("The radar does not answer");
}

void loop()
{
    radar.read();
    if (!radar.newData() || !radar.hasEngineeringData())
        return;

    Serial.print(radar.dataMillis());
    for (int gate = 0; gate < HLK_LD2410::GATES; gate++)
        Serial.printf(",%u,%u", radar.movementEnergyAtDistance(gate), radar.restingEnergyAtDistance(gate));
    Serial.println();
}
```

The radar returns to basic mode when it loses power, so enable engineering mode in `setup()`.

### Changing the settings

```cpp
#include <HLK_LD2410.h>

HLK_LD2410 radar;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, 26, 27);
    radar.begin(Serial1);
    delay(1000);

    if (!radar.enableConfigMode()) // one session for all the commands
    {
        Serial.println("The radar does not answer");
        return;
    }
    bool ok = radar.setDistanceAndDuration(6, 6, 10);      // gates 0..6, "no person" after 10 s
    ok = radar.setSensitivity(3, 40, 35) && ok;            // gate 3: moving 40, stationary 35

    HLK_LD2410::RadarParameters p = {};
    ok = radar.reqParameters(p) && ok;                     // read back
    radar.disableConfigMode();                             // the radar starts reporting again

    Serial.printf("%s, highest gates: %u / %u, no-person duration: %u s\n", ok ? "OK" : "FAILED",
        p.maxMovingDistanceGateN, p.maxStaticDistanceGateN, p.noPersonDuration);
}

void loop()
{
}
```

The radar stores these settings, they are kept without power. There is no need to write them at every start.

<a name="examples"></a>
### Examples

Start with `radar_menu` if you have a new module, or with `radar_web` if you prefer a graphical interface.

| Example | What it does |
|---|---|
| `basic_presence` | Prints the presence state whenever it changes |
| `radar_menu` | Menu on the serial monitor for reading and configuring the radar. Finds the baud rate, checks which commands the module supports and offers only those. Prints every library call with its result |
| `radar_web` | [Web interface](#web-interface) hosted on the ESP32: live data, settings and raw bytes. Needs two more libraries |
| `engineering_plot` | Shows the energy per gate in the Serial Plotter |
| `configure_and_persist` | Changes settings, verifies them and checks that they survive a restart. **Ends with a factory reset** of the radar, see `RESET_DEFAULTS` in the sketch |
| `aux_light_control` | Light-assisted control of the OUT pin, for example presence only when it is dark |
| `rd01_module` | Using the Ai-Thinker RD-01 |
| `ack_timing` | Measures how fast your module answers and suggests values for the timing |
| `auto_threshold` | Automatic threshold calibration (untested, see [Limitations](#limitations)) |
| `persistence_check` | Test: are all the settings kept after a power cycle |
| `soak_test` | Test: counts lost and bad frames over a longer time |

<a name="web-interface"></a>
### Web interface

The `radar_web` example turns the ESP32 into a small web server. Its page shows what the radar is reporting and configures the module, on a computer or on a phone:

![Web interface of the radar_web example](extras/ld2410web.png)

- The bars are the energy of the moving and of the stationary target in every distance gate. Drag the round handles to change the thresholds, then press *Apply*.
- The graph shows the distances and the energies of the last minutes.
- The other settings are on the right: baud rate, range, resolution, light-assisted OUT pin, Bluetooth, restart and factory reset. The page offers only what the module supports.
- The window at the bottom shows the raw bytes as the radar sends them. It can be minimized or turned off.

To use it:

1. Install the libraries **ESP Async WebServer** and **Async TCP**, both by ESP32Async, with the Library Manager.
2. Enter the name and the password of your Wi-Fi network at the top of the sketch. If you leave the name empty, the ESP32 starts its own network `LD2410-Radar`.
3. Upload the sketch and open `http://ld2410.local`, or the address printed on the serial monitor. On its own network the address is `http://192.168.4.1`.

As delivered, the page has no login and the own network has no password, so anyone nearby can change the settings of the radar. Set `PAGE_USER` and `PAGE_PASSWORD`, and `AP_PASSWORD` for the own network, to prevent that.

<a name="how-it-works"></a>
## How it works

### Data frames

The radar continuously sends a data frame about every 100 ms: 23 bytes in basic mode, 45 bytes in engineering mode. `read()` takes the bytes that have arrived into a circular buffer of 128 bytes, finds the frames there and returns immediately. Every frame is checked (header, length, type, inner markers and footer). A damaged frame is dropped and the search goes on from its next byte, so a valid frame behind it is not lost.

A valid frame is copied into a buffer of its own: data frames into one, ACK frames into another. The getters, such as `movingTarget()` and `detectionDistance()`, return the data of the **last data frame**. They send nothing to the radar.

`newData()` returns `true` once for every new data frame (once for several, if more came in since the last call), so call it after `read()` to detect new data. It also reports a data frame that a configuration function received while it waited for its ACK. `dataMillis()` is the `millis()` at which `read()` completed the last data frame: use it for the age of the data (its old name `frameStartMillis()` still works, but is deprecated). Do not use the return value of `read()` to detect frames: a frame can also be completed from bytes taken earlier.

Only the last frame is kept. If `loop()` can be busy for longer, make the receive buffer larger with `Serial1.setRxBufferSize(1024)` before `Serial1.begin()`. The buffers of the library do not help here: they are filled only when `read()` is called.

The size of the buffers can be changed with build flags (the same for the sketch and the library, see [Log messages](#log-messages)): `HLK_LD2410_RING_SIZE` (128, a power of 2) and `HLK_LD2410_MAX_FRAME`, the longest accepted frame (64).

### Distance gates and sensitivity

The radar divides the space in front of it into 9 distance gates, numbered 0 to 8. A gate is 0.75 m deep by default, or 0.2 m if you change the resolution. Gate 3 at the default resolution therefore covers about 2.25 m to 3 m.

For every gate the radar measures the energy (0 to 100) of moving and of stationary targets. A target is detected when its energy is above the configured value for that gate. So, in spite of the name, **a lower sensitivity value makes the radar more sensitive**, and 100 turns the gate off.

Factory settings according to the LD2410B protocol document:

| Gate | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| Moving | 50 | 50 | 40 | 30 | 20 | 15 | 15 | 15 | 15 |
| Stationary | not settable | not settable | 40 | 40 | 30 | 30 | 20 | 20 | 20 |

The highest gate is 8 for both kinds of targets and the no-person duration is 5 s: the radar goes on reporting a person for that long after the last detection.

### Configuration mode

The radar accepts commands only in configuration mode, and it does not report targets while it is in it. It answers every command with an acknowledgement (ACK) frame.

The configuration functions do this for you: they enter configuration mode, send the command, wait for the ACK and leave. To send several commands, call `enableConfigMode()` before and `disableConfigMode()` after them, as in the example above. That is faster and the radar stops reporting only once.

These functions **block** until the ACK arrives or the timeout expires (50 ms by default). Entering configuration mode is tried up to 3 times, because the radar sometimes misses the command while it is reporting.

The ACK frames have their own buffer, so during and after a command the getters go on returning the last target data, and `dataMillis()` does not change. If the radar stays in configuration mode, that data gets old: check `millis() - radar.dataMillis()` when the age matters. After `restart()` there is no target data until the first new frame: `hasTargetData()` is `false`. `ackMillis()` is the time of the last ACK.

A new baud rate, a new distance resolution and a factory reset take effect after `restart()`. After a change of the baud rate start the UART again at the new speed.

<a name="timing"></a>
### Timing and the RD-01

Two settings control the timing of the commands:

- `setFrameTimeOut()`: how long to wait for the ACK, 50 ms by default
- `setInterCommandDelay()`: the shortest pause between two commands, 0 by default

The `ack_timing` example measures how fast your module answers and suggests values for both. The results on real modules are in [`ld2410.out.txt`](https://github.com/Gjorgjevikj/HLK_LD2410/blob/master/examples/ack_timing/ld2410.out.txt) and [`RD-01.out.txt`](https://github.com/Gjorgjevikj/HLK_LD2410/blob/master/examples/ack_timing/RD-01.out.txt):

| Module | ACK delay, average | ACK delay, longest | Suggested ACK timeout | Suggested pause |
|---|---|---|---|---|
| LD2410 | about 4 ms | about 21 ms | **50 ms** (the default) | 0 |
| RD-01 | about 11 ms | about 43 ms (entering configuration mode while reporting) | **100 ms** | 0 |

So no pause between the commands is needed: the library always waits for the ACK of a command before it sends the next one. The setting is kept, with the value 0, for modules that may need it (`INTER_COMMAND_DELAY_MS` in the examples). The RD-01 answers more slowly, so give it a longer timeout:

```cpp
radar.begin(Serial1);
radar.setFrameTimeOut(100); // RD-01
```

Restart, factory reset, baud rate and Bluetooth commands were not measured, so `radar_menu` and `radar_web` wait up to 250 ms for every ACK.

The RD-01 protocol document describes only the basic commands: configuration mode, parameters, engineering mode and sensitivity. The other functions may return `false` or zeros on it.

### Light-assisted OUT pin

The LD2410B has a light sensor. `setAuxControl()` makes the OUT pin signal presence only when it is also darker (or brighter) than a threshold, so the module can switch a lamp without any code running on the ESP32:

```cpp
radar.setAuxControl(HLK_LD2410::LIGHT_BELOW_THRESHOLD, 0x60); // only when dark
```

To choose the threshold, read `lightLevel()` in engineering mode.

<a name="log-messages"></a>
### Log messages

The library prints errors and warnings to `Serial`. Change it with `setLogger()`:

```cpp
radar.setLogger(&Serial2, HLK_LD2410::LOG_WARN); // to another port
radar.setLogger(nullptr);                        // off
```

More detailed messages, such as a hex dump of all the frames, have to be compiled in with the build flag `-D_LOG_LEVEL=7`. The levels are described at the beginning of [HLK_LD2410.h](https://github.com/Gjorgjevikj/HLK_LD2410/blob/master/src/HLK_LD2410.h).

<a name="limitations"></a>
### Limitations

- The library is tested on the ESP32 only. The code does not depend on it, but it needs a little endian processor.
- The values given to the configuration functions are not range checked.
- The light level, the OUT pin state and the light-assisted control need a module with a light sensor and firmware that supports it. Some firmware versions do not support the Bluetooth commands.
- `startAutoThreshold()` and `reqAutoThresholdStatus()` are **untested**. They need firmware 2.44 or newer and are not in the Hi-Link documents; their format is taken from other libraries. Please [report](https://github.com/Gjorgjevikj/HLK_LD2410/issues) whether they work on your module.

<a name="api-summary"></a>
## API summary

All the types and constants belong to the class, for example `HLK_LD2410::BAUD_115200`. The full description of every function is in [HLK_LD2410.h](https://github.com/Gjorgjevikj/HLK_LD2410/blob/master/src/HLK_LD2410.h) and in the [online documentation](https://gjorgjevikj.github.io/HLK_LD2410/).

### Setup and reading

| Function | Description |
|---|---|
| `bool begin(Stream& uart)` | Connects the object to an already started UART. Sends nothing, always returns `true` |
| `int read()` | Processes the received bytes, returns the number taken from the UART. Call it often |
| `bool hasTargetData()` | A data frame has been received, the target getters are valid |
| `bool hasEngineeringData()` | The last data frame is an engineering frame, the per-gate getters are valid |
| `bool newData()` | `true` once for every new data frame since the last call (call it after `read()`) |
| `unsigned long dataMillis()` | `millis()` when the last data frame was received, 0 before the first (old name `frameStartMillis()`, deprecated) |
| `unsigned long ackMillis()` | `millis()` when the last ACK frame was received, 0 before the first |
| `FrameType frameType()` | Type of the last data frame: `BASIC_DATA`, `ENGINEERING_DATA`, or `UNKNOWN_FRAME` before the first |

### Target data

| Function | Description |
|---|---|
| `uint8_t target()` | 0 no target, 1 moving, 2 stationary, 3 both |
| `bool movingTarget()` | A moving target is detected |
| `uint16_t movingTargetDistance()` | Distance in cm |
| `uint8_t movingTargetEnergy()` | Energy, 0 to 100 |
| `bool stationaryTarget()` | A stationary target is detected |
| `uint16_t stationaryTargetDistance()` | Distance in cm |
| `uint8_t stationaryTargetEnergy()` | Energy, 0 to 100 |
| `uint16_t detectionDistance()` | Detection distance in cm |

### Engineering data

| Function | Description |
|---|---|
| `uint8_t movementEnergyAtDistance(int gate)` | Energy of a moving target in the gate, 0 to 100 |
| `uint8_t restingEnergyAtDistance(int gate)` | Energy of a stationary target in the gate, 0 to 100 |
| `uint8_t maxMovingDistanceGates()` | Highest gate used for moving targets |
| `uint8_t maxStaticDistanceGates()` | Highest gate used for stationary targets |
| `uint8_t lightLevel()` | Light level, 0 to 255 |
| `bool outPinState()` | The OUT pin signals presence |
| `GATES` | Number of gates (9) |

### Configuration

The functions that return `bool` return `true` if the radar confirmed the command.

| Function | Description |
|---|---|
| `bool enableConfigMode(uint8_t attempts = 3)` | Enters configuration mode |
| `bool disableConfigMode()` | Leaves it, the radar starts reporting again |
| `RadarParameters reqParameters()` | Reads the highest gates, the sensitivities and the no-person duration. All 0 if it fails |
| `bool reqParameters(RadarParameters& p)` | The same, returns `true` on success; `p` is not changed if it fails |
| `bool setDistanceAndDuration(movingGate, stationaryGate, seconds)` | Highest gates (2 to 8) and the no-person duration (0 to 65535 s) |
| `bool setSensitivity(gate, moving, stationary)` | Sensitivity (0 to 100) of a gate (0 to 8) or of all (`GATE_ALL`) |
| `bool enableEngineeringMode()` | Turns engineering mode on |
| `bool disableEngineeringMode()` | Back to basic data |
| `bool setDistanceResolution(DistanceResolution r)` | Gate depth: `DR_0_75` or `DR_0_2`. Needs `restart()` |
| `DistanceResolution reqDistanceResolution()` | Reads the gate depth, `DR_ERROR` if it fails |
| `bool setAuxControl(mode, threshold = 0x80, outDefault = OUT_DEFAULT_LOW)` | Light-assisted OUT pin: `LIGHT_CONTROL_OFF`, `LIGHT_BELOW_THRESHOLD` or `LIGHT_ABOVE_THRESHOLD` |
| `bool reqAuxControl(AuxControl& aux)` | Reads the light-assisted control |
| `bool startAutoThreshold(uint16_t seconds = 10)` | Starts the automatic calibration (untested) |
| `AutoThresholdStatus reqAutoThresholdStatus()` | State of the automatic calibration (untested) |

### Module

| Function | Description |
|---|---|
| `FirmwareVersion reqFirmwareVersion()` | Firmware version, all 0 if it fails. Print the parts as hexadecimal numbers |
| `bool reqFirmwareVersion(FirmwareVersion& v)` | The same, returns `true` on success; `v` is not changed if it fails |
| `uint16_t protocolVersion()` | Protocol version, known after the first command |
| `bool setBaudRate(BaudRate rate)` | `BAUD_9600` to `BAUD_460800`. Needs `restart()` |
| `static unsigned long baudValue(BaudRate rate)` | The speed of a code, e.g. 256000 for `BAUD_256000`; 0 for an invalid code |
| `static BaudRate baudCode(unsigned long speed)` | The code of a speed, e.g. `BAUD_256000` for 256000; `BAUD_UNKNOWN` if the radar does not support it |
| `bool setBluetooth(BluetoothMode state)` | `BluetoothOn` or `BluetoothOff` |
| `bool setBluetoothPassword(const char* password)` | Exactly 6 characters, the factory default is `HiLink` |
| `MACaddress reqMacAddress()` | Bluetooth MAC address, all 0 if it fails |
| `bool reqMacAddress(MACaddress& m)` | The same, returns `true` on success; `m` is not changed if it fails |
| `bool reset()` | Factory reset. Needs `restart()` |
| `bool restart()` | Restarts the radar |

### Library settings

| Function | Description |
|---|---|
| `void setFrameTimeOut(unsigned long ms)` | Time to wait for an ACK, default 50 ms |
| `unsigned long getFrameTimeOut()` | Returns it |
| `void setInterCommandDelay(unsigned long ms)` | Shortest pause between two commands, default 0 |
| `unsigned long getInterCommandDelay()` | Returns it |
| `void setLogger(Print* out, LogLevel level = LOG_WARN)` | Where the log messages go, `nullptr` turns them off |
| `Print* logger()` | Returns the destination |
| `LogLevel logLevelSet()` | Returns the level |
| `HLK_LD2410_VERSION` | The version of the library as text, `"1.1.0"`; also `HLK_LD2410_VERSION_MAJOR`, `_MINOR`, `_PATCH` as numbers |

### Debugging and low level

| Function | Description |
|---|---|
| `void dumpFrame(Print& out)` | Prints the bytes of the last data frame in hexadecimal, `[]` before the first |
| `void dumpAckFrame(Print& out)` | Prints the bytes of the last ACK frame in hexadecimal, `[]` before the first |
| `void sendRaw(const uint8_t* frame, int size)` | Sends a complete command frame as it is: no configuration mode, no wait for the ACK (for measuring tools, see `ack_timing`) |
| `uint16_t lastAckReply()` | Reply word of the last ACK (command word \| `0x0100`), 0 before the first |
| `uint16_t lastAckStatus()` | Status of the last ACK: 0 success, 1 failure |

<a name="history-of-changes"></a>
## History of changes

| Version | Date | Changes |
|---|---|---|
| 1.1.0 | 15.12.2026 | **Major refactoring**, see [What is new in 1.1.0](#whats-new). Frames are read in blocks through a circular buffer, and the last data frame and the last ACK are kept in separate buffers. Changed behaviour: the getters keep the target data during configuration commands; `frameType()` describes the last data frame and never returns `ACK_FRAME`; `frameStartMillis()` is renamed to `dataMillis()` (the old name is deprecated): it is the time the data frame was completed and is not changed by ACKs; `frameType()` and `frameStartMillis()` have no parameter any more (`CURRENT_FRAME` and `FrameCL` are removed); the new `ackMillis()` gives the time of the last ACK; after `restart()` there is no old target data. `RECEIVE_BUFFER_SIZE` is replaced by the build flags `HLK_LD2410_RING_SIZE` and `HLK_LD2410_MAX_FRAME`; ACKs longer than 64 bytes are rejected. New `newData()`, `reqParameters(p)`, `reqFirmwareVersion(v)` and `reqMacAddress(m)` that return `true` on success, `baudValue()` and `baudCode()`. All configuration commands go through one function: every read now checks that the ACK carries its data (before, only `reqAuxControl()` and `reqAutoThresholdStatus()` did), and a command sent outside configuration mode no longer waits the inter-command delay a second time before ending the configuration mode. `write()` is renamed to `sendRaw()`; `sendCommand()`, `commandAccknowledged()` and `setParameters()` are private; new `lastAckReply()` and `lastAckStatus()` for measuring tools. `_dumpLastFrame()`, `_dumpCurrentFrame()` and `_dumpFrame()` are replaced by `dumpFrame(Print&)` and `dumpAckFrame(Print&)`, which always print. New version macros `HLK_LD2410_VERSION` and `HLK_LD2410_VERSION_MAJOR` / `_MINOR` / `_PATCH`. Removed (unused): `readAckFrame()`, `FrameHeadByte` and the `FrameField` values `ACK_FRAME_HEADER`, `ACK_FRAME_TRAILER`, `DAT_FRAME_TRAILER`. Timing measured with `ack_timing` on an LD2410 and an RD-01: an ACK timeout of 50 ms (LD2410) and 100 ms (RD-01) is a safe choice; the inter-command delay is probably not needed and is 0 in all the examples. The examples use `newData()`, `dataMillis()`, the new read functions and the baud functions; `ack_timing` uses `sendRaw()`, `ackMillis()`, `lastAckReply()` and `lastAckStatus()`, and its results on both modules are included; `soak_test` counts the data frames that arrive during configuration commands separately. All examples were tested on real hardware |
| 1.0.0 | 13.12.2026 | New example `radar_web`: web interface hosted on the ESP32. No changes in the library functions |
| 0.9.5 | 12.12.2026 | New frame parser that checks every frame and recovers from damaged ones. Light level, OUT pin state and light-assisted control, Bluetooth password, automatic threshold calibration (untested), protocol version. Run-time logger. ACKs matched to their command, retries when entering configuration mode, pause between commands set per object. Default ACK timeout 50 ms (was 120 ms). New examples and automated tests |
| 0.9.3 | 31.01.2024 | Changes in low level reading, timing between commands to support the RD-01 |
| 0.9.2 | 25.01.2024 | Distance resolution, Bluetooth, MAC address. Fixed a bug in the reset function |
| 0.9.1 | 23.01.2024 | Fixed reading the version and the parameters outside of configuration mode |
| 0.9.0 | 14.01.2024 | First version |

<a name="license"></a>
## License

Released under the [GNU General Public License v3.0](https://www.gnu.org/licenses/gpl-3.0.html), see the [LICENSE](https://github.com/Gjorgjevikj/HLK_LD2410/blob/master/LICENSE) file.

This library is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
