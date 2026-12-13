/**
  @file
  HLK-LD2410 library v 1.1.0
  Name: HLK_LD2410
  Purpose: Arduino library for the Hi-Link LD2410 24 GHz FMCW radar sensor (also supports Ai-Thinker RD-01)

  @author Dejan Gjorgjevikj
  @version 1.1.0, 12/2026

  This sensor is a Frequency Modulated Continuous Wave radar, which makes it good for presence detection and its sensitivity at different ranges to both static and moving targets can be configured.

  The library talks to the sensor over a UART (any Stream) using the binary protocol of the sensor:
    - data frames: the sensor continuously reports the target state (no target / moving / stationary / both),
      the distance and energy of the moving and of the stationary target, and the detection distance;
      in engineering mode also the energy per distance gate (gates 0..8), the light level and the OUT pin state
    - configuration commands (sent in configuration mode, each answered with an ACK frame): maximum distance gates
      and no-person duration, sensitivity per gate, distance resolution (0.75 m / 0.2 m per gate), engineering mode,
      light-assisted OUT pin control, baud rate, Bluetooth, firmware version, MAC address, factory reset, restart

  The received bytes are collected in a circular buffer (HLK_LD2410_RING_SIZE) and every frame is checked there
  (header, length, type, inner markers, footer). Corrupted frames are dropped and the search continues from the next
  byte, so no valid frame is lost. A valid frame is copied into a 4-byte aligned buffer: the last data frame and the
  last ACK frame have separate buffers, so the getters always return the data of the last valid data frame.

Usage:
    @code{.cpp}
    HLK_LD2410 radar;
    Serial1.begin(256000, SERIAL_8N1, RX_PIN, TX_PIN); // the UART at the baud rate of the sensor (default 256000 8N1)
    radar.begin(Serial1);
    @endcode
  - call radar.read() often in loop(); it processes all received bytes and never blocks
  - then read the data of the last complete frame with the getters: movingTarget(), stationaryTarget(),
    detectionDistance(), movementEnergyAtDistance(gate), ... ; frameStartMillis() changes when a new data frame arrives,
    hasTargetData() / hasEngineeringData() tell which getters return valid data
  - the configuration functions (set...(), req...(), enable.../disable...()) enter configuration mode by themselves
    and leave it afterwards; for several commands in one session call enableConfigMode() before and
    disableConfigMode() after them. They block until the ACK frame arrives or the frame timeout expires
    (setFrameTimeOut(), default 50 ms per command)
  - Ai-Thinker RD-01: setInterCommandDelay(50) and setFrameTimeOut(100)
  - logging: setLogger(&Serial, HLK_LD2410::LOG_WARN) - see "Logging" below
  - see the examples folder for complete sketches

Known limitations:
  - little endian targets only (all common Arduino platforms): the frames are mapped onto packed structs
  - the configuration functions block: up to the frame timeout per command (3 x for entering configuration mode)
  - while in configuration mode the sensor does not report targets; the getters go on returning the last data
    (check millis() - frameStartMillis() for its age)
  - only the last complete frame is kept; if read() is not called often enough the UART receive buffer can overflow
    and frames are lost (on ESP32 a larger buffer helps, e.g. Serial1.setRxBufferSize(1024))
  - parameter values are not range checked (gates 2..8, sensitivity 0..100, duration 0..65535 s)
  - a changed distance resolution or baud rate takes effect only after a restart of the sensor
  - light level, OUT pin state and the light-assisted OUT control are LD2410B features (not supported by older
    modules / firmware); the Bluetooth commands are not supported by some firmware versions
  - UNTESTED (not yet verified on a real module): the automatic threshold calibration
    startAutoThreshold() / reqAutoThresholdStatus() (0x000B / 0x001B, firmware >= 2.44 - these two
    commands are not in the Hi-Link datasheets, their format is taken from other libraries)
  - not implemented: Bluetooth permission / login (0x00A8) - the module answers it over Bluetooth only
  - library.properties lists esp32 only: the code is portable, but it has been tested on ESP32 only

Resources:
  The code in this library was developed from scratch based on the manufacturer datasheet(s):
  https://drive.google.com/drive/folders/1ypOlacBmmFXY6lDQ0f1hEJFmczNe-0WG (LD2410C, serial communication protocol)
  https://drive.google.com/drive/folders/1p4dhbEJA3YubyIjIIC7wwVsSo8x29Fq- (LD2410 / LD2410B)
  and http://www.ai-thinker.com/pro_view-125.html (for the commands that are supported by this module)

History of changes:
    14.01.2024 - v0.9.0 initial 
    23.01.2024 - v0.9.1 corrected minor bug in reqVersion and reqParameter that did not work correctly if not called from config mode
    25.01.2024 - v0.9.2 added functions for distance resolution reading and setting, Bluetooth, MAC address, fixed bug in reset function, ...
    31.01.2024 - v0.9.3 changes in low level reading, support for timing during sending (to support RD-01 module), refactoring in readAckFrame()
    12.12.2026 - v0.9.5 frame parser rewritten as a state machine with frame validation and resync, per-instance inter-command delay,
                        light level / OUT state and light-assisted OUT control, runtime logger, ACK matched to its command and enableConfigMode() retries,
                        Bluetooth password, automatic threshold calibration (UNTESTED)
    13.12.2026 - v1.0.0 added the example radar_web (web interface hosted on the ESP32), no changes in the library functions
    13.12.2026 - v1.1.0 frames read through a circular buffer in blocks, separate buffers for the last data frame and the last ACK:
                        the getters keep the target data during configuration, frameType() describes the last data frame (never ACK_FRAME),
                        frameStartMillis() is the time the data frame was completed, new ackMillis(), no old data after restart(),
                        RECEIVE_BUFFER_SIZE replaced by the build flags HLK_LD2410_RING_SIZE and HLK_LD2410_MAX_FRAME, ACKs longer than 64 bytes rejected

License:
  Released under the GNU General Public License v3.0 (GPL-3.0),
  see https://www.arduinolibraries.info/licenses/gpl-3-0 and the LICENSE file for the full license.
  This library is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
  the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.

https://github.com/Gjorgjevikj/HLK_LD2410.git
*/


#pragma once

#ifndef _HLK_LD2410_h
#define _HLK_LD2410_h
#include <Arduino.h>

#define HLK_LD_LIB_VERSION 1.1.0

#ifndef _LOG_LEVEL
#define _LOG_LEVEL 2
#endif

// Logging
// The library logs through a Print object set at run time with setLogger() (Serial, Serial2, a display, a buffer...)
// using print() only, so it works on every platform. Two settings:
//
//   _LOG_LEVEL (build flag)      the most detail compiled in (messages above it cost no flash):
//                                0 none, 1 errors, 2 + warnings (default), 4 + info, 6 + debug, 7 + frame dumps, 8 + verbose
//   setLogger(&out, level)       where the messages go and how much of the compiled-in detail is printed (run time)
//
//   HLK_LD2410_DEBUG_STREAM      the default destination on ESP32 / ESP8266 (default Serial; e.g. Serial1, Serial2,
//                                USBSerial - any object declared by <Arduino.h>); on other platforms logging is off
//                                until setLogger() is called (on boards with one UART Serial may be wired to the radar)
//
// Build flags must be the same for the sketch and for the library source (HLK_LD2410.cpp), so set them as build flags,
// e.g. arduino-cli: --build-property "compiler.cpp.extra_flags=-D_LOG_LEVEL=7 -DHLK_LD2410_DEBUG_STREAM=Serial2"
//      PlatformIO:  build_flags = -D_LOG_LEVEL=7 -DHLK_LD2410_DEBUG_STREAM=Serial2
// (a #define in the sketch before #include <HLK_LD2410.h> does not reach the library source).
#ifndef HLK_LD2410_DEBUG_STREAM
#define HLK_LD2410_DEBUG_STREAM Serial
#endif

#define HLK_LD2410_LOG_LEVEL _LOG_LEVEL

// the messages are string literals; F() keeps them in flash on AVR (no cost on the other platforms)
#if HLK_LD2410_LOG_LEVEL >= 1
#define R_LOG_ERROR(msg) logMsg(LOG_ERROR, F(msg))
#else
#define R_LOG_ERROR(msg) { }
#endif
#if HLK_LD2410_LOG_LEVEL >= 2
#define R_LOG_WARN(msg) logMsg(LOG_WARN, F(msg))
#else
#define R_LOG_WARN(msg) { }
#endif
#if HLK_LD2410_LOG_LEVEL >= 4
#define R_LOG_INFO(msg) logMsg(LOG_INFO, F(msg))
#else
#define R_LOG_INFO(msg) { }
#endif
#if HLK_LD2410_LOG_LEVEL >= 6
#define R_LOG_DEBUG(msg) logMsg(LOG_DEBUG, F(msg))
#else
#define R_LOG_DEBUG(msg) { }
#endif
#if HLK_LD2410_LOG_LEVEL >= 7
#define DEBUG_DUMP_FRAME(buf, len, pre, post) { if (logOut && logLevel >= LOG_FRAMES) _dumpFrame(buf, len, pre, post, *logOut); }
#else
#define DEBUG_DUMP_FRAME(buf, len, pre, post) { }
#endif
#if HLK_LD2410_LOG_LEVEL >= 8
#define R_LOG_VERBOSE(msg) logMsg(LOG_VERBOSE, F(msg))
#else
#define R_LOG_VERBOSE(msg) { }
#endif

// This library is made for little endian systems only!
// The radar protocol is little endian and the received frames are mapped directly onto packed
// structs (and the outgoing frames are built from them), so the CPU must be little endian too.
// GCC / Clang (all Arduino toolchains) report the byte order in __BYTE_ORDER__.
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "HLK_LD2410: this library supports little endian systems only, and it is being compiled for a big endian system!"
#endif
#elif !defined(_MSC_VER) // all MSVC targets are little endian
#error "HLK_LD2410: cannot determine the byte order of the target - this library supports little endian systems only."
#endif

// Receive buffers (build flags, the same for the sketch and the library source, like _LOG_LEVEL):
//   HLK_LD2410_MAX_FRAME   the longest accepted frame in bytes (the longest known is 45, the sensor reports a 64-byte buffer)
//   HLK_LD2410_RING_SIZE   the circular buffer for the received bytes: a power of 2, at least 2 x HLK_LD2410_MAX_FRAME
#ifndef HLK_LD2410_MAX_FRAME
#define HLK_LD2410_MAX_FRAME 64
#endif
#ifndef HLK_LD2410_RING_SIZE
#define HLK_LD2410_RING_SIZE 128
#endif

/// <summary>
/// The radar sensor, connected to a UART. One object per sensor, see begin() and read()
/// </summary>
class HLK_LD2410
{
public:
    /// <summary>
    /// Type of a received frame (see frameType())
    /// </summary>
    enum FrameType : uint8_t 
    { 
        UNIDENTIFIED_FRAME  = 0x00, ///< the frame being received is too short to tell its type
        ENGINEERING_DATA    = 0x01, ///< target data and the energy per gate, light level, OUT state
        BASIC_DATA          = 0x02, ///< target data only
        UNKNOWN_DATA_FORMAT = 0x0f, ///< not used
        ACK_FRAME           = 0xff, ///< answer to a command
        UNKNOWN_FRAME       = 0xfe  ///< no valid frame (also before the first one is received)
    };
    /// <summary>
    /// Command words of the configuration commands (the ACK frame echoes the command word | 0x0100)
    /// </summary>
    enum RadarCommand : uint16_t 
    {
        ENABLE_CONFIG_MODE       = 0x00FF, ///< enable configuration mode
        DISABLE_CONFIG_MODE      = 0x00FE, ///< disable configuration mode
        SET_MAX_DIST_AND_DUR     = 0x0060, ///< set the maximum Distance Gate and Unmanned Duration Parameter
        READ_PARAMETER           = 0x0061, ///< read the parameters from the radar
        ENABLE_ENGINEERING_MODE  = 0x0062, ///< enable engineering mode of the radar
        DISABLE_ENGINEERING_MODE = 0x0063, ///< disable engineering mode
        SET_GATE_SENS_CONFIG     = 0x0064, ///< set sensitivity 0-100% for moving and stationary gates
        READ_FIRMWARE_VERSION    = 0x00A0, ///< read the firmware version
        SET_BAUDRATE             = 0x00A1, ///< set serial baud rate
        FACTORY_RESET            = 0x00A2, ///< Factory Reset
        RESTART                  = 0x00A3, ///< Restart the radar
        SET_BLUETOOTH            = 0x00A4, ///< Turn on/off bluetooth
        READ_MAC_ADDRESS         = 0x00A5, ///< Read the MAC address
        SET_DISTANCE_RESOLUTION  = 0x00AA, ///< Set the distance gates resolution 0.2m | 0.75m
        READ_DISTANCE_RESOLUTION = 0x00AB, ///< Query the distance resolution 
        SET_AUX_CONTROL = 0x00AD,          ///< Set the light-assisted OUT pin control (LD2410B)
        READ_AUX_CONTROL = 0x00AE,         ///< Query the light-assisted OUT pin control (LD2410B)
        SET_BT_PASSWORD          = 0x00A9, ///< Set the Bluetooth password (6 ASCII characters, default "HiLink")
        START_AUTO_THRESHOLD     = 0x000B, ///< Start the automatic threshold calibration (fw >= 2.44) - UNTESTED, not in the datasheets
        QUERY_AUTO_THRESHOLD     = 0x001B  ///< Query the automatic threshold calibration state (fw >= 2.44) - UNTESTED, not in the datasheets
        // 0x00A8 Bluetooth permission (password login) is not implemented: the module answers it over Bluetooth only
    };

    /// <summary>
    /// Communication speed to the radar sensor UART
    /// </summary>
    enum BaudRate : uint16_t
    {
        BAUD_9600   = 0X0001,
        BAUD_19200  = 0X0002,
        BAUD_38400  = 0X0003,
        BAUD_57600  = 0X0004,
        BAUD_115200 = 0X0005,
        BAUD_230400 = 0X0006,
        BAUD_256000 = 0X0007,  ///< radar's default baud rate
        BAUD_460800 = 0X0008
    };
    /// <summary>
    /// Distance resolution (size of one distance gate) - DR_ERROR is returned by reqDistanceResolution() if reading failed
    /// </summary>
    enum DistanceResolution : uint16_t
    {
        DR_0_75  = 0x0000, ///< 0.75 m per gate (factory default)
        DR_0_2   = 0x0001, ///< 0.2 m per gate
        DR_ERROR = 0x00ff  ///< reading failed
    };
    /// <summary>
    /// Distance gate selector for setSensitivity() - GATE_ALL sets the same sensitivity for all gates
    /// </summary>
    enum GateType : uint32_t // for setSensitivity
    {
        GATE_0   = 0x00000000,
        GATE_1   = 0x00000001,
        GATE_2   = 0x00000002,
        GATE_3   = 0x00000003,
        GATE_4   = 0x00000004,
        GATE_5   = 0x00000005,
        GATE_6   = 0x00000006,
        GATE_7   = 0x00000007,
        GATE_8   = 0x00000008,
        GATE_ALL = 0x0000ffff
    };
    /// <summary>
    /// Frame header and trailer words (the 4 marker bytes read as a little endian uint32_t)
    /// </summary>
    enum FrameField : uint32_t
    {
        CMD_FRAME_HEADER  = 0xFAFBFCFD,
        CMD_FRAME_TRAILER = 0x01020304,
        ACK_FRAME_HEADER  = 0xFAFBFCFD,
        ACK_FRAME_TRAILER = 0x01020304,
        DAT_FRAME_HEADER  = 0xF1F2F3F4,
        DAT_FRAME_TRAILER = 0xF5F6F7F8
    };
    /// <summary>
    /// First byte of the frame header - a frame can start only with one of these
    /// </summary>
    enum FrameHeadByte : uint8_t
    {
        ACK_FRAME_HEAD_BYTE = 0xfd,
        DAT_FRAME_HEAD_BYTE = 0xf4
    };
    /// <summary>
    /// Bluetooth on / off for setBluetooth()
    /// </summary>
    enum BluetoothMode : uint16_t
    {
        BluetoothOff = 0x0000,
        BluetoothOn  = 0x0001  ///< as in the datasheet example bytes "01 00" - the datasheet text says 0x0100, the example is right
    };
    /// <summary>
    /// Light-assisted control of the OUT pin (command 0x00AD, datasheet Table 9)
    /// </summary>
    enum LightControl : uint8_t
    {
        LIGHT_CONTROL_OFF = 0x00,     ///< OUT follows the radar only (factory default)
        LIGHT_BELOW_THRESHOLD = 0x01, ///< OUT can signal presence only while the light level is below the threshold (e.g. only when dark)
        LIGHT_ABOVE_THRESHOLD = 0x02  ///< OUT can signal presence only while the light level is above the threshold
    };
    /// <summary>
    /// Electrical level of the OUT pin when no person is present (command 0x00AD, datasheet Table 9)
    /// </summary>
    enum OutDefault : uint8_t
    {
        OUT_DEFAULT_LOW = 0x00,       ///< low when no person, high on presence (factory default)
        OUT_DEFAULT_HIGH = 0x01       ///< high when no person, low on presence
    };
    /// <summary>
    /// Log levels for setLogger() - only the levels compiled in (_LOG_LEVEL build flag, default 2) can be printed
    /// </summary>
    enum LogLevel : uint8_t
    {
        LOG_OFF     = 0,  ///< nothing
        LOG_ERROR   = 1,  ///< errors
        LOG_WARN    = 2,  ///< also warnings
        LOG_INFO    = 4,  ///< also information
        LOG_DEBUG   = 6,  ///< also debug messages
        LOG_FRAMES  = 7,  ///< also hex dumps of the sent and received frames
        LOG_VERBOSE = 8   ///< everything
    };
    // Frame markers in the order the bytes arrive (the protocol is little endian) - used by the frame parser
    static constexpr uint8_t DAT_HEAD[4] = { 0xF4, 0xF3, 0xF2, 0xF1 }; ///< data frame header
    static constexpr uint8_t DAT_FOOT[4] = { 0xF8, 0xF7, 0xF6, 0xF5 }; ///< data frame footer
    static constexpr uint8_t ACK_HEAD[4] = { 0xFD, 0xFC, 0xFB, 0xFA }; ///< command and ACK frame header
    static constexpr uint8_t ACK_FOOT[4] = { 0x04, 0x03, 0x02, 0x01 }; ///< command and ACK frame footer

    /// <summary>
    /// State of the automatic threshold calibration (see reqAutoThresholdStatus()) - UNTESTED
    /// </summary>
    enum AutoThresholdStatus : uint16_t
    {
        AUTO_THRESHOLD_NOT_RUN = 0x0000, ///< not started since power-on
        AUTO_THRESHOLD_RUNNING = 0x0001, ///< measuring the background - keep the area empty
        AUTO_THRESHOLD_DONE    = 0x0002, ///< finished, the new thresholds are in use
        AUTO_THRESHOLD_ERROR   = 0xFFFF  ///< the query failed (no ACK, or the firmware does not support it)
    };

    /// <summary>
    /// Frame selector for frameType() and frameStartMillis(): the frame being received or the last completely received one
    /// </summary>
    enum FrameCL : bool
    {
        CURRENT_FRAME = false, ///< the frame being received
        LAST_FRAME = true      ///< the last completely received frame
    };

#pragma pack (1)
    // The structs below are mapped directly onto the frames as they are sent / received (packed, little endian).
    // The byte# comments count the bytes of the frame from 1.

    /// <summary>
    /// Frame header / trailer: 4 marker bytes, accessible as a little endian word or as bytes
    /// </summary>
    union FrameMarkerType
    {
        uint32_t frameWord;
        uint8_t frameBytes[4];
    };
    /// <summary>
    /// The common start of all frames: header, length of the intra-frame data and (for data frames) the frame type
    /// </summary>
    struct FrameStart
    {
        FrameMarkerType header;
        uint16_t ifDataLength;
        uint8_t modeType; // if data frame - 0x01 engineering data, 0x02 target basic information
    };
    /// <summary>
    /// Command frame without a value (FD FC FB FA, length 2, command word, 04 03 02 01)
    /// </summary>
    struct REQframeCommand
    {
        FrameMarkerType header; // FD FC FB FA 0xfafbfcfd
        uint16_t ifDataLength;
        uint16_t commandWord;
        FrameMarkerType trailer; // 04 03 02 01 0x01020304
    };
    /// <summary>
    /// Command frame with a 2-byte value (length 4), e.g. enable configuration mode, baud rate, Bluetooth, distance resolution
    /// </summary>
    struct REQframeCommandWithValue
    {
        FrameMarkerType header;  // FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;   // 04 00 == 0x0004
        uint16_t commandWord;    // FF 00 == 0x00ff
        uint16_t commandValue;   // 01 00 == 0x0001
        FrameMarkerType trailer; // 04 03 02 01 == 0x01020304
    };
    /// <summary>
    /// ACK frame without data (length 4): command word | 0x0100 and the status (0 success, 1 failure)
    /// </summary>
    struct ACKframeCommand
    {
        FrameMarkerType header;  // FD FC FB FA 0xfafbfcfd
        uint16_t ifDataLength;   // 04 00 == 0x0004
        uint16_t commandReply;
        uint16_t ackStatus;
        FrameMarkerType trailer; // 04 03 02 01 0x01020304
    };
    /// <summary>
    /// ACK frame of the enable configuration mode command: status, protocol version and buffer size of the sensor
    /// </summary>
    struct ACKframeEnableConfig
    {
        FrameMarkerType header;  // FD FC FB FA 0xfafbfcfd
        uint16_t ifDataLength;   // 08 00 == 0x0008
        uint16_t commandReply;   // FF 01 == 0x01ff
        uint16_t ackStatus;      // 0 / 1
        uint16_t protocolVer;    // 0x0001
        uint16_t bufferSize;     // 0x0040
        FrameMarkerType trailer; // 04 03 02 01 0x01020304
    };

    /// <summary>
    /// struct representing the firmware version of the radar sensor (contains the firmware type, major, minor and bugfix parts of the version)
    /// </summary>
    struct FirmwareVersion
    {
        uint16_t type;    ///< firmware type
        uint8_t minor;    ///< minor version of the radar firmware (hexadecimal digits: 0x44 is .44)
        uint8_t major;    ///< major version of the radar firmware
        uint32_t bugfix;  ///< bug fix version of the radar firmware (hexadecimal digits: 0x22062416 is .22062416)
    };
    /// <summary>
    /// ACK frame of the read firmware version command (0x00A0)
    /// </summary>
    struct ACKframeFirmwareVersion
    {
        FrameMarkerType header; // FD FC FB FA 0xfafbfcfd
        uint16_t ifDataLength;
        uint16_t commandReply;
        uint16_t ackStatus;
        FirmwareVersion version;
        FrameMarkerType trailer; // 04 03 02 01 0x01020304
    };
    /// <summary>
    /// ACK frame of the read distance resolution command (0x00AB)
    /// </summary>
    struct ACKframeDistanceResolution
    {
        FrameMarkerType header; // FD FC FB FA 0xfafbfcfd
        uint16_t ifDataLength;  // 06 00 == 0x0006
        uint16_t commandReply;  // AB 01 == 0x01ab
        uint16_t ackStatus;     // 0 / 1
        DistanceResolution distanceResolution;
        FrameMarkerType trailer; // 04 03 02 01 0x01020304
    };

    /// <summary>
    /// Distance (cm) and energy (0-100) of a target
    /// </summary>
    struct TargetData
    {
        uint16_t distance; ///< distance in cm
        uint8_t energy;    ///< energy 0-100
    };
    /// <summary>
    /// Basic data frame (23 bytes): target state, moving and stationary target data, detection distance
    /// </summary>
    struct ReportingFrame
    {
        FrameMarkerType header; // F4 F3 F2 F1 0xf1f2f3f4
        uint16_t ifDataLength;
        uint8_t modeType; // 0x01 Engineering data, 0x02 Target basic information
        uint8_t ifHead;   // 0xAA
        // intraframe begin - target data
        uint8_t targetState; // 0x00 No target, 0x01 Moving, 0x02 Stationary, 0x03 Moving+Stationary target
        TargetData movingTarget;
        TargetData stationaryTarget;
        uint16_t detectionDistance;
        // intraframe end
        uint8_t ifTail;  // 0x55
        uint8_t ifCheck; // 0x00
        FrameMarkerType trailer; // F8 F7 F6 F5 0xf5f6f7f8
    };
    /// <summary>
    /// Engineering mode data frame (45 bytes): the basic target data + the maximum gates, the energy per gate,
    /// the light level and the OUT pin state
    /// </summary>
    struct EngineeringFrame
    {
        FrameMarkerType header; // F4 F3 F2 F1 0xf1f2f3f4
        uint16_t ifDataLength;
        uint8_t modeType; // 0x01 Engineering data, 0x02 Target basic information
        uint8_t ifHead;   // 0xAA
        // target data
        uint8_t targetState; // 0x00 No target, 0x01 Moving, 0x02 Stationary, 0x03 Moving+Stationary target
        TargetData movingTarget;
        TargetData stationaryTarget;
        uint16_t detectionDistance;
        // engineering data
        uint8_t maxMovingDistanceGateN;
        uint8_t maxStaticDistanceGateN;
        uint8_t movementDistanceEnergy[9];
        uint8_t staticDistanceEnergy[9];
        uint8_t lightLevel; // photosensitive detection value 0..255 (LD2410B)
        uint8_t outState;   // OUT pin status: 0 no person, 1 person
        // intraframe end
        uint8_t ifTail;  // 0x55
        uint8_t ifCheck; // 0x00
        FrameMarkerType trailer; // F8 F7 F6 F5 0xf5f6f7f8
    };

    /// <summary>
    /// struct representing the parameters of the radar sensor (highest gates, sensitivity per gate, no-person duration)
    /// </summary>
    struct RadarParameters
    {
        uint8_t maxDistanceGateN;                 ///< highest gate of the module (8); byte 12
        uint8_t maxMovingDistanceGateN;           ///< highest gate used for moving targets; byte 13
        uint8_t maxStaticDistanceGateN;           ///< highest gate used for stationary targets; byte 14
        uint8_t motionSensitivityDistanceGate[9]; ///< sensitivity (0-100) for moving targets per gate; bytes 15-23
        uint8_t restSensitivityDistanceGate[9];   ///< sensitivity (0-100) for stationary targets per gate; bytes 24-32
        uint16_t noPersonDuration;                ///< seconds without a target before "no person" is signalled; bytes 33-34
    };
    /// <summary>
    /// ACK frame of the read parameters command (0x0061)
    /// </summary>
    struct ACKframeParameter
    {                                             // byte#
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 1c 00 == 0x001c (28) 
        uint16_t commandReply;                    //  7- 8  = 61 01 == 0x0161
        uint16_t ackStatus;                       //  9-10  = 00 00 / 01 00 == 0x0000 / 0x0001
        uint8_t ifHead;                           //    11  = AA    == 0xaa
        RadarParameters param;                    // 12-34
        FrameMarkerType trailer;                  // 35-38  = 04 03 02 01 == 0x01020304
    };

    /// <summary>
    /// Command frame with three word / value pairs (length 20): set maximum distance gates and duration (0x0060),
    /// set gate sensitivity (0x0064)
    /// </summary>
    struct REQframeSetParameters
    {
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 14 00 == 0x0014 (20)
        uint16_t commandWord;                     //  7- 8  = 60 00 == 0x0060
        uint16_t distanceGatePar0;                //  9-10  = 00    == 0x0000
        uint32_t distanceGateVal0;                // 11-14  = xx 00 00 00 == 0x000000xx
        uint16_t distanceGatePar1;                // 15-16  = 01    == 0x0001
        uint32_t distanceGateVal1;                // 17-20  = xx 00 00 00 == 0x000000xx
        uint16_t distanceGatePar2;                // 21-22  = 02    == 0x0002
        uint32_t distanceGateVal2;                // 23-26  = xx 00 00 00 == 0x000000xx
        FrameMarkerType trailer;                  // 27-30  = 04 03 02 01 == 0x01020304
    };

    /// <summary>
    /// Bluetooth MAC address of the sensor (6 bytes)
    /// </summary>
    struct MACaddress
    {
        uint8_t mac[6]; ///< in the usual (printing) order
    };
    /// <summary>
    /// ACK frame of the read MAC address command (0x00A5)
    /// </summary>
    struct ACKframeMacAddress
    {                                             // byte#
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 0A 00 == 0x000a (10)
        uint16_t commandReply;                    //  7- 8  = A5 01 == 0x01a5
        uint16_t ackStatus;                       //  9-10  = 00 00 / 01 00 == 0x0000 / 0x0001
        MACaddress macAddress;                    // 11-16
        FrameMarkerType trailer;                  // 17-20  = 04 03 02 01 == 0x01020304
    };
    /// <summary>
    /// The light-assisted OUT pin control configuration (4-byte value of commands 0x00AD / 0x00AE)
    /// </summary>
    struct AuxControl
    {
        LightControl mode; ///< light-assisted control off / active below / active above the threshold
        uint8_t threshold; ///< light level threshold 0..255 (factory default 0x80)
        OutDefault outDefault; ///< OUT pin level when no person is present
        uint8_t reserved; ///< 0x00
    };
    /// <summary>
    /// Command frame of the set light-assisted OUT pin control command (0x00AD)
    /// </summary>
    struct REQframeAuxControl
    {
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 06 00 == 0x0006
        uint16_t commandWord;                     //  7- 8  = AD 00 == 0x00ad
        AuxControl value;                         //  9-12
        FrameMarkerType trailer;                  // 13-16  = 04 03 02 01 == 0x01020304
    };
    /// <summary>
    /// ACK frame of the read light-assisted OUT pin control command (0x00AE)
    /// </summary>
    struct ACKframeAuxControl
    {
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 08 00 == 0x0008
        uint16_t commandReply;                    //  7- 8  = AE 01 == 0x01ae
        uint16_t ackStatus;                       //  9-10  = 00 00 / 01 00
        AuxControl value;                         // 11-14
        FrameMarkerType trailer;                  // 15-18  = 04 03 02 01 == 0x01020304
    };
    /// <summary>
    /// Command frame of the set Bluetooth password command (0x00A9): 6 ASCII characters
    /// </summary>
    struct REQframeBtPassword
    {
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 08 00 == 0x0008
        uint16_t commandWord;                     //  7- 8  = A9 00 == 0x00a9
        char password[6];                         //  9-14  = e.g. "HiLink" (no terminating 0)
        FrameMarkerType trailer;                  // 15-18  = 04 03 02 01 == 0x01020304
    };
    /// <summary>
    /// ACK frame of the query automatic threshold calibration command (0x001B) - UNTESTED
    /// </summary>
    struct ACKframeAutoThreshold
    {
        FrameMarkerType header;                   //  1- 4  = FD FC FB FA == 0xfafbfcfd
        uint16_t ifDataLength;                    //  5- 6  = 06 00 == 0x0006
        uint16_t commandReply;                    //  7- 8  = 1B 01 == 0x011b
        uint16_t ackStatus;                       //  9-10  = 00 00 / 01 00
        uint16_t state;                           // 11-12  = AutoThresholdStatus
        FrameMarkerType trailer;                  // 13-16  = 04 03 02 01 == 0x01020304
    };

#pragma pack (0)

public:
    /*
    const FrameMarkerType headerCMD = { 0xFAFBFCFD };
    const FrameMarkerType trailerCMD = { 0x01020304 };
    const FrameMarkerType headerACK = { 0xFAFBFCFD };
    const FrameMarkerType trailerACK = { 0x01020304 };
    const FrameMarkerType headerDAT = { 0xF1F2F3F4 };
    const FrameMarkerType trailerDAT = { 0xF5F6F7F8 };
    */
    
    /// <summary>
    /// Creates the object, nothing is sent to the sensor. Call begin() before using the other functions
    /// </summary>
    HLK_LD2410();

    /// <summary>
    /// Initialize the radar sensor and associate it to UART 
    /// </summary>
    /// <param name="rStream">Stream object representing the UART</param>
    /// <remarks>The UART has to be initialized to the speed of the sensor before calling begin(). Nothing is sent to the
    /// sensor, so this does not check that it is connected (use enableConfigMode() or reqFirmwareVersion() for that)</remarks>
    /// <returns>always true</returns>
    bool begin(Stream& rStream);

    /// <summary>
    /// Sets the timeout for waiting for an acknowledgement frame
    /// </summary>
    /// <param name="timeout">Time in ms to wait for a response (ACK frame), default 50 ms</param>
    void setFrameTimeOut(unsigned long timeout) { frameTimeOut = timeout; }

    /// <summary>
    /// Returns the timeout for waiting for an acknowledgement frame in milliseconds
    /// </summary>
    /// <returns>Time in milliseconds to wait for a response (ACK frame)</returns>
    unsigned long getFrameTimeOut() const { return frameTimeOut; }

    /// <summary>
    /// Sets the minimum time between issuing two successive commands to the radar
    /// </summary>
    /// <param name="interComDelay">Time in milliseconds between two successive commands, default 0</param>
    /// <remarks>Some radars are slower in processing issued commands and have small input buffers (RD-01)</remarks>
    void setInterCommandDelay(unsigned long interComDelay) { interCommandDelay = interComDelay; }

    /// <summary>
    /// Returns the minimum time between issuing two successive commands to the radar
    /// </summary>
    /// <returns>Time in milliseconds between two successive commands</returns>
    unsigned long getInterCommandDelay() const { return interCommandDelay; }

    /// <summary>
    /// Sets the communication speed of the sensor  
    /// </summary>
    /// <remarks>Sends the command Set Serial Port Baud Rate to the sensor and waits for reply (ACK frame) from the sensor</remarks>
    /// <remarks>The sensor uses the new speed after restart(), then the UART has to be changed to the same speed</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="rate">speed in Bits per second HLK_LD2410::BAUD_xxxx {
    /// <list type="bullet">
    /// <item>BAUD_9600, </item>
    /// <item>BAUD_19200, </item>
    /// <item>BAUD_38400, </item>
    /// <item>BAUD_57600, </item>
    /// <item>BAUD_115200, </item>
    /// <item>BAUD_230400, </item>
    /// <item>BAUD_256000, </item>
    /// <item>BAUD_460800</item>
    /// </list>
    /// }</param>
    /// <returns>true on success</returns>
    bool setBaudRate(BaudRate rate) { return sendCommand(SET_BAUDRATE, rate); }
    
    /// <summary>
    /// Enables the Engineering mode on the radar sensor  
    /// </summary>
    /// <remarks>Sends the command to the sensor to enter engineering mode and waits for reply (ACK frame) from the sensor</remarks>
    /// <remarks>The sensor should start reporting engineering data after this</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns>true on success</returns>
    bool enableEngineeringMode() { return sendCommand(ENABLE_ENGINEERING_MODE); }

    /// <summary>
    /// Disable the Engineering mode on the radar sensor  
    /// </summary>
    /// <remarks>Sends the command to the sensor to exit engineering mode (goes back to basic target reporting mode) and waits for reply (ACK frame) from the sensor</remarks>
    /// <remarks>The sensor should start reporting basic target data after this</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns>true on success</returns>
    bool disableEngineeringMode() { return sendCommand(DISABLE_ENGINEERING_MODE); }
    
    /// <summary>
    /// Resets the radar sensor - performs a factory reset to defaults 
    /// </summary>
    /// <remarks>Sends the reset command to the sensor and waits for reply (ACK frame) from the sensor</remarks>
    /// <remarks>Restores all configuration values of the sensor to their default values (will become active after sensor restart)</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns>true on success</returns>
    bool reset() { return sendCommand(FACTORY_RESET); } // reset device settings to defaults
    
    /// <summary>
    /// Restart the radar sensor 
    /// </summary>
    /// <remarks>Sends the restart command to the sensor and waits for reply (ACK frame) from the sensor</remarks>
    /// <remarks>The sensor leaves the command mode and starts reporting again after the restart</remarks>
    /// <returns>true on success</returns>
    bool restart() { return sendCommand(RESTART); } // restart the device 

    /// <summary>
    /// Returns the firmware version of the radar sensor
    /// </summary>
    /// <remarks>Sends the Read Firmware Version command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns><see cref="HLK_LD2410::FirmwareVersion">FirmwareVersion</see> struct containing the firmware type, major, minor and bugfix parts of the version (all 0 if reading failed)</returns>
    FirmwareVersion reqFirmwareVersion();

    /// <summary>
    /// Returns the parameters of the radar sensor
    /// </summary>
    /// <remarks>Sends the Read Parameter command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns><see cref="HLK_LD2410::RadarParameters">RadarParameters</see> containing all the parameters of the sensor (highest gates, sensitivity per gate, no-person duration), all 0 if reading failed</returns>
    RadarParameters reqParameters();

    /// <summary>
    /// Sets the maximum distance and no-person duration for the radar sensor
    /// </summary>
    /// <remarks>Sends the Maximum distance gate and unmanned duration parameter configuration command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="maxMovingDistanceGate">highest gate for moving targets (2-8)</param>
    /// <param name="maxRestingDistanceGate">highest gate for stationary targets (2-8)</param>
    /// <param name="noPersonDuration">time without a target before "no person" is signalled (0-65535 seconds)</param>
    /// <returns>true on success</returns>
    bool setDistanceAndDuration(uint32_t maxMovingDistanceGate, uint32_t maxRestingDistanceGate, uint32_t noPersonDuration) {
        return setParameters(SET_MAX_DIST_AND_DUR, maxMovingDistanceGate, maxRestingDistanceGate, noPersonDuration);
    }

    /// <summary>
    /// Sets the sensitivity of the radar sensor for a specified gate (distance)
    /// </summary>
    /// <remarks>Sends the Range Gate Sensitivity Configuration command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="distanceGate">the gate number (0-8) or GATE_ALL (0xFFFF) for all gates</param>
    /// <param name="motionSensitivity">motion sensitivity (0-100)</param>
    /// <param name="restingSensitivity">resting sensitivity (0-100)</param>
    /// <returns>true on success</returns>
    bool setSensitivity(uint32_t distanceGate, uint32_t motionSensitivity, uint32_t restingSensitivity) {
        return setParameters(SET_GATE_SENS_CONFIG, distanceGate, motionSensitivity, restingSensitivity);
    }

    /// <summary>
    /// Sets the distance resolution for the gates (0.2m/0.75m)
    /// </summary>
    /// <remarks>Sends the Set Distance Resolution command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>The new resolution takes effect after restart()</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="distR">HLK_LD2410::DR_0_75 / HLK_LD2410::DR_0_2</param>
    /// <returns>true on success</returns>
    bool setDistanceResolution(DistanceResolution distR) { return sendCommand(SET_DISTANCE_RESOLUTION, distR); }
    
    /// <summary>
    /// Returns the distance resolution of the radar sensor
    /// </summary>
    /// <remarks>Sends the Read Distance Resolution command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns><see cref="HLK_LD2410::DistanceResolution">DistanceResolution</see>: either DR_0_75, DR_0_2 or DR_ERROR if reading failed</returns>
    DistanceResolution reqDistanceResolution();

    /// <summary>
    /// Sets where the library's log messages go and how much is printed
    /// </summary>
    /// <remarks>Only the messages compiled in (_LOG_LEVEL build flag, default 2 = errors and warnings) can be printed.
    /// Default: HLK_LD2410_DEBUG_STREAM (Serial) with LOG_WARN on ESP32 / ESP8266, no logging on other platforms.</remarks>
    /// <param name="out">any Print (Serial, Serial2, a display, a buffer...) or nullptr to turn logging off</param>
    /// <param name="level">the most detailed level to print (LOG_OFF ... LOG_VERBOSE)</param>
    void setLogger(Print* out, LogLevel level = LOG_WARN) { logOut = out; logLevel = level; }

    /// <summary>
    /// Returns the current log destination
    /// </summary>
    /// <returns>the Print object set with setLogger(), nullptr if logging is off</returns>
    Print* logger() const { return logOut; }

    /// <summary>
    /// Returns the current log level
    /// </summary>
    /// <returns>the most detailed level that is printed</returns>
    LogLevel logLevelSet() const { return logLevel; }

    /// <summary>
    /// Sets the light-assisted control of the OUT pin (LD2410B, command 0x00AD)
    /// </summary>
    /// <remarks>With the light-assisted control on, OUT signals presence only when the radar detects a person
    /// and the light condition is met; it returns to no-presence when the radar detects no person.</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="mode">LIGHT_CONTROL_OFF, LIGHT_BELOW_THRESHOLD or LIGHT_ABOVE_THRESHOLD</param>
    /// <param name="threshold">light level threshold 0..255 (factory default 0x80)</param>
    /// <param name="outDefault">OUT pin level when no person is present: OUT_DEFAULT_LOW (factory default) or OUT_DEFAULT_HIGH</param>
    /// <returns>true on success (false also if the firmware does not support the command)</returns>
    bool setAuxControl(LightControl mode, uint8_t threshold = 0x80, OutDefault outDefault = OUT_DEFAULT_LOW);

    /// <summary>
    /// Reads the light-assisted control of the OUT pin (LD2410B, command 0x00AE)
    /// </summary>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="aux">receives the configuration (unchanged if reading failed)</param>
    /// <returns>true on success (false also if the firmware does not support the command)</returns>
    bool reqAuxControl(AuxControl& aux);


    /// <summary>
    /// Turns Bluetooth ON / OFF
    /// </summary>
    /// <remarks>Controls Bluetooth function of the module</remarks>
    /// <remarks>Sends the command to turn on/off Bluetooth and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <remarks>This feature is not supported on some modules (firmware v1.07.22082218 or is it type 0 of the firmware) or older</remarks>
    /// <param name="state">HLK_LD2410::BluetoothOff / HLK_LD2410::BluetoothOn</param>
    /// <returns>true on success</returns>
    bool setBluetooth(BluetoothMode state) { return sendCommand(SET_BLUETOOTH, state); } // turn on/off bluetooth

    /// <summary>
    /// Sets the Bluetooth password (command 0x00A9)
    /// </summary>
    /// <remarks>The password is used by the phone app to connect over Bluetooth. It may take effect only after restart().
    /// A factory reset() should restore the default "HiLink" (not verified).</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="password">exactly 6 printable ASCII characters without spaces (factory default "HiLink")</param>
    /// <returns>true on success; false without sending anything if the password is not 6 printable characters</returns>
    bool setBluetoothPassword(const char* password);

    /// <summary>
    /// Starts the automatic threshold calibration (command 0x000B, firmware >= 2.44) - UNTESTED on a real module
    /// </summary>
    /// <remarks>The radar measures the background for the given time and sets the sensitivity of every gate.
    /// Keep the area empty while it runs and poll reqAutoThresholdStatus() until AUTO_THRESHOLD_DONE.
    /// The command is not in the Hi-Link datasheets - its format is taken from other libraries.</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="seconds">measuring time in seconds (default 10)</param>
    /// <returns>true on success (false also if the firmware does not support the command)</returns>
    bool startAutoThreshold(uint16_t seconds = 10) { return sendCommand(START_AUTO_THRESHOLD, seconds); }

    /// <summary>
    /// Returns the state of the automatic threshold calibration (command 0x001B, firmware >= 2.44) - UNTESTED on a real module
    /// </summary>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns>AUTO_THRESHOLD_NOT_RUN, AUTO_THRESHOLD_RUNNING, AUTO_THRESHOLD_DONE or AUTO_THRESHOLD_ERROR if the query failed</returns>
    AutoThresholdStatus reqAutoThresholdStatus();
    
    /// <summary>
    /// Returns the Bluetooth MAC address of the radar sensor
    /// </summary>
    /// <remarks>Sends the Read MAC address command to the sensor and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <returns><see cref="HLK_LD2410::MACaddress">the MAC address</see> (all 0 if reading failed)</returns>
    MACaddress reqMacAddress();

    /// <summary>
    /// Reads the data coming from the radar sensor
    /// </summary>
    /// <remarks>Takes the bytes received from the radar and processes all the complete frames, never blocks.
    /// To be called repeatedly in the loop()</remarks>
    /// <remarks>A frame can also be completed from bytes taken earlier (e.g. right after a configuration command),
    /// so use frameStartMillis() and not the return value to detect a new frame</remarks>
    /// <returns>number of bytes taken from the UART</returns>
    int read();

    /// <summary>
    /// Returns the time (millis) when the last data frame was received
    /// </summary>
    /// <remarks>Changes with every new data frame (not with ACK frames), so it can be used to detect new data and its age.
    /// It is taken when read() completes the frame, so it includes the delay until read() is called.</remarks>
    /// <param name="frame">LAST_FRAME (default) for the last data frame; CURRENT_FRAME (not recommended, kept for
    /// compatibility) returns the time when bytes were last taken from the UART</param>
    /// <returns>time in milliseconds, 0 before the first data frame</returns>
    unsigned long frameStartMillis(bool frame = true) const { return frame ? dataFrameTS : lastFillTS; }

    /// <summary>
    /// Returns the time (millis) when the last ACK frame was received
    /// </summary>
    /// <returns>time in milliseconds, 0 before the first ACK frame</returns>
    unsigned long ackMillis() const { return ackFrameTS; }

    /// <summary>
    /// Returns the type of the current/last frame 
    /// </summary>
    /// <remarks>can select current or previous frame</remarks>
    /// <remarks>LAST_FRAME is the last data frame (ACK frames have their own buffer), so it is BASIC_DATA, ENGINEERING_DATA
    /// or UNKNOWN_FRAME (no data frame yet, e.g. after begin() or restart()); CURRENT_FRAME can also be ACK_FRAME</remarks>
    /// <param name="frame">frame selector: true (default) for the last data frame / false for the frame being received</param>
    /// <returns>FrameType value  
    /// <list type="bullet">
    /// <item>UNIDENTIFIED_FRAME, </item>
    /// <item>ENGINEERING_DATA, </item>
    /// <item>BASIC_DATA, </item>
    /// <item>UNKNOWN_DATA_FORMAT, </item>
    /// <item>ACK_FRAME, </item>
    /// <item>UNKNOWN_FRAME </item>
    /// </list>
    /// </returns>
    FrameType frameType(bool frame = HLK_LD2410::LAST_FRAME) const; // type of the last completely received frame by default

    /// Number of distance gates reported in engineering mode (gates 0..8)
    static const int GATES = sizeof(EngineeringFrame::movementDistanceEnergy);

    /// <summary>
    /// Is target data available (a basic or an engineering data frame has been received)
    /// </summary>
    /// <remarks>Stays true during and after configuration commands; false after begin() and restart() until the first data frame</remarks>
    /// <returns>true if the target getters return valid data</returns>
    bool hasTargetData() const
    {
        const FrameType t = frameType(LAST_FRAME);
        return t == BASIC_DATA || t == ENGINEERING_DATA;
    }

    /// <summary>
    /// Is engineering data available (the last data frame is an engineering data frame)
    /// </summary>
    /// <returns>true if the per-gate getters (maxMovingDistanceGates, movementEnergyAtDistance, ...) return valid data</returns>
    bool hasEngineeringData() const { return frameType(LAST_FRAME) == ENGINEERING_DATA; }

    /// <summary>
    /// Enter the configuration mode of the radar sensor
    /// </summary>
    /// <remarks>Sends the command to the sensor to enable configuration mode and waits for reply (ACK frame) from the sensor.
    /// While reporting, the sensor sometimes misses the command, so it is sent up to attempts times
    /// (each attempt waits at most the frame timeout).</remarks>
    /// <param name="attempts">how many times to send the command before giving up (default 3)</param>
    /// <returns>true on success</returns>
    bool enableConfigMode(uint8_t attempts = 3);

    /// <summary>
    /// Returns the version of the serial protocol that the sensor reported when it last entered the configuration mode
    /// </summary>
    /// <remarks>Sends nothing: the version is taken from the ACK of enableConfigMode(), which all the configuration
    /// functions call by themselves</remarks>
    /// <returns>protocol version (0x0001 in the datasheet), 0 if the configuration mode has not been entered yet</returns>
    uint16_t protocolVersion() const { return protocolVer; }

    /// <summary>
    /// Exit the configuration mode of the radar sensor
    /// </summary>
    /// <remarks>Sends the command to the sensor to end configuration mode</remarks>
    /// <returns>true on success</returns>
    bool disableConfigMode();

    /// <summary>
    /// Returns data about the targets
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>target state: encoded as movingTarget(0/1), stationaryTarget(0/1) existence in the 2 LSB</returns>
    uint8_t target() const { return hasTargetData() ? rep()->targetState : 0; }

    /// <summary>
    /// Has a movement been registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>moving target detected - true / false</returns>
    bool movingTarget() const { return target() & 0b01; }

    /// <summary>
    /// Has a stationary target (resting person) been registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>stationary target detected true / false</returns>
    bool stationaryTarget() const { return target() & 0b10; }

    /// <summary>
    /// Returns the distance to the moving target registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>the distance (in cm)</returns>
    uint16_t movingTargetDistance() const { return hasTargetData() ? rep()->movingTarget.distance : 0; }

    /// <summary>
    /// Returns the energy of the moving target registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>energy value (0-100)</returns>
    uint8_t movingTargetEnergy() const { return hasTargetData() ? rep()->movingTarget.energy : 0; }

    /// <summary>
    /// Returns the distance to the stationary (resting) target registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>the distance (in cm)</returns>
    uint16_t stationaryTargetDistance() const { return hasTargetData() ? rep()->stationaryTarget.distance : 0; }

    /// <summary>
    /// Returns the energy of the stationary (resting) target registered by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>energy value (0-100)</returns>
    uint8_t stationaryTargetEnergy() const { return hasTargetData() ? rep()->stationaryTarget.energy : 0; }

    /// <summary>
    /// Returns the detection distance reported by the radar sensor
    /// </summary>
    /// <remarks>Note: returns the data from the last completely received packet (the sensor sends one about every 100 ms)</remarks>
    /// <returns>distance (in cm)</returns>
    uint16_t detectionDistance() const { return hasTargetData() ? rep()->detectionDistance : 0; }

    /// <summary>
    /// Returns the highest gate used for moving targets as configured in the radar sensor (engineering mode only)
    /// </summary>
    /// <returns>gate number 0..8 (0 if the last frame is not an engineering frame)</returns>
    uint8_t maxMovingDistanceGates() const { return hasEngineeringData() ? eng()->maxMovingDistanceGateN : 0; }

    /// <summary>
    /// Returns the highest gate used for stationary targets as configured in the radar sensor (engineering mode only)
    /// </summary>
    /// <returns>gate number 0..8 (0 if the last frame is not an engineering frame)</returns>
    uint8_t maxStaticDistanceGates() const { return hasEngineeringData() ? eng()->maxStaticDistanceGateN : 0; }

    /// <summary>
    /// Returns the energy of the moving target at given distance
    /// </summary>
    /// <param name="n">the number of the gate 0..GATES-1 (default 75cm per gate)</param>
    /// <returns>energy (0-100), 0 if the last frame is not an engineering frame or n is out of range</returns>
    uint8_t movementEnergyAtDistance(int n) const { return (hasEngineeringData() && n >= 0 && n < GATES) ? eng()->movementDistanceEnergy[n] : 0; }

    /// <summary>
    /// Returns the energy of the stationary (resting) target at given distance
    /// </summary>
    /// <param name="n">the number of the gate 0..GATES-1 (default 75cm per gate)</param>
    /// <returns>energy (0-100), 0 if the last frame is not an engineering frame or n is out of range</returns>
    uint8_t restingEnergyAtDistance(int n) const { return (hasEngineeringData() && n >= 0 && n < GATES) ? eng()->staticDistanceEnergy[n] : 0; }

    /// <summary>
    /// Returns the ambient light level measured by the photodiode of the module (LD2410B, engineering mode only)
    /// </summary>
    /// <returns>light level 0..255 (0 if the last frame is not an engineering frame)</returns>
    uint8_t lightLevel() const { return hasEngineeringData() ? eng()->lightLevel : 0; }

    /// <summary>
    /// Returns the state of the OUT pin as reported by the module (engineering mode only)
    /// </summary>
    /// <remarks>This is the logical state (person present), after the light-assisted control if it is enabled.
    /// The electrical level of the pin depends on the OUT default level (see setAuxControl): with OUT_DEFAULT_HIGH
    /// the pin is low when this returns true.</remarks>
    /// <returns>true if the OUT pin signals presence (false if the last frame is not an engineering frame)</returns>
    bool outPinState() const { return hasEngineeringData() && eng()->outState != 0; }
    
//private:

    /// <summary>
    /// Sends raw data to the sensor
    /// </summary>
    /// <remarks>Waits until the inter command delay since the previous command has passed, returns when all the bytes are sent</remarks>
    /// <param name="data">pointer to the data buffer</param>
    /// <param name="size">number of bytes to send</param>
    void write(const uint8_t* data, int size);

    /// <summary>
    /// Waits for the response from the radar (ACK frame) after issuing a command to the radar
    /// </summary>
    /// <remarks>Processes the incoming frames until the ACK frame of the given command is received (it is then in the
    /// ACK buffer) or the frame timeout expires (one deadline for the whole wait). Data frames received meanwhile update
    /// the target data; ACK frames of other commands (e.g. the late ACK of an earlier, timed out command) are skipped.</remarks>
    /// <param name="cmd">the command whose ACK is expected</param>
    /// <returns>true on success, false on timeout</returns>
    bool readAckFrame(RadarCommand cmd);

    /// <summary>
    /// Waits for any ACK frame from the radar (see readAckFrame(cmd), which should be preferred)
    /// </summary>
    /// <returns>true on success, false on timeout</returns>
    bool readAckFrame() { return waitForAck(0); }

    /// <summary>
    /// Issues a command to the radar
    /// </summary>
    /// <remarks>Sends the given command to the radar sensor waits for the ACK frame and checks its validity</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="command">command to be sent (see <see cref="HLK_LD2410::RadarCommand">RadarCommand</see>)</param>
    /// <returns>true on success</returns>
    bool sendCommand(RadarCommand command);

    /// <summary>
    /// Issues a command with parameter to the radar
    /// </summary>
    /// <remarks>Sends the given command + parameter to the radar sensor waits for the ACK frame and checks its validity</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="command">command to be sent (see <see cref="HLK_LD2410::RadarCommand">RadarCommand</see>)</param>
    /// <param name="value">value of the parameter</param>
    /// <returns>true on success</returns>
    bool sendCommand(RadarCommand command, uint16_t value);

    /// <summary>
    /// Checks the received ACK frame and ends the configuration mode if requested
    /// </summary>
    /// <remarks>Does not wait for the ACK frame: call readAckFrame(cmd) first and pass its result</remarks>
    /// <param name="command">the command that was sent (see <see cref="HLK_LD2410::RadarCommand">RadarCommand</see>)</param>
    /// <param name="AckFrameReceived">was an ACK frame successfully received</param>
    /// <param name="remainInConfig">true to stay in configuration mode, false to leave it</param>
    /// <returns>true if the radar acknowledged this command with the status success</returns>
    bool commandAccknowledged(RadarCommand command, bool AckFrameReceived, bool remainInConfig);

    /// <summary>
    /// Setting the parameters of the radar sensor
    /// </summary>
    /// <remarks>Sends the command to the sensor for setting radar parameters + the values for the parameters and waits for reply from the sensor</remarks>
    /// <remarks>If the sensor was already in command mode before calling this function it will remain in command mode</remarks>
    /// <param name="command">command to be sent (see <see cref="HLK_LD2410::RadarCommand">RadarCommand</see>)</param>
    /// <param name="par0">value for the first parameter (word 0x0000)</param>
    /// <param name="par1">value for the second parameter (word 0x0001)</param>
    /// <param name="par2">value for the third parameter (word 0x0002)</param>
    /// <returns>true on success</returns>
    bool setParameters(RadarCommand command, uint32_t par0, uint32_t par1, uint32_t par2);


    /// <summary>
    /// DEBUGGING: Dumps the bytes of the last data frame
    /// </summary>
    /// <remarks>Prints only if the frame dumps are compiled in (_LOG_LEVEL >= 7 build flag), otherwise does nothing,
    /// so the calls can stay in a sketch</remarks>
    /// <param name="label">text printed before the frame</param>
    /// <param name="dumpStream">where to print</param>
    void _dumpLastFrame(const char* label = "", Print& dumpStream = HLK_LD2410_DEBUG_STREAM) const {
#if HLK_LD2410_LOG_LEVEL >= 7
        dumpStream.print(label);
        _dumpFrame(lastData, frameLength(lastData) <= DATA_BUFFER_SIZE ? frameLength(lastData) : DATA_BUFFER_SIZE, "[", "]", dumpStream);
#else
        (void)label; (void)dumpStream;
#endif
    }
    /// <summary>
    /// DEBUGGING: _dumpLastFrame() for a String label
    /// </summary>
    /// <param name="label">text printed before the frame</param>
    /// <param name="dumpStream">where to print</param>
    void _dumpLastFrame(const String& label, Print& dumpStream = HLK_LD2410_DEBUG_STREAM) const { _dumpLastFrame(label.c_str(), dumpStream); }

    /// <summary>
    /// DEBUGGING: Dumps the bytes of the current (ongoing) frame - the bytes waiting in the circular buffer
    /// </summary>
    /// <remarks>Prints only if the frame dumps are compiled in (_LOG_LEVEL >= 7 build flag), otherwise does nothing,
    /// so the calls can stay in a sketch</remarks>
    /// <param name="label">text printed before the frame</param>
    /// <param name="dumpStream">where to print</param>
    void _dumpCurrentFrame(const char* label = "", Print& dumpStream = HLK_LD2410_DEBUG_STREAM) const {
#if HLK_LD2410_LOG_LEVEL >= 7
        dumpStream.print(label);
        dumpCurrent("[", "]", dumpStream);
#else
        (void)label; (void)dumpStream;
#endif
    }
    /// <summary>
    /// DEBUGGING: _dumpCurrentFrame() for a String label
    /// </summary>
    /// <param name="label">text printed before the frame</param>
    /// <param name="dumpStream">where to print</param>
    void _dumpCurrentFrame(const String& label, Print& dumpStream = HLK_LD2410_DEBUG_STREAM) const { _dumpCurrentFrame(label.c_str(), dumpStream); }

    /// <summary>
    /// DEBUGGING: Dumps a buffer as a frame
    /// </summary>
    /// <remarks>Always prints (it is not affected by _LOG_LEVEL)</remarks>
    /// <remarks>pre / post are printed before / after the hex bytes; the const char* version allocates nothing
    /// (all internal calls pass string literals), the const String& version is for String labels</remarks>
    /// <param name="buff">the bytes</param>
    /// <param name="len">number of bytes</param>
    /// <param name="pre">printed before the bytes</param>
    /// <param name="post">printed after the bytes</param>
    /// <param name="dumpStream">where to print</param>
    static void _dumpFrame(const uint8_t* buff, int len, const char* pre = "", const char* post = "", Print& dumpStream = HLK_LD2410_DEBUG_STREAM);
    /// <summary>
    /// DEBUGGING: _dumpFrame() for String labels
    /// </summary>
    /// <param name="buff">the bytes</param>
    /// <param name="len">number of bytes</param>
    /// <param name="pre">printed before the bytes</param>
    /// <param name="post">printed after the bytes</param>
    /// <param name="dumpStream">where to print</param>
    static void _dumpFrame(const uint8_t* buff, int len, const String& pre, const String& post, Print& dumpStream = HLK_LD2410_DEBUG_STREAM)
        { _dumpFrame(buff, len, pre.c_str(), post.c_str(), dumpStream); }

private:
    /// <summary>
    /// Empties the circular buffer, forgets the last data and ACK frames (their times are kept) and resets the
    /// configuration mode flag (nothing is sent to the sensor)
    /// </summary>
    void init();
    /// <summary>
    /// Result of nextFrame()
    /// </summary>
    enum FrameReady : uint8_t { NO_FRAME_READY, DATA_FRAME_READY, ACK_FRAME_READY };
    /// <summary>
    /// Size of the buffer of the last data frame: the engineering frame (45 bytes) rounded up to a multiple of 4
    /// </summary>
    static const int DATA_BUFFER_SIZE = (sizeof(EngineeringFrame) + 3) & ~3;
    static_assert(HLK_LD2410_RING_SIZE > 0 && (HLK_LD2410_RING_SIZE & (HLK_LD2410_RING_SIZE - 1)) == 0, "HLK_LD2410_RING_SIZE must be a power of 2");
    static_assert(HLK_LD2410_RING_SIZE <= 32768, "HLK_LD2410_RING_SIZE must be at most 32768");
    static_assert(HLK_LD2410_MAX_FRAME >= static_cast<int>(sizeof(EngineeringFrame)), "HLK_LD2410_MAX_FRAME must hold the engineering frame (45 bytes)");
    static_assert(HLK_LD2410_MAX_FRAME % 4 == 0, "HLK_LD2410_MAX_FRAME must be a multiple of 4");
    static_assert(HLK_LD2410_RING_SIZE >= 2 * HLK_LD2410_MAX_FRAME, "HLK_LD2410_RING_SIZE must hold at least 2 frames");
    /// <summary>
    /// Number of received bytes in the circular buffer that have not been processed yet
    /// </summary>
    uint16_t ringCount() const { return static_cast<uint16_t>(ringHead - ringTail); }
    /// <summary>
    /// Returns a byte of the circular buffer
    /// </summary>
    /// <param name="i">position after the oldest unprocessed byte (the tail)</param>
    uint8_t ringAt(unsigned i) const { return ring[(ringTail + i) & (HLK_LD2410_RING_SIZE - 1)]; }
    /// <summary>
    /// Takes the available bytes from the UART into the circular buffer (as many as fit), never waits
    /// </summary>
    /// <returns>number of bytes taken</returns>
    int fillRing();
    /// <summary>
    /// Checks the possible frame at the tail of the circular buffer (its first byte is a frame head byte)
    /// </summary>
    /// <param name="len">set to the total length of the frame if it is valid</param>
    /// <returns>1 valid frame, 0 more bytes are needed, -1 not a frame, -2 a complete frame that is not valid</returns>
    int8_t checkFrame(uint16_t& len) const;
    /// <summary>
    /// Processes the bytes in the circular buffer until a valid frame is found (it is copied into the data or the ACK
    /// buffer and its time is taken) or more bytes are needed; skips everything that is not a valid frame
    /// </summary>
    /// <returns>which buffer received a frame, NO_FRAME_READY if more bytes are needed</returns>
    FrameReady nextFrame();
    /// <summary>
    /// Returns the total length of a frame, calculated from its length field
    /// </summary>
    /// <param name="f">the frame</param>
    /// <returns>number of bytes with the header and the footer</returns>
    static int frameLength(const uint8_t* f) { return (f[4] | (f[5] << 8)) + 10; }
    /// <summary>
    /// Processes the bytes (first those already in the circular buffer, then the UART) until one valid frame is found
    /// </summary>
    /// <returns>which buffer received a frame, NO_FRAME_READY if no bytes are left</returns>
    FrameReady pollFrame();
    /// <summary>
    /// Waits for an ACK frame, at most the frame timeout
    /// </summary>
    /// <param name="reply">the expected command reply word (command | 0x0100), 0 = any ACK</param>
    /// <returns>true if it has been received, false on timeout</returns>
    bool waitForAck(uint16_t reply);
    /// <summary>
    /// Returns the command reply word of an ACK frame
    /// </summary>
    /// <param name="f">the ACK frame</param>
    /// <returns>command | 0x0100</returns>
    static uint16_t ackCommand(const uint8_t* f) { return f[6] | (f[7] << 8); }
    /// <summary>
    /// Dumps the unprocessed bytes of the circular buffer (at most HLK_LD2410_MAX_FRAME)
    /// </summary>
    void dumpCurrent(const char* pre, const char* post, Print& dumpStream) const
    {
        uint8_t tmp[HLK_LD2410_MAX_FRAME];
        int n = ringCount() < HLK_LD2410_MAX_FRAME ? ringCount() : HLK_LD2410_MAX_FRAME;
        for (int i = 0; i < n; i++)
            tmp[i] = ringAt(i);
        _dumpFrame(tmp, n, pre, post, dumpStream);
    }
    /// <summary>
    /// Returns the last data frame as a basic data frame
    /// </summary>
    /// <returns>pointer to it, meaningful only if hasTargetData()</returns>
    const ReportingFrame* rep() const { return reinterpret_cast<const ReportingFrame*>(lastData); }
    /// <summary>
    /// Returns the last data frame as an engineering data frame
    /// </summary>
    /// <returns>pointer to it, meaningful only if hasEngineeringData()</returns>
    const EngineeringFrame* eng() const { return reinterpret_cast<const EngineeringFrame*>(lastData); }
    /// <summary>
    /// Prints a message to the log if its level is enabled
    /// </summary>
    /// <param name="level">level of the message</param>
    /// <param name="msg">the message</param>
    void logMsg(LogLevel level, const __FlashStringHelper* msg) const
    {
        if (logOut && level <= logLevel)
            logOut->print(msg);
    }
    Stream* radarUART; ///< the UART of the sensor
    alignas(4) uint8_t lastData[DATA_BUFFER_SIZE]; ///< the last valid data frame (the getters read it)
    alignas(4) uint8_t lastAck[HLK_LD2410_MAX_FRAME]; ///< the last valid ACK frame (the configuration functions read it)
    uint8_t ring[HLK_LD2410_RING_SIZE]; ///< circular buffer for the received bytes, the frames are checked here
    uint16_t ringHead; ///< free running write position (masked when used)
    uint16_t ringTail; ///< free running position of the oldest unprocessed byte
    unsigned long dataFrameTS; ///< millis() when the last data frame was received (completed)
    unsigned long ackFrameTS; ///< millis() when the last ACK frame was received (completed)
    unsigned long lastFillTS; ///< millis() when bytes were last taken from the UART
    unsigned long frameTimeOut; ///< user settable - timeout in milliseconds to wait for reply (ACK frame) after issuing a command
    unsigned long interCommandDelay; ///< user settable - minimum time between issued commands to the radar (req for RD-01)
    unsigned long lastCommandIssuedAt; ///< the timestamp (milliseconds) when the last command was sent to the radar (per instance)
    Print* logOut; ///< where the log messages go (nullptr = no logging)
    LogLevel logLevel; ///< the most detailed level printed
    uint16_t protocolVer; ///< protocol version from the ACK of the last enable config mode command (0 = not known)
    bool inConfigMode; ///< is the radar sensor in config mode
};

#endif //_HLK_LD2410_h
