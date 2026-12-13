# HLK_LD2410 1.1.0: usage of functions and members, repeated code, refactoring proposals

Branch `LD2410circ`, commit `523e65a`. Written as an analysis of that commit; the proposals were then implemented (uncommitted), see "Implementation" at the end.

Counted: calls in `src/` (the library, declarations and definitions included), in the 11 examples (calls on the radar object only, so `Serial.read()` is not counted as `read()`), and in `test/test_hlk_ld2410.cpp`. The test results of 1.1.0 (host tests, comparison with 1.0.0, `soak_test` and `ack_timing` on the real radar) are used where they matter.

## 1. Public functions

### 1.1 Never used in the examples

| Function | Library | Examples | Tests | Remark |
|---|---|---|---|---|
| `readAckFrame()` (no argument) | 1 (declaration) | 0 | 0 | Not used anywhere, not in the README. Accepts any ACK, so it is also risky |
| `readAckFrame(cmd)` | 19 | 0 | 0 | Internal only: one line, `waitForAck(cmd \| 0x0100)` |
| `setParameters()` | 4 | 0 | 0 | Internal only, wrapped by `setDistanceAndDuration()` and `setSensitivity()` |
| `_dumpLastFrame()` (2 overloads) | 4 | 0 | 1 | Debug aid, in the public part. Only one test calls it |
| `_dumpCurrentFrame()` (2 overloads) | 4 | 0 | 1 | The same |
| `_dumpFrame(..., String, String, ...)` | 1 | 0 | 0 | The `String` overload is never called |
| `frameType(CURRENT_FRAME)` | 2 | 0 | 2 | Only the tests ask for the type of the frame being received |
| `frameStartMillis(false)` | 1 | 0 | 1 | Only one test. In 1.1.0 it gives the time of the last block read from the UART, not the start of a frame, so the name no longer fits |

### 1.2 Used in only one or two examples

| Function | Examples | Calls there | Remark |
|---|---|---|---|
| `write()` | ack_timing | 1 | Low-level: sends raw command frames. Not in the README |
| `sendCommand()` (2 overloads) | ack_timing | 2 | Low-level, used to compare with the public functions |
| `commandAccknowledged()` | ack_timing | 1 | Low-level. Also has a side effect: it may leave configuration mode |
| `getInterCommandDelay()` | radar_menu | 2 | Pair of a setter used in 5 examples; fine |
| `getFrameTimeOut()` | radar_menu | 2 | The same |
| `logger()`, `logLevelSet()` | radar_menu | 1 each | Used to switch the log off and back on |
| `ackMillis()` | ack_timing | 2 | New in 1.1.0 |
| `startAutoThreshold()`, `reqAutoThresholdStatus()` | auto_threshold | 1 and 2 | UNTESTED on a real module |
| `setBaudRate()`, `setBluetooth()`, `setBluetoothPassword()`, `reqMacAddress()`, `protocolVersion()` | radar_menu, radar_web | 1 each | Normal for rarely needed settings |
| `hasEngineeringData()` | aux_light_control, radar_web | 3 | |
| `maxMovingDistanceGates()`, `maxStaticDistanceGates()` | radar_web, soak_test | 1 each | |

All other public functions are used in 3 to 11 examples (`begin()` and `read()` in all of them).

### 1.3 Private helpers

All private helpers are used: `ringAt()` 22, `ringCount()` 7, `nextFrame()` 6, `logMsg()` 6 (through the macros), `rep()` and `eng()` 7 each, `init()` 4, `fillRing()` 4, `frameLength()` 4, `waitForAck()` 4, `checkFrame()` 3, `pollFrame()` 3, `dumpCurrent()` 3, `ackCommand()` 2 (one call).

## 2. Types, constants and macros

| Item | Library | Examples | Tests | Remark |
|---|---|---|---|---|
| `R_LOG_ERROR`, `R_LOG_INFO`, `R_LOG_DEBUG`, `R_LOG_VERBOSE` | defined only | 0 | 0 | **No message uses them.** Only `R_LOG_WARN` (7 messages) and the frame dumps (level 7) exist, so the documented levels 1, 4, 6 and 8 print nothing more than level 2 |
| `FrameHeadByte` (`ACK_FRAME_HEAD_BYTE`, `DAT_FRAME_HEAD_BYTE`) | defined only | 0 | 0 | Replaced by `DAT_HEAD[0]`, `ACK_HEAD[0]` |
| `FrameField`: `ACK_FRAME_HEADER`, `ACK_FRAME_TRAILER`, `DAT_FRAME_TRAILER` | 1 use / 0 / 0 | 0 | 0 | `ACK_*` have the same values as `CMD_*`. Only `CMD_FRAME_HEADER`/`TRAILER` (every command) and `DAT_FRAME_HEADER` (1, `frameType()`) are needed |
| The commented-out `const FrameMarkerType headerCMD ...` block | dead code | | | In the public part of the class |
| `GateType` `GATE_0` ... `GATE_8` | defined only | 0 | 0 | `setSensitivity()` takes `uint32_t`, so the enum is not even the parameter type. Only `GATE_ALL` is used (3 examples) |
| `UNKNOWN_DATA_FORMAT` | defined only | 0 | 0 | "not used" says its own comment |
| `ACK_FRAME` | 1 (`frameType(CURRENT_FRAME)`) | 1 (soak_test) | 0 | Since 1.1.0 `frameType()` of the last frame never returns it, so the test in soak_test is dead |
| `FrameCL` (`CURRENT_FRAME`, `LAST_FRAME`) | 3 | 0 | 3 | Only for the two rarely used parameters of §1.1 |
| `FrameMarkerType::frameBytes`, `ACKframeEnableConfig::bufferSize` | 0 reads | 0 | 0 | Needed for the layout, but never read. The buffer size (64) reported by the radar could be offered next to `protocolVersion()` |
| `HLK_LD_LIB_VERSION` | 1 | 0 | 0 | Defined as `1.1.0`, which is not a valid C++ expression: it can only be stringified. Nobody uses it |
| `ACKframeCommand`, `FrameStart` | 1 cast each | 0 | 0 | Fine |

## 3. Data members

| Member | Uses (.cpp / .h) | Remark |
|---|---|---|
| `inConfigMode` | 28 / 1 | Most of them in the repeated pattern of §4.1 |
| `lastAck` | 16 / 1 | |
| `radarUART` | 9 / 1 | |
| `ringTail`, `ringHead`, `ring` | 7, 5, 4 | `ringHead = ringTail = 0` appears in 3 places (`init()`, `begin()`, `enableConfigMode()`) |
| `lastData` | 6 / 6 | |
| `interCommandDelay`, `lastCommandIssuedAt`, `frameTimeOut` | 5, 3, 3 | `interCommandDelay` is also used in `commandAccknowledged()`, see §4.6 |
| `logOut`, `logLevel` | 4 / 7, 3 / 5 | |
| `protocolVer` | 3 / 3 | Set in the constructor body, all other members in the initializer list |
| `dataFrameTS`, `ackFrameTS` | 2 / 2 each | Written once, read by one getter each |
| **`lastFillTS`** | 2 / 2 | **Only for `frameStartMillis(false)`**, used by one test only. Written on every block read |

No member is unused. `lastFillTS` is the only one that exists for a feature nobody uses.

## 4. Repeated code in the library

### 4.1 The command transaction, 11 times (largest repetition)

`reqFirmwareVersion`, `reqParameters`, `reqMacAddress`, `reqDistanceResolution`, `reqAuxControl`, `reqAutoThresholdStatus`, `setParameters`, `setAuxControl`, `setBluetoothPassword` and both `sendCommand` overloads all contain the same steps:

```cpp
bool wasInConfigMode = inConfigMode;
if (!inConfigMode && !enableConfigMode())
    return <error value>;
<build the command frame>
write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
bool ackValid = readAckFrame(CMD);
const ACKframeXxx* ack = reinterpret_cast<const ACKframeXxx*>(lastAck);
<copy the answer>
return commandAccknowledged(CMD, ackValid, wasInConfigMode) ? <answer> : <error value>;
```

That is about 90 of the 450 lines of `HLK_LD2410.cpp`, and the copies have drifted apart:

- **Only `reqAuxControl()` and `reqAutoThresholdStatus()` check the length of the ACK.** `reqFirmwareVersion()`, `reqParameters()`, `reqMacAddress()` and `reqDistanceResolution()` do not. A short ACK with status 0 would make them return the bytes left in `lastAck` by an earlier, longer ACK.
- The error values are written in 3 ways: `((struct FirmwareVersion) { 0, 0, 0, 0 })` (a GNU compound literal, twice per function), a local variable that is zeroed, and an enum constant.
- 7 functions build their frame as `const static`, the others on the stack.

**Proposal:** one private function that does the transaction, and every command function only builds its frame and reads its answer:

```cpp
// sends a command frame and waits for its ACK; on success the ACK is in lastAck
// minAck: the shortest acceptable ACK (intra-frame length), so the answer can be read safely
bool transact(const void* frame, size_t size, RadarCommand cmd, uint16_t minAck = 4);
```

`transact()` contains the `wasInConfigMode` logic, `write()`, `waitForAck()`, the length check and the status check, and leaves configuration mode when needed. Every caller copies its answer from `lastAck` only if `transact()` returned true. The ACK must be copied before configuration mode is left (the reason for the comment "copy now" in two functions), so `transact()` would take an optional `void* out, size_t outSize, size_t outOffset` for that. With it, `reqFirmwareVersion()` becomes:

```cpp
FirmwareVersion v{};
transact(&REQ_FIRMWARE, sizeof(REQ_FIRMWARE), READ_FIRMWARE_VERSION, 0x0C, &v, sizeof(v), offsetof(ACKframeFirmwareVersion, version));
return v;
```

Expected effect: roughly 60 lines less, the same length check everywhere, and probably less flash, since `enableConfigMode()`/`commandAccknowledged()` are called from one place. The 75 host tests cover every command function, so the behaviour would be checked.

### 4.2 Command frames without a value

The frame `{ CMD_FRAME_HEADER, 0x0002, <command>, CMD_FRAME_TRAILER }` is written out 7 times (`disableConfigMode` and 6 `req...` functions), and `sendCommand(cmd)` builds the same frame on the stack. `reqMacAddress()` builds `{..., 0x0004, READ_MAC_ADDRESS, 0x0001, ...}`, which is what `sendCommand(cmd, value)` builds. With §4.1 these become one helper `sendSimple(cmd)` or the frame is built inside `transact()` from the command word and an optional value.

### 4.3 Clearing the circular buffer, 3 times

`ringHead = ringTail = 0;` in `init()`, `begin()` and `enableConfigMode()`. A private `clearRing()` names the intention. `begin()` could also call `init()`: then `begin()` would forget the last frames as well, which is what a new stream needs.

### 4.4 Frame markers, 3 representations

The same 4 marker bytes exist as `FrameField` words, as `FrameHeadByte` (unused), as the `DAT_HEAD`/`ACK_HEAD`/`..._FOOT` arrays and in the commented-out block. Since 1.1.0 the parser only uses the arrays, and the outgoing frames use `CMD_FRAME_HEADER`/`TRAILER`. **Proposal:** keep the arrays and the two `CMD_*` words (and `DAT_FRAME_HEADER` for `frameType()`), remove `FrameHeadByte`, the `ACK_*`/`DAT_FRAME_TRAILER` words and the commented-out block.

### 4.5 Header comparison in the circular buffer, twice

`checkFrame()` compares the header with a loop, `frameType(CURRENT_FRAME)` with 8 explicit `ringAt()` comparisons. A helper `bool ringStartsWith(const uint8_t* marker)` serves both. If `frameType(CURRENT_FRAME)` is removed (§5.2), the second copy goes away anyway.

### 4.6 `commandAccknowledged()` checks what is already checked

- `waitForAck()` only returns true for an ACK with the right command word, and `lastAck` only ever holds ACK frames. The header and command word checks in `commandAccknowledged()` are therefore always true when `AckFrameReceived` is true, **except in ack_timing**, which calls `commandAccknowledged(cmd, true, true)` after its own `read()` loop. With §4.1 the checks move into `transact()`, and ack_timing can compare the command word itself (`lastAck` is private, see §5.1).
- It dumps the frame with `ack->ifDataLength + 10`, which is `frameLength(lastAck)`.
- Before `disableConfigMode()` it waits `delay(1 + interCommandDelay)`. `write()` already waits until `interCommandDelay` has passed since the last command, so only the extra 1 ms is new. `ack_timing` on the LD2410 found that a pause of 0 ms works, so this costs 1 + `interCommandDelay` ms on every command outside a session without a measured need. It may have been there for the RD-01; I would remove the `interCommandDelay` part (write() does it) and keep the 1 ms only if the RD-01 needs it.
- The name has a spelling error (`Accknowledged`) and the function has a side effect a reader does not expect from its name (it may leave configuration mode).

### 4.7 Small items

- `readAckFrame(cmd)` is only `waitForAck(cmd | 0x0100)`: 19 calls could call `waitForAck()` with the command (move the `| 0x0100` inside), and both `readAckFrame` overloads can go.
- `sendCommand(cmd)` has a commented-out line (`//wasInConfigMode = inConfigMode = false; ...`) and handles `RESTART` specially; `restart()` could do this itself and `sendCommand()` would stay general.
- `reqFirmwareVersion()` declares `FirmwareVersion ver; // = { 0, 0, 0, 0 };`: leftover comment.
- `protocolVer = 0;` in the constructor body; it belongs in the initializer list.
- `_dumpLastFrame()` and `_dumpCurrentFrame()` each have a `String` overload only to call the `const char*` one. Without them, no `String` is needed in the header.

## 5. Proposals for functions that are rarely or never used

### 5.1 Make the internals private

The `//private:` comment marks the block with `write()`, `readAckFrame()` (2), `sendCommand()` (2), `commandAccknowledged()`, `setParameters()` and the dump functions. The README documents none of them. Only ack_timing uses 3 of them, because it measures the raw command/ACK timing.

**Proposal:** make `readAckFrame()`, `setParameters()` private (nobody outside uses them), and give ack_timing what it needs in one documented low-level function instead of three internals, for example:

```cpp
// sends a raw command frame (waits for the inter-command delay) and returns when it has been sent
void sendRaw(const uint8_t* frame, int size);    // = today's write()
// the last ACK received: its command word and status (for measuring tools)
uint16_t lastAckCommand() const; uint16_t lastAckStatus() const;
```

Then `sendCommand()` and `commandAccknowledged()` can become private as well, and §4.1 can change them freely. ack_timing would check `lastAckCommand() == (cmd | 0x0100) && lastAckStatus() == 0` itself.

### 5.2 `frameType(CURRENT_FRAME)`, `frameStartMillis(false)`, `FrameCL`, `lastFillTS`

Only tests use them. In 1.1.0 they describe the circular buffer, which is an implementation detail, and `frameStartMillis(false)` returns something else than its name says (the time of the last UART block). **Proposal:** deprecate both parameters (keep the default behaviour, mark the `false` variant deprecated in 1.2, remove later). That removes `FrameCL`, `lastFillTS` (4 bytes RAM, one `millis()` call per block) and the second header comparison (§4.5). `_dumpCurrentFrame()` keeps the possibility to look at the bytes being received.

### 5.3 The debug dump functions

`_dumpLastFrame()`, `_dumpCurrentFrame()` and the public `_dumpFrame()` are used by one test each and no example. They compile to nothing below `_LOG_LEVEL` 7. Keep one public `dumpFrames(Print&)` that prints both the last data frame and the last ACK, or move them to the private part. The `String` overloads can go in any case.

### 5.4 The unused log levels

Either add messages for levels 1, 4, 6, 8 (for example: errors when `begin()` was not called, info when config mode is entered/left, debug with the ACK delay, verbose for every skipped byte), or reduce the documented levels to what exists: off, warnings, frame dumps. Today a user who sets `LOG_INFO` or `LOG_DEBUG` sees exactly the same as with `LOG_WARN`.

### 5.5 A "new data frame" helper (replaces code repeated in 9 places in the examples)

Every example that reacts to new data repeats the same 3 lines with its own `lastFrameTS` variable: basic_presence, engineering_plot, rd01_module, soak_test, radar_menu (2 times), radar_web (2 times), ack_timing:

```cpp
radar.read();
if (radar.frameStartMillis() != lastFrameTS && (ft == BASIC_DATA || ft == ENGINEERING_DATA)) {
    lastFrameTS = radar.frameStartMillis();
```

Since 1.1.0 `frameStartMillis()` changes only when a data frame arrives, so the `frameType()` test in basic_presence and rd01_module is no longer needed. The soak test showed that frames arrive inside the configuration functions too (one per configuration cycle), and `read()` returns 0 for them, so `read()`'s return value cannot replace this test (radar_menu's `waitForData()` uses `radar.read() && ...` and therefore can react one frame late).

**Proposal:** a counter of data frames kept by the library, and one call that answers "is there a new one since I last asked":

```cpp
bool newData();   // true once for every new data frame (also one received inside a configuration function)
```

implemented with one `uint8_t`/`bool` member set in `nextFrame()` and cleared by `newData()`. The examples become `radar.read(); if (radar.newData()) { ... }`. You earlier decided against a frame counter (`frameCount()`); this is a smaller variant (a flag), only proposed because the same code appears 9 times.

### 5.6 Results that need a validity test in every example

The same checks are repeated in the examples because the `req...()` functions return zeros on failure:

| Test | Where |
|---|---|
| `p.maxDistanceGateN == 0` (parameters failed) | ack_timing, auto_threshold, configure_and_persist, persistence_check, radar_menu, radar_web, soak_test (2) |
| `v.type \|\| v.major \|\| v.minor \|\| v.bugfix` (firmware) | radar_menu, radar_web |
| a loop over the 6 MAC bytes | radar_menu, radar_web |
| `r != DR_0_75 && r != DR_0_2` / `r != DR_ERROR` | radar_web, persistence_check |

`reqAuxControl(AuxControl&)` already returns `bool` and fills a reference. **Proposal:** add the same form for the others, `bool reqParameters(RadarParameters&)`, `bool reqFirmwareVersion(FirmwareVersion&)`, `bool reqMacAddress(MACaddress&)`, and keep the current functions as they are (no break). With §4.1 these are the primary implementations and the old ones are one-line wrappers.

### 5.7 Baud rate codes

radar_menu and radar_web contain the same table that maps `BaudRate` codes to the speed in baud (8 entries). A `static unsigned long baudValue(BaudRate)` (and the reverse) in the library would remove both copies; the protocol defines the mapping, so it belongs to the library.

### 5.8 Version macro

`HLK_LD_LIB_VERSION 1.1.0` cannot be compared or printed without extra macro tricks. Proposal: `HLK_LD2410_VERSION "1.1.0"` plus `HLK_LD2410_VERSION_MAJOR/MINOR/PATCH` numbers. One-time change; nobody uses the old macro.

## 6. Repeated code in the examples

Each example must compile on its own in the Arduino IDE, so the examples cannot share a source file. Repetition is only worth removing where the library can offer the function (§5.5 to §5.7). The rest:

| What | Where | Proposal |
|---|---|---|
| `RADAR_RX_PIN 26`, `RADAR_TX_PIN 27`, `Serial1.begin(...)`, `radar.begin(Serial1)` | all 11 | Leave: every example must show the wiring |
| `tryBaud()`, `findRadar()`, `supports()`, `readFirmware()`, `readMac()`, `waitForData()`, `restartRadar()`, the baud table | radar_menu and radar_web, nearly identical | §5.5 to §5.7 shrink them. A library `findBaudRate(HardwareSerial&)` is not proposed, because `updateBaudRate()` is ESP32-specific |
| Printing the parameters | configure_and_persist, radar_menu, persistence_check, auto_threshold | Leave: each prints what its purpose needs |
| `INTER_COMMAND_DELAY_MS 50`, `ACK_TIMEOUT_MS 100/250` | radar_menu, radar_web, rd01_module, soak_test | soak_test (an LD2410 test) carries the comment "the RD-01 may answer slower than the LD2410" copied from rd01_module, and its two defines stand in the middle of the file. On the LD2410 ack_timing measured: pause 0 ms is enough, the longest ACK was 21 ms, suggested timeout 30 to 50 ms. The defaults of the library (0 ms, 50 ms) fit; the examples could use them and only rd01_module set its own |
| `else if (ft != ACK_FRAME) st.unknown++` | soak_test | Dead since 1.1.0 (`frameType()` never returns `ACK_FRAME`, and `frameStartMillis()` only changes for data frames). The `unknown` counter can never count; remove it or count `UNKNOWN_FRAME` only |
| The `frameType()` test next to `frameStartMillis()` | basic_presence, rd01_module | No longer needed since 1.1.0, see §5.5 |
| `radar.read() == 0` as "nothing new" | ack_timing (2), radar_menu `waitForData()` | Correct in ack_timing (no command runs in between). In radar_menu a frame completed from bytes a command left in the buffer is seen at the next `read()` that gets bytes, about 100 ms later. §5.5 fixes it |

## 7. Order I would suggest

| Step | Change | Breaks the API? | Gain |
|---|---|---|---|
| 1 | Remove dead code: `FrameHeadByte`, unused `FrameField` words, commented-out blocks, `readAckFrame()` without argument, `String` dump overloads, leftover comments; `clearRing()`; `protocolVer` in the initializer list | No (none of it is used or documented) | Clearer header |
| 2 | `transact()` (§4.1, §4.2, §4.6, §4.7): one command path with the ACK length check everywhere | No | ~60 lines, a real fix for 4 functions that do not check the ACK length |
| 3 | Bool-returning `req...(T&)` overloads (§5.6) and `baudValue()` (§5.7) | No (additions) | Simpler examples |
| 4 | `newData()` (§5.5), and use it in the 9 places in the examples | No (addition) | Simpler examples, fixes the late reaction in radar_menu |
| 5 | Low-level API for ack_timing, then `write()`, `sendCommand()`, `commandAccknowledged()`, `setParameters()`, `readAckFrame()` private (§5.1) | Yes, for sketches that use the internals | Freedom to change the internals |
| 6 | Deprecate `frameType(CURRENT_FRAME)` and `frameStartMillis(false)`, remove later with `FrameCL` and `lastFillTS` (§5.2) | Yes, after the deprecation period | 4 bytes RAM, less code |
| 7 | Log levels (§5.4), version macro (§5.8) | No | Documentation matches the behaviour |

Steps 1 to 4 fit in a 1.2.0 without breaking anything. Steps 5 and 6 change the API and need a note in the history (or wait for 2.0). Every step can be checked with the 75 host tests, the ESP32 compile of the 11 examples, and the soak test on the radar.

## Implementation

Steps 1 to 7 are implemented on `LD2410circ` (not committed), all inside 1.1.0, which is not released yet. Decisions taken on the way:

- **Step 5:** `write()` became the public `sendRaw()`; new read-only `lastAckReply()` and `lastAckStatus()`. `sendCommand()`, `commandAccknowledged()`, `setParameters()` are private, `readAckFrame()` is removed. `ack_timing` measures as before with `sendRaw()`, `ackMillis()`, `lastAckReply()`, `lastAckStatus()`, and its verification step calls the public functions.
- **Step 6:** removed instead of deprecated: `frameType(CURRENT_FRAME)`, `frameStartMillis(false)`, `FrameCL`, `lastFillTS`. `frameStartMillis()` is renamed to `dataMillis()` (pairs with `ackMillis()`); the old name stays as a `[[deprecated]]` alias. `UNIDENTIFIED_FRAME` and `ACK_FRAME` stay in `FrameType` for compatibility, documented as not returned.
- **Dumps (§5.3):** `_dumpLastFrame()`, `_dumpCurrentFrame()`, `_dumpFrame()` are replaced by `dumpFrame(Print&)` and `dumpAckFrame(Print&)`, which always print (`[]` before the first frame). The internal frame dumps of level 7 are unchanged.
- **Step 7:** the log levels and messages are left as they are (your decision). Version macros `HLK_LD2410_VERSION` "1.1.0" and `_MAJOR` / `_MINOR` / `_PATCH`; the old `HLK_LD_LIB_VERSION` is kept.
- **Checks:** 85 host tests pass (with default and with all logging), all 11 examples compile for ESP32 without warnings, `arduino-lint` (strict) reports nothing, Doxygen has no warnings. `basic_presence`: 289,965 bytes of flash (1.0.0: 289,977). Not run on the real radar after these steps.
