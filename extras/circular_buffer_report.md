# Reading the frames through a circular buffer: comparison and plan

Branch `LD2410circ`, compared with version 1.0.0. **Implemented** on this branch (not committed); the results are in "Results of the implementation" at the end.

## Conclusion

The circular buffer is worth doing, but not because it handles errors better. The present parser already finds every undamaged frame after an error, and so does the new one. The gains are:

- **Simpler code.** Losing sync becomes "move the tail by one byte". The push-back buffer, the buffer swapping and the state machine disappear.
- **Fewer calls to the UART driver.** The bytes are read in blocks: about 2 calls per frame instead of about 70 in my test.
- **Target data stays available during configuration**, because data frames and ACKs get separate final buffers (decided).

The RAM per object stays about the same, about 290 bytes instead of 300.

## How the figures were obtained

I ran the real 1.0.0 parser and a separate model of the new one on the same simulated byte streams on the PC: 9 kinds of errors, 200,000 frames each, delivered byte by byte and in blocks of up to 120 bytes. The model is not library code. **Nothing has been measured on an ESP32 or with a real radar.**

## The two approaches

| | Present (1.0.0) | Circular buffer |
|---|---|---|
| Buffers | 2 frame buffers of 80 + 80 push-back | 128 circular + 48 for the last data frame + 64 for the last ACK |
| Reading the UART | `available()` and `read()` for every byte | `available()`, then one or two blocks |
| Parsing | state machine, one byte at a time | looks at the frame that begins at the tail: valid, incomplete or not a frame |
| Lost sync | copy the bytes to the push-back buffer, then parse them again | tail + 1 |
| Valid frame | swap two pointers | copy at most 64 bytes (in 1 or 2 parts) |
| Address of the valid frame | one of two | fixed for data and fixed for ACKs, both divisible by 4 |

## Error scenarios

In all the simulated scenarios both approaches returned the same frames in the same order, and neither lost an undamaged frame. The last three rows were not simulated; they follow from reading the code.

| Scenario | Present | Circular buffer |
|---|---|---|
| No errors | all frames | same |
| Byte lost in a frame (UART overflow) | that frame is dropped, the next one is found inside the bytes already read | same, without copying |
| Extra byte in a frame | frame dropped; accepted if the byte changes nothing that can be checked | same |
| 5 to 60 bytes lost | the next undamaged frame is found | same |
| Start in the middle of a frame | skipped up to the next header | same |
| Noise, also with `F4` / `FD` bytes | skipped | same |
| Wrong header, type, inner marker or footer | frame dropped, search continues from its 2nd byte | same |
| Wrong length in a data frame | rejected after 7 bytes | same |
| Wrong length in an ACK | waits for up to 80 bytes | waits for up to 64 bytes, so it recovers sooner |
| False ACK header | a good frame behind it can be reported one frame period (about 100 ms) later | same |
| **Wrong value inside a frame** | **not detected** | **not detected** |
| Radar goes silent in the middle of a frame | the rest is completed wrongly, rejected, next frame found | same |
| Wrong baud rate | no frames | same |
| `loop()` blocked for too long | the UART buffer overflows | same |

Two limits stay as they are:

- **The protocol has no checksum.** When one random bit in a frame was flipped, about 57% of those frames were accepted, because the bit was in a value and not in a marker. No parser can see that. Checking the ranges (target state 0 to 3, energy up to 100) would catch some of them, and would be a separate change.
- **The circular buffer does not protect against a blocked `loop()`.** It is filled only when `read()` is called. The default 256-byte buffer of the ESP32 driver holds about 5 engineering frames, about half a second. The remedy is still `setRxBufferSize()`.

## Speed

| | Present | Circular buffer |
|---|---|---|
| UART driver calls per frame, bytes in blocks | about 70 | about 2 |
| UART driver calls per frame, byte by byte | 103 | 103 |
| PC time per engineering frame, no errors | 275 ns | 45 ns |
| PC time per engineering frame, every 3rd damaged | 289 ns | 57 ns |

- On the ESP32 every one of these calls locks a mutex, so fewer calls should help there too. How much has to be measured.
- The radar sends only about 10 frames per second, so the saving will hardly be noticed in a sketch. It is not a reason by itself.
- The extra copy of the valid frame costs much less than the calls it replaces.

## Memory

RAM for one object (32-bit). The first row is measured, the others are calculated:

| | Bytes |
|---|---|
| Present | 300 |
| Circular 128, one final buffer of 64 | about 240 |
| **Circular 128, separate data (48) and ACK (64) buffers: chosen** | **about 290** |
| Circular 256, separate data (48) and ACK (80, the present limit) buffers | about 435 |

The parser functions take about 700 bytes of flash now. I expect a similar or smaller size.

## Size of the buffers

- The longest known frames are the engineering frame (45 bytes) and the ACK with the parameters (38 bytes). Two of the longest are 90 bytes, so the next power of 2 is **128**.
- For the longest accepted frame I propose **64**: the radar itself reports a 64-byte buffer in its answer to "enable configuration mode". The present limit of 80 would need a circular buffer of 256 bytes to hold two frames.
- With 64 and 128 the buffer cannot get stuck: an incomplete frame takes at most 63 bytes, so at least 65 are always free for the rest of it.

## Address divisible by 4

- The present buffers already happen to be aligned on a 32-bit processor, because they follow a pointer in the class. `alignas(4)` would make it a guarantee.
- By itself it brings no speed. The frame structs are packed, so the ESP32 compiler still reads them byte by byte, even from an aligned buffer. I checked the generated code.
- It does allow the header to be read with one instruction, if that is written explicitly. The distances are at odd positions in the frame (bytes 9 and 12, counted from 0), so they cannot be aligned without unpacking the frame.

## Problems to solve in the implementation

1. **Wrap-around.** A frame can continue at the beginning of the buffer. Only the validation deals with this, through one small function that returns byte *i* after the tail. The structs are used only on the copy.
2. **Block reading must not wait.** `readBytes()` can wait for its timeout, so ask only for as many bytes as `available()` reports, and count the bytes really returned. It works with any `Stream`. Classes without their own `readBytes()`, such as `RadarTap` in `radar_web`, work but still read byte by byte underneath.
3. **Bytes left after an ACK.** The wait for an ACK stops at the ACK, while the following data frame may already be in the circular buffer and no longer in the UART. So `read()` must parse the buffer first, even if the UART is empty. It can then complete a frame and return 0, which today happens only rarely. The loops in the examples are not affected, but this must be documented.
4. **Dropping old data.** `enableConfigMode()` empties the UART to get rid of old frames. It must also empty the circular buffer.
5. **Time of the frame.** Taken when the frame is complete, see "Timestamps" below.
6. **Public functions for the frame being received.** `frameType(CURRENT_FRAME)`, `frameStartMillis(CURRENT_FRAME)` and `_dumpCurrentFrame()` have to read from the circular buffer.
7. **Use from several tasks.** The library is not thread safe and that does not change. But a getter called from another task during the copy could see half of the old and half of the new frame. Today the pointer swap makes that less likely.
8. **Buffer sizes as build flags.** They change the size of the class, so they must be the same for the sketch and the library, like `_LOG_LEVEL`.

## Two existing faults found on the way

The new design removes both:

- **After `restart()` the getters can return an old frame.** `init()` always selects the same one of the two buffers as "last". Depending on how many frames came before, that is the ACK or an old data frame. I reproduced it with the 1.0.0 code: after 2 data frames and an ACK, `hasTargetData()` is true again with old values.
- **The buffers and the time of the last frame are not initialised** in the constructor. For a global object they are zero, for a local or `new` object they are random until the first frame.

## Timestamps

### In 1.0.0

| Where | What it does |
|---|---|
| `parseByte()` | `currentFrameStartTS = millis()` when a possible first byte (`F4` or `FD`) is parsed, also when the bytes are parsed again after a rejected frame |
| `swapBuffers()` | copies it to `lastFrameStartTS` when a valid frame is complete |
| `frameStartMillis(bool)` | returns one of the two, the last frame by default |

- **No library function uses them.** The ACK wait and the timeouts have their own `millis()`.
- **Neither is initialised in the constructor.**
- **The time is not when the byte arrived** at the UART, but when `read()` got to it. It includes the delay of `loop()`.

### Users

- **Detecting a new frame:** all examples and the README compare `frameStartMillis()` with the previous value. Only the change matters, not the time itself.
- **Time of the data:** only `radar_web` sends it to the page, which uses it for the time axis of the graph and to detect gaps longer than 1.5 s. A few milliseconds make no difference there.
- **Nobody uses `frameStartMillis(CURRENT_FRAME)`**, neither the examples nor the tests.
- **One test** checks the value (`parses_basic_frame_from_datasheet`, 100). With the simulated clock the completion time is the same.

### Start or completion

At the default 256000 baud the ESP32 driver passes the received bytes on in blocks. It waits for 120 bytes, or for a pause after the last byte. A whole frame (1.8 ms on the line) therefore arrives at once. The first byte and the completion are processed in the same `read()` call, nearly always within the same millisecond.

At 57600 baud and below, the driver passes on every byte. Then the two times differ by the length of the frame on the line: an engineering frame takes about 8 ms at 57600 and 47 ms at 9600.

### Proposal for the circular buffer

- **Keep the time of completion.** It is a single `millis()` when the valid frame is copied, with no state for an incomplete frame.
- **Keeping the start time is not necessary.** Every user only needs a value that changes with each new frame. Keeping it would take a stored time and a flag for the frame at the tail, which must be reset at every rejected byte. It would also mean only "when `read()` got to the first byte", not when the byte arrived.
- **The name `frameStartMillis()` stays**, so no sketch has to change. Its description becomes "time when the frame was received".
- **`frameStartMillis(CURRENT_FRAME)` stays for compatibility.** It returns the time of the last block read from the UART, which is when the bytes of the incomplete frame arrived as far as the library can tell. In the documentation it is marked as not recommended.
- **ACKs** get their own completion time in `ackMillis()`.
- **Both times start at 0.**

### A weakness of both approaches

Detection by time fails if two frames complete in the same millisecond in two different `read()` calls: the second one would not be noticed. At 10 frames per second this practically never happens. In one call the getters only show the last frame anyway, so nothing is hidden. A frame counter (`frameCount()`) would avoid this. Decided: not added, the timestamps stay the only way to detect a new frame.

## Decided: separate buffers for data frames and ACKs

The last data frame is no longer overwritten by the ACKs. One rule keeps this consistent: **the getters, `hasTargetData()`, `hasEngineeringData()`, `frameType()` and `frameStartMillis()` all describe the last data frame.** ACKs are handled separately.

`frameStartMillis()` has to follow this rule. The README and the examples detect new data with `hasTargetData() && frameStartMillis() != lastFrame`. If an ACK still changed the time, this would report the old data as new after every command.

What changes for a sketch:

| | 1.0.0 | New |
|---|---|---|
| Getters after a command | 0 until the next data frame | the last target data |
| `hasTargetData()` after a command | false until the next data frame | stays true |
| `frameStartMillis()` | changes with data frames and ACKs | changes with data frames only |
| `frameType()` | can be `ACK_FRAME` | type of the last data frame, never `ACK_FRAME` |
| After `restart()` | sometimes an old frame | no data until the first new frame |

- **The data can be older than before.** If the radar stays in configuration mode or stops sending, the getters go on returning the last values. A sketch that needs fresh data has to check `millis() - radar.frameStartMillis()`. A radar that stops sending already behaves like this in 1.0.0.
- **A new function is needed:** `ackMillis()`, the time when the last ACK was received. `ack_timing` finds the ACK with `frameType()` and `frameStartMillis()`, which will not work any more. It is the only example that has to be changed.
- **Two existing tests have to be changed:** `target_getters_return_0_while_an_ack_is_the_last_frame` and the last part of `light_level_and_out_state_need_engineering_frame` check exactly the old behaviour.
- **User sketches that wait for `ACK_FRAME` themselves** will stop working. This is probably rare, because the configuration functions do the waiting, but it belongs in the history of changes.

## Implementation plan

Not started. Commits only when you ask.

1. **Tests first** (`test/test_hlk_ld2410.cpp`), before the library is changed:
   - a frame across the end of the buffer, for every possible position
   - all single lost, changed and inserted bytes, in blocks of different sizes
   - a data frame directly after an ACK, completed by `read()` with an empty UART
   - long false ACK, full buffer, noise made of header bytes
   - no old data after `restart()`; both final buffers divisible by 4
   - after a command the getters still return the last data, and `frameStartMillis()` has not changed
   - `frameStartMillis()` is the time of completion, also when the frame arrives in pieces at different milliseconds
   - a damaged or foreign ACK does not touch the data, and a data frame does not touch the ACK
   - `target_getters_return_0_while_an_ack_is_the_last_frame` replaced by its opposite
   - `readBytes()` is never asked for more than is available
   - a comparison with the frames returned by 1.0.0 on random damaged streams (run outside the repository)
2. **Header** (`src/HLK_LD2410.h`):
   - `HLK_LD2410_MAX_FRAME` (64) and `HLK_LD2410_RING_SIZE` (128) instead of `RECEIVE_BUFFER_SIZE`, changeable with build flags
   - new public function `ackMillis()`; `lastFrameStartTS` / `currentFrameStartTS` replaced by `dataMillis`, `ackMillis_` and the time of the last block read, all set to 0 in `init()`
   - compile-time checks: power of 2, at least two frames, frame sizes divisible by 4, the engineering frame fits in `lastData`
   - members `alignas(4) lastData[48]`, `alignas(4) lastAck[HLK_LD2410_MAX_FRAME]`, `ring[]`, `head`, `tail`; the two buffers, two pointers, push-back buffer and its counters removed
3. **Parser** (`src/HLK_LD2410.cpp`):
   - `fillRing()` reads blocks from the UART
   - `checkFrame()` answers valid, incomplete or not a frame, with the same rules as now
   - `nextFrame()` skips, rejects, or copies the valid frame into the data or the ACK buffer and moves the tail; it returns which of the two it was
   - `parseByte()`, `rejectFrame()` and `swapBuffers()` removed
4. **Connect the rest:** `read()`, `pollFrame()`, `enableConfigMode()`, `init()`, `begin()` and the functions for the current frame. The getters read `lastData`; `waitForAck()`, `commandAccknowledged()` and the functions that read settings use `lastAck`. All the existing functions keep their names and parameters.
5. **Example** `ack_timing`: detect the ACK with `ackMillis()`
6. **Check on the PC:** 63 of the 65 existing tests with their expectations unchanged, the two changed ones, the new tests, and `radar_web` with the simulated radar.
7. **Check for ESP32 only:** compile all examples without warnings and compare RAM and flash with 1.0.0.
8. **Check on your hardware, by you or with your permission:** `soak_test` and `ack_timing` with 1.0.0 and with the new version, and the time spent in `read()`.
9. **Documentation:** "How it works", "Configuration mode" and the function table in the README, the comments of the getters, `keywords.txt`, history with the changed behaviour, Doxygen. The version number is your decision; I would suggest 1.1.0.

The work is finished when all the old and new tests pass, no undamaged frame is lost in the random comparison, the examples compile with only `ack_timing` changed, and the soak test on the radar is not worse than with 1.0.0.

## Results of the implementation

- **Host tests:** 75 of 75 pass, with the default logging and with all logging compiled in. That is 63 unchanged tests, 2 changed to the new behaviour, and 10 new ones. The new tests cover every start position in the circular buffer, every single lost, changed or inserted byte in blocks of 1 to 200 bytes, a long false ACK, more bytes than the buffer holds, restart, completion time, and `readBytes()` never asked for more than is available.
- **Comparison with 1.0.0:** 20,000 random damaged streams with 1.2 million frames, fed byte by byte and in blocks of up to 30 and 300 bytes. The new parser returned every frame that 1.0.0 returned, in the same order, with one exception. In 79 streams, 1.0.0 accepted a garbage "ACK" of 65 to 80 bytes that began with a false header and ended at the footer of a real ACK. The new parser rejects it, because it is longer than 64 bytes, and returns the real frames inside it as well.
- **Memory:** the object is 284 bytes instead of 300 (32-bit, measured).
- **ESP32:** all 11 examples compile without warnings. `basic_presence` compared with 1.0.0: 16 bytes less RAM, but 192 bytes more flash. The library code grew from 949 to 1155 bytes, more than the "similar or smaller" I expected, because the access to the circular buffer is inlined in many places.
- **`arduino-lint`:** no errors or warnings in strict mode. HLK_LD2410 1.0.0 is now in Arduino's Library Manager, so it has to be checked with `--library-manager update`.
- **`radar_web` with the simulated radar:** live data at 9.9 frames per second, with no frame lost except the damaged ones and every raw byte shown. Applying a setting reads the values back correctly, and the restart works: the data stops until the first new frame, and the settings are read again.
- **Real radar (ESP32, LD2410 at 256000 baud, 13.12.2026):** `soak_test` (10 minutes, engineering frames, a configuration cycle every minute) and `ack_timing`, each once with 1.0.0 and once with 1.1.0.

  | | 1.0.0 | 1.1.0 |
  |---|---|---|
  | soak_test result | PASSED | PASSED |
  | data frames in 600 s | 5946 | 5956 |
  | implausible frames, gaps over 300 ms, failed configuration cycles | 0 | 0 |
  | longest time between two frames | 101 ms | 111 ms |
  | bytes returned by `read()` minus bytes of the counted frames | 0 | -405 |
  | ACK delay in a configuration session, average / longest | 4.72 / 20.91 ms | 4.11 / 11.27 ms |
  | ACK delay of "enable config" while reporting, average (basic / engineering) | 4.26 / 4.10 ms | 4.01 / 3.87 ms |
  | "enable config" without an ACK in time while reporting (of 100, basic / engineering) | 1 / 2 | 3 / 2 |
  | suggested ACK timeout | 50 ms | 30 ms |

  1.1.0 counts one more data frame in almost every configuration cycle. It is a frame that arrives while a command waits for its ACK: 1.0.0 dropped it, 1.1.0 keeps it as the last data. The library reads its bytes inside the command, not in `read()`, so `soak_test` showed a negative number of discarded bytes (9 frames of 45 bytes). This was a fault of the test's counting, not lost or extra bytes. The bytes returned by `read()` were the same in both runs. `soak_test` now counts these frames separately (`inCfg`) and leaves their bytes out of the comparison. A second 10-minute run of 1.1.0 with the corrected test: PASSED, 5956 frames, 10 of them in configuration cycles (one per cycle), 0 bytes discarded, longest time between frames 101 ms.

  Every command's ACK was seen 0.3 to 0.8 ms earlier with 1.1.0, most for the longest ACK (read parameters), which fits reading in blocks. The longest delays and the ACKs missing while reporting vary from run to run; one run of each is not enough to call them a difference. In the first 1.1.0 run the longest time between frames grew slowly from 101 to 111 ms over the 10 configuration cycles. In the second run, with the corrected test, it stayed at 101 ms, so it was not a lasting change; I have not found its cause.
- **Not checked:** the time spent in `read()` on the ESP32.

