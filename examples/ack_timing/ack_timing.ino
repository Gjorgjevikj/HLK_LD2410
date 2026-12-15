/*
    ack_timing - measures how fast the radar answers the configuration commands (ESP32)

    Purpose: find low but reliable values for setInterCommandDelay() and setFrameTimeOut()
    (INTER_COMMAND_DELAY_MS and ACK_TIMEOUT_MS in the other examples) for your module.

    The radar accepts commands only in configuration mode, where it does not report targets. While it is
    reporting, the only command it accepts is "enable config". So there are two different ways to use it,
    and they are measured separately:

      A. CONFIG SESSION - the radar is already in configuration mode and several commands are sent one after another:
             enableConfigMode(); reqFirmwareVersion(); reqParameters(); ... disableConfigMode();
         measured: the commands only, "enable config" and "end config" are sent outside of the measurement.

      B. REPORTING, BASIC FRAMES - the radar is sending basic data frames and has to enter configuration mode:
             enableConfigMode();
         measured: only the ACK delay of "enable config". It arrives while the radar is busy reporting, so the ACK
         may take longer or the command may be missed. No pause between commands is involved here: before every
         "enable config" the test waits for a data frame and then for a random part of the reporting interval.

      C. REPORTING, ENGINEERING FRAMES - the same as B, but with the longer engineering frames (45 instead of 23 bytes).

    The steps of A:
      1. measure  a long pause between the commands: minimum / average / maximum ACK delay of every command
      2. sweep    ever shorter pauses (sweepDelays[]), stops at the first one at which commands fail
      3. verify   the suggested values with the normal library functions
    The steps of B and C:
      1. measure  minimum / average / maximum ACK delay of "enable config", waiting up to ENABLE_TIMEOUT_MS,
                  and how many of the commands would be acknowledged in time with shorter timeouts (tolerances[])
      2. verify   the suggested timeout with enableConfigMode() / disableConfigMode()
    A summary that compares A, B and C is printed at the end. The whole test takes about 3 minutes.

    The ACK delay is the time from the last byte of the command sent to the complete ACK frame received.
    A command is never sent twice in a row, only a command that failed may be repeated.

    The pause (inter-command delay) is counted from the end of sending the previous command and the library
    always waits for the ACK first, so a pause shorter than the ACK delay has the same effect as no pause.

    In B and C every "enable config" is sent only once and counted as
      acknowledged   the ACK arrived within ENABLE_TIMEOUT_MS
      ignored        no ACK and the radar went on reporting
      no ACK in time the radar stopped reporting (it did enter configuration mode), but the ACK was lost or too late
    enableConfigMode() of the library sends the command up to 3 times, so a few missed ones are harmless.

    Please note:
      - with WRITE_COMMANDS 1 the current parameters of the radar are read and the SAME values are written back
        in every round of the config session (A). Writing is probably the slowest operation, so it should be
        measured, but it may wear the flash memory of the module: about 120 rounds with 2 writes each per run.
        Do not leave the sketch running on a board that restarts often.
      - the radar is left in basic (not engineering) reporting mode
      - commands that the module does not answer are left out (e.g. MAC address on the RD-01)
      - factory reset, restart, baud rate and Bluetooth commands are not measured, as they change the module
        settings. They may need a longer timeout.

    Send 'r' in the serial monitor to run the test again.

    Results on real modules: ld2410.out.txt (LD2410) and RD-01.out.txt (Ai-Thinker RD-01) in this folder.
    No pause between the commands was needed on either; the suggested ACK timeout was 50 ms for the LD2410
    and 100 ms for the RD-01.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND (the RD-01 at 3.3 V).
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX
#define RADAR_BAUD 256000

#define WRITE_COMMANDS 1 // 1: also measure the commands that write parameters (the values are not changed)
#define TEST_GATE 3      // the gate whose sensitivity is written back

// number of rounds: in one round of the session every command is sent once
#define SESSION_MEASURE_ROUNDS 20
#define SESSION_SWEEP_ROUNDS 10
#define REPORTING_ROUNDS 100 // "enable config" commands sent while reporting (B, C)
#define VERIFY_ROUNDS 20

#define LONG_DELAY_MS 200UL      // pause between the commands while measuring (surely long enough)
#define LONG_TIMEOUT_MS 1000UL   // wait for an ACK in the session (surely long enough)
#define ENABLE_TIMEOUT_MS 150UL  // wait for the ACK of "enable config" while reporting; also the longest timeout suggested for it
#define REPORT_INTERVAL_MS 100   // the radar sends a data frame about every 100 ms
#define REPORT_TIMEOUT_MS 2000UL // give up waiting for a data frame after this time
#define MAX_FAILURES 5           // give up a step after this many failures

const unsigned long sweepDelays[] = { 50, 30, 20, 10, 5, 2, 1, 0 }; // pauses in ms, descending (A)
const unsigned long tolerances[] = { 10, 20, 40, 60, 80, 100, ENABLE_TIMEOUT_MS }; // timeouts in ms, ascending (B, C)
const int N_TOLERANCES = sizeof(tolerances) / sizeof(tolerances[0]);

enum Situation { CONFIG_SESSION, REPORTING_BASIC, REPORTING_ENGINEERING, N_SITUATIONS };
const char* const situationNames[N_SITUATIONS] =
    { "A. config session", "B. reporting, basic", "C. reporting, engineering" };

struct Command
{
    const char* name;
    HLK_LD2410::RadarCommand cmd;
    bool inSession;   // sent in the config session (A)
    uint8_t valueLen; // number of value bytes after the command word
    uint8_t value[18];
    bool use;         // false: not answered by this module / not to be sent
    // ACK delay statistics of the current step
    unsigned long acked, failed, minUs, maxUs;
    unsigned long long sumUs;
};

// The commands in the order in which they are sent. No command may follow itself, so the first and the last
// command of the session must differ.
Command commands[] = {
    { "enable config",         HLK_LD2410::ENABLE_CONFIG_MODE,       false,  2, { 0x01, 0x00 } }, // measured while reporting (B, C)
    { "read firmware",         HLK_LD2410::READ_FIRMWARE_VERSION,    true,   0, {} },
    { "read parameters",       HLK_LD2410::READ_PARAMETER,           true,   0, {} },
    { "engineering on",        HLK_LD2410::ENABLE_ENGINEERING_MODE,  true,   0, {} },
    { "read MAC",              HLK_LD2410::READ_MAC_ADDRESS,         true,   2, { 0x01, 0x00 } },
    { "write gates+duration",  HLK_LD2410::SET_MAX_DIST_AND_DUR,     true,  18, {} }, // value: see prepareCommands()
    { "read resolution",       HLK_LD2410::READ_DISTANCE_RESOLUTION, true,   0, {} },
    { "write sensitivity",     HLK_LD2410::SET_GATE_SENS_CONFIG,     true,  18, {} }, // value: see prepareCommands()
    { "read aux control",      HLK_LD2410::READ_AUX_CONTROL,         true,   0, {} },
    { "engineering off",       HLK_LD2410::DISABLE_ENGINEERING_MODE, true,   0, {} }
};
Command& enableConfig = commands[0];

enum Result { ACKED, REJECTED, NO_ACK };

// average and maximum ACK delay of several commands
struct Delays
{
    unsigned long count, maxUs;
    unsigned long long sumUs;
};

struct SituationResult
{
    bool valid;          // false: could not be tested
    Delays delays;       // of the measure step: all the commands (A) / "enable config" (B, C)
    unsigned long longestUs; // longest ACK delay in all the successful steps
    unsigned long sent, ignored, late; // "enable config" commands (B, C)
    unsigned long lowestPause, pause;  // lowest reliable and suggested pause (only A)
    unsigned long timeout; // suggested timeout
    int failedVerify;
};

HLK_LD2410 radar;
HLK_LD2410::RadarParameters original;

// ---------------------------------------------------------------- commands

// value of the commands with three word / value pairs: 00 00 v0 01 00 v1 02 00 v2 (v = 4 bytes, little endian)
void setValue(Command& c, uint32_t v0, uint32_t v1, uint32_t v2)
{
    const uint32_t v[3] = { v0, v1, v2 };
    for (int i = 0; i < 3; i++)
    {
        uint8_t* p = c.value + 6 * i;
        p[0] = i;
        p[1] = 0;
        for (int b = 0; b < 4; b++)
            p[2 + b] = v[i] >> (8 * b);
    }
}

// the write commands get the values that are already stored in the radar
void prepareCommands()
{
    for (Command& c : commands)
    {
        c.use = true;
        if (c.cmd == HLK_LD2410::SET_MAX_DIST_AND_DUR)
        {
            c.use = WRITE_COMMANDS;
            setValue(c, original.maxMovingDistanceGateN, original.maxStaticDistanceGateN, original.noPersonDuration);
        }
        else if (c.cmd == HLK_LD2410::SET_GATE_SENS_CONFIG)
        {
            c.use = WRITE_COMMANDS;
            setValue(c, TEST_GATE, original.motionSensitivityDistanceGate[TEST_GATE], original.restSensitivityDistanceGate[TEST_GATE]);
        }
    }
}

void clearStats()
{
    for (Command& c : commands)
    {
        c.acked = c.failed = c.maxUs = 0;
        c.minUs = 0xFFFFFFFFUL;
        c.sumUs = 0;
    }
}

// Sends one command and measures the time until its ACK has been received (data frames are skipped).
// The library functions check for the ACK once per millisecond; here it is polled continuously.
Result issue(Command& c, unsigned long timeout = LONG_TIMEOUT_MS)
{
    uint8_t frame[4 + 2 + 2 + sizeof(c.value) + 4] = { 0xFD, 0xFC, 0xFB, 0xFA };
    int n = 4;
    frame[n++] = 2 + c.valueLen; // length of command word + value
    frame[n++] = 0;
    frame[n++] = c.cmd & 0xFF;
    frame[n++] = c.cmd >> 8;
    for (int i = 0; i < c.valueLen; i++)
        frame[n++] = c.value[i];
    for (int i = 4; i > 0; i--) // 04 03 02 01
        frame[n++] = i;

    radar.read(); // process what has been received until now
    const unsigned long previousAck = radar.ackMillis();
    radar.sendRaw(frame, n); // waits for the inter-command delay and returns when the last byte has been sent
    const unsigned long sentAt = micros();
    while (micros() - sentAt < timeout * 1000UL)
    {
        if (radar.read() == 0)
        {
            yield();
            continue;
        }
        if (radar.ackMillis() == previousAck)
            continue; // no new ACK frame yet (data frames have their own buffer)
        const unsigned long us = micros() - sentAt;
        if (radar.lastAckReply() != (c.cmd | 0x0100) || radar.lastAckStatus() != 0) // the command word and the status
            return REJECTED;
        c.acked++;
        c.sumUs += us;
        if (us < c.minUs) c.minUs = us;
        if (us > c.maxUs) c.maxUs = us;
        return ACKED;
    }
    return NO_ACK;
}

// after a failure: let the radar recover and drop an ACK that comes too late
void settle()
{
    delay(300);
    radar.read();
}

// issues a command and counts a failure, returns the number of failures (0 / 1)
int issueAndCount(Command& c)
{
    if (issue(c) == ACKED)
        return 0;
    c.failed++;
    settle();
    return 1;
}

// ---------------------------------------------------------------- A: config session

// all the commands one after another, the radar is already in configuration mode
int sessionRound()
{
    int failures = 0;
    for (Command& c : commands)
        if (c.use && c.inSession)
            failures += issueAndCount(c);
    return failures;
}

// ---------------------------------------------------------------- B, C: reporting mode

HLK_LD2410::FrameType reportType(Situation s)
{
    return s == REPORTING_ENGINEERING ? HLK_LD2410::ENGINEERING_DATA : HLK_LD2410::BASIC_DATA;
}

// waits until a new data frame of the given type arrives: the radar is really reporting
bool waitForReport(HLK_LD2410::FrameType type)
{
    radar.read();
    radar.newData(); // forget the frames received until now
    const unsigned long start = millis();
    while (millis() - start < REPORT_TIMEOUT_MS)
    {
        radar.read();
        if (radar.newData() && radar.frameType() == type)
            return true;
        yield();
    }
    return false;
}

// Sends "enable config" REPORTING_ROUNDS times, each time while the radar is reporting.
// inTime[i] = how many of them were acknowledged within tolerances[i]
bool measureEnable(Situation s, SituationResult& res, unsigned long* inTime)
{
    for (int i = 0; i < N_TOLERANCES; i++)
        inTime[i] = 0;
    for (int r = 0; r < REPORTING_ROUNDS; r++)
    {
        if (!waitForReport(reportType(s)))
            return false;
        delay(random(REPORT_INTERVAL_MS)); // at any moment between two data frames
        radar.setInterCommandDelay(0);     // the previous command was sent long ago
        const unsigned long long sumBefore = enableConfig.sumUs;
        const Result result = issue(enableConfig, ENABLE_TIMEOUT_MS);
        radar.setInterCommandDelay(LONG_DELAY_MS);
        res.sent++;
        if (result == ACKED)
        {
            const unsigned long us = enableConfig.sumUs - sumBefore;
            for (int i = 0; i < N_TOLERANCES; i++)
                if (us <= tolerances[i] * 1000UL)
                    inTime[i]++;
        }
        else
        {
            enableConfig.failed++;
            settle();
            if (waitForReport(reportType(s)))
            {
                res.ignored++; // still reporting
                continue;
            }
            res.late++; // in configuration mode
        }
        if (!radar.disableConfigMode() && !radar.disableConfigMode()) // back to reporting, not measured
            return false;
    }
    return true;
}

// ---------------------------------------------------------------- the steps

// library settings that surely work, used for everything that is not measured
void safeTiming()
{
    radar.setInterCommandDelay(LONG_DELAY_MS);
    radar.setFrameTimeOut(LONG_TIMEOUT_MS);
}

bool setReportingMode(Situation s)
{
    safeTiming();
    const bool ok = s == REPORTING_ENGINEERING ? radar.enableEngineeringMode() : radar.disableEngineeringMode();
    return ok && waitForReport(reportType(s));
}

// runs a number of rounds of the session with the given pause between the commands, returns the number of failed commands
int runSession(unsigned long pause, int rounds)
{
    clearStats();
    safeTiming();
    int failures = 0;
    if (radar.enableConfigMode()) // not measured here
    {
        radar.setInterCommandDelay(pause);
        for (int r = 0; r < rounds && failures < MAX_FAILURES; r++)
            failures += sessionRound();
        safeTiming();
    }
    else
    {
        Serial.println("          entering configuration mode failed");
        failures = MAX_FAILURES;
    }
    if (!radar.disableConfigMode())
        radar.disableConfigMode();
    return failures;
}

// the command with the longest ACK delay in the current step
const Command& slowest()
{
    const Command* s = &commands[0];
    for (const Command& c : commands)
        if (c.maxUs > s->maxUs)
            s = &c;
    return *s;
}

void addDelays(Delays& d, const Command& c)
{
    d.count += c.acked;
    d.sumUs += c.sumUs;
    if (c.maxUs > d.maxUs)
        d.maxUs = c.maxUs;
}

float averageMs(unsigned long long sumUs, unsigned long count)
{
    return count ? sumUs / 1000.0f / count : 0.0f;
}

void printTable()
{
    Serial.println("command                 ACKs  failed   min ms   avg ms   max ms");
    for (const Command& c : commands)
    {
        if (c.acked + c.failed == 0)
            continue; // not sent in this situation
        Serial.printf("%-22s %5lu  %6lu", c.name, c.acked, c.failed);
        if (c.acked)
            Serial.printf(" %8.2f %8.2f %8.2f", c.minUs / 1000.0f, averageMs(c.sumUs, c.acked), c.maxUs / 1000.0f);
        Serial.println();
    }
}

// one line of the sweep: all the commands together
void printSweepLine(unsigned long pause, int failures, bool ok)
{
    Delays all = { 0, 0, 0 };
    for (const Command& c : commands)
        addDelays(all, c);
    Serial.printf("%8lu  %5lu  %6d %8.2f %8.2f  %-22s", pause, all.count, failures,
        averageMs(all.sumUs, all.count), all.maxUs / 1000.0f, all.count ? slowest().name : "-");
    Serial.println(ok ? "ok" : "NOT RELIABLE");
    for (const Command& c : commands)
        if (c.failed)
            Serial.printf("          failed: %s (%lu x)\n", c.name, c.failed);
}

// sends one command with the normal library function
bool libraryCall(const Command& c)
{
    switch (c.cmd)
    {
    case HLK_LD2410::SET_MAX_DIST_AND_DUR:
        return radar.setDistanceAndDuration(original.maxMovingDistanceGateN, original.maxStaticDistanceGateN, original.noPersonDuration);
    case HLK_LD2410::SET_GATE_SENS_CONFIG:
        return radar.setSensitivity(TEST_GATE, original.motionSensitivityDistanceGate[TEST_GATE], original.restSensitivityDistanceGate[TEST_GATE]);
    case HLK_LD2410::READ_FIRMWARE_VERSION:
    {
        HLK_LD2410::FirmwareVersion v;
        return radar.reqFirmwareVersion(v);
    }
    case HLK_LD2410::READ_PARAMETER:
    {
        HLK_LD2410::RadarParameters p;
        return radar.reqParameters(p);
    }
    case HLK_LD2410::ENABLE_ENGINEERING_MODE:
        return radar.enableEngineeringMode();
    case HLK_LD2410::DISABLE_ENGINEERING_MODE:
        return radar.disableEngineeringMode();
    case HLK_LD2410::READ_MAC_ADDRESS:
    {
        HLK_LD2410::MACaddress m;
        return radar.reqMacAddress(m);
    }
    case HLK_LD2410::READ_DISTANCE_RESOLUTION:
        return radar.reqDistanceResolution() != HLK_LD2410::DR_ERROR;
    case HLK_LD2410::READ_AUX_CONTROL:
    {
        HLK_LD2410::AuxControl a;
        return radar.reqAuxControl(a);
    }
    default:
        return false; // a command without a library function here
    }
}

// The session with the normal library functions and the suggested settings, returns the number of failures
int verifySession(unsigned long pause, unsigned long timeout)
{
    int failures = 0;
    for (int r = 0; r < VERIFY_ROUNDS && failures < MAX_FAILURES; r++)
    {
        safeTiming(); // entering configuration mode is tested in B and C
        if (!radar.enableConfigMode())
        {
            Serial.println("          failed: enableConfigMode()");
            failures++;
            settle();
            continue;
        }
        radar.setInterCommandDelay(pause);
        radar.setFrameTimeOut(timeout);
        for (const Command& c : commands)
        {
            if (!c.use || !c.inSession || libraryCall(c))
                continue;
            Serial.printf("          failed: %s\n", c.name);
            failures++;
            settle();
        }
        if (!radar.disableConfigMode())
        {
            Serial.println("          failed: disableConfigMode()");
            failures++;
            settle();
        }
    }
    safeTiming();
    return failures;
}

// enableConfigMode() while reporting with the suggested timeout, returns the number of failures
int verifyEnable(Situation s, unsigned long timeout)
{
    int failures = 0;
    for (int r = 0; r < VERIFY_ROUNDS && failures < MAX_FAILURES; r++)
    {
        if (!waitForReport(reportType(s)))
            return failures + 1;
        delay(random(REPORT_INTERVAL_MS));
        radar.setInterCommandDelay(0);
        radar.setFrameTimeOut(timeout);
        if (!radar.enableConfigMode())
        {
            Serial.println("          failed: enableConfigMode()");
            failures++;
            settle();
        }
        safeTiming();
        if (!radar.disableConfigMode())
            radar.disableConfigMode();
    }
    return failures;
}

// twice the longest ACK delay + 5 ms, rounded up to 10 ms
unsigned long timeoutFor(unsigned long longestUs)
{
    return (2 * longestUs / 1000 + 5 + 9) / 10 * 10;
}

// A: measure, sweep and verify
SituationResult testSession()
{
    SituationResult res = SituationResult();
    Serial.printf("\n=== %s ===\n", situationNames[CONFIG_SESSION]);
    Serial.println("The radar is in configuration mode (no data frames), the commands follow one after another.");

    // 1. measure
    Serial.printf("\n1. ACK delay, %d rounds, %lu ms between the commands\n", SESSION_MEASURE_ROUNDS, LONG_DELAY_MS);
    int failures = runSession(LONG_DELAY_MS, SESSION_MEASURE_ROUNDS);
    printTable();
    if (failures)
    {
        Serial.printf("Not reliable even with %lu ms between the commands - check the wiring and the power supply.\n", LONG_DELAY_MS);
        return res;
    }
    for (const Command& c : commands)
        addDelays(res.delays, c);
    res.longestUs = res.delays.maxUs;

    // 2. sweep
    Serial.printf("\n2. Shorter and shorter pause between the commands, %d rounds each\n", SESSION_SWEEP_ROUNDS);
    Serial.println("pause ms   ACKs  failed   avg ms   max ms  slowest command");
    bool limitFound = false;
    unsigned long oneAbove = LONG_DELAY_MS;
    res.lowestPause = LONG_DELAY_MS;
    for (unsigned long d : sweepDelays)
    {
        failures = runSession(d, SESSION_SWEEP_ROUNDS);
        printSweepLine(d, failures, failures == 0);
        if (failures)
        {
            limitFound = true;
            break;
        }
        oneAbove = res.lowestPause;
        res.lowestPause = d;
        if (slowest().maxUs > res.longestUs)
            res.longestUs = slowest().maxUs;
    }
    res.pause = limitFound ? oneAbove : res.lowestPause; // one step above the lowest reliable one if a shorter one failed
    res.timeout = timeoutFor(res.longestUs);

    // 3. verify
    Serial.printf("\n3. Verifying pause %lu ms and timeout %lu ms with the library functions, %d rounds\n",
        res.pause, res.timeout, VERIFY_ROUNDS);
    res.failedVerify = verifySession(res.pause, res.timeout);
    Serial.println(res.failedVerify ? "FAILED - larger values are needed" : "passed");
    res.valid = true;
    return res;
}

// B, C: measure and verify "enable config"
SituationResult testReporting(Situation s)
{
    SituationResult res = SituationResult();
    Serial.printf("\n=== %s ===\n", situationNames[s]);
    Serial.println("The radar is sending data frames, only \"enable config\" is measured.");
    if (!setReportingMode(s))
    {
        Serial.println("The reporting mode could not be set.");
        return res;
    }

    // 1. measure
    Serial.printf("\n1. ACK delay, %d times, waiting up to %lu ms\n", REPORTING_ROUNDS, ENABLE_TIMEOUT_MS);
    clearStats();
    unsigned long inTime[N_TOLERANCES];
    const bool completed = measureEnable(s, res, inTime);
    printTable();
    Serial.printf("sent %lu: acknowledged %lu, ignored %lu, no ACK in time %lu\n", res.sent, enableConfig.acked, res.ignored, res.late);
    if (!completed)
    {
        Serial.println("Stopped - the radar does not return to reporting mode.");
        return res;
    }
    if (enableConfig.acked == 0)
        return res;
    Serial.println("timeout ms  acknowledged in time");
    for (int i = 0; i < N_TOLERANCES; i++)
        Serial.printf("%10lu  %5lu of %lu\n", tolerances[i], inTime[i], res.sent);
    addDelays(res.delays, enableConfig);
    res.longestUs = res.delays.maxUs;
    res.timeout = timeoutFor(res.longestUs);
    if (res.timeout > ENABLE_TIMEOUT_MS)
        res.timeout = ENABLE_TIMEOUT_MS;

    // 2. verify
    Serial.printf("\n2. Verifying timeout %lu ms with enableConfigMode(), %d times\n", res.timeout, VERIFY_ROUNDS);
    res.failedVerify = verifyEnable(s, res.timeout);
    Serial.println(res.failedVerify ? "FAILED - a longer timeout is needed" : "passed");
    res.valid = true;
    return res;
}

void printSummary(const SituationResult* results)
{
    Serial.println("\n=== Summary ===");
    Serial.println("                            measured         ACK delay ms         lowest    suggested ms");
    Serial.println("                            commands         avg      longest     pause ms  pause   timeout");
    unsigned long timeout = 0;
    bool complete = true;
    for (int s = 0; s < N_SITUATIONS; s++)
    {
        const SituationResult& r = results[s];
        Serial.printf("%-26s  ", situationNames[s]);
        if (!r.valid)
        {
            Serial.println("not reliable, no result");
            complete = false;
            continue;
        }
        Serial.printf("%-13s  %6.2f  %11.2f  ", s == CONFIG_SESSION ? "in session" : "enable config",
            averageMs(r.delays.sumUs, r.delays.count), r.longestUs / 1000.0f);
        if (s == CONFIG_SESSION)
            Serial.printf("%11lu  %5lu", r.lowestPause, r.pause);
        else
            Serial.printf("%11s  %5s", "-", "-");
        Serial.printf("  %7lu%s\n", r.timeout, r.failedVerify ? "  VERIFY FAILED" : "");
        if (r.failedVerify)
            complete = false;
        if (r.timeout > timeout) timeout = r.timeout;
    }
    for (int s = REPORTING_BASIC; s < N_SITUATIONS; s++)
        if (results[s].sent)
            Serial.printf("\"enable config\" in %s: %lu of %lu ignored, %lu without ACK in time\n", situationNames[s],
                results[s].ignored, results[s].sent, results[s].late);

    Serial.println(complete ? "\nThe library uses one timeout for all the commands, so take the longest one:"
        : "\nNOT all the situations were reliable - use larger values than these:");
    if (results[CONFIG_SESSION].valid)
        Serial.printf("    #define INTER_COMMAND_DELAY_MS %lu\n", results[CONFIG_SESSION].pause);
    Serial.printf("    #define ACK_TIMEOUT_MS %lu\n", timeout);
}

void runTest()
{
    Serial.println("\nACK timing test");
    safeTiming();
    if (!radar.reqParameters(original))
    {
        Serial.println("The radar does not answer - check the wiring and RADAR_BAUD. Send 'r' to try again.");
        return;
    }
    prepareCommands();

    // leave out the commands that the module does not answer (tried twice)
    runSession(LONG_DELAY_MS, 2);
    for (Command& c : commands)
        if (c.use && c.inSession && c.acked == 0)
        {
            c.use = false;
            Serial.printf("\"%s\" is not supported by this module - left out\n", c.name);
        }

    SituationResult results[N_SITUATIONS];
    results[CONFIG_SESSION] = testSession();
    results[REPORTING_BASIC] = testReporting(REPORTING_BASIC);
    results[REPORTING_ENGINEERING] = testReporting(REPORTING_ENGINEERING);
    printSummary(results);

    // back to basic frames; the parameters must be the same as before the test
    safeTiming();
    if (!radar.disableEngineeringMode())
        Serial.println("WARNING: the radar could not be switched back to basic reporting!");
    const HLK_LD2410::RadarParameters now = radar.reqParameters();
    Serial.println(memcmp(&now, &original, sizeof(now)) == 0 ? "The radar parameters are unchanged."
        : "WARNING: the radar parameters could not be read or differ from those before the test!");
    Serial.println("Send 'r' to run the test again.");
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(1024);
    Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    radar.setLogger(nullptr); // the failures are counted and reported here
    delay(2000);
    runTest();
}

void loop()
{
    radar.read();
    if (Serial.available() && Serial.read() == 'r')
        runTest();
}
