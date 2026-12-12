/*
    soak_test - on-target endurance test for the HLK-LD2410 library (ESP32)

    Runs for SOAK_MINUTES at the full frame rate and counts:
      frames      complete data frames (basic / engineering)
      unknown     frames of an unexpected type
      bad         implausible frames (state > 3, energy > 100, gate counts > 8): a proxy for
                  corrupted frames, as the library does not check the inner markers / footer yet (H-3)
      gaps        intervals without frames longer than GAP_MS (lost frames)
      bytes       bytes received in loop() vs. bytes in the counted frames (the difference was discarded)
    Every CONFIG_CYCLE_MS it runs a config cycle: read the parameters, write the same values back,
    read again and compare. The time spent in config mode is excluded from the gap statistics.
    A report is printed every REPORT_MS and a PASS / FAIL summary at the end.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

#define SOAK_MINUTES 10
#define USE_ENGINEERING_MODE 1 // 1: engineering frames (45 bytes), 0: basic frames (23 bytes)
#define CONFIG_CYCLE_MS 60000UL
#define REPORT_MS 10000UL
#define GAP_MS 300UL // the radar sends a frame about every 100 ms

const uint16_t BASIC_FRAME_LEN = 23;       // 4 header + 2 length + 13 data + 4 trailer
const uint16_t ENGINEERING_FRAME_LEN = 45; // 4 header + 2 length + 35 data + 4 trailer

HLK_LD2410 radar;

struct Stats
{
    unsigned long frames, basic, engineering, unknown, bad, gaps;
    unsigned long maxGapMs;
    unsigned long long bytesRead, bytesInFrames;
    unsigned long cfgCycles, cfgFail, cfgMismatch;
} st;

unsigned long startMs, lastFrameTS, lastFrameAt, lastCfg, lastReport;
bool finished = false;

bool plausible(HLK_LD2410::FrameType ft)
{
    if (radar.target() > 3 || radar.movingTargetEnergy() > 100 || radar.stationaryTargetEnergy() > 100)
        return false;
    if (ft == HLK_LD2410::ENGINEERING_DATA)
    {
        if (radar.maxMovingDistanceGates() > 8 || radar.maxStaticDistanceGates() > 8)
            return false;
        for (int g = 0; g <= 8; g++)
            if (radar.movementEnergyAtDistance(g) > 100 || radar.restingEnergyAtDistance(g) > 100)
                return false;
    }
    return true;
}

void configCycle()
{
    st.cfgCycles++;
    HLK_LD2410::RadarParameters a = radar.reqParameters();
    bool ok = a.maxDistanceGateN != 0;
    ok = ok && radar.setDistanceAndDuration(a.maxMovingDistanceGateN, a.maxStaticDistanceGateN, a.noPersonDuration);
    HLK_LD2410::RadarParameters b = radar.reqParameters();
    if (!ok || b.maxDistanceGateN == 0)
        st.cfgFail++;
    else if (memcmp(&a, &b, sizeof(a)) != 0)
        st.cfgMismatch++;
#if USE_ENGINEERING_MODE
    radar.enableEngineeringMode(); // make sure the radar is still in engineering mode
#endif
    lastFrameAt = millis(); // the config time does not count as a gap
}

void report(const char* title)
{
    Serial.printf("%s t=%lus frames=%lu (basic %lu, eng %lu) unknown=%lu bad=%lu gaps=%lu maxGap=%lums "
        "bytes=%llu inFrames=%llu discarded=%lld cfg=%lu fail=%lu mismatch=%lu\n",
        title, (millis() - startMs) / 1000, st.frames, st.basic, st.engineering, st.unknown, st.bad,
        st.gaps, st.maxGapMs, st.bytesRead, st.bytesInFrames, (long long)(st.bytesRead - st.bytesInFrames),
        st.cfgCycles, st.cfgFail, st.cfgMismatch);
}

#define INTER_COMMAND_DELAY_MS 100 // pause between configuration commands
#define ACK_TIMEOUT_MS 250         // the RD-01 may answer slower than the LD2410

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(1024);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    delay(1000);

    radar.setFrameTimeOut(ACK_TIMEOUT_MS);
    delay(200);
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    delay(2000);

#if USE_ENGINEERING_MODE
    if (!radar.enableEngineeringMode())
        Serial.println("# enabling engineering mode failed");
#else
    radar.disableEngineeringMode();
#endif
    Serial.printf("Soak test: %d minutes\n", SOAK_MINUTES);
    startMs = lastFrameAt = lastCfg = lastReport = millis();
}

void loop()
{
    if (finished)
        return;

    st.bytesRead += radar.read();
    unsigned long now = millis();
    if (radar.frameStartMillis() != lastFrameTS)
    {
        lastFrameTS = radar.frameStartMillis();
        HLK_LD2410::FrameType ft = radar.frameType();
        if (ft == HLK_LD2410::BASIC_DATA || ft == HLK_LD2410::ENGINEERING_DATA)
        {
            st.frames++;
            if (ft == HLK_LD2410::BASIC_DATA) { st.basic++; st.bytesInFrames += BASIC_FRAME_LEN; }
            else { st.engineering++; st.bytesInFrames += ENGINEERING_FRAME_LEN; }
            if (!plausible(ft))
                st.bad++;
            unsigned long gap = now - lastFrameAt;
            if (gap > st.maxGapMs) st.maxGapMs = gap;
            if (gap > GAP_MS) st.gaps++;
            lastFrameAt = now;
        }
        else if (ft != HLK_LD2410::ACK_FRAME)
            st.unknown++;
    }

    if (now - lastCfg >= CONFIG_CYCLE_MS)
    {
        lastCfg = now;
        configCycle();
    }
    if (now - lastReport >= REPORT_MS)
    {
        lastReport = now;
        report("[soak]");
    }
    if (now - startMs >= SOAK_MINUTES * 60000UL)
    {
        finished = true;
        report("[final]");
        bool pass = st.frames > 0 && st.unknown == 0 && st.bad == 0 && st.cfgFail == 0 && st.cfgMismatch == 0;
        Serial.println(pass ? "SOAK TEST PASSED" : "SOAK TEST FAILED");
        if (st.gaps)
            Serial.println("Note: gaps mean lost frames - check the UART RX buffer size and the loop() load.");
    }
}
