/*
    persistence_check - sensor-in-the-loop regression test for the HLK-LD2410 setters (ESP32)

    Writes a known test set through every parameter setter, lets you power-cycle the radar,
    then reads everything back and reports PASS / FAIL per item.
    The original values are stored in the ESP32 NVS (Preferences), so they survive a reset of
    the ESP32 too and can be restored with 'o'.

    Commands (Serial Monitor, 115200, any line ending):
      w  save the originals (first time only) and write the test set, then verify it
      r  read back and compare with the test set (do this after power-cycling the radar)
      p  power-cycle the radar through MODULE_POWER_PIN (if wired)
      a  automatic run: w, p, r (needs MODULE_POWER_PIN)
      o  restore the original values and forget them
      s  show the current values

    Also tested: the light-assisted OUT control of the LD2410B (setAuxControl / reqAuxControl, 0x00AD / 0x00AE) -
    mode, light threshold and OUT default level. The datasheet does not say whether it survives a power cycle.
    On modules / firmware without it the item is reported as SKIPPED.
    Caution: the test set inverts the OUT default level, so a device driven by the OUT pin sees the
    opposite level until the original values are restored with 'o'.

    Note: a changed distance resolution takes effect only after a restart of the radar.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
    Optional: MODULE_POWER_PIN switches the radar supply (e.g. through a MOSFET / relay).
*/
#include <HLK_LD2410.h>
#include <Preferences.h>
#include "snapshot.h" // struct Snapshot: all the values the test reads and writes

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX
#define MODULE_POWER_PIN -1 // -1: not wired, power-cycle the radar by hand
#define MODULE_POWER_ON HIGH

HLK_LD2410 radar;
Preferences prefs;

// the test set: different from the factory defaults
const uint8_t TEST_MAX_MOVING_GATE = 5;
const uint8_t TEST_MAX_STATIONARY_GATE = 6;
const uint16_t TEST_DURATION = 7;
uint8_t testMotionSens(int g) { return 30 + g; } // gates 2..8
uint8_t testRestSens(int g) { return 20 + g; }   // gates 2..8 (gates 0, 1 have fixed stationary sensitivity)

// the NVS key of the original values (changed when the Snapshot layout changed - older entries are ignored)
const char* ORIG_KEY = "orig2";


bool readSnapshot(Snapshot& s)
{
    bool ok = radar.enableConfigMode();
    s.par = radar.reqParameters();
    s.resolution = radar.reqDistanceResolution();
    s.auxOk = radar.reqAuxControl(s.aux); // optional - not a failure if the module does not support it
    ok = radar.disableConfigMode() && ok;
    return ok && s.par.maxDistanceGateN != 0 && s.resolution != HLK_LD2410::DR_ERROR;
}

void printSnapshot(const char* title, const Snapshot& s)
{
    Serial.printf("%s: moving gate %u, stationary gate %u, duration %u s, resolution %s\n", title,
        s.par.maxMovingDistanceGateN, s.par.maxStaticDistanceGateN, s.par.noPersonDuration,
        s.resolution == HLK_LD2410::DR_0_2 ? "0.2 m" : s.resolution == HLK_LD2410::DR_0_75 ? "0.75 m" : "?");
    Serial.print("  motion sens: ");
    for (int g = 0; g <= 8; g++) Serial.printf("%3u", s.par.motionSensitivityDistanceGate[g]);
    Serial.print("\n  rest sens:   ");
    for (int g = 0; g <= 8; g++) Serial.printf("%3u", s.par.restSensitivityDistanceGate[g]);
    Serial.println();
    if (s.auxOk)
        Serial.printf("  light control: mode %u (0 off, 1 below, 2 above threshold), threshold %u, OUT default %s\n",
            s.aux.mode, s.aux.threshold, s.aux.outDefault == HLK_LD2410::OUT_DEFAULT_HIGH ? "high" : "low");
    else
        Serial.println("  light control: not supported by this module / firmware");
}

uint16_t testResolution(const Snapshot& orig)
{
    return orig.resolution == HLK_LD2410::DR_0_75 ? HLK_LD2410::DR_0_2 : HLK_LD2410::DR_0_75;
}

bool writeSet(const Snapshot& s)
{
    bool ok = radar.enableConfigMode();
    ok = radar.setDistanceAndDuration(s.par.maxMovingDistanceGateN, s.par.maxStaticDistanceGateN, s.par.noPersonDuration) && ok;
    for (int g = 2; g <= 8; g++)
        ok = radar.setSensitivity(g, s.par.motionSensitivityDistanceGate[g], s.par.restSensitivityDistanceGate[g]) && ok;
    ok = radar.setDistanceResolution((HLK_LD2410::DistanceResolution)s.resolution) && ok;
    if (s.auxOk)
        ok = radar.setAuxControl(s.aux.mode, s.aux.threshold, s.aux.outDefault) && ok;
    ok = radar.disableConfigMode() && ok;
    return ok;
}

// compares only the values the test set changes
int compare(const Snapshot& expected, const Snapshot& got)
{
    int fails = 0;
    auto check = [&](const char* name, int e, int g) {
        bool ok = e == g;
        if (!ok) fails++;
        Serial.printf("  %-26s expected %5d got %5d  %s\n", name, e, g, ok ? "PASS" : "FAIL");
    };
    check("max moving gate", expected.par.maxMovingDistanceGateN, got.par.maxMovingDistanceGateN);
    check("max stationary gate", expected.par.maxStaticDistanceGateN, got.par.maxStaticDistanceGateN);
    check("no-person duration", expected.par.noPersonDuration, got.par.noPersonDuration);
    char name[32];
    for (int g = 2; g <= 8; g++)
    {
        snprintf(name, sizeof(name), "motion sensitivity gate %d", g);
        check(name, expected.par.motionSensitivityDistanceGate[g], got.par.motionSensitivityDistanceGate[g]);
        snprintf(name, sizeof(name), "rest sensitivity gate %d", g);
        check(name, expected.par.restSensitivityDistanceGate[g], got.par.restSensitivityDistanceGate[g]);
    }
    check("distance resolution", expected.resolution, got.resolution);
    if (expected.auxOk)
    {
        if (!got.auxOk)
        {
            fails++;
            Serial.println("  light control               reading failed                FAIL");
        }
        else
        {
            check("light control mode", expected.aux.mode, got.aux.mode);
            check("light threshold", expected.aux.threshold, got.aux.threshold);
            check("OUT default level", expected.aux.outDefault, got.aux.outDefault);
        }
    }
    else
        Serial.println("  light control               not supported                 SKIPPED");
    return fails;
}

bool loadOriginal(Snapshot& s)
{
    return prefs.getBytes(ORIG_KEY, &s, sizeof(s)) == sizeof(s);
}

bool makeTestSet(Snapshot& t)
{
    Snapshot orig;
    if (!loadOriginal(orig))
        return false;
    t = orig;
    t.par.maxMovingDistanceGateN = TEST_MAX_MOVING_GATE;
    t.par.maxStaticDistanceGateN = TEST_MAX_STATIONARY_GATE;
    t.par.noPersonDuration = TEST_DURATION;
    for (int g = 2; g <= 8; g++)
    {
        t.par.motionSensitivityDistanceGate[g] = testMotionSens(g);
        t.par.restSensitivityDistanceGate[g] = testRestSens(g);
    }
    t.resolution = testResolution(orig);
    if (orig.auxOk) // a light control configuration different from the original in every field
    {
        t.aux.mode = orig.aux.mode == HLK_LD2410::LIGHT_BELOW_THRESHOLD ? HLK_LD2410::LIGHT_ABOVE_THRESHOLD
                                                                       : HLK_LD2410::LIGHT_BELOW_THRESHOLD;
        t.aux.threshold = orig.aux.threshold == 0x5A ? 0x6B : 0x5A;
        t.aux.outDefault = orig.aux.outDefault == HLK_LD2410::OUT_DEFAULT_LOW ? HLK_LD2410::OUT_DEFAULT_HIGH
                                                                             : HLK_LD2410::OUT_DEFAULT_LOW;
    }
    return true;
}

void cmdWrite()
{
    Snapshot orig, t, got;
    if (!loadOriginal(orig))
    {
        if (!readSnapshot(orig)) { Serial.println("Reading the original values failed."); return; }
        prefs.putBytes(ORIG_KEY, &orig, sizeof(orig));
        printSnapshot("Original values saved to NVS", orig);
    }
    makeTestSet(t);
    Serial.println(writeSet(t) ? "Test set written." : "Writing the test set FAILED (some command not acknowledged).");
    if (!readSnapshot(got)) { Serial.println("Reading back failed."); return; }
    Serial.println("Immediate read-back:");
    int f = compare(t, got);
    Serial.printf("Immediate read-back: %s (%d mismatches)\n", f ? "FAIL" : "PASS", f);
    Serial.println("Now power-cycle the radar (or send 'p'), wait 2 s and send 'r'.");
}

void cmdRead()
{
    Snapshot t, got;
    if (!makeTestSet(t)) { Serial.println("No test set written yet - send 'w' first."); return; }
    if (!readSnapshot(got)) { Serial.println("Reading back failed."); return; }
    Serial.println("Read-back after power cycle:");
    int f = compare(t, got);
    Serial.printf("PERSISTENCE: %s (%d mismatches)\n", f ? "FAIL" : "PASS", f);
}

void cmdPowerCycle()
{
#if MODULE_POWER_PIN >= 0
    Serial.println("Power-cycling the radar...");
    digitalWrite(MODULE_POWER_PIN, !MODULE_POWER_ON);
    delay(1500);
    digitalWrite(MODULE_POWER_PIN, MODULE_POWER_ON);
    delay(2000);
#else
    Serial.println("MODULE_POWER_PIN is not set - power-cycle the radar by hand.");
#endif
}

void cmdRestore()
{
    Snapshot orig;
    if (!loadOriginal(orig)) { Serial.println("No original values stored."); return; }
    if (writeSet(orig))
    {
        prefs.remove(ORIG_KEY);
        Serial.println("Original values restored (restart the radar to apply the distance resolution).");
    }
    else
        Serial.println("Restoring FAILED - the original values are kept in NVS, try again.");
}

void cmdShow()
{
    Snapshot s;
    if (readSnapshot(s)) printSnapshot("Current", s);
    else Serial.println("Reading failed.");
}

void setup()
{
    Serial.begin(115200);
#if MODULE_POWER_PIN >= 0
    pinMode(MODULE_POWER_PIN, OUTPUT);
    digitalWrite(MODULE_POWER_PIN, MODULE_POWER_ON);
#endif
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    prefs.begin("ld2410chk", false);
    delay(1000);
    Serial.println("persistence_check: w=write test set, r=read back, p=power cycle, a=auto, o=restore, s=show");
    Snapshot orig;
    if (loadOriginal(orig))
        printSnapshot("Stored original values (restore with 'o')", orig);
}

void loop()
{
    radar.read(); // keep the UART buffer drained
    if (!Serial.available())
        return;
    char c = Serial.read();
    switch (c)
    {
    case 'w': cmdWrite(); break;
    case 'r': cmdRead(); break;
    case 'p': cmdPowerCycle(); break;
    case 'a':
#if MODULE_POWER_PIN >= 0
        cmdWrite(); cmdPowerCycle(); cmdRead();
#else
        Serial.println("Automatic mode needs MODULE_POWER_PIN.");
#endif
        break;
    case 'o': cmdRestore(); break;
    case 's': cmdShow(); break;
    default: break;
    }
}
