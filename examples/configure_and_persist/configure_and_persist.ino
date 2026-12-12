/*
    configure_and_persist - read, change, verify and persist HLK-LD2410 parameters (ESP32)

    1. reads the current parameters
    2. changes the maximum gates, the no-person duration and the sensitivity of gate 3
    3. reads them back to verify the change
    4. restarts the radar and reads them again to verify that they were saved
    5. performs a FACTORY RESET of the radar (RESET_DEFAULTS 1): all the settings return to their defaults.
       To restore the original values instead set RESET_DEFAULTS to 0 and uncomment RESTORE_ORIGINAL,
       to keep the new values set only RESET_DEFAULTS to 0

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

//#define RESTORE_ORIGINAL 1
#define RESET_DEFAULTS 1
#define TEST_GATE 3

HLK_LD2410 radar;

void printParameters(const char* title, const HLK_LD2410::RadarParameters& p)
{
    Serial.println(title);
    Serial.print("  max gate: "); Serial.print(p.maxDistanceGateN);
    Serial.print("  max moving gate: "); Serial.print(p.maxMovingDistanceGateN);
    Serial.print("  max stationary gate: "); Serial.print(p.maxStaticDistanceGateN);
    Serial.print("  no-person duration: "); Serial.print(p.noPersonDuration); Serial.println(" s");
    Serial.print("  motion sensitivity:     ");
    for (int g = 0; g <= 8; g++) { Serial.print(p.motionSensitivityDistanceGate[g]); Serial.print(' '); }
    Serial.println();
    Serial.print("  stationary sensitivity: ");
    for (int g = 0; g <= 8; g++) { Serial.print(p.restSensitivityDistanceGate[g]); Serial.print(' '); }
    Serial.println();
}

bool matches(const HLK_LD2410::RadarParameters& p, uint8_t maxGate, uint16_t duration, uint8_t sens)
{
    return p.maxMovingDistanceGateN == maxGate && p.maxStaticDistanceGateN == maxGate
        && p.noPersonDuration == duration
        && p.motionSensitivityDistanceGate[TEST_GATE] == sens && p.restSensitivityDistanceGate[TEST_GATE] == sens;
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    delay(1000);

    // 1. read
    HLK_LD2410::RadarParameters orig = radar.reqParameters();
    if (orig.maxDistanceGateN == 0)
    {
        Serial.println("Reading the parameters failed - check the wiring and the baud rate.");
        return;
    }
    printParameters("Original parameters:", orig);

    // 2. change - pick values that differ from the current ones
    const uint8_t newGate = orig.maxMovingDistanceGateN == 6 ? 5 : 6;
    const uint16_t newDuration = orig.noPersonDuration == 10 ? 15 : 10;
    const uint8_t newSens = orig.motionSensitivityDistanceGate[TEST_GATE] == 40 ? 45 : 40;
    bool ok = radar.setDistanceAndDuration(newGate, newGate, newDuration);
    ok = radar.setSensitivity(TEST_GATE, newSens, newSens) && ok;
    Serial.println(ok ? "New values written." : "Writing the new values FAILED.");

    // 3. verify
    HLK_LD2410::RadarParameters p = radar.reqParameters();
    printParameters("Read back:", p);
    Serial.println(matches(p, newGate, newDuration, newSens) ? "Verify: OK" : "Verify: MISMATCH");

    // 4. persist - the LD2410 stores the parameters in flash, so they must survive a restart
    Serial.println("Restarting the radar...");
    radar.restart();
    delay(2000);
    p = radar.reqParameters();
    printParameters("After restart:", p);
    Serial.println(matches(p, newGate, newDuration, newSens) ? "Persist: OK" : "Persist: MISMATCH");

#if RESET_DEFAULTS
    // 5. reset defaults
    ok = radar.reset();
    if(ok)
    {
        delay(500);
        ok = radar.restart();
        Serial.println(ok ? "Default values restored." : "Restoring defaults FAILED.");
        delay(2000);
        p = radar.reqParameters();
        printParameters("After restart:", p);
    }
    else
        Serial.println("Reset FAILED.");
#elif RESTORE_ORIGINAL
    // 5. restore
    ok = radar.setDistanceAndDuration(orig.maxMovingDistanceGateN, orig.maxStaticDistanceGateN, orig.noPersonDuration);
    ok = radar.setSensitivity(TEST_GATE, orig.motionSensitivityDistanceGate[TEST_GATE], orig.restSensitivityDistanceGate[TEST_GATE]) && ok;
    Serial.println(ok ? "Original values restored." : "Restoring the original values FAILED.");
#endif


}

void loop()
{
}
