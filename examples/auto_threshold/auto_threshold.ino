/*
    auto_threshold - HLK-LD2410 automatic threshold calibration (ESP32)

    *** UNTESTED: startAutoThreshold() / reqAutoThresholdStatus() (commands 0x000B / 0x001B) have not been
    *** verified on a real module. They need firmware 2.44 or newer and are not in the Hi-Link datasheets -
    *** the frame format is taken from other libraries. Please report whether it works on your module.

    The radar measures the background (the empty room) for a while and sets the sensitivity of every
    distance gate by itself. The sketch:
      1. prints the firmware version and the current gate sensitivities,
      2. counts down (leave the area in front of the radar!),
      3. starts the calibration and polls its state once a second until it is done,
      4. prints the gate sensitivities again, so you can see what the calibration changed.
    Send 'c' over the Serial Monitor to run the calibration again.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

const uint16_t CALIBRATION_SECONDS = 10; // how long the radar measures the background
const int COUNTDOWN_SECONDS = 10;        // time to leave the room before the calibration starts
const unsigned long MAX_WAIT_MS = (CALIBRATION_SECONDS + 30) * 1000UL;

HLK_LD2410 radar;

void printSensitivities(const char* title)
{
    HLK_LD2410::RadarParameters p = radar.reqParameters();
    if (p.maxDistanceGateN == 0)
    {
        Serial.printf("%s: reading the parameters failed\n", title);
        return;
    }
    Serial.printf("%s (gate: moving / stationary sensitivity)\n", title);
    for (int g = 0; g < HLK_LD2410::GATES; g++)
        Serial.printf("  gate %d: %3u / %3u\n", g, p.motionSensitivityDistanceGate[g], p.restSensitivityDistanceGate[g]);
}

const char* stateName(HLK_LD2410::AutoThresholdStatus s)
{
    switch (s)
    {
    case HLK_LD2410::AUTO_THRESHOLD_NOT_RUN: return "not run";
    case HLK_LD2410::AUTO_THRESHOLD_RUNNING: return "running";
    case HLK_LD2410::AUTO_THRESHOLD_DONE: return "done";
    case HLK_LD2410::AUTO_THRESHOLD_ERROR: return "query failed";
    default: return "unknown";
    }
}

void calibrate()
{
    printSensitivities("Before");
    Serial.printf("Leave the area in front of the radar - the calibration starts in %d s\n", COUNTDOWN_SECONDS);
    for (int i = COUNTDOWN_SECONDS; i > 0; i--)
    {
        Serial.printf("%d ", i);
        delay(1000);
    }
    Serial.println();

    if (!radar.startAutoThreshold(CALIBRATION_SECONDS))
    {
        Serial.println("Starting the calibration failed (firmware older than 2.44, or the command format differs)");
        return;
    }
    Serial.printf("Calibrating for %u s...\n", CALIBRATION_SECONDS);

    const unsigned long start = millis();
    HLK_LD2410::AutoThresholdStatus s = HLK_LD2410::AUTO_THRESHOLD_RUNNING;
    while (millis() - start < MAX_WAIT_MS)
    {
        delay(1000);
        s = radar.reqAutoThresholdStatus();
        Serial.printf("  %lu s: %s\n", (millis() - start) / 1000, stateName(s));
        if (s != HLK_LD2410::AUTO_THRESHOLD_RUNNING)
            break;
    }
    if (s == HLK_LD2410::AUTO_THRESHOLD_DONE)
        printSensitivities("After");
    else
        Serial.println("The calibration did not finish");
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    delay(500);

    HLK_LD2410::FirmwareVersion v = radar.reqFirmwareVersion();
    Serial.printf("Firmware V%x.%02x.%08lx (the calibration needs 2.44 or newer)\n", v.major, v.minor, (unsigned long)v.bugfix);
    Serial.printf("Calibration state since power-on: %s\n", stateName(radar.reqAutoThresholdStatus()));
    calibrate();
    Serial.println("Send 'c' to calibrate again");
}

void loop()
{
    if (Serial.available() && Serial.read() == 'c')
        calibrate();
    radar.read(); // keep the UART buffer empty
}
