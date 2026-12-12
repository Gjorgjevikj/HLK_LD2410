/*
    rd01_module - using the library with the Ai-Thinker RD-01 module (ESP32)

    The RD-01 speaks the LD2410 protocol but needs a pause between consecutive
    configuration commands. setInterCommandDelay() makes the library wait at least
    that long after the previous command before sending the next one.

    Set RD01_BAUD to the baud rate of your module.
    Commands that the RD-01 firmware does not implement (e.g. Bluetooth / MAC address)
    simply fail with no ACK.

    Wiring: RD-01 TX -> RADAR_RX_PIN, RD-01 RX -> RADAR_TX_PIN, power, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX
#define RD01_BAUD 256000

#define INTER_COMMAND_DELAY_MS 50 // pause between configuration commands
#define ACK_TIMEOUT_MS 100        // the RD-01 may answer slower than the LD2410

HLK_LD2410 radar;
unsigned long lastFrameTS = 0;
unsigned long lastPrint = 0;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(RD01_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);
    delay(1000);

    // several commands in one config session: the delay is applied between each of them
    if (!radar.enableConfigMode())
        Serial.println("Entering config mode failed - check the wiring and RD01_BAUD.");

    HLK_LD2410::FirmwareVersion ver = radar.reqFirmwareVersion();
    Serial.print("Firmware: V");
    Serial.print(ver.major, HEX); Serial.print('.');
    if (ver.minor < 0x10) Serial.print('0'); // the parts are hexadecimal digits: 0x07 is .07
    Serial.print(ver.minor, HEX); Serial.print('.');
    Serial.println(ver.bugfix, HEX);

    HLK_LD2410::RadarParameters par = radar.reqParameters();
    Serial.print("Max moving gate: "); Serial.print(par.maxMovingDistanceGateN);
    Serial.print(", max stationary gate: "); Serial.print(par.maxStaticDistanceGateN);
    Serial.print(", no-person duration: "); Serial.print(par.noPersonDuration); Serial.println(" s");

    radar.disableConfigMode();
}

void loop()
{
    radar.read();
    HLK_LD2410::FrameType ft = radar.frameType();
    if (radar.frameStartMillis() != lastFrameTS && (ft == HLK_LD2410::BASIC_DATA || ft == HLK_LD2410::ENGINEERING_DATA))
    {
        lastFrameTS = radar.frameStartMillis();
        if (millis() - lastPrint >= 500) // print twice per second
        {
            lastPrint = millis();
            Serial.print("state: "); Serial.print(radar.target());
            Serial.print("  moving: "); Serial.print(radar.movingTargetDistance()); Serial.print(" cm / ");
            Serial.print(radar.movingTargetEnergy());
            Serial.print("  stationary: "); Serial.print(radar.stationaryTargetDistance()); Serial.print(" cm / ");
            Serial.println(radar.stationaryTargetEnergy());
        }
    }
}
