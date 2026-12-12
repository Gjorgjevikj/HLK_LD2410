/*
    basic_presence - minimal HLK-LD2410 presence detection (ESP32)

    Prints the target state whenever it changes.
    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

HLK_LD2410 radar;
unsigned long lastFrameTS = 0;
uint8_t lastState = 0xff;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN); // 256000 is the LD2410 default baud rate
    radar.begin(Serial1);
}

void loop()
{
    radar.read(); // call often: collects the bytes arrived on the UART
    HLK_LD2410::FrameType ft = radar.frameType();
    if (radar.frameStartMillis() != lastFrameTS && (ft == HLK_LD2410::BASIC_DATA || ft == HLK_LD2410::ENGINEERING_DATA))
    {
        lastFrameTS = radar.frameStartMillis(); // a new data frame has been received
        if (radar.target() != lastState) // print only when the state changes
        {
            lastState = radar.target();
            Serial.print("moving: ");
            Serial.print(radar.movingTarget() ? "yes" : "no ");
            Serial.print("  stationary: ");
            Serial.print(radar.stationaryTarget() ? "yes" : "no ");
            Serial.print("  distance: ");
            Serial.print(radar.detectionDistance());
            Serial.println(" cm");
        }
    }
}
