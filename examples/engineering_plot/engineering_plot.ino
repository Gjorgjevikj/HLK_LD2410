/*
    engineering_plot - HLK-LD2410 per-gate energies for the Arduino Serial Plotter (ESP32)

    Switches the radar to engineering mode and prints one line per frame in the
    "label:value,label:value" format understood by the Serial Plotter of Arduino IDE 2.x:
      dist      - detection distance (cm)
      M0..M8    - moving target energy per distance gate (0-100)
      S0..S8    - stationary target energy per distance gate (0-100)
      light     - ambient light level from the photodiode (0-255, LD2410B)
      out       - OUT pin state scaled to 0 / 100 (person present = 100), so it is visible next to the energies
    Set PLOT_MOVING / PLOT_STATIONARY / PLOT_LIGHT_OUT to 0 to reduce the number of traces.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

#define PLOT_MOVING 1
#define PLOT_STATIONARY 1
#define PLOT_DISTANCE 1
#define PLOT_LIGHT_OUT 1

HLK_LD2410 radar;
unsigned long lastFrameTS = 0;

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    delay(500);
    if (!radar.enableEngineeringMode())
        Serial.println("# enabling engineering mode failed - check the wiring and the baud rate");
}

void loop()
{
    radar.read();
    if (radar.frameStartMillis() == lastFrameTS)
        return;
    lastFrameTS = radar.frameStartMillis();
    if (radar.frameType() != HLK_LD2410::ENGINEERING_DATA) // basic frames do not carry per-gate energies
        return;

    bool first = true;
#if PLOT_DISTANCE
    Serial.print("dist:");
    Serial.print(radar.detectionDistance());
    first = false;
#endif
#if PLOT_MOVING
    for (int g = 0; g < HLK_LD2410::GATES; g++)
    {
        Serial.print(first ? "M" : ",M");
        first = false;
        Serial.print(g);
        Serial.print(':');
        Serial.print(radar.movementEnergyAtDistance(g));
    }
#endif
#if PLOT_STATIONARY
    for (int g = 0; g < HLK_LD2410::GATES; g++)
    {
        Serial.print(first ? "S" : ",S");
        first = false;
        Serial.print(g);
        Serial.print(':');
        Serial.print(radar.restingEnergyAtDistance(g));
    }
#endif
#if PLOT_LIGHT_OUT
    Serial.print(first ? "light:" : ",light:");
    Serial.print(radar.lightLevel());
    Serial.print(",out:");
    Serial.print(radar.outPinState() ? 100 : 0);
#endif
    Serial.println();
}
