/*
    aux_light_control - HLK-LD2410B light-assisted OUT pin control (ESP32)

    The LD2410B has a photodiode. With the light-assisted control enabled, the OUT pin signals
    presence only when the radar detects a person AND the light condition is met - for example
    "switch the lamp on only when it is dark". OUT returns to no-presence when the radar no longer
    detects a person.

    The sketch:
      1. reads and prints the current light-assisted control configuration (command 0x00AE),
      2. sets the configuration below (command 0x00AD) and reads it back to verify,
      3. switches to engineering mode and prints once a second the light level, the OUT state
         reported by the module, the level measured on the OUT pin (optional) and the target state.
    Send 'r' over the Serial Monitor to restore the factory defaults (off, threshold 0x80, OUT low).

    Notes:
      - The light level and the OUT state are sent only in engineering mode.
      - Modules or firmware without the light-assisted control answer the commands with a failure
        status (the sketch reports it).
      - Cover the module (dark) / light it up and walk in front of it to see OUT follow both conditions.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND,
            optionally LD2410 OUT -> OUT_SENSE_PIN to compare the reported and the measured state.
*/
#include <HLK_LD2410.h>

#define RADAR_RX_PIN 26  // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27  // ESP32 pin connected to the radar RX
#define OUT_SENSE_PIN -1 // ESP32 pin connected to the radar OUT pin (-1 = not connected)
#define LIGHT_CONTROL_MOVEMENT_PIN 22 // will flash on moving target
#define LIGHT_CONTROL_STATIONARY_PIN 2 // will flash on close stationary target

// the configuration to set
const HLK_LD2410::LightControl LIGHT_MODE = HLK_LD2410::LIGHT_BELOW_THRESHOLD; // OUT only when dark
const uint8_t LIGHT_THRESHOLD = 0x60;                                          // 0..255
const HLK_LD2410::OutDefault OUT_DEFAULT = HLK_LD2410::OUT_DEFAULT_LOW;        // OUT high on presence

HLK_LD2410 radar;
unsigned long lastPrint = 0;

const char* modeName(HLK_LD2410::LightControl m)
{
    switch (m)
    {
    case HLK_LD2410::LIGHT_CONTROL_OFF: return "off";
    case HLK_LD2410::LIGHT_BELOW_THRESHOLD: return "active below threshold";
    case HLK_LD2410::LIGHT_ABOVE_THRESHOLD: return "active above threshold";
    default: return "unknown";
    }
}

bool printAuxControl(const char* title)
{
    HLK_LD2410::AuxControl aux;
    if (!radar.reqAuxControl(aux))
    {
        Serial.printf("%s: reading the light-assisted control failed (not supported by this module / firmware?)\n", title);
        return false;
    }
    Serial.printf("%s: mode %s, threshold %u, OUT default %s\n", title, modeName(aux.mode), aux.threshold,
        aux.outDefault == HLK_LD2410::OUT_DEFAULT_HIGH ? "high" : "low");
    return true;
}

void configure(HLK_LD2410::LightControl mode, uint8_t threshold, HLK_LD2410::OutDefault outDefault)
{
    radar.enableConfigMode();
    printAuxControl("before");
    if (radar.setAuxControl(mode, threshold, outDefault))
    {
        HLK_LD2410::AuxControl aux;
        bool ok = radar.reqAuxControl(aux) && aux.mode == mode && aux.threshold == threshold && aux.outDefault == outDefault;
        Serial.println(ok ? "set and verified" : "set, but the read back values differ!");
        printAuxControl("after");
    }
    else
        Serial.println("setting the light-assisted control failed");
    radar.enableEngineeringMode(); // light level and OUT state are reported in engineering mode only
    radar.disableConfigMode();
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    pinMode(LIGHT_CONTROL_MOVEMENT_PIN, OUTPUT);
    pinMode(LIGHT_CONTROL_STATIONARY_PIN, OUTPUT);
    // pinMode(4, OUTPUT);
    // pinMode(15, OUTPUT);
    // digitalWrite(4, LOW);
    // digitalWrite(15, LOW);

    radar.begin(Serial1);
    if (OUT_SENSE_PIN >= 0)
        pinMode(OUT_SENSE_PIN, INPUT);
    for(int i = 0; i<2; i++)
    {
        digitalWrite(LIGHT_CONTROL_MOVEMENT_PIN, HIGH);
        digitalWrite(LIGHT_CONTROL_STATIONARY_PIN, HIGH);
        delay(200);
        digitalWrite(LIGHT_CONTROL_MOVEMENT_PIN, LOW);
        digitalWrite(LIGHT_CONTROL_STATIONARY_PIN, LOW);
        delay(200);
    }
    analogWriteFrequency(16, 5000);
    analogWriteResolution(16, 8);
    delay(200);

    Serial.println("\nLD2410B light-assisted OUT control");
    configure(LIGHT_MODE, LIGHT_THRESHOLD, OUT_DEFAULT);
}

void loop()
{
    radar.read();

    if (Serial.available() && Serial.read() == 'r')
    {
        Serial.println("restoring the factory defaults");
        configure(HLK_LD2410::LIGHT_CONTROL_OFF, 0x80, HLK_LD2410::OUT_DEFAULT_LOW);
    }

    if (millis() - lastPrint < 1000)
        return;
    lastPrint = millis();
    if (!radar.hasEngineeringData())
    {
        Serial.println("waiting for engineering frames...");
        return;
    }
    Serial.printf("light %3u  OUT reported %-6s", radar.lightLevel(), radar.outPinState() ? "person" : "none");
    if (OUT_SENSE_PIN >= 0)
        Serial.printf("  OUT pin %s", digitalRead(OUT_SENSE_PIN) ? "HIGH" : "low ");
    bool movement = radar.movingTarget();
    int distance = radar.detectionDistance();
    Serial.printf("  target %s%s  distance %u cm\n",
        movement ? "moving " : "", radar.stationaryTarget() ? "stationary" : "",
        distance);

    digitalWrite(LIGHT_CONTROL_MOVEMENT_PIN, movement);
    int intensity=constrain(255-distance*2,0,255);
    analogWrite(LIGHT_CONTROL_STATIONARY_PIN,intensity);
}
