/*
    radar_menu - menu on the serial monitor for configuring and reading the radar (ESP32)

    At the start the sketch
      1. finds the baud rate of the radar,
      2. reads its protocol and firmware version, parameters, MAC address, ...
      3. finds out which commands the module supports. Only commands that change no stored settings are used.
         There is no harmless way to try the Bluetooth commands that change something, so they are offered
         if the module reports a MAC address.
    The menu then offers only what the connected module supports.

    Before a library function is called, the call is printed with its arguments, and after it the result:
        >> radar.setSensitivity(gate = 3, moving = 40, stationary = 35)
        << OK (212 ms)

    Using it: serial monitor at 115200 with line ending "New Line" (or "Both NL & CR").
    Type the number of a command and press Enter. When a value is asked for:
      Enter alone keeps the value shown as "now", q cancels the command (nothing is changed).

    Please note:
      - the settings are stored in the radar and stay there after power off ("Factory reset" restores the defaults)
      - a changed baud rate, distance resolution, Bluetooth state or a factory reset takes effect after a restart of
        the radar, the sketch offers to restart it

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <HLK_LD2410.h>
#include <stdarg.h>

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

// safe for all the modules (also the RD-01), can be changed in the menu
#define INTER_COMMAND_DELAY_MS 50
#define ACK_TIMEOUT_MS 250

#define LIVE_PRINT_MS 500    // how often the live data are printed
#define DATA_TIMEOUT_MS 5000 // wait for data frames after a restart
#define INPUT_SIZE 40        // longest input line
#define MENU_WIDTH 40        // characters in a column of the menu

typedef HLK_LD2410 R; // shorter names for the enums of the library

struct Baud
{
    unsigned long speed;
    R::BaudRate code;
};
const Baud bauds[] = {
    { 9600, R::BAUD_9600 }, { 19200, R::BAUD_19200 }, { 38400, R::BAUD_38400 }, { 57600, R::BAUD_57600 },
    { 115200, R::BAUD_115200 }, { 230400, R::BAUD_230400 }, { 256000, R::BAUD_256000 }, { 460800, R::BAUD_460800 }
};
const int N_BAUDS = sizeof(bauds) / sizeof(bauds[0]);
const unsigned long DEFAULT_BAUD = 256000;

// what the connected module supports (see inspectRadar())
struct Features
{
    bool firmware, parameters, resolution, aux, mac;
};

HLK_LD2410 radar;
Features has;
unsigned long radarBaud = 0; // 0: the radar has not been found
unsigned long calledAt = 0;

// ---------------------------------------------------------------- input from the serial monitor

bool afterCR = false; // the last character read was CR: a LF that follows belongs to the same line end

// waits for a line (without the line end), the radar data are processed meanwhile
void readLine(char* line, int size)
{
    int n = 0;
    for (;;)
    {
        radar.read(); // keep the UART buffer empty
        if (!Serial.available())
        {
            delay(1);
            continue;
        }
        const char c = Serial.read();
        if (c == '\n' && afterCR) // the second half of CR LF
        {
            afterCR = false;
            continue;
        }
        afterCR = c == '\r';
        if (c == '\r' || c == '\n')
            break;
        if (c == '\b' || c == 127) // backspace
            n = n > 0 ? n - 1 : 0;
        else if (n < size - 1 && (c > ' ' || (c == ' ' && n > 0))) // no leading spaces
            line[n++] = c;
    }
    while (n > 0 && line[n - 1] == ' ') // no trailing spaces
        n--;
    line[n] = 0;
    Serial.println(line); // echo
}

// any key pressed? (the rest of the line is dropped)
bool keyPressed()
{
    if (!Serial.available())
        return false;
    const bool lineEnd = Serial.read() == '\n' && afterCR; // the rest of the previous line, not a new key
    afterCR = false;
    if (lineEnd)
        return false;
    delay(50);
    while (Serial.available())
        Serial.read();
    return true;
}

bool isCancel(const char* line)
{
    return strcmp(line, "q") == 0 || strcmp(line, "Q") == 0;
}

// converts a whole line to a number, false if it is anything else
bool parseNumber(const char* line, long& value)
{
    char* end;
    value = strtol(line, &end, 10);
    return end != line && *end == 0;
}

// Asks for a number lowest..highest until a valid one is entered. Enter keeps the current value.
// Returns false if the user cancelled.
bool askNumber(const char* what, long lowest, long highest, long current, long& value)
{
    char line[INPUT_SIZE];
    for (;;)
    {
        Serial.printf("  %s [%ld..%ld], now %ld, q = cancel: ", what, lowest, highest, current);
        readLine(line, sizeof(line));
        if (isCancel(line))
            return false;
        if (line[0] == 0)
        {
            value = current;
            return true;
        }
        if (parseNumber(line, value) && value >= lowest && value <= highest)
            return true;
        Serial.printf("  Please enter a whole number from %ld to %ld.\n", lowest, highest);
    }
}

// Asks for one of n options, current = index of the current one or -1 if it is not known.
// Returns the index of the chosen option or -1 if the user cancelled.
int askChoice(const char* what, const char* const* options, int n, int current)
{
    char line[INPUT_SIZE];
    Serial.printf("  %s:\n", what);
    for (int i = 0; i < n; i++)
        Serial.printf("    %d) %s%s\n", i + 1, options[i], i == current ? "   <- now" : "");
    for (;;)
    {
        Serial.printf("  Choose 1..%d, %sq = cancel: ", n, current >= 0 ? "Enter = keep, " : "");
        readLine(line, sizeof(line));
        long value;
        if (isCancel(line))
            return -1;
        if (line[0] == 0 && current >= 0)
            return current;
        if (parseNumber(line, value) && value >= 1 && value <= n)
            return value - 1;
        Serial.printf("  Please enter a number from 1 to %d.\n", n);
    }
}

bool askYes(const char* question)
{
    char line[INPUT_SIZE];
    Serial.printf("  %s (y/n): ", question);
    readLine(line, sizeof(line));
    return line[0] == 'y' || line[0] == 'Y';
}

void cancelled()
{
    Serial.println("  Cancelled, nothing was changed.");
}

// ---------------------------------------------------------------- reporting the calls

// prints the library call that is about to be made
void call(const char* format, ...)
{
    char text[160];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    Serial.printf(">> radar.%s\n", text);
    calledAt = millis();
}

// prints the result of the call, returns ok
bool result(bool ok)
{
    const unsigned long took = millis() - calledAt;
    if (ok)
        Serial.printf("<< OK (%lu ms)\n", took);
    else
        Serial.printf("<< FAILED: no answer or rejected by the radar (%lu ms)\n", took);
    return ok;
}

// ---------------------------------------------------------------- reading the radar

const char* const lightModes[] = { "off, OUT follows the radar only", "OUT signals only when darker than the threshold",
    "OUT signals only when brighter than the threshold" };
const char* const outLevels[] = { "low (high = person present)", "high (low = person present)" };

const char* resolutionName(R::DistanceResolution r)
{
    return r == R::DR_0_75 ? "0.75 m per gate" : r == R::DR_0_2 ? "0.20 m per gate" : "unknown";
}

bool readFirmware()
{
    call("reqFirmwareVersion()");
    const R::FirmwareVersion v = radar.reqFirmwareVersion();
    if (!result(v.type || v.major || v.minor || v.bugfix))
        return false;
    // the digits of the version are the hexadecimal digits of the fields, e.g. V1.02.22062416
    Serial.printf("   Firmware: V%x.%02x.%08lx (type 0x%04x)\n", v.major, v.minor, (unsigned long)v.bugfix, v.type);
    return true;
}

bool readProtocol()
{
    call("enableConfigMode()"); // the radar reports the version when it enters the configuration mode
    if (!result(radar.enableConfigMode()))
        return false;
    call("disableConfigMode()");
    result(radar.disableConfigMode());
    call("protocolVersion()");
    Serial.printf("<< 0x%04x\n", radar.protocolVersion());
    return true;
}

bool readParameters(R::RadarParameters& p)
{
    call("reqParameters()");
    p = radar.reqParameters();
    return result(p.maxDistanceGateN != 0);
}

void printParameters(const R::RadarParameters& p)
{
    Serial.printf("   Highest gate of the module: %u, used for moving targets: %u, for stationary targets: %u\n",
        p.maxDistanceGateN, p.maxMovingDistanceGateN, p.maxStaticDistanceGateN);
    Serial.printf("   No-person duration: %u s\n", p.noPersonDuration);
    Serial.println("   Sensitivity (0-100)  gate  moving  stationary");
    for (int g = 0; g < R::GATES; g++)
        Serial.printf("                        %4d  %6u  %10u\n", g, p.motionSensitivityDistanceGate[g], p.restSensitivityDistanceGate[g]);
}

bool readResolution(R::DistanceResolution& r)
{
    call("reqDistanceResolution()");
    r = radar.reqDistanceResolution();
    if (!result(r != R::DR_ERROR))
        return false;
    Serial.printf("   Distance resolution: %s\n", resolutionName(r));
    return true;
}

bool readAux(R::AuxControl& aux)
{
    call("reqAuxControl(aux)");
    if (!result(radar.reqAuxControl(aux)))
        return false;
    Serial.printf("   Light control: %s\n", aux.mode <= R::LIGHT_ABOVE_THRESHOLD ? lightModes[aux.mode] : "unknown");
    Serial.printf("   Light threshold: %u, OUT level without a person: %s\n", aux.threshold,
        outLevels[aux.outDefault == R::OUT_DEFAULT_HIGH ? 1 : 0]);
    return true;
}

bool readMac()
{
    call("reqMacAddress()");
    const R::MACaddress m = radar.reqMacAddress();
    bool ok = false;
    for (int i = 0; i < 6; i++)
        ok = ok || m.mac[i] != 0;
    if (!result(ok))
        return false;
    Serial.printf("   Bluetooth MAC address: %02X:%02X:%02X:%02X:%02X:%02X\n", m.mac[0], m.mac[1], m.mac[2], m.mac[3], m.mac[4], m.mac[5]);
    return true;
}

bool showParameters()
{
    R::RadarParameters p;
    if (!readParameters(p))
        return false;
    printParameters(p);
    return true;
}

bool showResolution()
{
    R::DistanceResolution r;
    return readResolution(r);
}

bool showAux()
{
    R::AuxControl aux;
    return readAux(aux);
}

// ---------------------------------------------------------------- data frames

// waits for a new data frame, returns false if none arrives
bool waitForData(unsigned long timeout)
{
    radar.read();
    const unsigned long previous = radar.frameStartMillis();
    const unsigned long start = millis();
    while (millis() - start < timeout)
    {
        if (radar.read() && radar.hasTargetData() && radar.frameStartMillis() != previous)
            return true;
        delay(1);
    }
    return false;
}

void printReporting(bool reporting)
{
    Serial.printf("   The radar is sending %s.\n", reporting ? "data frames" : "NO data frames");
}

void printTarget()
{
    Serial.printf("%-6s %-10s detection %3u cm | moving %3u cm, energy %3u | stationary %3u cm, energy %3u\n",
        radar.movingTarget() ? "MOVING" : "-", radar.stationaryTarget() ? "STATIONARY" : "-", radar.detectionDistance(),
        radar.movingTargetDistance(), radar.movingTargetEnergy(),
        radar.stationaryTargetDistance(), radar.stationaryTargetEnergy());
}

bool liveData()
{
    Serial.println(">> radar.read() in a loop and the getters of the target data. Press Enter to stop");
    unsigned long lastFrame = radar.frameStartMillis(), lastPrint = millis() - LIVE_PRINT_MS, lastData = millis();
    while (!keyPressed())
    {
        radar.read();
        if (radar.hasTargetData() && radar.frameStartMillis() != lastFrame) // a new frame
        {
            lastFrame = radar.frameStartMillis();
            lastData = millis();
            if (millis() - lastPrint >= LIVE_PRINT_MS)
            {
                lastPrint = millis();
                printTarget();
            }
        }
        else if (millis() - lastData > 2000)
        {
            Serial.println("   No data frames from the radar");
            lastData = millis();
        }
        delay(1);
    }
    return true;
}

// ---------------------------------------------------------------- finding and inspecting the radar

// does the radar answer at this baud rate?
bool tryBaud(unsigned long speed)
{
    Serial.printf("   %lu baud: ", speed);
    Serial1.updateBaudRate(speed);
    delay(50);
    const bool ok = radar.enableConfigMode();
    if (ok)
        radar.disableConfigMode();
    Serial.println(ok ? "the radar answers" : "no answer");
    return ok;
}

// finds the baud rate of the radar: first the expected one, then the others from the fastest to the slowest
bool findRadar(unsigned long expected)
{
    Serial.println("Looking for the radar, calling radar.enableConfigMode() at each baud rate");
    radarBaud = tryBaud(expected) ? expected : 0;
    for (int i = N_BAUDS - 1; i >= 0 && !radarBaud; i--)
        if (bauds[i].speed != expected && tryBaud(bauds[i].speed))
            radarBaud = bauds[i].speed;
    if (!radarBaud)
        Serial.println("The radar does not answer. Check the wiring (TX and RX crossed), the pins and the power supply.");
    return radarBaud != 0;
}

// a failed query is repeated once, so that one lost command does not hide a feature
bool supports(bool (*query)())
{
    return query() || query();
}

void printFeature(const char* name, bool supported)
{
    Serial.printf("   %-42s %s\n", name, supported ? "yes" : "no, not offered in the menu");
}

// reads everything from the module and finds out what it supports (changes no stored settings)
void inspectRadar()
{
    Serial.println("\n=== Reading the module === (commands that it does not support will fail)");
    printReporting(waitForData(1000));

    readProtocol();
    has.firmware = supports(readFirmware);
    has.parameters = supports(showParameters);
    has.resolution = supports(showResolution);
    has.aux = supports(showAux);
    has.mac = supports(readMac);

    Serial.println("\n=== Supported by this module ===");
    printFeature("Firmware version", has.firmware);
    printFeature("Parameters (gates, duration, sensitivity)", has.parameters);
    printFeature("Distance resolution", has.resolution);
    printFeature("Light-assisted OUT control", has.aux);
    printFeature("Bluetooth (judging by the MAC address)", has.mac);
}

// finds the radar and reads what it supports
bool connectRadar()
{
    Print* const log = radar.logger();
    const R::LogLevel level = radar.logLevelSet();
    radar.setLogger(nullptr); // no warnings about the missing answers, they are expected here
    const bool found = findRadar(radarBaud ? radarBaud : DEFAULT_BAUD);
    if (found)
        inspectRadar();
    radar.setLogger(log, level);
    return found;
}

// ---------------------------------------------------------------- restart

// restarts the radar and waits until it is reporting again, newBaud = its baud rate after the restart
bool restartRadar(unsigned long newBaud)
{
    call("restart()");
    if (!result(radar.restart()))
        return false;
    if (newBaud != radarBaud)
    {
        Serial.printf("   Changing Serial1 to %lu baud\n", newBaud);
        Serial1.updateBaudRate(newBaud);
        radarBaud = newBaud;
    }
    Serial.println("   Waiting for the radar to start...");
    delay(500);
    const bool reporting = waitForData(DATA_TIMEOUT_MS);
    printReporting(reporting);
    return reporting || connectRadar(); // perhaps it is running at another baud rate
}

bool restartCommand()
{
    return restartRadar(radarBaud);
}

// for the settings that take effect after a restart, returns true if the radar has been restarted
bool offerRestart()
{
    if (askYes("The change takes effect after a restart of the radar. Restart it now?"))
        return restartRadar(radarBaud);
    Serial.println("   Not restarted, the change is not in effect yet.");
    return false;
}

// ---------------------------------------------------------------- configuring the radar

bool setDistance()
{
    R::RadarParameters p;
    long moving, stationary, duration;
    if (!readParameters(p))
        return false;
    if (!askNumber("Highest gate for moving targets", 2, p.maxDistanceGateN, p.maxMovingDistanceGateN, moving)
        || !askNumber("Highest gate for stationary targets", 2, p.maxDistanceGateN, p.maxStaticDistanceGateN, stationary)
        || !askNumber("No-person duration in seconds", 0, 65535, p.noPersonDuration, duration))
    {
        cancelled();
        return false;
    }
    call("setDistanceAndDuration(maxMovingGate = %ld, maxStationaryGate = %ld, duration = %ld)", moving, stationary, duration);
    if (!result(radar.setDistanceAndDuration(moving, stationary, duration)) || !readParameters(p))
        return false;
    const bool same = p.maxMovingDistanceGateN == moving && p.maxStaticDistanceGateN == stationary && p.noPersonDuration == duration;
    Serial.printf("   %s: gates %u and %u, duration %u s\n", same ? "Checked, the radar stored" : "NOT as requested, the radar stored",
        p.maxMovingDistanceGateN, p.maxStaticDistanceGateN, p.noPersonDuration);
    return same;
}

bool setGateSensitivity()
{
    const long ALL = R::GATES; // the number after the last gate
    R::RadarParameters p;
    long gate, moving, stationary;
    if (!readParameters(p))
        return false;
    printParameters(p);
    Serial.printf("  Which gate? 0..%d = one gate, %ld = all the gates with the same values\n", R::GATES - 1, ALL);
    if (!askNumber("Gate", 0, ALL, ALL, gate))
    {
        cancelled();
        return false;
    }
    const int shown = gate == ALL ? 0 : gate; // the gate whose values are offered as the current ones
    if (gate == ALL)
        Serial.println("  The values shown as \"now\" are those of gate 0");
    if (!askNumber("Sensitivity for moving targets", 0, 100, p.motionSensitivityDistanceGate[shown], moving)
        || !askNumber("Sensitivity for stationary targets", 0, 100, p.restSensitivityDistanceGate[shown], stationary))
    {
        cancelled();
        return false;
    }
    if (gate == ALL)
        call("setSensitivity(gate = GATE_ALL, moving = %ld, stationary = %ld)", moving, stationary);
    else
        call("setSensitivity(gate = %ld, moving = %ld, stationary = %ld)", gate, moving, stationary);
    if (!result(radar.setSensitivity(gate == ALL ? (long)R::GATE_ALL : gate, moving, stationary)) || !readParameters(p))
        return false;
    printParameters(p);
    for (int g = 0; g < R::GATES; g++)
        if ((gate == ALL || g == gate) && (p.motionSensitivityDistanceGate[g] != moving || p.restSensitivityDistanceGate[g] != stationary))
            Serial.printf("   Note: the radar stored other values than requested for gate %d\n", g);
    return true;
}

bool setResolution()
{
    const char* const options[] = { "0.75 m per gate (farther)", "0.20 m per gate (finer, but nearer)" };
    R::DistanceResolution r;
    if (!readResolution(r))
        return false;
    const int i = askChoice("Distance resolution", options, 2, r == R::DR_0_75 ? 0 : r == R::DR_0_2 ? 1 : -1);
    if (i < 0)
    {
        cancelled();
        return false;
    }
    call("setDistanceResolution(%s)", i == 0 ? "DR_0_75" : "DR_0_2");
    if (!result(radar.setDistanceResolution(i == 0 ? R::DR_0_75 : R::DR_0_2)))
        return false;
    return offerRestart() && readResolution(r);
}

bool setLightControl()
{
    const char* const modeNames[] = { "LIGHT_CONTROL_OFF", "LIGHT_BELOW_THRESHOLD", "LIGHT_ABOVE_THRESHOLD" };
    R::AuxControl aux;
    long threshold = 0;
    int level = -1;
    if (!readAux(aux))
        return false;
    const int mode = askChoice("Light control of the OUT pin", lightModes, 3, aux.mode <= R::LIGHT_ABOVE_THRESHOLD ? aux.mode : -1);
    if (mode >= 0 && askNumber("Light threshold", 0, 255, aux.threshold, threshold))
        level = askChoice("Level of the OUT pin without a person", outLevels, 2, aux.outDefault == R::OUT_DEFAULT_HIGH ? 1 : 0);
    if (level < 0)
    {
        cancelled();
        return false;
    }
    call("setAuxControl(%s, threshold = %ld, %s)", modeNames[mode], threshold, level ? "OUT_DEFAULT_HIGH" : "OUT_DEFAULT_LOW");
    return result(radar.setAuxControl(static_cast<R::LightControl>(mode), threshold, static_cast<R::OutDefault>(level))) && readAux(aux);
}

bool setBluetooth()
{
    const char* const options[] = { "off", "on" };
    const int i = askChoice("Bluetooth (the radar does not report the present state)", options, 2, -1);
    if (i < 0)
    {
        cancelled();
        return false;
    }
    call("setBluetooth(%s)", i ? "BluetoothOn" : "BluetoothOff");
    return result(radar.setBluetooth(i ? R::BluetoothOn : R::BluetoothOff)) && offerRestart();
}

bool setPassword()
{
    char password[INPUT_SIZE];
    Serial.print("  New Bluetooth password, exactly 6 characters without spaces (factory default HiLink), Enter = cancel: ");
    readLine(password, sizeof(password));
    if (password[0] == 0)
    {
        cancelled();
        return false;
    }
    bool valid = strlen(password) == 6;
    for (const char* c = password; *c; c++)
        valid = valid && *c > ' ' && *c <= '~';
    if (!valid)
    {
        Serial.println("  This is not a valid password, nothing was changed.");
        return false;
    }
    call("setBluetoothPassword(\"%s\")", password);
    return result(radar.setBluetoothPassword(password)) && offerRestart();
}

// ---------------------------------------------------------------- the module

bool setBaud()
{
    const char* const options[] = { "9600", "19200", "38400", "57600", "115200", "230400", "256000 (factory default)", "460800" };
    int current = -1;
    for (int i = 0; i < N_BAUDS; i++)
        if (bauds[i].speed == radarBaud)
            current = i;
    const int i = askChoice("Baud rate of the radar", options, N_BAUDS, current);
    if (i < 0 || i == current
        || !askYes("The radar will be restarted with the new baud rate. Your other sketches will have to use it too. Continue?"))
    {
        cancelled();
        return false;
    }
    call("setBaudRate(BAUD_%lu)", bauds[i].speed);
    return result(radar.setBaudRate(bauds[i].code)) && restartRadar(bauds[i].speed);
}

bool factoryReset()
{
    if (!askYes("ALL the settings of the radar will be replaced by the factory defaults. Continue?"))
    {
        cancelled();
        return false;
    }
    call("reset()");
    if (!result(radar.reset()))
        return false;
    if (!askYes("The change takes effect after a restart of the radar. Restart it now?"))
    {
        Serial.printf("   Not restarted. After the next restart the radar will probably use %lu baud.\n", DEFAULT_BAUD);
        return false;
    }
    return restartRadar(DEFAULT_BAUD) && showParameters(); // the baud rate is a setting too
}

// ---------------------------------------------------------------- settings of the library (nothing is sent to the radar)

bool setTimeout()
{
    long ms;
    if (!askNumber("Longest wait for an answer of the radar (ACK) in ms", 10, 2000, radar.getFrameTimeOut(), ms))
    {
        cancelled();
        return false;
    }
    call("setFrameTimeOut(%ld)", ms);
    radar.setFrameTimeOut(ms);
    Serial.printf("<< getFrameTimeOut() = %lu\n", radar.getFrameTimeOut());
    return true;
}

bool setCommandDelay()
{
    long ms;
    if (!askNumber("Shortest time between two commands in ms", 0, 1000, radar.getInterCommandDelay(), ms))
    {
        cancelled();
        return false;
    }
    call("setInterCommandDelay(%ld)", ms);
    radar.setInterCommandDelay(ms);
    Serial.printf("<< getInterCommandDelay() = %lu\n", radar.getInterCommandDelay());
    return true;
}

// ---------------------------------------------------------------- menu

// when an item is offered
bool always() { return true; }
bool hasFirmware() { return has.firmware; }
bool hasParameters() { return has.parameters; }
bool hasResolution() { return has.resolution; }
bool hasAux() { return has.aux; }
bool hasBluetooth() { return has.mac; }

struct MenuItem
{
    int column;        // 0 = left, 1 = right
    const char* group; // heading, printed when it changes
    const char* text;  // at most MENU_WIDTH - 7 characters
    bool (*available)();
    bool (*run)();
};

// first all the items of the left column, then those of the right one
const MenuItem menu[] = {
    { 0, "Read", "Firmware version", hasFirmware, readFirmware },
    { 0, "Read", "Protocol version", always, readProtocol },
    { 0, "Read", "Gates, duration and sensitivity", hasParameters, showParameters },
    { 0, "Read", "Distance resolution", hasResolution, showResolution },
    { 0, "Read", "Light-assisted OUT control", hasAux, showAux },
    { 0, "Read", "Bluetooth MAC address", hasBluetooth, readMac },

    { 0, "Target data", "Show live data", always, liveData },

    { 0, "Library settings", "Timeout for the answers (ACK)", always, setTimeout },
    { 0, "Library settings", "Delay between commands", always, setCommandDelay },

    { 1, "Configure", "Highest gates, no-person duration", hasParameters, setDistance },
    { 1, "Configure", "Sensitivity of the gates", hasParameters, setGateSensitivity },
    { 1, "Configure", "Distance resolution", hasResolution, setResolution },
    { 1, "Configure", "Light-assisted OUT control", hasAux, setLightControl },
    { 1, "Configure", "Bluetooth on / off", hasBluetooth, setBluetooth },
    { 1, "Configure", "Bluetooth password", hasBluetooth, setPassword },

    { 1, "Module", "Baud rate", always, setBaud },
    { 1, "Module", "Restart", always, restartCommand },
    { 1, "Module", "Factory reset", always, factoryReset },
    { 1, "Module", "Find and inspect again", always, connectRadar }
};
const int N_MENU = sizeof(menu) / sizeof(menu[0]);

// prints the available items in two columns, numbered from 1, and puts their indexes in shown[]
// returns how many there are
int printMenu(int* shown)
{
    struct Cell
    {
        int number; // 0 = heading of a group
        const char* text;
    };
    Cell cells[2][2 * N_MENU]; // enough even if every item had its own heading
    int rows[2] = { 0, 0 };
    int n = 0;
    const char* group = "";
    for (int i = 0; i < N_MENU; i++)
    {
        if (!menu[i].available())
            continue;
        const int c = menu[i].column;
        if (strcmp(group, menu[i].group) != 0)
        {
            group = menu[i].group;
            cells[c][rows[c]++] = { 0, group };
        }
        shown[n++] = i;
        cells[c][rows[c]++] = { n, menu[i].text };
    }

    Serial.printf("\n=== Menu === radar at %lu baud\n", radarBaud);
    for (int row = 0; row < rows[0] || row < rows[1]; row++)
    {
        for (int c = 0; c < 2; c++)
        {
            char text[MENU_WIDTH + 1] = "";
            if (row < rows[c] && cells[c][row].number)
                snprintf(text, sizeof(text), "  %2d) %s", cells[c][row].number, cells[c][row].text);
            else if (row < rows[c])
                snprintf(text, sizeof(text), " %s", cells[c][row].text);
            if (c == 0)
                Serial.printf("%-*s", MENU_WIDTH, text); // filled with spaces up to the right column
            else
                Serial.println(text);
        }
    }
    return n;
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(1024);
    Serial1.begin(DEFAULT_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(Serial1);
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);
    delay(1500); // the radar needs some time after power on
    Serial.println("\nLD2410 radar menu");
    connectRadar();
}

void loop()
{
    char line[INPUT_SIZE];
    if (!radarBaud)
    {
        Serial.print("Press Enter to look for the radar again: ");
        readLine(line, sizeof(line));
        connectRadar();
        return;
    }
    int shown[N_MENU];
    const int n = printMenu(shown);
    Serial.printf("Command 1..%d: ", n);
    readLine(line, sizeof(line));
    if (line[0] == 0)
        return; // print the menu again
    long choice;
    if (!parseNumber(line, choice) || choice < 1 || choice > n)
    {
        Serial.println("  There is no such command.");
        return;
    }
    const MenuItem& item = menu[shown[choice - 1]];
    Serial.printf("\n--- %s: %s ---\n", item.group, item.text);
    item.run();
}
