/*
    radar_web - web interface for reading and configuring the radar, hosted on the ESP32 itself

    The ESP32 serves one page that
      - shows the live data: target state, distances, the energy of every distance gate and a time graph,
      - configures the radar: sensitivity (drag the thresholds in the picture), range, no-person duration,
        resolution, light-assisted OUT pin, Bluetooth, baud rate, restart, factory reset, ...
      - shows all the raw bytes as the radar sends them, in a window at the bottom (minimize it or turn it off).
    The page is complete in page.h, the browser loads nothing from the internet.

    Wi-Fi: with WIFI_SSID and WIFI_PASSWORD filled in, the ESP32 joins that network. If WIFI_SSID is empty,
    or the network cannot be joined, it starts its own access point AP_SSID.
    Open http://ld2410.local or the address printed on the serial monitor (115200 baud),
    on its own access point http://192.168.4.1

    ATTENTION: with the settings as they are here the access point is open and the page has no login, so anyone nearby
    can change the settings of the radar. Fill in AP_PASSWORD and / or PAGE_USER and PAGE_PASSWORD to prevent it.

    Needs the libraries "ESP Async WebServer" and "Async TCP", both by ESP32Async (Library Manager).

    At the start the sketch finds the baud rate of the radar and which commands it supports, the page offers only those.
    Not included: the automatic threshold calibration, see the auto_threshold example.

    Wiring: LD2410 TX -> RADAR_RX_PIN, LD2410 RX -> RADAR_TX_PIN, 5V, GND.
*/
#include <WiFi.h>
#include <ESPmDNS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <HLK_LD2410.h>
#include <stdarg.h>
#include "radar_tap.h" // copies the raw bytes between the radar and the library
#include "page.h"      // the web page

// ---------------------------------------------------------------- settings

#define WIFI_SSID "" // the network to join, empty = start an own access point
#define WIFI_PASSWORD ""

#define AP_SSID "LD2410-Radar" // the own access point
#define AP_PASSWORD ""         // empty = open network, otherwise at least 8 characters

#define PAGE_USER "" // login for the page, empty = no login
#define PAGE_PASSWORD ""

#define HOST_NAME "ld2410" // http://ld2410.local

#define RADAR_RX_PIN 26 // ESP32 pin connected to the radar TX
#define RADAR_TX_PIN 27 // ESP32 pin connected to the radar RX

// safe for all the modules (also the RD-01)
#define INTER_COMMAND_DELAY_MS 50
#define ACK_TIMEOUT_MS 250

#define WIFI_TIMEOUT_MS 20000 // how long to try to join the network
#define DATA_TIMEOUT_MS 5000  // wait for data frames after a restart of the radar
#define RAW_INTERVAL_MS 50    // how often the raw bytes are sent to the page
#define HEALTH_INTERVAL_MS 1000 // how often the sign of life is sent, the page reconnects when it is missing
#define MAX_PAGES 4           // how many pages can be open at the same time

// ---------------------------------------------------------------- the radar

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

// what is known about the connected module
struct RadarInfo
{
    bool hasFirmware, hasParameters, hasResolution, hasAux, hasMac; // what it supports
    R::FirmwareVersion firmware;
    R::RadarParameters parameters;
    R::DistanceResolution resolution, nextResolution; // in effect now, after the next restart
    R::AuxControl aux;
    R::MACaddress mac;
};

RadarTap tap(Serial1);
HLK_LD2410 radar;
RadarInfo info;
unsigned long radarBaud = 0;           // 0: the radar has not been found
unsigned long nextBaud = DEFAULT_BAUD; // the baud rate of the radar after its next restart
bool restartNeeded = false;            // a changed setting is not in effect yet
bool wantEngineering = true;           // the radar forgets the engineering mode when it restarts
unsigned long lastFrame = 0;           // frameStartMillis() of the last frame sent to the pages
unsigned long modeCheckedAt = 0;       // when the radar was last in the wanted mode

bool joinedNetwork = false;            // false: the own access point is used
volatile uint32_t wifiDrops = 0;       // how many times the connection to the network was lost
volatile uint8_t wifiDropReason = 0;   // wifi_err_reason_t of the last time

// ---------------------------------------------------------------- the open pages

// The web server runs in its own task, but the functions of the radar library block and may be used from one task only.
// So the web server only puts the commands into a queue, and loop() executes them.
struct Command
{
    uint32_t page; // number of the WebSocket client
    char text[100];
};
struct Page
{
    uint32_t id;     // number of the WebSocket client, 0 = free
    bool raw;        // wants the raw bytes
    uint32_t missed; // raw bytes that could not be sent to it
};

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
AsyncAuthenticationMiddleware login;
QueueHandle_t commands;
Page pages[MAX_PAGES]; // used only by loop()
char token[17];        // random, the page has to know it to connect to the WebSocket

// a JSON text for the pages
struct Text
{
    char buffer[1024];
    size_t length = 0;

    void add(const char* format, ...) __attribute__((format(printf, 2, 3)))
    {
        va_list args;
        va_start(args, format);
        const int n = vsnprintf(buffer + length, sizeof(buffer) - length, format, args);
        va_end(args);
        if (n > 0)
            length = min(length + static_cast<size_t>(n), sizeof(buffer) - 1);
    }
    void addList(const char* name, const uint8_t* values, int n)
    {
        add("\"%s\":[", name);
        for (int i = 0; i < n; i++)
            add("%s%u", i ? "," : "", values[i]);
        add("]");
    }
};

// page = 0: to all the pages
void sendText(const Text& text, uint32_t page)
{
    for (Page& p : pages)
        if (p.id && (page == 0 || p.id == page))
            ws.text(p.id, text.buffer, text.length);
}

// tells the pages what loop() is busy with, "" = ready again
void sendBusy(const char* what)
{
    Text t;
    t.add("{\"t\":\"busy\",\"text\":\"%s\"}", what);
    sendText(t, 0);
    if (*what)
        Serial.println(what);
}

// result of a command, the page shows it in the card that the command came from
void sendResult(uint32_t page, const char* card, bool ok, const char* message)
{
    Text t;
    t.add("{\"t\":\"result\",\"card\":\"%s\",\"ok\":%d,\"text\":\"%s\"}", card, ok, message);
    sendText(t, page);
}

// all the settings, page = 0: to all the pages
void sendState(uint32_t page)
{
    Text t;
    t.add("{\"t\":\"state\",\"baud\":%lu,\"restart\":%d,\"eng\":%d,\"protocol\":%u",
        radarBaud, restartNeeded, wantEngineering, radar.protocolVersion());
    if (info.hasFirmware) // the parts of the version are hexadecimal digits
        t.add(",\"firmware\":\"%x.%02x.%08lx\",\"type\":%u", info.firmware.major, info.firmware.minor,
            static_cast<unsigned long>(info.firmware.bugfix), info.firmware.type);
    if (info.hasParameters)
    {
        const R::RadarParameters& p = info.parameters;
        t.add(",\"gates\":[%u,%u,%u],", p.maxMovingDistanceGateN, p.maxStaticDistanceGateN, p.noPersonDuration);
        t.addList("moving", p.motionSensitivityDistanceGate, R::GATES);
        t.add(",");
        t.addList("still", p.restSensitivityDistanceGate, R::GATES);
    }
    if (info.hasResolution)
        t.add(",\"resolution\":%d,\"nextResolution\":%d", info.resolution == R::DR_0_2, info.nextResolution == R::DR_0_2);
    if (info.hasAux)
        t.add(",\"aux\":[%u,%u,%u]", info.aux.mode, info.aux.threshold, info.aux.outDefault);
    if (info.hasMac)
    {
        const uint8_t* m = info.mac.mac;
        t.add(",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\"", m[0], m[1], m[2], m[3], m[4], m[5]);
    }
    t.add("}");
    sendText(t, page);
}

// the data of the last frame, read with the getters of the library
void sendLiveData()
{
    Text t;
    t.add("{\"t\":\"data\",\"ms\":%lu,\"moving\":%d,\"still\":%d,\"md\":%u,\"me\":%u,\"sd\":%u,\"se\":%u,\"dd\":%u",
        radar.frameStartMillis(), radar.movingTarget(), radar.stationaryTarget(),
        radar.movingTargetDistance(), radar.movingTargetEnergy(),
        radar.stationaryTargetDistance(), radar.stationaryTargetEnergy(), radar.detectionDistance());
    if (radar.hasEngineeringData())
    {
        uint8_t moving[R::GATES], still[R::GATES];
        for (int gate = 0; gate < R::GATES; gate++)
        {
            moving[gate] = radar.movementEnergyAtDistance(gate);
            still[gate] = radar.restingEnergyAtDistance(gate);
        }
        t.add(",\"max\":[%u,%u],\"light\":%u,\"out\":%d,", radar.maxMovingDistanceGates(), radar.maxStaticDistanceGates(),
            radar.lightLevel(), radar.outPinState());
        t.addList("m", moving, R::GATES);
        t.add(",");
        t.addList("s", still, R::GATES);
    }
    t.add("}");
    for (Page& p : pages)
        if (p.id && ws.availableForWrite(p.id)) // a slow connection misses some frames
            ws.text(p.id, t.buffer, t.length);
}

// Sign of life, sent also when the radar is silent: signal strength and memory.
// "block" is the largest free piece, much smaller than "heap" means that the memory is fragmented.
void sendHealth()
{
    Text t;
    t.add("{\"t\":\"esp\",\"up\":%lu,\"heap\":%lu,\"least\":%lu,\"block\":%lu,\"drops\":%lu", millis() / 1000,
        static_cast<unsigned long>(ESP.getFreeHeap()), static_cast<unsigned long>(ESP.getMinFreeHeap()),
        static_cast<unsigned long>(ESP.getMaxAllocHeap()), static_cast<unsigned long>(wifiDrops));
    if (joinedNetwork)
        t.add(",\"rssi\":%d", static_cast<int>(WiFi.RSSI()));
    t.add("}");
    for (Page& p : pages)
        if (p.id && ws.availableForWrite(p.id))
            ws.text(p.id, t.buffer, t.length);

    static uint32_t reported = 0;
    if (wifiDrops != reported)
    {
        reported = wifiDrops;
        Serial.printf("Wi-Fi connection lost (%lu times, last reason %u), joining again\n",
            static_cast<unsigned long>(reported), wifiDropReason);
    }
}

// the raw bytes collected since the last time, to the pages that show them
void sendRaw()
{
    static unsigned long sentAt = 0;
    if (tap.size() == 0 || millis() - sentAt < RAW_INTERVAL_MS)
        return;
    sentAt = millis();
    for (Page& p : pages)
    {
        if (!p.id || !p.raw)
            continue;
        if (!ws.availableForWrite(p.id)) // the connection is too slow: the page will show how much is missing
        {
            p.missed += tap.size();
            continue;
        }
        if (p.missed)
        {
            uint8_t lost[RadarTap::HEAD + 4];
            ws.binary(p.id, lost, RadarTap::makeLost(lost, p.missed));
            p.missed = 0;
        }
        ws.binary(p.id, tap.data(), tap.size());
    }
    tap.clear();
}

// ---------------------------------------------------------------- reading the radar

// a failed query is repeated once, so that one lost command does not hide a feature
bool supports(bool (*query)())
{
    return query() || query();
}

bool readFirmware()
{
    info.firmware = radar.reqFirmwareVersion();
    return info.firmware.type || info.firmware.major || info.firmware.minor || info.firmware.bugfix;
}

bool readParameters()
{
    const R::RadarParameters p = radar.reqParameters();
    if (p.maxDistanceGateN == 0)
        return false; // reading failed, keep the old ones
    info.parameters = p;
    return true;
}

bool readResolution()
{
    const R::DistanceResolution r = radar.reqDistanceResolution();
    if (r != R::DR_0_75 && r != R::DR_0_2)
        return false;
    info.resolution = info.nextResolution = r;
    return true;
}

bool readAux()
{
    return radar.reqAuxControl(info.aux);
}

bool readMac()
{
    info.mac = radar.reqMacAddress();
    for (uint8_t b : info.mac.mac)
        if (b)
            return true;
    return false;
}

// reads everything from the module and finds out what it supports (changes no settings)
void inspectRadar()
{
    const bool session = radar.enableConfigMode(); // one session, so the radar stops reporting only once
    info.hasFirmware = supports(readFirmware);
    info.hasParameters = supports(readParameters);
    info.hasResolution = supports(readResolution);
    info.hasAux = supports(readAux);
    info.hasMac = supports(readMac);
    if (session)
        radar.disableConfigMode();
}

// sets the reporting mode, the radar always starts in basic mode
bool applyMode()
{
    modeCheckedAt = millis();
    return wantEngineering ? radar.enableEngineeringMode() : radar.disableEngineeringMode();
}

// does the radar answer at this baud rate?
bool tryBaud(unsigned long speed)
{
    Serial1.updateBaudRate(speed);
    delay(50);
    if (!radar.enableConfigMode())
        return false;
    radar.disableConfigMode();
    return true;
}

// finds the baud rate of the radar, first the expected one, and reads everything from it
bool findRadar(unsigned long expected)
{
    sendBusy("Looking for the radar...");
    radarBaud = tryBaud(expected) ? expected : 0;
    for (int i = N_BAUDS - 1; i >= 0 && !radarBaud; i--)
        if (bauds[i].speed != expected && tryBaud(bauds[i].speed))
            radarBaud = bauds[i].speed;
    if (radarBaud)
    {
        nextBaud = radarBaud;
        sendBusy("Reading the radar...");
        inspectRadar();
        applyMode();
        Serial.printf("The radar answers at %lu baud\n", radarBaud);
    }
    else
    {
        info = RadarInfo();
        Serial.println("The radar does not answer. Check the wiring (TX and RX crossed), the pins and the power supply.");
    }
    return radarBaud != 0;
}

bool waitForData(unsigned long timeout)
{
    const unsigned long previous = radar.frameStartMillis();
    const unsigned long start = millis();
    while (millis() - start < timeout)
    {
        radar.read();
        if (radar.hasTargetData() && radar.frameStartMillis() != previous)
            return true;
        sendRaw();
        delay(1);
    }
    return false;
}

// restarts the radar, waits until it is reporting again and reads all the settings
bool restartRadar()
{
    sendBusy("Restarting the radar...");
    if (!radar.restart())
        return false;
    restartNeeded = false;
    if (nextBaud != radarBaud)
    {
        Serial1.updateBaudRate(nextBaud);
        radarBaud = nextBaud;
    }
    delay(500);
    radar.read(); // whatever arrived at the moment of the restart
    if (!waitForData(DATA_TIMEOUT_MS))
        return findRadar(radarBaud); // perhaps it is running at another baud rate
    inspectRadar();
    applyMode();
    return true;
}

// ---------------------------------------------------------------- commands from the page

bool inRange(int value, int lowest, int highest)
{
    return value >= lowest && value <= highest;
}

// sends the changed sensitivities: values[] = moving targets, gates 0..8, then stationary targets, gates 0..8
bool setSensitivities(const int* values)
{
    const int* const moving = values;
    const int* const still = values + R::GATES;
    bool changed[R::GATES];
    int count = 0;
    bool same = true; // for all the gates (the stationary values of gates 0 and 1 are not settable)
    for (int g = 0; g < R::GATES; g++)
    {
        changed[g] = moving[g] != info.parameters.motionSensitivityDistanceGate[g]
            || still[g] != info.parameters.restSensitivityDistanceGate[g];
        count += changed[g];
        same = same && moving[g] == moving[0] && (g < 2 || still[g] == still[2]);
    }
    if (count > 1 && same)
        return radar.setSensitivity(R::GATE_ALL, moving[0], still[2]);
    bool ok = true;
    for (int g = 0; g < R::GATES; g++)
        if (changed[g])
            ok = radar.setSensitivity(g, moving[g], still[g]) && ok;
    return ok;
}

// the setting is stored, but the radar uses it only after a restart
bool needsRestart(bool ok)
{
    restartNeeded = restartNeeded || ok;
    return ok;
}

// Executes "name number number ...". The cards of the page are named like the commands.
void execute(const Command& command)
{
    const char* const AFTER_RESTART = "Saved, in effect after a restart of the radar";

    char name[12] = "";
    int nameLength = 0;
    if (sscanf(command.text, "%11s%n", name, &nameLength) != 1)
        return;
    const char* const rest = command.text + nameLength;

    const int MOST = 2 * R::GATES;
    int v[MOST]; // the numbers
    int n = 0;
    for (const char* p = rest; n < MOST; n++)
    {
        char* end;
        v[n] = strtol(p, &end, 10);
        if (end == p)
            break;
        p = end;
    }
    const uint32_t page = command.page;
    auto is = [&](const char* what, int numbers) { return strcmp(name, what) == 0 && n >= numbers; };
    auto result = [&](bool ok, const char* good) { sendResult(page, name, ok, ok ? good : "The radar did not accept the command"); };
    auto invalid = [&]() { sendResult(page, name, false, "Invalid value, nothing was changed"); };

    // --- the pages

    if (is("hello", 0)) // a new page
    {
        for (Page& p : pages)
            if (!p.id)
            {
                p = { page, false, 0 };
                sendState(page);
                return;
            }
        ws.close(page, 1013, "too many pages"); // 1013 = try again later
        return;
    }
    if (is("bye", 0) || is("raw", 1))
    {
        for (Page& p : pages)
            if (p.id == page)
                p = { is("raw", 1) ? page : 0, n > 0 && v[0] != 0, 0 };
        return;
    }

    // --- the radar

    if (is("find", 0))
    {
        const bool ok = findRadar(radarBaud ? radarBaud : DEFAULT_BAUD);
        sendResult(page, name, ok, ok ? "The radar answers" : "The radar does not answer");
    }
    else if (!radarBaud)
        sendResult(page, name, false, "The radar has not been found");
    else if (is("sens", MOST))
    {
        for (int value : v)
            if (!inRange(value, 0, 100))
                return invalid();
        sendBusy("Saving...");
        bool ok = radar.enableConfigMode(); // one session for all the commands
        if (ok)
        {
            ok = setSensitivities(v);
            ok = readParameters() && ok; // the page shows what the radar has really stored
            radar.disableConfigMode();
        }
        result(ok, "Saved");
    }
    else if (is("gates", 3))
    {
        if (!inRange(v[0], 2, 8) || !inRange(v[1], 2, 8) || !inRange(v[2], 0, 65535))
            return invalid();
        sendBusy("Saving...");
        bool ok = radar.enableConfigMode();
        if (ok)
        {
            ok = radar.setDistanceAndDuration(v[0], v[1], v[2]);
            ok = readParameters() && ok;
            radar.disableConfigMode();
        }
        result(ok, "Saved");
    }
    else if (is("mode", 1))
    {
        const bool before = wantEngineering;
        wantEngineering = v[0] != 0;
        const bool ok = applyMode();
        if (!ok)
            wantEngineering = before;
        result(ok, wantEngineering ? "Engineering mode is on" : "Engineering mode is off");
    }
    else if (is("resolution", 1))
    {
        if (!inRange(v[0], 0, 1))
            return invalid();
        const R::DistanceResolution resolution = v[0] ? R::DR_0_2 : R::DR_0_75;
        const bool ok = needsRestart(radar.setDistanceResolution(resolution));
        if (ok)
            info.nextResolution = resolution;
        result(ok, AFTER_RESTART);
    }
    else if (is("aux", 3))
    {
        if (!inRange(v[0], 0, 2) || !inRange(v[1], 0, 255) || !inRange(v[2], 0, 1))
            return invalid();
        sendBusy("Saving...");
        bool ok = radar.enableConfigMode();
        if (ok)
        {
            ok = radar.setAuxControl(static_cast<R::LightControl>(v[0]), v[1], static_cast<R::OutDefault>(v[2]));
            ok = readAux() && ok;
            radar.disableConfigMode();
        }
        result(ok, "Saved");
    }
    else if (is("bluetooth", 1))
        result(needsRestart(radar.setBluetooth(v[0] ? R::BluetoothOn : R::BluetoothOff)), AFTER_RESTART);
    else if (is("password", 0))
    {
        const char* const password = *rest == ' ' ? rest + 1 : rest;
        bool valid = strlen(password) == 6;
        for (const char* c = password; *c; c++)
            valid = valid && *c > ' ' && *c <= '~';
        if (!valid)
            return invalid();
        result(needsRestart(radar.setBluetoothPassword(password)), AFTER_RESTART);
    }
    else if (is("baud", 1))
    {
        const Baud* baud = nullptr;
        for (const Baud& b : bauds)
            if (b.speed == static_cast<unsigned long>(v[0]))
                baud = &b;
        if (!baud)
            return invalid();
        bool ok = radar.setBaudRate(baud->code);
        if (ok)
        {
            nextBaud = baud->speed;
            ok = restartRadar();
        }
        result(ok, "The radar uses the new baud rate");
    }
    else if (is("restart", 0))
        result(restartRadar(), "The radar has been restarted");
    else if (is("reset", 0))
    {
        bool ok = radar.reset();
        if (ok)
        {
            nextBaud = DEFAULT_BAUD; // the baud rate is a setting too
            ok = restartRadar();
        }
        result(ok, "The factory settings are restored");
    }
    else
        return invalid();
    sendBusy("");
    sendState(0); // all the pages show the same settings
}

// ---------------------------------------------------------------- Wi-Fi and web server

// returns true if connected to the network, false if the own access point is used
bool startWiFi()
{
    if (strlen(WIFI_SSID) > 0)
    {
        WiFi.mode(WIFI_STA);
        WiFi.setHostname(HOST_NAME);
        WiFi.setSleep(false); // quicker answers
        WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); // with several access points of the same name
        WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL); // join the strongest one, not the first one found
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        Serial.printf("Joining the network %s ", WIFI_SSID);
        const unsigned long start = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS)
        {
            delay(500);
            Serial.print('.');
        }
        Serial.println();
        if (WiFi.status() == WL_CONNECTED)
        {
            Serial.printf("Joined, signal %d dBm (better than -70 is good)\n", static_cast<int>(WiFi.RSSI()));
            WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t details) {
                wifiDropReason = details.wifi_sta_disconnected.reason;
                wifiDrops = wifiDrops + 1;
            }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
            return true;
        }
        Serial.println("The network cannot be joined, starting an own access point");
        WiFi.disconnect(true);
    }
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(AP_SSID, strlen(AP_PASSWORD) > 0 ? AP_PASSWORD : nullptr))
        Serial.println("Starting the access point failed (AP_PASSWORD needs at least 8 characters)");
    return false;
}

// runs in the task of the web server, so it only fills the queue
void onWebSocket(AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data, size_t length)
{
    Command command = { client->id(), "" };
    if (type == WS_EVT_CONNECT)
    {
        client->setCloseClientOnQueueFull(false); // a slow page misses some data, but stays connected
        strcpy(command.text, "hello");
    }
    else if (type == WS_EVT_DISCONNECT)
        strcpy(command.text, "bye");
    else if (type == WS_EVT_DATA)
    {
        const AwsFrameInfo* frame = static_cast<AwsFrameInfo*>(arg);
        if (!frame->final || frame->index != 0 || frame->len != length || frame->opcode != WS_TEXT || length >= sizeof(command.text))
            return; // not from our page
        memcpy(command.text, data, length);
        command.text[length] = 0;
        if (strncmp(command.text, "hello", 5) == 0 || strncmp(command.text, "bye", 3) == 0)
            return; // only for the two events above
    }
    else
        return;
    xQueueSend(commands, &command, 0); // must not wait here; when the queue is full, loop() finds lost pages by itself
}

void startServer()
{
    snprintf(token, sizeof(token), "%08lx%08lx", static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
    if (strlen(PAGE_USER) > 0 && strlen(PAGE_PASSWORD) > 0)
    {
        login.setUsername(PAGE_USER);
        login.setPassword(PAGE_PASSWORD);
        login.setRealm("LD2410 radar");
        login.setAuthType(AsyncAuthType::AUTH_DIGEST);
    }

    server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
        request->send(200, "text/html; charset=utf-8", reinterpret_cast<const uint8_t*>(PAGE), sizeof(PAGE) - 1);
    }).addMiddleware(&login);

    // Other web sites open in the same browser could try to use the WebSocket too, but they cannot read this token.
    server.on("/token", HTTP_GET, [](AsyncWebServerRequest* request) {
        AsyncWebServerResponse* response = request->beginResponse(200, "text/plain", token);
        response->addHeader("Cache-Control", "no-store");
        request->send(response);
    }).addMiddleware(&login);

    server.onNotFound([](AsyncWebServerRequest* request) { request->send(404, "text/plain", "Not found"); });

    ws.handleHandshake([](AsyncWebServerRequest* request) {
        return request->hasParam("token") && request->getParam("token")->value() == token;
    });
    ws.onEvent(onWebSocket);
    server.addHandler(&ws);
    server.begin();
}

// ----------------------------------------------------------------

void setup()
{
    Serial.begin(115200);
    Serial.println("\nLD2410 radar web interface");
    Serial1.setRxBufferSize(1024);
    Serial1.begin(DEFAULT_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
    radar.begin(tap); // instead of Serial1, to get a copy of the raw bytes
    radar.setInterCommandDelay(INTER_COMMAND_DELAY_MS);
    radar.setFrameTimeOut(ACK_TIMEOUT_MS);

    commands = xQueueCreate(16, sizeof(Command));
    joinedNetwork = startWiFi();
    startServer();
    if (MDNS.begin(HOST_NAME))
        MDNS.addService("http", "tcp", 80);
    if (!joinedNetwork)
        Serial.printf("Connect to the Wi-Fi network %s\n", AP_SSID);
    Serial.printf("Open http://%s.local or http://%s\n", HOST_NAME,
        (joinedNetwork ? WiFi.localIP() : WiFi.softAPIP()).toString().c_str());

    if (millis() < 1500)
        delay(1500 - millis()); // the radar needs some time after power on
    findRadar(DEFAULT_BAUD);
}

void loop()
{
    radar.read(); // collects the bytes arrived on the UART
    if (radar.hasTargetData() && radar.frameStartMillis() != lastFrame) // a new data frame
    {
        lastFrame = radar.frameStartMillis();
        sendLiveData();
        if (radar.hasEngineeringData() == wantEngineering)
            modeCheckedAt = millis();
        else if (radarBaud && millis() - modeCheckedAt > 5000)
            applyMode(); // the radar has been without power and has forgotten it
    }
    sendRaw();

    static unsigned long healthAt = 0;
    if (millis() - healthAt > HEALTH_INTERVAL_MS)
    {
        healthAt = millis();
        sendHealth();
    }

    Command command;
    if (xQueueReceive(commands, &command, 0))
        execute(command);

    static unsigned long cleanedAt = 0;
    if (millis() - cleanedAt > 1000)
    {
        cleanedAt = millis();
        ws.cleanupClients(MAX_PAGES + 1);
        for (Page& p : pages)
            if (p.id && !ws.hasClient(p.id))
                p = { 0, false, 0 };
    }
    delay(1); // time for the other tasks
}
