#include "HLK_LD2410.h" // <Arduino.h> also provides memcmp / memmove / memcpy (<string.h>)

// definitions of the frame markers declared in the header (needed until C++17, memcmp takes their address)
constexpr uint8_t HLK_LD2410::DAT_HEAD[4];
constexpr uint8_t HLK_LD2410::DAT_FOOT[4];
constexpr uint8_t HLK_LD2410::ACK_HEAD[4];
constexpr uint8_t HLK_LD2410::ACK_FOOT[4];

HLK_LD2410::HLK_LD2410() : radarUART(nullptr), dataFrameTS(0), ackFrameTS(0),
    frameTimeOut(50), interCommandDelay(0), lastCommandIssuedAt(0),
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ESP32) || defined(ESP8266)
    logOut(&HLK_LD2410_DEBUG_STREAM), logLevel(LOG_WARN), // as before: warnings on Serial
#else
    logOut(nullptr), logLevel(LOG_OFF), // off until setLogger(): on boards with one UART Serial may be wired to the radar
#endif
    protocolVer(0)
{
    init();
}

// empties the circular buffer and forgets the last frames - the times are kept, so a sketch comparing
// dataMillis() does not take the change for a new frame (the type of the empty data buffer is UNKNOWN_FRAME)
void HLK_LD2410::init()
{
    inConfigMode = false;
    newDataFlag = false;
    clearRing();
    memset(lastData, 0, sizeof(lastData));
    memset(lastAck, 0, sizeof(lastAck));
}

bool HLK_LD2410::begin(Stream& rStream)
{
    radarUART = &rStream;
    clearRing(); // bytes of another stream are not continued
    return true;
}

// takes the available bytes from the UART into the circular buffer, in at most two blocks (up to the end of the buffer
// and from its beginning); asks readBytes() only for bytes that are already available, so it never waits
int HLK_LD2410::fillRing()
{
    const int avail = radarUART->available();
    if (avail <= 0)
        return 0;
    const unsigned room = HLK_LD2410_RING_SIZE - ringCount();
    const unsigned n = static_cast<unsigned>(avail) < room ? static_cast<unsigned>(avail) : room;
    if (n == 0)
        return 0;
    const unsigned at = ringHead & (HLK_LD2410_RING_SIZE - 1);
    const unsigned first = n < HLK_LD2410_RING_SIZE - at ? n : HLK_LD2410_RING_SIZE - at;
    size_t got = radarUART->readBytes(ring + at, first);
    if (got == first && n > first)
        got += radarUART->readBytes(ring, n - first);
    ringHead += static_cast<uint16_t>(got);
    return static_cast<int>(got);
}

// checks the possible frame at the tail (its first byte is 0xF4 or 0xFD) with the rules of the protocol:
// the 4-byte header, then a data frame type with its fixed length or an ACK frame that fits in the ACK buffer,
// then (complete frame) the inner markers 0xAA, 0x55, 0x00 of data frames and the footer
// returns 1 valid (len = total length), 0 more bytes are needed, -1 not a frame, -2 a complete frame that is not valid
int8_t HLK_LD2410::checkFrame(uint16_t& len) const
{
    const unsigned n = ringCount();
    const bool data = ringAt(0) == DAT_HEAD[0];
    const uint8_t* head = data ? DAT_HEAD : ACK_HEAD;
    for (unsigned i = 1; i < 4 && i < n; i++)
        if (ringAt(i) != head[i])
            return -1;
    if (n < 7)
        return 0;
    const uint16_t dl = ringAt(4) | (ringAt(5) << 8);
    if (data ? !((ringAt(6) == BASIC_DATA && dl == 0x0D) || (ringAt(6) == ENGINEERING_DATA && dl == 0x23))
             : dl + 10 > HLK_LD2410_MAX_FRAME)
        return -1;
    const uint16_t total = dl + 10;
    if (n < total)
        return 0;
    if (data && !(ringAt(7) == 0xAA && ringAt(dl + 4) == 0x55 && ringAt(dl + 5) == 0x00))
        return -2;
    const uint8_t* foot = data ? DAT_FOOT : ACK_FOOT;
    for (unsigned i = 0; i < 4; i++)
        if (ringAt(dl + 6 + i) != foot[i])
            return -2;
    len = total;
    return 1;
}

// the frame parser: skips the bytes that cannot start a frame, drops only the first byte of a rejected frame
// (the frame being searched for may start inside it - a byte was lost or the frame was cut off), and copies a valid
// frame into the data or the ACK buffer; every rejection removes at least one byte, so it always ends
HLK_LD2410::FrameReady HLK_LD2410::nextFrame()
{
    while (ringCount())
    {
        const uint8_t first = ringAt(0);
        if (first != DAT_HEAD[0] && first != ACK_HEAD[0])
        {
            ringTail++; // not a frame start - skip
            continue;
        }
        uint16_t len = 0;
        const int8_t check = checkFrame(len);
        if (check == 0)
            return NO_FRAME_READY; // wait for more bytes
        if (check < 0)
        {
            if (check == -2)
                R_LOG_WARN("Invalid frame dropped\n");
            R_LOG_WARN("Sync!\n");
            ringTail++; // drop only the first byte, search again from the next one
            continue;
        }
        const bool data = first == DAT_HEAD[0];
        uint8_t* to = data ? lastData : lastAck; // a data frame (45 bytes at most) always fits in lastData
        const unsigned at = ringTail & (HLK_LD2410_RING_SIZE - 1);
        const unsigned part = len < HLK_LD2410_RING_SIZE - at ? len : HLK_LD2410_RING_SIZE - at;
        memcpy(to, ring + at, part);
        memcpy(to + part, ring, len - part); // the rest after the end of the circular buffer (if any)
        ringTail += len;
        if (data)
        {
            dataFrameTS = millis();
            newDataFlag = true;
        }
        else
            ackFrameTS = millis();
        return data ? DATA_FRAME_READY : ACK_FRAME_READY;
    }
    return NO_FRAME_READY;
}

// processes all complete frames (first those already in the circular buffer, then the bytes available on the UART);
// the last data frame is in lastData, the last ACK in lastAck
// returns the number of bytes taken from the UART
int HLK_LD2410::read()
{
    int rc = 0;
    for (;;)
    {
        while (nextFrame() != NO_FRAME_READY)
            ;
        const int n = fillRing(); // after nextFrame() an incomplete frame takes less than half of the buffer
        if (n == 0)
            break;
        rc += n;
    }
    return rc;
}

// sends a complete frame: first waits until the inter-command delay since the previous command has passed,
// returns when all the bytes have been sent (flush)
void HLK_LD2410::sendRaw(const uint8_t* data, int size)
{
    DEBUG_DUMP_FRAME(data, size, ">>[","]");
    if (interCommandDelay > 0)
    {
        unsigned long sinceLast = millis() - lastCommandIssuedAt;
        if(sinceLast < interCommandDelay)
            delay(interCommandDelay - sinceLast);
    }
    radarUART->write(data, size);
    radarUART->flush();
    lastCommandIssuedAt = millis(); // the delay is measured from the end of sending the previous command
}

// type of the last data frame (the empty buffer, before the first frame, has no header)
HLK_LD2410::FrameType HLK_LD2410::frameType() const
{
    const FrameStart* f = reinterpret_cast<const FrameStart*>(lastData);
    return f->header.frameWord == DAT_FRAME_HEADER ? static_cast<FrameType>(f->modeType) : UNKNOWN_FRAME;
}

// processes bytes (first those already in the circular buffer, then the UART) until one valid frame has been
// found - unlike read() it stops there, the following bytes stay in the circular buffer for later
HLK_LD2410::FrameReady HLK_LD2410::pollFrame()
{
    for (;;)
    {
        const FrameReady f = nextFrame();
        if (f != NO_FRAME_READY)
            return f;
        if (fillRing() == 0)
            return NO_FRAME_READY;
    }
}

// waits for the ACK frame of the command (its reply word is the command word | 0x0100) - one deadline (frameTimeOut)
// for the whole wait; data frames update the target data, ACK frames of other commands are skipped
bool HLK_LD2410::waitForAck(RadarCommand cmd)
{
    const uint16_t reply = cmd | 0x0100;
    const unsigned long start = millis();
    while (millis() - start < frameTimeOut)
    {
        const FrameReady f = pollFrame();
        if (f == NO_FRAME_READY)
        {
            delay(1); // nothing to process - let the UART fill (also yields on ESP)
            continue;
        }
        if (f != ACK_FRAME_READY)
            continue; // a data frame (sent before the radar entered config mode)
        if (ackCommand(lastAck) == reply)
        {
            DEBUG_DUMP_FRAME(lastAck, frameLength(lastAck), "==[", "]");
            return true;
        }
        R_LOG_WARN("# ACK of another command skipped\n");
    }
#if HLK_LD2410_LOG_LEVEL >= 7
    if (logOut && logLevel >= LOG_FRAMES)
        dumpCurrent("##[", "]", *logOut);
#endif
    R_LOG_WARN("# TimeOut while waiting for ACK\n");
    return false;
}

// sends "enable configuration mode" up to attempts times; the ACK also carries the protocol version
bool HLK_LD2410::enableConfigMode(uint8_t attempts)
{
    const static REQframeCommandWithValue cmdEnableConfMode = { CMD_FRAME_HEADER, 0x0004, ENABLE_CONFIG_MODE, 0x0001, CMD_FRAME_TRAILER };
    for (uint8_t i = 0; i < attempts; i++)
    {
        // drop the reporting frames already received (and a late ACK of a previous attempt)
        while (radarUART->available())
            radarUART->read();
        clearRing(); // drop the partially received frame (if any), its remaining bytes were discarded
        sendRaw(reinterpret_cast<const uint8_t*>(&cmdEnableConfMode), sizeof(REQframeCommandWithValue));
        if (commandAccknowledged(ENABLE_CONFIG_MODE, waitForAck(ENABLE_CONFIG_MODE), true))
        {
            const ACKframeEnableConfig* ack = reinterpret_cast<const ACKframeEnableConfig*>(lastAck);
            if (ack->ifDataLength >= 0x0006) // carries the protocol version
                protocolVer = ack->protocolVer;
            return inConfigMode = true;
        }
        R_LOG_WARN("# Enable config mode not acknowledged\n");
    }
    return inConfigMode = false;
}

bool HLK_LD2410::disableConfigMode()
{
    const static REQframeCommand cmdEndConfMode = { CMD_FRAME_HEADER, 0x0002, DISABLE_CONFIG_MODE, CMD_FRAME_TRAILER };
    sendRaw(reinterpret_cast<const uint8_t*>(&cmdEndConfMode), sizeof(REQframeCommand));
    inConfigMode = !commandAccknowledged(DISABLE_CONFIG_MODE, waitForAck(DISABLE_CONFIG_MODE), true);
    return !inConfigMode;
}

// checks the ACK in the ACK buffer (it is an ACK frame, the parser accepts nothing else there): the reply word of
// this command and the status success; leaves the configuration mode if remainInConfig is false
bool HLK_LD2410::commandAccknowledged(RadarCommand cmd, bool AckFrameReceived, bool remainInConfig)
{
    DEBUG_DUMP_FRAME(lastAck, frameLength(lastAck), "<<[", "]");
    const ACKframeCommand* ack = reinterpret_cast<const ACKframeCommand*>(lastAck);
    const bool validAck = AckFrameReceived && ack->commandReply == (cmd | 0x0100) && ack->ackStatus == 0;
    leaveConfigMode(remainInConfig);
    return validAck;
}

// ends the configuration mode, unless the radar was in it before the command (then the sketch ends it)
void HLK_LD2410::leaveConfigMode(bool wasInConfigMode)
{
    if (wasInConfigMode)
        return;
    delay(1); // sendRaw() keeps the inter-command delay
    disableConfigMode();
}

// the common path of all configuration commands: enters the configuration mode if needed, sends the frame and waits
// for the ACK of this command; the ACK must have the status success and at least minLength bytes of intra-frame data
// (so that the answer is in it); the answer (outSize bytes from outOffset of the ACK frame) is copied to out only on
// success, and before the configuration mode is left (that brings another ACK); leaves the configuration mode if the
// radar was not in it before
bool HLK_LD2410::transact(const void* frame, size_t size, RadarCommand cmd, uint16_t minLength, void* out, size_t outSize, size_t outOffset)
{
    const bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    sendRaw(static_cast<const uint8_t*>(frame), static_cast<int>(size));
    const bool received = waitForAck(cmd);
    const bool ok = commandAccknowledged(cmd, received && ackDataLength() >= minLength, true);
    if (ok && out)
        memcpy(out, lastAck + outOffset, outSize);
    if (cmd == RESTART && ok)
    {
        init(); // the radar restarts in reporting mode right after the ACK - no end of the configuration mode
        return true;
    }
    leaveConfigMode(wasInConfigMode);
    return ok;
}

// a command without a value: FD FC FB FA 02 00 <command word> 04 03 02 01
bool HLK_LD2410::query(RadarCommand cmd, uint16_t minLength, void* out, size_t outSize, size_t outOffset)
{
    const REQframeCommand frame = { CMD_FRAME_HEADER, 0x0002, cmd, CMD_FRAME_TRAILER };
    return transact(&frame, sizeof(frame), cmd, minLength, out, outSize, outOffset);
}

bool HLK_LD2410::sendCommand(RadarCommand cmd)
{
    return query(cmd);
}

bool HLK_LD2410::sendCommand(RadarCommand cmd, uint16_t value)
{
    const REQframeCommandWithValue frame = { CMD_FRAME_HEADER, 0x0004, cmd, value, CMD_FRAME_TRAILER };
    return transact(&frame, sizeof(frame), cmd);
}

// the intra-frame data length of an ACK frame struct (header, length and trailer are 10 bytes)
#define ACK_DATA_LENGTH(AckFrame) static_cast<uint16_t>(sizeof(AckFrame) - 10)

bool HLK_LD2410::reqFirmwareVersion(FirmwareVersion& version)
{
    return query(READ_FIRMWARE_VERSION, ACK_DATA_LENGTH(ACKframeFirmwareVersion),
        &version, sizeof(version), offsetof(ACKframeFirmwareVersion, version));
}

HLK_LD2410::FirmwareVersion HLK_LD2410::reqFirmwareVersion()
{
    FirmwareVersion version = { 0, 0, 0, 0 };
    reqFirmwareVersion(version);
    return version;
}

bool HLK_LD2410::reqParameters(RadarParameters& parameters)
{
    return query(READ_PARAMETER, ACK_DATA_LENGTH(ACKframeParameter),
        &parameters, sizeof(parameters), offsetof(ACKframeParameter, param));
}

HLK_LD2410::RadarParameters HLK_LD2410::reqParameters()
{
    RadarParameters parameters = {};
    reqParameters(parameters);
    return parameters;
}

bool HLK_LD2410::reqMacAddress(MACaddress& mac)
{
    const REQframeCommandWithValue frame = { CMD_FRAME_HEADER, 0x0004, READ_MAC_ADDRESS, 0x0001, CMD_FRAME_TRAILER };
    return transact(&frame, sizeof(frame), READ_MAC_ADDRESS, ACK_DATA_LENGTH(ACKframeMacAddress),
        &mac, sizeof(mac), offsetof(ACKframeMacAddress, macAddress));
}

HLK_LD2410::MACaddress HLK_LD2410::reqMacAddress()
{
    MACaddress mac = { { 0, 0, 0, 0, 0, 0 } };
    reqMacAddress(mac);
    return mac;
}

HLK_LD2410::DistanceResolution HLK_LD2410::reqDistanceResolution()
{
    DistanceResolution resolution = DR_ERROR;
    query(READ_DISTANCE_RESOLUTION, ACK_DATA_LENGTH(ACKframeDistanceResolution),
        &resolution, sizeof(resolution), offsetof(ACKframeDistanceResolution, distanceResolution));
    return resolution;
}

bool HLK_LD2410::reqAuxControl(AuxControl& aux)
{
    return query(READ_AUX_CONTROL, ACK_DATA_LENGTH(ACKframeAuxControl), &aux, sizeof(aux), offsetof(ACKframeAuxControl, value));
}

// UNTESTED on a real module - the command is not in the Hi-Link datasheets
HLK_LD2410::AutoThresholdStatus HLK_LD2410::reqAutoThresholdStatus()
{
    uint16_t state = 0;
    if (!query(QUERY_AUTO_THRESHOLD, ACK_DATA_LENGTH(ACKframeAutoThreshold), &state, sizeof(state), offsetof(ACKframeAutoThreshold, state)))
        return AUTO_THRESHOLD_ERROR;
    return static_cast<AutoThresholdStatus>(state);
}

bool HLK_LD2410::setParameters(RadarCommand cmd, uint32_t distanceGatePar0, uint32_t distanceGatePar1, uint32_t distanceGatePar2)
{
    const REQframeSetParameters frame = {
        CMD_FRAME_HEADER,
        0x0014, // (20)
        cmd,
        0x0000,
        distanceGatePar0,
        0x0001,
        distanceGatePar1,
        0x0002,
        distanceGatePar2,
        CMD_FRAME_TRAILER
    };
    return transact(&frame, sizeof(frame), cmd);
}

bool HLK_LD2410::setAuxControl(LightControl mode, uint8_t threshold, OutDefault outDefault)
{
    const REQframeAuxControl frame = { CMD_FRAME_HEADER, 0x0006, SET_AUX_CONTROL, { mode, threshold, outDefault, 0x00 }, CMD_FRAME_TRAILER };
    return transact(&frame, sizeof(frame), SET_AUX_CONTROL);
}

bool HLK_LD2410::setBluetoothPassword(const char* password)
{
    if (!password || strlen(password) != 6)
        return false;
    for (int i = 0; i < 6; i++)
        if (password[i] < 0x21 || password[i] > 0x7E) // printable ASCII, no space
            return false;
    REQframeBtPassword frame = { CMD_FRAME_HEADER, 0x0008, SET_BT_PASSWORD, { 0 }, CMD_FRAME_TRAILER };
    memcpy(frame.password, password, 6);
    return transact(&frame, sizeof(frame), SET_BT_PASSWORD);
}

// the speeds of the baud rate codes 1 (BAUD_9600) to 8 (BAUD_460800)
static const unsigned long BAUD_SPEEDS[] = { 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800 };

unsigned long HLK_LD2410::baudValue(BaudRate rate)
{
    return rate >= BAUD_9600 && rate <= BAUD_460800 ? BAUD_SPEEDS[rate - BAUD_9600] : 0;
}

HLK_LD2410::BaudRate HLK_LD2410::baudCode(unsigned long speed)
{
    for (unsigned i = 0; i < sizeof(BAUD_SPEEDS) / sizeof(BAUD_SPEEDS[0]); i++)
        if (BAUD_SPEEDS[i] == speed)
            return static_cast<BaudRate>(BAUD_9600 + i);
    return BAUD_UNKNOWN;
}

void HLK_LD2410::dumpBytes(const uint8_t* buff, int len, const char* pre, const char* post, Print& dumpStream)
{
    dumpStream.print(pre);
    static const char hexDigits[] = "0123456789abcdef";
    for (int i = 0; i < len; i++) // no printf, so it compiles on all platforms
    {
        dumpStream.print(hexDigits[buff[i] >> 4]);
        dumpStream.print(hexDigits[buff[i] & 0x0f]);
    }
    dumpStream.println(post);
}

void HLK_LD2410::dumpFrame(Print& out) const
{
    dumpBytes(lastData, hasTargetData() ? frameLength(lastData) : 0, "[", "]", out); // a valid data frame fits in lastData
}

void HLK_LD2410::dumpAckFrame(Print& out) const
{
    const bool any = memcmp(lastAck, ACK_HEAD, sizeof(ACK_HEAD)) == 0; // the empty buffer has no header
    dumpBytes(lastAck, any ? frameLength(lastAck) : 0, "[", "]", out);
}
