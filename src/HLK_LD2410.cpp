#include "HLK_LD2410.h" // <Arduino.h> also provides memcmp / memmove / memcpy (<string.h>)

// definitions of the frame markers declared in the header (needed until C++17, memcmp takes their address)
constexpr uint8_t HLK_LD2410::DAT_HEAD[4];
constexpr uint8_t HLK_LD2410::DAT_FOOT[4];
constexpr uint8_t HLK_LD2410::ACK_HEAD[4];
constexpr uint8_t HLK_LD2410::ACK_FOOT[4];

HLK_LD2410::HLK_LD2410() : radarUART(nullptr), dataFrameTS(0), ackFrameTS(0), lastFillTS(0),
    frameTimeOut(50), interCommandDelay(0), lastCommandIssuedAt(0),
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ESP32) || defined(ESP8266)
    logOut(&HLK_LD2410_DEBUG_STREAM), logLevel(LOG_WARN) // as before: warnings on Serial
#else
    logOut(nullptr), logLevel(LOG_OFF) // off until setLogger(): on boards with one UART Serial may be wired to the radar
#endif
{
    protocolVer = 0;
    init();
}

// empties the circular buffer and forgets the last frames - the times are kept, so a sketch comparing
// frameStartMillis() does not take the change for a new frame (the type of the empty data buffer is UNKNOWN_FRAME)
void HLK_LD2410::init()
{
    inConfigMode = false;
    ringHead = ringTail = 0;
    memset(lastData, 0, sizeof(lastData));
    memset(lastAck, 0, sizeof(lastAck));
}

bool HLK_LD2410::begin(Stream& rStream)
{
    radarUART = &rStream;
    ringHead = ringTail = 0; // bytes of another stream are not continued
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
    if (got)
        lastFillTS = millis();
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
            dataFrameTS = millis();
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

void HLK_LD2410::write(const uint8_t* data, int size) //send raw data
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

// type of the last data frame (LAST_FRAME) or of the frame being received (CURRENT_FRAME)
HLK_LD2410::FrameType HLK_LD2410::frameType(bool frame) const
{
    if (frame)
    {
        const FrameStart* f = reinterpret_cast<const FrameStart*>(lastData);
        return f->header.frameWord == DAT_FRAME_HEADER ? static_cast<FrameType>(f->modeType) : UNKNOWN_FRAME;
    }
    if (ringCount() > 6) // after read() the tail is at the start of a possible frame
    {
        if (ringAt(0) == DAT_HEAD[0] && ringAt(1) == DAT_HEAD[1] && ringAt(2) == DAT_HEAD[2] && ringAt(3) == DAT_HEAD[3])
            return static_cast<FrameType>(ringAt(6));
        if (ringAt(0) == ACK_HEAD[0] && ringAt(1) == ACK_HEAD[1] && ringAt(2) == ACK_HEAD[2] && ringAt(3) == ACK_HEAD[3])
            return ACK_FRAME;
        return UNKNOWN_FRAME;
    }
    return UNIDENTIFIED_FRAME; // not yet identified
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

bool HLK_LD2410::readAckFrame(RadarCommand cmd)
{
    return waitForAck(cmd | 0x0100);
}

// waits for the ACK frame with the given command reply word (0 = any ACK frame) - one deadline (frameTimeOut)
// for the whole wait; data frames update the target data, ACK frames of other commands are skipped
bool HLK_LD2410::waitForAck(uint16_t reply)
{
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
        if (reply == 0 || ackCommand(lastAck) == reply)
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

bool HLK_LD2410::enableConfigMode(uint8_t attempts)
{
    const static REQframeCommandWithValue cmdEnableConfMode = { CMD_FRAME_HEADER, 0x0004, ENABLE_CONFIG_MODE, 0x0001, CMD_FRAME_TRAILER };
    for (uint8_t i = 0; i < attempts; i++)
    {
        // drop the reporting frames already received (and a late ACK of a previous attempt)
        while (radarUART->available())
            radarUART->read();
        ringHead = ringTail = 0; // drop the partially received frame (if any), its remaining bytes were discarded
        write(reinterpret_cast<const uint8_t*>(&cmdEnableConfMode), sizeof(REQframeCommandWithValue));
        if (commandAccknowledged(ENABLE_CONFIG_MODE, readAckFrame(ENABLE_CONFIG_MODE), true))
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
    write(reinterpret_cast<const uint8_t *>(&cmdEndConfMode), sizeof(REQframeCommand));
    inConfigMode = !commandAccknowledged(DISABLE_CONFIG_MODE, readAckFrame(DISABLE_CONFIG_MODE), true);
    return !inConfigMode;
}

HLK_LD2410::FirmwareVersion HLK_LD2410::reqFirmwareVersion()
{
    bool wasInConfigMode = inConfigMode;
    FirmwareVersion ver; // = { 0, 0, 0, 0 };
    if (!inConfigMode && !enableConfigMode())
        return ((struct FirmwareVersion) { 0, 0, 0, 0 }); // the radar did not answer - do not send the command
    const static REQframeCommand cmd = { CMD_FRAME_HEADER, 0x0002, READ_FIRMWARE_VERSION, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeCommand));
    bool ackValid = readAckFrame(READ_FIRMWARE_VERSION);
    const ACKframeFirmwareVersion* ack = reinterpret_cast<const ACKframeFirmwareVersion*>(lastAck);
    ver = ack->version;
    return commandAccknowledged(READ_FIRMWARE_VERSION, ackValid, wasInConfigMode) ? ver : ((struct FirmwareVersion) { 0, 0, 0, 0 });
}

HLK_LD2410::RadarParameters HLK_LD2410::reqParameters()
{
    bool wasInConfigMode = inConfigMode;
    RadarParameters par;
    if (!inConfigMode && !enableConfigMode())
        return ((struct RadarParameters) { 0, 0, 0 }); // the radar did not answer - do not send the command
    const static REQframeCommand cmd = { CMD_FRAME_HEADER, 0x0002, READ_PARAMETER, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeCommand));
    bool ackValid=readAckFrame(READ_PARAMETER);
    const ACKframeParameter* ack = reinterpret_cast<const ACKframeParameter*>(lastAck);
    par = ack->param;
    return commandAccknowledged(READ_PARAMETER, ackValid, wasInConfigMode) ? par : ((struct RadarParameters) { 0, 0, 0 });
}

HLK_LD2410::MACaddress HLK_LD2410::reqMacAddress()
{
    bool wasInConfigMode = inConfigMode;
    MACaddress mac = { 0, 0, 0, 0, 0, 0 };
    if (!inConfigMode && !enableConfigMode())
        return mac; // the radar did not answer - do not send the command
    const static REQframeCommandWithValue cmdReadMacAaddress = { CMD_FRAME_HEADER, 0x0004, READ_MAC_ADDRESS, 0x0001, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmdReadMacAaddress), sizeof(REQframeCommandWithValue));
    bool ackValid = readAckFrame(READ_MAC_ADDRESS);
    const ACKframeMacAddress* ack = reinterpret_cast<const ACKframeMacAddress*>(lastAck);
    mac = ack->macAddress;
    return commandAccknowledged(READ_MAC_ADDRESS, ackValid, wasInConfigMode) ? mac : ((struct MACaddress) { 0, 0, 0, 0, 0, 0 });
}

bool HLK_LD2410::setParameters(RadarCommand cmd, uint32_t distanceGatePar0, uint32_t distanceGatePar1, uint32_t distanceGatePar2)
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    REQframeSetParameters cmdFrame = {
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

    write(reinterpret_cast<const uint8_t*>(&cmdFrame), sizeof(REQframeSetParameters));
    return commandAccknowledged(cmd, readAckFrame(cmd),wasInConfigMode);
}

HLK_LD2410::DistanceResolution HLK_LD2410::reqDistanceResolution()
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return DR_ERROR; // the radar did not answer - do not send the command
    const static REQframeCommand cmd = { CMD_FRAME_HEADER, 0x0002, READ_DISTANCE_RESOLUTION, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeCommand));
    bool ackValid = readAckFrame(READ_DISTANCE_RESOLUTION);
    const ACKframeDistanceResolution* ack = reinterpret_cast<const ACKframeDistanceResolution*>(lastAck);
    DistanceResolution deRet = ack->distanceResolution;
    return commandAccknowledged(READ_DISTANCE_RESOLUTION, ackValid , wasInConfigMode) ? deRet : DR_ERROR;
}

bool HLK_LD2410::setAuxControl(LightControl mode, uint8_t threshold, OutDefault outDefault)
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    const REQframeAuxControl cmd = { CMD_FRAME_HEADER, 0x0006, SET_AUX_CONTROL, { mode, threshold, outDefault, 0x00 }, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeAuxControl));
    return commandAccknowledged(SET_AUX_CONTROL, readAckFrame(SET_AUX_CONTROL), wasInConfigMode);
}

bool HLK_LD2410::reqAuxControl(AuxControl& aux)
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    const static REQframeCommand cmd = { CMD_FRAME_HEADER, 0x0002, READ_AUX_CONTROL, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeCommand));
    const bool ackValid = readAckFrame(READ_AUX_CONTROL);
    const ACKframeAuxControl* ack = reinterpret_cast<const ACKframeAuxControl*>(lastAck);
    const bool lengthOk = ackValid && ack->ifDataLength == 0x0008; // only an ACK carrying the 4-byte configuration
    AuxControl received = ack->value; // copy now - commandAccknowledged() may end config mode and receive another ACK
    if (!commandAccknowledged(READ_AUX_CONTROL, ackValid, wasInConfigMode) || !lengthOk)
        return false;
    aux = received;
    return true;
}

bool HLK_LD2410::setBluetoothPassword(const char* password)
{
    if (!password || strlen(password) != 6)
        return false;
    for (int i = 0; i < 6; i++)
        if (password[i] < 0x21 || password[i] > 0x7E) // printable ASCII, no space
            return false;
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    REQframeBtPassword cmd = { CMD_FRAME_HEADER, 0x0008, SET_BT_PASSWORD, { 0 }, CMD_FRAME_TRAILER };
    memcpy(cmd.password, password, 6);
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeBtPassword));
    return commandAccknowledged(SET_BT_PASSWORD, readAckFrame(SET_BT_PASSWORD), wasInConfigMode);
}

// UNTESTED on a real module - the command is not in the Hi-Link datasheets
HLK_LD2410::AutoThresholdStatus HLK_LD2410::reqAutoThresholdStatus()
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return AUTO_THRESHOLD_ERROR; // the radar did not answer - do not send the command
    const static REQframeCommand cmd = { CMD_FRAME_HEADER, 0x0002, QUERY_AUTO_THRESHOLD, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmd), sizeof(REQframeCommand));
    const bool ackValid = readAckFrame(QUERY_AUTO_THRESHOLD);
    const ACKframeAutoThreshold* ack = reinterpret_cast<const ACKframeAutoThreshold*>(lastAck);
    const bool lengthOk = ackValid && ack->ifDataLength == 0x0006; // only an ACK carrying the 2-byte state
    const uint16_t state = ack->state; // copy now - commandAccknowledged() may end config mode and receive another ACK
    if (!commandAccknowledged(QUERY_AUTO_THRESHOLD, ackValid, wasInConfigMode) || !lengthOk)
        return AUTO_THRESHOLD_ERROR;
    return static_cast<AutoThresholdStatus>(state);
}

bool HLK_LD2410::sendCommand(RadarCommand cmd)
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    REQframeCommand cmdFrame = { CMD_FRAME_HEADER, 0x0002, cmd, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmdFrame), sizeof(REQframeCommand));
    bool ackValid = readAckFrame(cmd);
    // do not try to return from config mode after restart 
    // the radar will restart in reporting mode immediately after sending ACK 
    if (cmd == RESTART && ackValid)
    {
        init();
        return true;
    }
        //wasInConfigMode = inConfigMode = false; // ?? restoring all other class variables to initial values 
    return commandAccknowledged(cmd, ackValid, wasInConfigMode);
}

bool HLK_LD2410::sendCommand(RadarCommand cmd, uint16_t value)
{
    bool wasInConfigMode = inConfigMode;
    if (!inConfigMode && !enableConfigMode())
        return false; // the radar did not answer - do not send the command
    REQframeCommandWithValue cmdFrame = { CMD_FRAME_HEADER, 0x0004, cmd, value, CMD_FRAME_TRAILER };
    write(reinterpret_cast<const uint8_t*>(&cmdFrame), sizeof(REQframeCommandWithValue));
    return commandAccknowledged(cmd, readAckFrame(cmd), wasInConfigMode);
}

bool HLK_LD2410::commandAccknowledged(RadarCommand cmd, bool AckFrameReceived, bool remainInConfig)
{
    const ACKframeCommand* ack = reinterpret_cast<const ACKframeCommand*>(lastAck);
    DEBUG_DUMP_FRAME(lastAck, ack->ifDataLength + 10, "<<[", "]");
    bool validAck = (AckFrameReceived
        && ack->header.frameWord == ACK_FRAME_HEADER)
        && (ack->commandReply == (cmd | 0x0100))
        && (ack->ackStatus == 0);
    if (!remainInConfig)
    {
        delay(1+interCommandDelay);
        disableConfigMode();
    }
    return validAck;
}

void HLK_LD2410::_dumpFrame(const uint8_t* buff, int len, const char* pre, const char* post, Print& dumpStream)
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
