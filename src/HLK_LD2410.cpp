#include "HLK_LD2410.h" // <Arduino.h> also provides memcmp / memmove / memcpy (<string.h>)

// definitions of the frame markers declared in the header (needed until C++17, memcmp takes their address)
constexpr uint8_t HLK_LD2410::DAT_HEAD[4];
constexpr uint8_t HLK_LD2410::DAT_FOOT[4];
constexpr uint8_t HLK_LD2410::ACK_HEAD[4];
constexpr uint8_t HLK_LD2410::ACK_FOOT[4];

HLK_LD2410::HLK_LD2410() : radarUART(nullptr), frameTimeOut(50), interCommandDelay(0), lastCommandIssuedAt(0),
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ESP32) || defined(ESP8266)
    logOut(&HLK_LD2410_DEBUG_STREAM), logLevel(LOG_WARN) // as before: warnings on Serial
#else
    logOut(nullptr), logLevel(LOG_OFF) // off until setLogger(): on boards with one UART Serial may be wired to the radar
#endif
{
    protocolVer = 0;
    init();
}

void HLK_LD2410::init()
{
    inConfigMode = inFrame = frameReady = false;
    receivedFrameLen = currentFrameIndex = 0;
    pendingPos = pendingLen = 0;
    bufferLastFrame = receiveBuffer[1];
    bufferCurrentFrame = receiveBuffer[0];
}

bool HLK_LD2410::begin(Stream& rStream)
{
    radarUART = &rStream;
    return true;
}

//swap reading buffers: the just completed frame becomes the last frame,
//the buffer of the previous last frame is reused for the next frame
void HLK_LD2410::swapBuffers()
{
    uint8_t* tmp = bufferLastFrame;
    bufferLastFrame = bufferCurrentFrame;
    receivedFrameLen = currentFrameIndex;
    lastFrameStartTS = currentFrameStartTS;
    bufferCurrentFrame = tmp;
    currentFrameIndex = 0;
}

// reads all available bytes (first the ones left over from a rejected frame, then the UART) and
// feeds them to the frame parser; when a valid frame is completed the buffers are swapped,
// so the completed frame is in bufferLastFrame and frameReady is set
// returns the number of bytes taken from the UART
int HLK_LD2410::read()
{
    int rc = 0;
    for (;;)
    {
        uint8_t c;
        if (pendingPos < pendingLen)
            c = pending[pendingPos++]; // first re-scan what a rejected frame left over
        else if (radarUART->available())
        {
            c = radarUART->read();
            rc++;
        }
        else
            break;
        parseByte(c);
    }
    return rc;
}

// checks the first 7 bytes of a frame (header, length, type): known header, a data frame type
// with its fixed length, or an ACK frame that fits in the receive buffer
// (bytes are accessed one by one - safe for any alignment)
bool HLK_LD2410::frameStartIsValid(const uint8_t* f)
{
    const uint16_t len = f[4] | (f[5] << 8);
    if (memcmp(f, DAT_HEAD, 4) == 0)
        return (f[6] == BASIC_DATA && len == 0x0D) || (f[6] == ENGINEERING_DATA && len == 0x23);
    if (memcmp(f, ACK_HEAD, 4) == 0)
        return len + 10 <= RECEIVE_BUFFER_SIZE;
    return false;
}

// checks a completely received frame: the start (see frameStartIsValid), the footer and,
// for data frames, the inner markers 0xAA (head), 0x55 (tail) and 0x00 (check)
bool HLK_LD2410::frameIsValid(const uint8_t* f)
{
    if (!frameStartIsValid(f))
        return false;
    const uint16_t len = f[4] | (f[5] << 8);
    if (f[0] == DAT_HEAD[0])
        return f[7] == 0xAA && f[len + 4] == 0x55 && f[len + 5] == 0x00 && memcmp(f + len + 6, DAT_FOOT, 4) == 0;
    return memcmp(f + len + 6, ACK_FOOT, 4) == 0;
}

// the frame parser (a state machine driven by the position of the byte in the frame):
//   SEARCH  (index 0)        skip bytes until a frame head byte (0xF4 data / 0xFD ACK)
//   HEADER  (index 1..3)     every byte must match the 4-byte header chosen by the first byte
//   LENGTH  (index 6)        header, length and type known - frameStartIsValid()
//   BODY    (index len+9)    frame complete - frameIsValid() - then the buffers are swapped
// any mismatch rejects the frame (see rejectFrame) - the bytes are scanned again for a header
// returns true when a valid frame has been completed
bool HLK_LD2410::parseByte(uint8_t c)
{
    const int i = currentFrameIndex; // position of c in the frame
    if (i == 0) // SEARCH
    {
        if (c != DAT_HEAD[0] && c != ACK_HEAD[0])
            return false; // not a frame start - skip
        inFrame = true;
        currentFrameStartTS = millis();
    }
    bufferCurrentFrame[currentFrameIndex++] = c;

    if (i < 4) // HEADER
    {
        const uint8_t* head = (bufferCurrentFrame[0] == DAT_HEAD[0]) ? DAT_HEAD : ACK_HEAD;
        if (c != head[i])
            rejectFrame();
        return false;
    }
    if (i == 6) // LENGTH (also guarantees that the whole frame fits in the buffer)
    {
        if (!frameStartIsValid(bufferCurrentFrame))
            rejectFrame();
        return false;
    }
    if (i > 6 && currentFrameIndex == frameLength(bufferCurrentFrame)) // BODY complete
    {
        if (!frameIsValid(bufferCurrentFrame))
        {
            R_LOG_WARN("Invalid frame dropped\n");
            rejectFrame();
            return false;
        }
        frameReady = true; // a new complete frame is available in bufferLastFrame
        swapBuffers(); // only a verified frame replaces the last good one (resets currentFrameIndex)
        inFrame = false;
        return true;
    }
    return false;
}

// The bytes after the first one of a rejected frame may hold the start of the next frame
// (e.g. a byte was lost or a frame was truncated): put them in front of the pending bytes to be scanned again.
// The frame buffer and the unprocessed pending bytes together never hold more than RECEIVE_BUFFER_SIZE bytes,
// so pending cannot overflow; every rejection drops at least one byte, so the re-scanning always ends.
void HLK_LD2410::rejectFrame()
{
    R_LOG_WARN("Sync!\n");
    const uint8_t* from = bufferCurrentFrame + 1; // drop only the first byte
    int n = currentFrameIndex - 1;
    while (n > 0 && *from != DAT_HEAD[0] && *from != ACK_HEAD[0]) // SEARCH would skip these anyway
    {
        from++;
        n--;
    }
    const int rest = pendingLen - pendingPos; // the not yet processed pending bytes stay after them
    memmove(pending + n, pending + pendingPos, rest);
    memcpy(pending, from, n);
    pendingPos = 0;
    pendingLen = static_cast<uint8_t>(n + rest);
    currentFrameIndex = 0;
    inFrame = false;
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

// check the type of the frame
// frame=true -> last completed frame, frame=false -> current frame
HLK_LD2410::FrameType HLK_LD2410::frameType(bool frame) const
{
    if (frame || currentFrameIndex > 6) // the basic type can be determined by the first byte only
    {
        const FrameStart* fheadid = reinterpret_cast<const FrameStart*>(frame ? bufferLastFrame : bufferCurrentFrame);
        switch (fheadid->header.frameWord)
        {
        case DAT_FRAME_HEADER:
            return static_cast<FrameType>(fheadid->modeType);
            break;
        case ACK_FRAME_HEADER:
            return ACK_FRAME;
        default:
            return UNKNOWN_FRAME;
        }
    }
    return UNIDENTIFIED_FRAME; // not yet identified
}

// processes bytes (first the ones left over from a rejected frame, then the UART) until one valid frame
// has been completed (it is then in bufferLastFrame) - unlike read() it stops there, so no frame is overwritten
bool HLK_LD2410::pollFrame()
{
    for (;;)
    {
        uint8_t c;
        if (pendingPos < pendingLen)
            c = pending[pendingPos++];
        else if (radarUART->available())
            c = radarUART->read();
        else
            return false;
        if (parseByte(c))
            return true;
    }
}

bool HLK_LD2410::readAckFrame(RadarCommand cmd)
{
    return waitForAck(cmd | 0x0100);
}

// waits for the ACK frame with the given command reply word (0 = any ACK frame) - one deadline (frameTimeOut)
// for the whole wait; data frames and ACK frames of other commands are skipped
bool HLK_LD2410::waitForAck(uint16_t reply)
{
    const unsigned long start = millis();
    while (millis() - start < frameTimeOut)
    {
        if (!pollFrame())
        {
            delay(1); // nothing to process - let the UART fill (also yields on ESP)
            continue;
        }
        if (frameType(LAST_FRAME) != ACK_FRAME)
            continue; // a data frame (sent before the radar entered config mode)
        if (reply == 0 || ackCommand(bufferLastFrame) == reply)
        {
            DEBUG_DUMP_FRAME(bufferLastFrame, receivedFrameLen, "==[", "]");
            return true;
        }
        R_LOG_WARN("# ACK of another command skipped\n");
    }
    DEBUG_DUMP_FRAME(bufferCurrentFrame, currentFrameIndex, "##[", "]");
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
        inFrame = false; // drop the partially received frame (if any), its remaining bytes were discarded
        currentFrameIndex = 0;
        pendingPos = pendingLen = 0;
        write(reinterpret_cast<const uint8_t*>(&cmdEnableConfMode), sizeof(REQframeCommandWithValue));
        if (commandAccknowledged(ENABLE_CONFIG_MODE, readAckFrame(ENABLE_CONFIG_MODE), true))
        {
            const ACKframeEnableConfig* ack = reinterpret_cast<const ACKframeEnableConfig*>(bufferLastFrame);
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
    const ACKframeFirmwareVersion* ack = reinterpret_cast<const ACKframeFirmwareVersion*>(bufferLastFrame);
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
    const ACKframeParameter* ack = reinterpret_cast<const ACKframeParameter*>(bufferLastFrame);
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
    const ACKframeMacAddress* ack = reinterpret_cast<const ACKframeMacAddress*>(bufferLastFrame);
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
    const ACKframeDistanceResolution* ack = reinterpret_cast<const ACKframeDistanceResolution*>(bufferLastFrame);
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
    const ACKframeAuxControl* ack = reinterpret_cast<const ACKframeAuxControl*>(bufferLastFrame);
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
    const ACKframeAutoThreshold* ack = reinterpret_cast<const ACKframeAutoThreshold*>(bufferLastFrame);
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
    const ACKframeCommand* ack = reinterpret_cast<const ACKframeCommand*>(bufferLastFrame);
    DEBUG_DUMP_FRAME(bufferLastFrame, ack->ifDataLength + 10, "<<[", "]");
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
