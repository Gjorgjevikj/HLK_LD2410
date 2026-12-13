// Host unit tests for the HLK_LD2410 library.
// Build and run:  make        (or see the Makefile for the plain g++ command)
//
// Frames marked "datasheet" are copied from the HLK-LD2410B serial protocol V1.06.
#include "testing.h"
#include <HLK_LD2410.h>
#include <new>

typedef HLK_LD2410 R;

// constructs T in zeroed memory, so members the constructor does not initialise are 0
template <class T> class Fresh
{
    alignas(T) unsigned char mem[sizeof(T)];
public:
    T* p;
    Fresh() { memset(mem, 0, sizeof(mem)); p = new (mem) T(); }
    ~Fresh() { p->~T(); }
    T* operator->() { return p; }
};

// ---------------------------------------------------------------- frames

// datasheet: basic (normal mode) report
const Bytes BASIC_DS = { 0xF4, 0xF3, 0xF2, 0xF1, 0x0D, 0x00, 0x02, 0xAA, 0x02, 0x51, 0x00, 0x00, 0x00, 0x00,
    0x3B, 0x00, 0x00, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5 };

// datasheet: engineering mode report (light value 0x60, OUT pin 1 at the end)
const Bytes ENGINEERING_DS = { 0xF4, 0xF3, 0xF2, 0xF1, 0x23, 0x00, 0x01, 0xAA, 0x03, 0x1E, 0x00, 0x3C, 0x00, 0x00,
    0x39, 0x00, 0x00, 0x08, 0x08, 0x3C, 0x22, 0x05, 0x03, 0x03, 0x04, 0x03, 0x06, 0x05, 0x00, 0x00, 0x39, 0x10,
    0x13, 0x06, 0x06, 0x08, 0x04, 0x60, 0x01, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5 };

// basic report with chosen values
Bytes basicFrame(uint8_t state, uint16_t movDist, uint8_t movEnergy, uint16_t statDist, uint8_t statEnergy, uint16_t detDist)
{
    Bytes f = { 0xF4, 0xF3, 0xF2, 0xF1, 0x0D, 0x00, 0x02, 0xAA, state };
    appendLE(f, movDist, 2);
    f.push_back(movEnergy);
    appendLE(f, statDist, 2);
    f.push_back(statEnergy);
    appendLE(f, detDist, 2);
    f.insert(f.end(), { 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5 });
    return f;
}

// ---------------------------------------------------------------- simulated LD2410

struct Ld2410Sim
{
    // RadarParameters (23 bytes): maxGate, maxMovingGate, maxStaticGate, motion sens[9], rest sens[9], duration (LE)
    uint8_t params[23] = { 8, 8, 8, 50, 50, 40, 30, 20, 15, 15, 15, 15, 0, 0, 40, 40, 30, 30, 20, 20, 20, 5, 0 };
    uint16_t resolution = 0;
    Bytes aux = { 0x00, 0x80, 0x00, 0x00 }; // light-assisted OUT control (factory default)
    bool knowsAux = true; // false: older firmware - answers 0xAD / 0xAE with status 1
    std::string btPassword = "HiLink"; // set with 0xA9
    bool knowsAutoThreshold = true; // false: firmware < 2.44 - answers 0x0B / 0x1B with status 1
    uint16_t autoState = 0; // 0 not run, 1 running, 2 done
    uint16_t autoSeconds = 0; // duration of the last 0x0B command
    int autoQueriesLeft = 0; // the calibration is done after this many 0x1B queries
    bool autoShortAck = false; // answer 0x1B without the state word
    uint16_t shortAckOf = 0xffff; // answer this command with status success but without its data
    Bytes beforeNextAck; // queued before the next ACK (data frames, noise)
    bool mute = false;
    uint16_t failCommand = 0xffff; // answer this command with status 1
    uint16_t corruptFooterOf = 0xffff; // answer this command only with an ACK whose footer is corrupted
    Bytes afterNextAck; // sent right after the next ACK (e.g. a data frame when leaving config mode)
    unsigned long ackDelayMs = 0; // the ACKs arrive this much later
    int ignoreEnable = 0; // number of enable-config-mode commands to miss
    bool streaming = false; // sends a basic data frame every 50 ms while not in config mode
    bool configMode = false;
    unsigned long lastStreamMs = 0;
    struct Timed { unsigned long at; Bytes bytes; };
    std::vector<Timed> later; // bytes delivered when the simulated clock reaches .at

    void attach(FakeSerial& port)
    {
        port.device = [this](FakeSerial& p, const Bytes& f) { handle(p, f); };
        port.idle = [this](FakeSerial& p) { tick(p); };
    }

    void tick(FakeSerial& port) // the passing of time: delayed bytes and the data stream
    {
        const unsigned long now = millis();
        for (size_t i = 0; i < later.size();)
            if (now >= later[i].at)
            {
                port.feed(later[i].bytes);
                later.erase(later.begin() + i);
            }
            else
                i++;
        if (streaming && !configMode && now - lastStreamMs >= 50)
        {
            lastStreamMs = now;
            port.feed(BASIC_DS);
        }
    }

    void handle(FakeSerial& port, const Bytes& f)
    {
        if (mute)
            return;
        uint16_t cmd = FakeSerial::commandOf(f);
        if (cmd == 0x00FF && ignoreEnable > 0)
        {
            ignoreEnable--;
            return;
        }
        if (cmd == 0x00FF) configMode = true;
        if (cmd == 0x00FE) configMode = false;
        Bytes extra;
        switch (cmd)
        {
        case 0x00FF: appendLE(extra, 0x0001, 2); appendLE(extra, 0x0040, 2); break; // protocol ver, buffer size
        case 0x00A0: extra = { 0x00, 0x01, 0x02, 0x01, 0x16, 0x24, 0x06, 0x22 }; break; // datasheet: V1.02.22062416
        case 0x0061: extra.push_back(0xAA); extra.insert(extra.end(), params, params + 23); break;
        case 0x0060:
            for (int i = 0; i < 3; i++)
            {
                uint16_t word = static_cast<uint16_t>(readLE(f, 8 + 6 * i, 2));
                uint32_t val = readLE(f, 10 + 6 * i, 4);
                if (word == 0) params[1] = static_cast<uint8_t>(val);
                if (word == 1) params[2] = static_cast<uint8_t>(val);
                if (word == 2) { params[21] = static_cast<uint8_t>(val); params[22] = static_cast<uint8_t>(val >> 8); }
            }
            break;
        case 0x0064:
        {
            uint32_t gate = readLE(f, 10, 4);
            uint8_t mot = static_cast<uint8_t>(readLE(f, 16, 4)), rest = static_cast<uint8_t>(readLE(f, 22, 4));
            for (uint32_t g = 0; g <= 8; g++)
                if (gate == 0xFFFF || gate == g) { params[3 + g] = mot; params[12 + g] = rest; }
            break;
        }
        case 0x00A5: extra = { 0x8F, 0x27, 0x2E, 0xB8, 0x0F, 0x65 }; break; // datasheet MAC
        case 0x00AA: resolution = static_cast<uint16_t>(readLE(f, 8, 2)); break;
        case 0x00AB: appendLE(extra, resolution, 2); break;
        case 0x00AD: if (knowsAux) aux.assign(f.begin() + 8, f.begin() + 12); break;
        case 0x00AE: if (knowsAux) extra = aux; break;
        case 0x00A9: btPassword.assign(f.begin() + 8, f.begin() + 14); break;
        case 0x000B:
            if (knowsAutoThreshold) { autoSeconds = static_cast<uint16_t>(readLE(f, 8, 2)); autoState = 1; autoQueriesLeft = 3; }
            break;
        case 0x001B:
            if (knowsAutoThreshold && autoState == 1 && --autoQueriesLeft <= 0)
                autoState = 2;
            if (knowsAutoThreshold && !autoShortAck)
                appendLE(extra, autoState, 2);
            break;
        default: break;
        }
        if (cmd == shortAckOf)
            extra.clear();
        port.feed(beforeNextAck);
        beforeNextAck.clear();
        const bool unsupported = (!knowsAux && (cmd == 0x00AD || cmd == 0x00AE))
            || (!knowsAutoThreshold && (cmd == 0x000B || cmd == 0x001B));
        Bytes ack = ackFrame(cmd, extra, (cmd == failCommand || unsupported) ? 1 : 0);
        if (cmd == corruptFooterOf)
            ack.back() = 0x00; // 04 03 02 00
        ack.insert(ack.end(), afterNextAck.begin(), afterNextAck.end());
        afterNextAck.clear();
        if (ackDelayMs)
            later.push_back({ millis() + ackDelayMs, ack });
        else
            port.feed(ack);
    }
};

struct Rig
{
    FakeSerial port;
    Ld2410Sim sim;
    Fresh<R> radar;
    explicit Rig(bool withSim = true)
    {
        if (withSim)
            sim.attach(port);
        radar->begin(port);
    }
    // a frame arriving 100 ms after the previous one, read in one read() call
    void deliver(const Bytes& b)
    {
        fake::advanceMicros(100000);
        port.feed(b);
        radar->read();
    }
    // the bytes the library sent for one command issued while already in config mode
    Bytes commandBytes(std::function<void(R&)> issue)
    {
        radar->enableConfigMode();
        port.sent.clear();
        issue(*radar.p);
        return port.sent.empty() ? Bytes() : port.sent[0];
    }
};

// ================================================================ parser

TEST(parses_basic_frame_from_datasheet)
{
    Rig r;
    r.deliver(BASIC_DS);
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->target(), 2);
    CHECK(!r.radar->movingTarget());
    CHECK(r.radar->stationaryTarget());
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);
    CHECK_EQ(r.radar->movingTargetEnergy(), 0);
    CHECK_EQ(r.radar->stationaryTargetDistance(), 0);
    CHECK_EQ(r.radar->stationaryTargetEnergy(), 0x3B);
    CHECK_EQ(r.radar->detectionDistance(), 0);
    CHECK_EQ(r.radar->dataMillis(), 100);
}

TEST(parses_engineering_frame_from_datasheet)
{
    Rig r;
    r.deliver(ENGINEERING_DS);
    CHECK_EQ(r.radar->frameType(), R::ENGINEERING_DATA);
    CHECK_EQ(r.radar->target(), 3);
    CHECK_EQ(r.radar->movingTargetDistance(), 30);
    CHECK_EQ(r.radar->movingTargetEnergy(), 60);
    CHECK_EQ(r.radar->stationaryTargetEnergy(), 57);
    CHECK_EQ(r.radar->maxMovingDistanceGates(), 8);
    CHECK_EQ(r.radar->maxStaticDistanceGates(), 8);
    const uint8_t mov[9] = { 0x3C, 0x22, 0x05, 0x03, 0x03, 0x04, 0x03, 0x06, 0x05 };
    const uint8_t stat[9] = { 0x00, 0x00, 0x39, 0x10, 0x13, 0x06, 0x06, 0x08, 0x04 };
    for (int g = 0; g <= 8; g++)
    {
        CHECK_EQ(r.radar->movementEnergyAtDistance(g), mov[g]);
        CHECK_EQ(r.radar->restingEnergyAtDistance(g), stat[g]);
    }
}

TEST(frame_split_one_byte_per_read)
{
    Rig r;
    fake::advanceMicros(100000);
    for (size_t i = 0; i < ENGINEERING_DS.size(); i++)
    {
        r.port.feed(Bytes(1, ENGINEERING_DS[i]));
        r.radar->read();
        if (i + 1 < ENGINEERING_DS.size())
            CHECK(r.radar->frameType() != R::ENGINEERING_DATA); // not complete yet
    }
    CHECK_EQ(r.radar->frameType(), R::ENGINEERING_DATA);
    CHECK_EQ(r.radar->movingTargetDistance(), 30);
    CHECK_EQ(r.radar->restingEnergyAtDistance(2), 0x39);
}

TEST(back_to_back_frames_in_one_read) // catches H-1
{
    Rig r;
    fake::advanceMicros(100000);
    r.port.feed(concat({ basicFrame(1, 111, 11, 0, 0, 111), basicFrame(2, 0, 0, 222, 22, 222) }));
    r.radar->read();
    CHECK_EQ(r.radar->target(), 2);
    CHECK_EQ(r.radar->stationaryTargetDistance(), 222);
    CHECK_EQ(r.radar->detectionDistance(), 222);
}

TEST(last_frame_intact_while_next_frame_arrives) // catches H-1
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes next = basicFrame(2, 0, 0, 222, 22, 222);
    r.port.feed(Bytes(next.begin(), next.begin() + 14)); // more than half of the next frame
    r.radar->read();
    CHECK_EQ(r.radar->target(), 1);
    CHECK_EQ(r.radar->movingTargetDistance(), 111);
    CHECK_EQ(r.radar->detectionDistance(), 111);
}

TEST(garbage_without_head_bytes_before_frame)
{
    Rig r;
    r.deliver(concat({ Bytes{ 0x00, 0x11, 0x55, 0xAA, 0x7F, 0x01 }, BASIC_DS }));
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);
}

TEST(head_bytes_inside_payload)
{
    Rig r;
    // F4 F3 F2 F1 inside the data must not start a new frame (the parser is length driven)
    r.deliver(concat({ basicFrame(1, 0xF3F4, 0xF2, 0xF1F4, 0xFD, 0xFCFD), basicFrame(2, 1, 2, 3, 4, 5) }));
    CHECK_EQ(r.radar->target(), 2);
    CHECK_EQ(r.radar->detectionDistance(), 5);
}

TEST(stray_head_byte_before_frame) // H-2 regression
{
    Rig r;
    r.deliver(concat({ Bytes{ 0x11, 0xF4, 0x22, 0x33 }, BASIC_DS }));
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);
}

TEST(bogus_length_is_rejected) // H-2 (length bound) - fixed with H-3: data frames have a fixed length
{
    Rig r;
    r.deliver(concat({ Bytes{ 0xF4, 0xF3, 0xF2, 0xF1, 0xFF, 0xFF, 0x02, 0xAA }, BASIC_DS }));
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);
}

TEST(truncated_frame_then_valid_frame) // H-2 regression
{
    Rig r;
    Bytes broken = basicFrame(1, 111, 11, 0, 0, 111);
    broken.resize(12);
    r.deliver(concat({ broken, basicFrame(2, 0, 0, 222, 22, 222) }));
    CHECK_EQ(r.radar->target(), 2);
    CHECK_EQ(r.radar->detectionDistance(), 222);
}

TEST(wrong_footer_is_rejected) // H-3 regression
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes bad = basicFrame(2, 0, 0, 222, 22, 222);
    bad.back() = 0x00; // F8 F7 F6 00
    r.deliver(bad);
    CHECK_EQ(r.radar->target(), 1); // the corrupted frame must not replace the good one
    CHECK_EQ(r.radar->detectionDistance(), 111);
}

TEST(wrong_inner_markers_are_rejected) // H-3 regression
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    const int offsets[] = { 7, 17, 18 }; // 0xAA head, 0x55 tail, 0x00 check
    for (int off : offsets)
    {
        Bytes bad = basicFrame(2, 0, 0, 222, 22, 222);
        bad[off] ^= 0x01;
        r.deliver(bad);
        CHECK_EQ(r.radar->target(), 1);
        CHECK_EQ(r.radar->detectionDistance(), 111);
    }
}

TEST(wrong_inner_markers_in_engineering_frame_are_rejected) // H-3
{
    Rig r;
    r.deliver(BASIC_DS);
    const int offsets[] = { 7, 39, 40, 44 }; // 0xAA, 0x55, 0x00, last footer byte
    for (int off : offsets)
    {
        Bytes bad = ENGINEERING_DS;
        bad[off] ^= 0x01;
        r.deliver(bad);
        CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    }
    r.deliver(ENGINEERING_DS); // the unmodified frame is still accepted
    CHECK_EQ(r.radar->frameType(), R::ENGINEERING_DATA);
}

TEST(unknown_data_type_is_rejected) // H-3: the type byte must be 0x01 or 0x02
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes bad = basicFrame(2, 0, 0, 222, 22, 222);
    bad[6] = 0x07;
    r.deliver(bad);
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->target(), 1);
}

TEST(type_and_length_must_match) // H-3: basic frame with the engineering length and vice versa
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes bad = basicFrame(2, 0, 0, 222, 22, 222);
    bad[4] = 0x23;
    r.deliver(concat({ bad, Bytes(22, 0x00) })); // padded to the length it claims
    Bytes bad2 = ENGINEERING_DS;
    bad2[6] = 0x02;
    r.deliver(bad2);
    CHECK_EQ(r.radar->target(), 1);
    CHECK_EQ(r.radar->detectionDistance(), 111);
}

TEST(dropped_byte_does_not_produce_a_shifted_frame) // H-3: the typical UART overrun case
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes lossy = basicFrame(2, 0, 0, 222, 22, 222);
    lossy.erase(lossy.begin() + 10); // one byte lost inside the frame
    // the shifted frame borrows the first byte of the next frame - it must not be reported,
    // and the next frame must not be lost with it (H-2: its header is found again on re-scan)
    r.deliver(lossy);
    CHECK_EQ(r.radar->target(), 1);
    CHECK_EQ(r.radar->detectionDistance(), 111);
    r.deliver(basicFrame(3, 333, 33, 333, 33, 333));
    CHECK_EQ(r.radar->target(), 3);
    CHECK_EQ(r.radar->detectionDistance(), 333);
    r.deliver(basicFrame(2, 0, 0, 444, 44, 444));
    CHECK_EQ(r.radar->detectionDistance(), 444);
}

// H-2: every resync case also byte by byte (one byte per read() call)
TEST(resync_cases_byte_by_byte)
{
    Bytes lossy = basicFrame(2, 0, 0, 222, 22, 222);
    lossy.erase(lossy.begin() + 10);
    Bytes truncated = basicFrame(1, 111, 11, 0, 0, 111);
    truncated.resize(12);
    const Bytes noise[] = {
        Bytes{ 0x11, 0xF4, 0x22, 0x33 },                                   // stray head byte
        Bytes{ 0xF4, 0xF3, 0xF2, 0xF1, 0xFF, 0xFF, 0x02, 0xAA },           // bogus length
        Bytes{ 0xF4, 0xF4, 0xF3, 0xF2, 0xF4, 0xF3 },                       // partial headers
        Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFD, 0xFC },           // truncated ACK
        lossy, truncated };
    for (const Bytes& n : noise)
    {
        Rig r;
        r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
        const Bytes in = concat({ n, basicFrame(3, 333, 33, 333, 33, 333) });
        for (uint8_t b : in)
        {
            r.port.feed(Bytes{ b });
            r.radar->read();
        }
        CHECK_EQ(r.radar->target(), 3);
        CHECK_EQ(r.radar->detectionDistance(), 333);
    }
}

TEST(frame_starting_inside_a_rejected_ack_is_found) // H-2: the re-scan also covers ACK frames
{
    Rig r;
    Bytes ack = ackFrame(0x0061, Bytes(24, 0x00), 0); // 34 bytes - long enough to hide a basic frame
    ack.resize(10);                                  // cut off after 10 bytes, the data frames follow directly:
    // the ACK is completed (38 bytes) only inside the second data frame and rejected there -
    // both data frames lie inside the rejected bytes and must be found on re-scan
    r.port.feed(concat({ ack, BASIC_DS, basicFrame(3, 333, 33, 333, 33, 333) }));
    r.radar->read();
    CHECK_EQ(r.radar->target(), 3);
    CHECK_EQ(r.radar->detectionDistance(), 333);
}

TEST(head_bytes_in_payload_do_not_cause_false_frames) // H-2: re-scanning must not invent frames
{
    Rig r;
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111));
    Bytes bad = basicFrame(2, 0xF3F4, 0xF2, 0xF1F4, 0xF4, 0xFDF4); // header-like bytes in the payload
    bad.back() = 0x00; // corrupted footer -> rejected -> its payload is re-scanned
    r.deliver(concat({ bad, basicFrame(3, 333, 33, 333, 33, 333) }));
    CHECK_EQ(r.radar->target(), 3);
    CHECK_EQ(r.radar->detectionDistance(), 333);
}

TEST(ack_with_corrupt_footer_is_ignored) // H-3: a corrupted ACK must not be parsed
{
    Rig r;
    r.deliver(BASIC_DS);
    r.sim.corruptFooterOf = 0x0060; // the only answer is an ACK (status OK) with a corrupted footer
    CHECK(!r.radar->setDistanceAndDuration(6, 6, 10));
    CHECK_EQ(r.radar->stationaryTargetEnergy(), 0x3B); // and it does not touch the data
}

TEST(engineering_accessors_return_0_for_basic_frame) // H-6 regression
{
    Rig r;
    r.deliver(BASIC_DS);
    for (int g = 0; g <= 8; g++)
        CHECK_EQ(r.radar->movementEnergyAtDistance(g), 0);
    CHECK_EQ(r.radar->maxMovingDistanceGates(), 0);
}

TEST(engineering_accessors_ignore_stale_bytes) // H-6: a basic frame in a buffer that held an engineering frame
{
    Rig r;
    r.deliver(ENGINEERING_DS); // fills both receive buffers with engineering data...
    r.deliver(ENGINEERING_DS);
    r.deliver(BASIC_DS);       // ...the basic frame overwrites only the first 23 bytes of one of them
    CHECK(!r.radar->hasEngineeringData());
    CHECK(r.radar->hasTargetData());
    CHECK_EQ(r.radar->maxMovingDistanceGates(), 0);   // would be 0x55 (inner tail)
    CHECK_EQ(r.radar->maxStaticDistanceGates(), 0);
    for (int g = 0; g < R::GATES; g++)
    {
        CHECK_EQ(r.radar->movementEnergyAtDistance(g), 0); // would be the footer / stale engineering bytes
        CHECK_EQ(r.radar->restingEnergyAtDistance(g), 0);
    }
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);    // the basic data itself is still there
}

TEST(gate_number_is_range_checked) // H-6
{
    Rig r;
    r.deliver(ENGINEERING_DS);
    CHECK_EQ(R::GATES, 9);
    const int bad[] = { -100, -1, 9, 10, 100, 100000 };
    for (int n : bad)
    {
        CHECK_EQ(r.radar->movementEnergyAtDistance(n), 0);
        CHECK_EQ(r.radar->restingEnergyAtDistance(n), 0);
    }
    CHECK_EQ(r.radar->movementEnergyAtDistance(0), 0x3C); // the valid range is unchanged
    CHECK_EQ(r.radar->movementEnergyAtDistance(8), 0x05);
    CHECK_EQ(r.radar->restingEnergyAtDistance(8), 0x04);
}

TEST(target_data_is_kept_during_configuration) // separate data and ACK buffers (1.1.0)
{
    Rig r;
    r.deliver(BASIC_DS);
    const unsigned long dataAt = r.radar->dataMillis();
    CHECK_EQ(r.radar->ackMillis(), 0); // no ACK yet
    fake::advanceMicros(5000);
    CHECK_EQ(r.radar->reqFirmwareVersion().major, 1); // the ACKs go to their own buffer
    CHECK(r.radar->ackMillis() > dataAt);
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);  // the last data frame, not the ACK
    CHECK_EQ(r.radar->dataMillis(), dataAt); // unchanged: no new data frame
    CHECK(r.radar->hasTargetData());
    CHECK(!r.radar->hasEngineeringData());
    CHECK_EQ(r.radar->target(), 2);
    CHECK_EQ(r.radar->movingTargetDistance(), 0x51);
    CHECK_EQ(r.radar->stationaryTargetEnergy(), 0x3B);
    const unsigned long ackAt = r.radar->ackMillis();
    r.deliver(basicFrame(1, 111, 11, 0, 0, 111)); // a data frame does not touch the ACK
    CHECK_EQ(r.radar->ackMillis(), ackAt);
    CHECK(r.radar->dataMillis() > dataAt);
    CHECK_EQ(r.radar->detectionDistance(), 111);
}

TEST(data_availability_per_frame_type) // H-6
{
    Rig r;
    CHECK(!r.radar->hasTargetData()); // nothing received yet
    CHECK(!r.radar->hasEngineeringData());
    r.deliver(BASIC_DS);
    CHECK(r.radar->hasTargetData());
    CHECK(!r.radar->hasEngineeringData());
    r.deliver(ENGINEERING_DS);
    CHECK(r.radar->hasTargetData());
    CHECK(r.radar->hasEngineeringData());
}

TEST(restart_noise_then_frame)
{
    Rig r;
    CHECK(r.radar->restart());
    // the module prints some bytes while booting, then starts reporting
    r.deliver(concat({ Bytes{ 0x00, 0x55, 0xAA, 0x12, 0x7F, 0x0D, 0x0A }, BASIC_DS }));
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA);
    CHECK_EQ(r.radar->stationaryTargetEnergy(), 0x3B);
}

// ================================================================ commands (simulated radar)

TEST(firmware_version_in_one_config_session)
{
    Rig r;
    R::FirmwareVersion v = r.radar->reqFirmwareVersion();
    CHECK_EQ(v.type, 0x0100);
    CHECK_EQ(v.major, 1);
    CHECK_EQ(v.minor, 2);
    CHECK_EQ(v.bugfix, 0x22062416);
    // enable config, read version, end config
    CHECK_EQ(r.port.sent.size(), 3);
    if (r.port.sent.size() == 3)
    {
        CHECK_EQ(FakeSerial::commandOf(r.port.sent[0]), 0x00FF);
        CHECK_EQ(FakeSerial::commandOf(r.port.sent[1]), 0x00A0);
        CHECK_EQ(FakeSerial::commandOf(r.port.sent[2]), 0x00FE);
    }
}

TEST(parameters_write_and_read_back)
{
    Rig r;
    CHECK(r.radar->setDistanceAndDuration(6, 5, 300));
    CHECK(r.radar->setSensitivity(3, 45, 35));
    R::RadarParameters p = r.radar->reqParameters();
    CHECK_EQ(p.maxDistanceGateN, 8);
    CHECK_EQ(p.maxMovingDistanceGateN, 6);
    CHECK_EQ(p.maxStaticDistanceGateN, 5);
    CHECK_EQ(p.noPersonDuration, 300);
    CHECK_EQ(p.motionSensitivityDistanceGate[3], 45);
    CHECK_EQ(p.restSensitivityDistanceGate[3], 35);
    CHECK_EQ(p.motionSensitivityDistanceGate[4], 20); // unchanged
}

TEST(sensitivity_for_all_gates)
{
    Rig r;
    CHECK(r.radar->setSensitivity(R::GATE_ALL, 40, 40));
    R::RadarParameters p = r.radar->reqParameters();
    for (int g = 0; g <= 8; g++)
    {
        CHECK_EQ(p.motionSensitivityDistanceGate[g], 40);
        CHECK_EQ(p.restSensitivityDistanceGate[g], 40);
    }
}

TEST(ack_found_after_pending_data_frames)
{
    Rig r;
    r.sim.beforeNextAck = concat({ BASIC_DS, ENGINEERING_DS, Bytes{ 0x00, 0x13 } });
    R::FirmwareVersion v = r.radar->reqFirmwareVersion();
    CHECK_EQ(v.major, 1);
    CHECK_EQ(v.bugfix, 0x22062416);
}

TEST(mac_address_and_distance_resolution)
{
    Rig r;
    R::MACaddress mac = r.radar->reqMacAddress();
    const uint8_t expected[6] = { 0x8F, 0x27, 0x2E, 0xB8, 0x0F, 0x65 };
    for (int i = 0; i < 6; i++)
        CHECK_EQ(mac.mac[i], expected[i]);
    CHECK_EQ(r.radar->reqDistanceResolution(), R::DR_0_75);
    CHECK(r.radar->setDistanceResolution(R::DR_0_2));
    CHECK_EQ(r.radar->reqDistanceResolution(), R::DR_0_2);
}

TEST(failed_ack_status_is_reported)
{
    Rig r;
    r.sim.failCommand = 0x0060;
    CHECK(!r.radar->setDistanceAndDuration(6, 6, 10));
}

TEST(no_answer_times_out)
{
    Rig r;
    r.sim.mute = true;
    unsigned long t0 = millis();
    R::FirmwareVersion v = r.radar->reqFirmwareVersion();
    CHECK_EQ(v.major, 0);
    CHECK_EQ(v.bugfix, 0);
    CHECK(millis() - t0 < 2000); // gives up instead of hanging
}

// ---------------------------------------------------------------- H-9: waiting for the ACK

static int countSent(const FakeSerial& port, uint16_t cmd)
{
    int n = 0;
    for (const Bytes& f : port.sent)
        if (FakeSerial::commandOf(f) == cmd)
            n++;
    return n;
}

TEST(stale_ack_of_another_command_is_skipped) // H-9
{
    Rig r;
    CHECK(r.radar->enableConfigMode());
    // a late ACK of an earlier command (firmware version) is already waiting, the real answer comes 20 ms later
    r.port.feed(ackFrame(0x00A0, Bytes{ 0x00, 0x01, 0x09, 0x09, 0x99, 0x99, 0x99, 0x99 }));
    r.sim.ackDelayMs = 20;
    R::RadarParameters p = r.radar->reqParameters();
    CHECK_EQ(p.maxDistanceGateN, 8); // read from the right ACK
    CHECK_EQ(p.motionSensitivityDistanceGate[0], 50);
}

TEST(ack_followed_by_data_frame_is_not_lost) // H-9: the radar reports again right after leaving config mode
{
    Rig r;
    CHECK(r.radar->enableConfigMode());
    r.sim.afterNextAck = BASIC_DS; // arrives in the same read as the ACK
    CHECK(r.radar->disableConfigMode());
    r.radar->read();
    CHECK_EQ(r.radar->frameType(), R::BASIC_DATA); // and the data frame is still processed
}

TEST(enable_config_mode_is_retried) // H-9: the first command is missed
{
    Rig r;
    r.sim.ignoreEnable = 1;
    R::FirmwareVersion v = r.radar->reqFirmwareVersion();
    CHECK_EQ(v.major, 1);
    CHECK_EQ(countSent(r.port, 0x00FF), 2);
    r.port.sent.clear();
    r.sim.ignoreEnable = 5; // more misses than attempts
    CHECK(!r.radar->enableConfigMode());
    CHECK_EQ(countSent(r.port, 0x00FF), 3);
    CHECK(r.radar->enableConfigMode(6)); // the number of attempts can be given
}

TEST(protocol_version_from_enable_config_ack)
{
    Rig r;
    CHECK_EQ(r.radar->protocolVersion(), 0); // not known yet
    r.radar->reqParameters();                // enters the configuration mode by itself
    CHECK_EQ(r.radar->protocolVersion(), 1);
}

TEST(no_command_is_sent_when_config_mode_fails) // H-9
{
    Rig r;
    r.sim.mute = true;
    CHECK(!r.radar->setDistanceAndDuration(5, 5, 5));
    CHECK_EQ(countSent(r.port, 0x0060), 0);
    CHECK_EQ(countSent(r.port, 0x00FE), 0);
}

TEST(mute_radar_time_bound) // H-9: attempts x frame timeout, then give up
{
    Rig r;
    r.sim.mute = true;
    CHECK_EQ(r.radar->getFrameTimeOut(), 50); // the default
    const unsigned long t0 = millis();
    r.radar->reqFirmwareVersion();
    const unsigned long took = millis() - t0;
    CHECK(took >= 3 * 50);
    CHECK(took <= 3 * 50 + 20);
}

TEST(streaming_does_not_stretch_the_timeout) // H-9: data frames keep arriving, the ACK never does
{
    Rig r;
    r.sim.streaming = true;
    r.sim.mute = true;
    r.radar->setFrameTimeOut(120); // long enough for several data frames
    const unsigned long t0 = millis();
    CHECK(!r.radar->enableConfigMode(1));
    CHECK(millis() - t0 <= 120 + 20); // before: the first data byte restarted the wait
}

TEST(data_frames_before_the_ack_are_skipped) // H-9
{
    Rig r;
    r.sim.streaming = true;
    r.radar->setFrameTimeOut(120);
    r.sim.ackDelayMs = 70; // a few data frames arrive before the ACK
    R::RadarParameters p = r.radar->reqParameters();
    CHECK_EQ(p.maxDistanceGateN, 8);
    CHECK(r.radar->setDistanceAndDuration(6, 6, 9));
    CHECK_EQ(r.radar->reqParameters().noPersonDuration, 9);
}

TEST(inter_command_delay_is_applied) // H-4 regression
{
    Rig r;
    r.radar->setInterCommandDelay(100);
    r.radar->reqFirmwareVersion();
    CHECK_EQ(r.port.sentAtMs.size(), 3);
    for (size_t i = 1; i < r.port.sentAtMs.size(); i++)
        CHECK(r.port.sentAtMs[i] - r.port.sentAtMs[i - 1] >= 100);
}

// ================================================================ outgoing frames vs. datasheet

TEST(frame_enable_config)
{
    Rig r;
    r.radar->enableConfigMode();
    CHECK_BYTES(r.port.sent.at(0), (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(frame_end_config)
{
    Rig r;
    r.radar->enableConfigMode();
    r.port.sent.clear();
    r.radar->disableConfigMode();
    CHECK_BYTES(r.port.sent.at(0), (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(frame_set_max_distance_and_duration)
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.setDistanceAndDuration(8, 8, 5); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x14, 0x00, 0x60, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x01, 0x00, 0x08, 0x00,
            0x00, 0x00, 0x02, 0x00, 0x05, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(frame_set_gate_sensitivity)
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.setSensitivity(3, 40, 40); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x14, 0x00, 0x64, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x28, 0x00,
            0x00, 0x00, 0x02, 0x00, 0x28, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01 }));
    CHECK_BYTES(r.commandBytes([](R& x) { x.setSensitivity(R::GATE_ALL, 40, 40); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x14, 0x00, 0x64, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x01, 0x00, 0x28, 0x00,
            0x00, 0x00, 0x02, 0x00, 0x28, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(frame_simple_commands)
{
    Rig r;
    struct { std::function<void(R&)> issue; Bytes payload; } cases[] = {
        { [](R& x) { x.reqParameters(); },                 { 0x61, 0x00 } },
        { [](R& x) { x.enableEngineeringMode(); },         { 0x62, 0x00 } },
        { [](R& x) { x.disableEngineeringMode(); },        { 0x63, 0x00 } },
        { [](R& x) { x.reqFirmwareVersion(); },            { 0xA0, 0x00 } },
        { [](R& x) { x.setBaudRate(R::BAUD_256000); },     { 0xA1, 0x00, 0x07, 0x00 } },
        { [](R& x) { x.reset(); },                         { 0xA2, 0x00 } },
        { [](R& x) { x.setBluetooth(R::BluetoothOn); },    { 0xA4, 0x00, 0x01, 0x00 } },
        { [](R& x) { x.reqMacAddress(); },                 { 0xA5, 0x00, 0x01, 0x00 } },
        { [](R& x) { x.setDistanceResolution(R::DR_0_2); },{ 0xAA, 0x00, 0x01, 0x00 } },
        { [](R& x) { x.reqDistanceResolution(); },         { 0xAB, 0x00 } },
        { [](R& x) { x.restart(); },                       { 0xA3, 0x00 } },
    };
    for (auto& c : cases)
        CHECK_BYTES(r.commandBytes(c.issue), cmdFrame(c.payload));
}

TEST(frame_aux_control) // H-7: the datasheet examples of 0x00AD and 0x00AE
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.setAuxControl(R::LIGHT_BELOW_THRESHOLD, 0x60, R::OUT_DEFAULT_LOW); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x06, 0x00, 0xAD, 0x00, 0x01, 0x60, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01 }));
    CHECK_BYTES(r.commandBytes([](R& x) { R::AuxControl a; x.reqAuxControl(a); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xAE, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(aux_control_write_and_read_back) // H-7
{
    Rig r;
    R::AuxControl a = { R::LIGHT_CONTROL_OFF, 0, R::OUT_DEFAULT_LOW, 0 };
    CHECK(r.radar->reqAuxControl(a));
    CHECK_EQ(a.mode, R::LIGHT_CONTROL_OFF); // factory defaults
    CHECK_EQ(a.threshold, 0x80);
    CHECK_EQ(a.outDefault, R::OUT_DEFAULT_LOW);
    CHECK(r.radar->setAuxControl(R::LIGHT_ABOVE_THRESHOLD, 0x33, R::OUT_DEFAULT_HIGH));
    CHECK(r.radar->reqAuxControl(a));
    CHECK_EQ(a.mode, R::LIGHT_ABOVE_THRESHOLD);
    CHECK_EQ(a.threshold, 0x33);
    CHECK_EQ(a.outDefault, R::OUT_DEFAULT_HIGH);
    CHECK_EQ(a.reserved, 0);
}

TEST(aux_control_unsupported_by_firmware) // H-7: status 1 -> false, the output is left unchanged
{
    Rig r;
    r.sim.knowsAux = false;
    CHECK(!r.radar->setAuxControl(R::LIGHT_BELOW_THRESHOLD, 0x10));
    R::AuxControl a = { R::LIGHT_ABOVE_THRESHOLD, 0x42, R::OUT_DEFAULT_HIGH, 0 };
    CHECK(!r.radar->reqAuxControl(a));
    CHECK_EQ(a.mode, R::LIGHT_ABOVE_THRESHOLD);
    CHECK_EQ(a.threshold, 0x42);
}

TEST(aux_control_read_rejects_short_ack) // H-7: a successful ACK without the 4 configuration bytes is not parsed
{
    Rig r;
    r.sim.aux.clear(); // the simulated firmware acknowledges 0xAE but sends no configuration
    R::AuxControl a = { R::LIGHT_ABOVE_THRESHOLD, 0x42, R::OUT_DEFAULT_HIGH, 0 };
    CHECK(!r.radar->reqAuxControl(a));
    CHECK_EQ(a.threshold, 0x42);
}

TEST(frame_bt_password_and_auto_threshold) // auto threshold is UNTESTED on a real module: the frames as proposed
{
    Rig r;
    CHECK_BYTES(r.commandBytes([](R& x) { x.setBluetoothPassword("HiLink"); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x08, 0x00, 0xA9, 0x00, 'H', 'i', 'L', 'i', 'n', 'k', 0x04, 0x03, 0x02, 0x01 }));
    CHECK_BYTES(r.commandBytes([](R& x) { x.startAutoThreshold(10); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0x0B, 0x00, 0x0A, 0x00, 0x04, 0x03, 0x02, 0x01 }));
    CHECK_BYTES(r.commandBytes([](R& x) { x.reqAutoThresholdStatus(); }),
        (Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x1B, 0x00, 0x04, 0x03, 0x02, 0x01 }));
}

TEST(bt_password_is_set)
{
    Rig r;
    CHECK(r.radar->setBluetoothPassword("abc123"));
    CHECK(r.sim.btPassword == "abc123");
    CHECK(!r.sim.configMode); // left config mode afterwards
}

TEST(bt_password_invalid_is_not_sent)
{
    Rig r;
    const char* bad[] = { nullptr, "", "short", "toolong7", "has sp", "ta\tb12" };
    for (const char* pw : bad)
    {
        r.port.sent.clear();
        CHECK(!r.radar->setBluetoothPassword(pw));
        CHECK(r.port.sent.empty());
    }
    CHECK(r.sim.btPassword == "HiLink");
}

TEST(auto_threshold_runs_to_done)
{
    Rig r;
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_NOT_RUN);
    CHECK(r.radar->startAutoThreshold(15));
    CHECK_EQ(r.sim.autoSeconds, 15);
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_RUNNING);
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_RUNNING);
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_DONE);
    CHECK(!r.sim.configMode);
}

TEST(auto_threshold_unsupported_by_firmware)
{
    Rig r;
    r.sim.knowsAutoThreshold = false;
    CHECK(!r.radar->startAutoThreshold());
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_ERROR);
}

TEST(auto_threshold_status_rejects_short_ack)
{
    Rig r;
    r.sim.autoShortAck = true;
    CHECK_EQ(r.radar->reqAutoThresholdStatus(), R::AUTO_THRESHOLD_ERROR);
}

TEST(light_level_and_out_state_from_engineering_frame) // H-7: datasheet example - light 0x60, OUT 1
{
    Rig r;
    r.deliver(ENGINEERING_DS);
    CHECK_EQ(r.radar->lightLevel(), 0x60);
    CHECK(r.radar->outPinState());
    Bytes f = ENGINEERING_DS;
    f[37] = 0xC8; // light 200
    f[38] = 0x00; // OUT: no person
    r.deliver(f);
    CHECK_EQ(r.radar->lightLevel(), 200);
    CHECK(!r.radar->outPinState());
}

TEST(light_level_and_out_state_need_engineering_frame) // H-7 with the H-6 rules
{
    Rig r;
    r.deliver(ENGINEERING_DS);
    r.deliver(ENGINEERING_DS);
    r.deliver(BASIC_DS); // stale engineering bytes behind the basic frame must not be reported
    CHECK_EQ(r.radar->lightLevel(), 0);
    CHECK(!r.radar->outPinState());
    r.deliver(ENGINEERING_DS);
    r.radar->reqFirmwareVersion(); // the ACK has its own buffer: the engineering data is kept (1.1.0)
    CHECK_EQ(r.radar->lightLevel(), 0x60);
    CHECK(r.radar->outPinState());
}

// ================================================================ circular buffer (1.1.0)

// feeds the bytes in blocks of the given size, 1 ms apart, and collects the detection distance of every new data frame
static std::vector<uint16_t> feedInBlocks(Rig& r, const Bytes& in, size_t block)
{
    std::vector<uint16_t> seen;
    unsigned long last = r.radar->dataMillis();
    for (size_t i = 0; i < in.size(); i += block)
    {
        fake::advanceMicros(1000);
        r.port.feed(Bytes(in.begin() + i, in.begin() + std::min(in.size(), i + block)));
        r.radar->read();
        if (r.radar->dataMillis() != last)
        {
            last = r.radar->dataMillis();
            seen.push_back(r.radar->detectionDistance());
        }
    }
    return seen;
}

TEST(frames_across_the_end_of_the_circular_buffer) // every position of the frame start in the buffer
{
    for (int kind = 0; kind < 2; kind++)
        for (int shift = 0; shift < HLK_LD2410_RING_SIZE; shift++)
        {
            Rig r;
            r.deliver(Bytes(shift, 0x00)); // moves the start of the next frame by shift bytes
            Bytes f = kind ? ENGINEERING_DS : basicFrame(1, 0, 0, 0, 0, static_cast<uint16_t>(shift));
            r.deliver(f);
            CHECK_EQ(r.radar->frameType(), kind ? R::ENGINEERING_DATA : R::BASIC_DATA);
            if (kind)
            {
                CHECK_EQ(r.radar->restingEnergyAtDistance(8), 0x04);
                CHECK_EQ(r.radar->lightLevel(), 0x60);
            }
            else
                CHECK_EQ(r.radar->detectionDistance(), shift);
            r.deliver(basicFrame(2, 0, 0, 0, 0, 7)); // and the next one after it
            CHECK_EQ(r.radar->detectionDistance(), 7);
        }
}

TEST(every_single_byte_error_in_blocks) // a lost, changed or inserted byte at every position, in different blocks
{
    const Bytes a = basicFrame(1, 0, 0, 0, 0, 1111), c = basicFrame(3, 0, 0, 0, 0, 3333);
    const Bytes b = basicFrame(2, 0, 0, 0, 0, 2222);
    const size_t blocks[] = { 1, 5, 23, 64, 200 };
    for (int kind = 0; kind < 3; kind++)
        for (size_t at = 0; at < b.size(); at++)
            for (size_t block : blocks)
            {
                Bytes bad = b;
                if (kind == 0) bad.erase(bad.begin() + at);
                if (kind == 1) bad[at] ^= 0x10;
                if (kind == 2) bad.insert(bad.begin() + at, 0xF4);
                Rig r;
                const std::vector<uint16_t> seen = feedInBlocks(r, concat({ a, bad, c }), block);
                // the frames on both sides are never lost (in one block only the last one is visible)
                CHECK(!seen.empty() && seen.back() == 3333);
                if (block <= 23)
                    CHECK(seen.front() == 1111);
                for (uint16_t d : seen) // a damaged frame can only be accepted if the change is in a value
                    CHECK(d == 1111 || d == 2222 || d == 3333 || kind == 1);
            }
}

TEST(read_completes_a_frame_left_in_the_buffer_by_a_command)
{
    Rig r;
    r.deliver(BASIC_DS);
    CHECK(r.radar->enableConfigMode());
    r.sim.afterNextAck = basicFrame(1, 0, 0, 0, 0, 4444); // comes with the ACK, in the same block
    CHECK(r.radar->disableConfigMode());                  // stops at the ACK, the data frame waits in the buffer
    CHECK(r.port.rx.empty());
    CHECK_EQ(r.radar->read(), 0);                         // nothing new from the UART...
    CHECK_EQ(r.radar->detectionDistance(), 4444);         // ...but the frame is completed
}

TEST(long_false_ack_header_delays_but_loses_nothing)
{
    Rig r;
    // a false ACK header with the longest accepted length (64 bytes in all), then three data frames
    const Bytes in = concat({ Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 54, 0x00 }, basicFrame(1, 0, 0, 0, 0, 1), basicFrame(1, 0, 0, 0, 0, 2),
        basicFrame(1, 0, 0, 0, 0, 3), basicFrame(1, 0, 0, 0, 0, 4) });
    const std::vector<uint16_t> seen = feedInBlocks(r, in, 1);
    // frames 1 and 2 lie inside the false frame: both are completed in the read() that rejects it, so only 2 is seen
    CHECK(seen == std::vector<uint16_t>({ 2, 3, 4 }));
    Rig r2; // one byte longer: rejected at once
    r2.deliver(concat({ Bytes{ 0xFD, 0xFC, 0xFB, 0xFA, 55, 0x00 }, basicFrame(1, 0, 0, 0, 0, 9) }));
    CHECK_EQ(r2.radar->detectionDistance(), 9);
}

TEST(more_bytes_than_the_circular_buffer_in_one_read)
{
    Rig r;
    Bytes in;
    for (int i = 0; i < 40; i++) // noise made of header bytes between the frames
        in.insert(in.end(), { 0xF4, 0xF3, 0xFD, 0xFC, 0xFB });
    for (int i = 1; i <= 20; i++)
        in = concat({ in, basicFrame(1, 0, 0, 0, 0, static_cast<uint16_t>(i)), ENGINEERING_DS });
    in = concat({ in, basicFrame(1, 0, 0, 0, 0, 77) });
    r.deliver(in);
    CHECK(r.port.rx.empty());
    CHECK_EQ(r.radar->detectionDistance(), 77);
}

TEST(no_old_data_after_restart)
{
    Rig r;
    r.deliver(BASIC_DS);
    const unsigned long dataAt = r.radar->dataMillis();
    CHECK(r.radar->restart());
    CHECK(!r.radar->hasTargetData());
    CHECK_EQ(r.radar->frameType(), R::UNKNOWN_FRAME);
    CHECK_EQ(r.radar->target(), 0);
    CHECK_EQ(r.radar->dataMillis(), dataAt); // kept: a sketch does not see a new frame
    r.deliver(BASIC_DS);
    CHECK(r.radar->hasTargetData());
    CHECK(r.radar->dataMillis() != dataAt);
}

TEST(frame_time_is_taken_on_completion)
{
    Rig r;
    CHECK_EQ(r.radar->dataMillis(), 0);
    fake::advanceMicros(1000000);
    r.port.feed(Bytes(ENGINEERING_DS.begin(), ENGINEERING_DS.begin() + 20));
    r.radar->read();
    CHECK_EQ(r.radar->dataMillis(), 0); // being received
    CHECK(!r.radar->hasTargetData());
    fake::advanceMicros(8000);
    r.port.feed(Bytes(ENGINEERING_DS.begin() + 20, ENGINEERING_DS.end()));
    r.radar->read();
    CHECK_EQ(r.radar->dataMillis(), 1008);
    CHECK_EQ(r.radar->frameType(), R::ENGINEERING_DATA);
}

TEST(buffers_are_aligned_to_4_bytes)
{
    CHECK(alignof(R) >= 4);
    CHECK_EQ(HLK_LD2410_MAX_FRAME % 4, 0);
}

// a UART that checks that readBytes() is never asked for bytes that are not there (it would wait for its timeout)
struct StrictSerial : FakeSerial
{
    int calls = 0, tooMany = 0;
    size_t readBytes(uint8_t* buf, size_t len) override
    {
        calls++;
        if (len > rx.size())
            tooMany++;
        return FakeSerial::readBytes(buf, len);
    }
};

TEST(read_bytes_only_what_is_available)
{
    StrictSerial port;
    Fresh<R> radar;
    radar->begin(port);
    Bytes in;
    for (int i = 0; i < 30; i++)
        in = concat({ in, ENGINEERING_DS, Bytes{ 0x00, 0xF4 } });
    size_t taken = 0;
    for (size_t i = 0; i < in.size(); i += 37)
    {
        port.feed(Bytes(in.begin() + i, in.begin() + std::min(in.size(), i + 37)));
        taken += radar->read();
    }
    CHECK_EQ(taken, in.size());
    CHECK_EQ(port.tooMany, 0);
    CHECK(port.calls < 3 * 40); // in blocks, not byte by byte
    CHECK_EQ(radar->lightLevel(), 0x60);
}

TEST(enable_config_mode_drops_the_buffered_bytes)
{
    Rig r;
    r.port.feed(Bytes(ENGINEERING_DS.begin(), ENGINEERING_DS.begin() + 30)); // half a frame in the buffer
    r.radar->read();
    CHECK(r.radar->enableConfigMode());
    CHECK(r.radar->disableConfigMode());
    r.deliver(Bytes(ENGINEERING_DS.begin() + 30, ENGINEERING_DS.end())); // the rest must not complete it
    CHECK(!r.radar->hasTargetData());
}

// ================================================================ debugging helpers

struct CapturePrint : Print
{
    std::string text;
    size_t write(uint8_t c) override { text += static_cast<char>(c); return 1; }
};

// ================================================================ one command path, new functions (1.1.0)

TEST(every_read_rejects_an_ack_without_its_data) // the length check of reqAuxControl() now applies to all reads
{
    Rig r;
    CHECK_EQ(r.radar->reqParameters().maxDistanceGateN, 8); // a long ACK stays in the ACK buffer
    r.sim.shortAckOf = 0x00A0;
    CHECK_EQ(r.radar->reqFirmwareVersion().major, 0);
    R::FirmwareVersion v = { 1, 2, 3, 4 };
    CHECK(!r.radar->reqFirmwareVersion(v));
    CHECK_EQ(v.type, 1); // unchanged
    r.sim.shortAckOf = 0x0061;
    CHECK_EQ(r.radar->reqParameters().maxDistanceGateN, 0);
    r.sim.shortAckOf = 0x00A5;
    CHECK_EQ(r.radar->reqMacAddress().mac[0], 0);
    r.sim.shortAckOf = 0x00AB;
    CHECK_EQ(r.radar->reqDistanceResolution(), R::DR_ERROR);
    r.sim.shortAckOf = 0xffff;
    CHECK_EQ(r.radar->reqDistanceResolution(), R::DR_0_75);
    CHECK(!r.radar->enableConfigMode() || r.radar->disableConfigMode()); // the radar is not left in config mode
    CHECK(!r.sim.configMode);
}

TEST(read_functions_with_a_result_flag)
{
    Rig r;
    R::FirmwareVersion v = {};
    CHECK(r.radar->reqFirmwareVersion(v));
    CHECK_EQ(v.major, 1);
    CHECK_EQ(v.bugfix, 0x22062416);
    R::RadarParameters p = {};
    CHECK(r.radar->reqParameters(p));
    CHECK_EQ(p.maxDistanceGateN, 8);
    CHECK_EQ(p.restSensitivityDistanceGate[2], 40);
    R::MACaddress m = {};
    CHECK(r.radar->reqMacAddress(m));
    CHECK_EQ(m.mac[0], 0x8F);
    CHECK_EQ(m.mac[5], 0x65);
    CHECK(!r.sim.configMode);
    // failures leave the outputs unchanged
    r.sim.failCommand = 0x0061;
    p.maxDistanceGateN = 77;
    CHECK(!r.radar->reqParameters(p));
    CHECK_EQ(p.maxDistanceGateN, 77);
    r.sim.mute = true;
    m.mac[0] = 0x11;
    CHECK(!r.radar->reqMacAddress(m));
    CHECK_EQ(m.mac[0], 0x11);
}

TEST(read_functions_in_one_config_session)
{
    Rig r;
    CHECK(r.radar->enableConfigMode());
    r.port.sent.clear();
    R::FirmwareVersion v = {};
    R::RadarParameters p = {};
    CHECK(r.radar->reqFirmwareVersion(v));
    CHECK(r.radar->reqParameters(p));
    CHECK_EQ(r.port.sent.size(), 2); // no enable / end config in between
    CHECK(r.sim.configMode);
    CHECK(r.radar->disableConfigMode());
}

TEST(baud_rate_codes_and_speeds)
{
    const unsigned long speeds[] = { 9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800 };
    for (int i = 0; i < 8; i++)
    {
        const R::BaudRate code = static_cast<R::BaudRate>(R::BAUD_9600 + i);
        CHECK_EQ(R::baudValue(code), speeds[i]);
        CHECK_EQ(R::baudCode(speeds[i]), code);
    }
    CHECK_EQ(R::baudValue(R::BAUD_256000), 256000);
    CHECK_EQ(R::baudCode(256000), R::BAUD_256000);
    CHECK_EQ(R::baudValue(R::BAUD_UNKNOWN), 0);
    CHECK_EQ(R::baudValue(static_cast<R::BaudRate>(9)), 0);
    CHECK_EQ(R::baudCode(9601), R::BAUD_UNKNOWN);
    CHECK_EQ(R::baudCode(0), R::BAUD_UNKNOWN);
}

TEST(new_data_once_per_data_frame)
{
    Rig r;
    CHECK(!r.radar->newData());
    r.deliver(BASIC_DS);
    CHECK(r.radar->newData());
    CHECK(!r.radar->newData()); // reported once
    r.radar->read();
    CHECK(!r.radar->newData()); // nothing new
    fake::advanceMicros(100000);
    r.port.feed(concat({ BASIC_DS, ENGINEERING_DS }));
    r.radar->read();
    CHECK(r.radar->newData()); // two frames, reported once, the getters show the last
    CHECK(!r.radar->newData());
    CHECK(r.radar->hasEngineeringData());
}

TEST(new_data_ignores_acks_and_counts_frames_inside_commands)
{
    Rig r;
    CHECK(r.radar->reqFirmwareVersion().major == 1);
    CHECK(!r.radar->newData()); // ACKs are not data
    r.sim.beforeNextAck = BASIC_DS; // a data frame before the ACK of enable config
    CHECK(r.radar->enableEngineeringMode());
    CHECK(r.radar->newData()); // received inside the command, read() returns nothing for it
    r.radar->read();
    CHECK(!r.radar->newData());
}

TEST(new_data_is_cleared_by_restart)
{
    Rig r;
    r.deliver(BASIC_DS);
    CHECK(r.radar->restart());
    CHECK(!r.radar->newData());
    r.deliver(BASIC_DS);
    CHECK(r.radar->newData());
}

TEST(one_shot_command_keeps_only_the_inter_command_delay) // no extra pause of the delay before end config
{
    Rig r;
    r.radar->setInterCommandDelay(50);
    r.sim.ackDelayMs = 20;
    fake::advanceMicros(1000000); // long after the last command
    const unsigned long start = millis();
    CHECK(r.radar->enableEngineeringMode()); // enable config, the command, end config
    const unsigned long took = millis() - start;
    // sent at 0, 50 and 100 ms (the pause counts from the previous command), the last ACK 20 ms later
    CHECK(took >= 120);
    CHECK(took < 125); // 1.0.0 waited 1 + 50 ms after the ACK of the command: 141 ms
}

TEST(dump_frame_and_ack_frame) // always print, whatever the log level
{
    Rig r;
    CapturePrint out;
    r.radar->dumpFrame(out);
    r.radar->dumpAckFrame(out);
    CHECK(out.text == "[]\r\n[]\r\n"); // nothing received yet
    out.text.clear();
    r.deliver(BASIC_DS);
    r.radar->dumpFrame(out);
    CHECK(out.text == "[f4f3f2f10d0002aa0251000000003b00005500f8f7f6f5]\r\n");
    out.text.clear();
    CHECK(r.radar->enableConfigMode());
    CHECK(r.radar->reqFirmwareVersion().major == 1);
    r.radar->dumpAckFrame(out);
    CHECK(out.text == "[fdfcfbfa0c00a00100000001020116240622" "04030201]\r\n");
    out.text.clear();
    CHECK(r.radar->disableConfigMode());
    r.radar->dumpAckFrame(out);
    CHECK(out.text == "[fdfcfbfa0400fe01000004030201]\r\n");
    out.text.clear();
    CHECK(r.radar->restart());
    r.radar->dumpFrame(out);
    r.radar->dumpAckFrame(out);
    CHECK(out.text == "[]\r\n[]\r\n"); // forgotten by restart()
}

TEST(send_raw_frame_and_check_its_ack) // the low-level functions used by ack_timing
{
    Rig r;
    CHECK_EQ(r.radar->lastAckReply(), 0);
    CHECK(r.radar->enableConfigMode());
    const uint8_t readFirmware[] = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xA0, 0x00, 0x04, 0x03, 0x02, 0x01 };
    const unsigned long before = r.radar->ackMillis();
    fake::advanceMicros(5000);
    r.port.sent.clear();
    r.radar->sendRaw(readFirmware, sizeof(readFirmware));
    CHECK_EQ(r.port.sent.size(), 1);
    CHECK(r.port.sent.size() == 1 && r.port.sent[0] == Bytes(readFirmware, readFirmware + sizeof(readFirmware)));
    r.radar->read();
    CHECK(r.radar->ackMillis() != before);
    CHECK_EQ(r.radar->lastAckReply(), 0x01A0);
    CHECK_EQ(r.radar->lastAckStatus(), 0);
    r.sim.failCommand = 0x00A0;
    r.radar->sendRaw(readFirmware, sizeof(readFirmware));
    r.radar->read();
    CHECK_EQ(r.radar->lastAckReply(), 0x01A0);
    CHECK_EQ(r.radar->lastAckStatus(), 1);
    CHECK(r.sim.configMode); // sendRaw() does not end the configuration mode
}

TEST(old_name_of_data_millis)
{
    Rig r;
    r.deliver(BASIC_DS);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    CHECK_EQ(r.radar->frameStartMillis(), r.radar->dataMillis());
#pragma GCC diagnostic pop
    CHECK_EQ(r.radar->dataMillis(), 100);
}

TEST(version_macros)
{
    CHECK(std::string(HLK_LD2410_VERSION) == "1.1.0");
    CHECK_EQ(HLK_LD2410_VERSION_MAJOR * 10000 + HLK_LD2410_VERSION_MINOR * 100 + HLK_LD2410_VERSION_PATCH, 10100);
}

// ================================================================ logging (H-8)

const bool WARNINGS_COMPILED_IN = HLK_LD2410_LOG_LEVEL >= 2; // _LOG_LEVEL 0 / 1: warnings are never printed

TEST(logging_off_by_default_off_esp) // the host is not an ESP: no logger until setLogger()
{
    Rig r;
    CHECK(r.radar->logger() == nullptr);
    CHECK_EQ(r.radar->logLevelSet(), R::LOG_OFF);
}

TEST(warnings_go_to_the_logger)
{
    Rig r;
    CapturePrint log;
    r.radar->setLogger(&log); // LOG_WARN by default
    r.deliver(Bytes{ 0xF4, 0x22 }); // a false start -> rejected
    CHECK((log.text.find("Sync!") != std::string::npos) == WARNINGS_COMPILED_IN);
    log.text.clear();
    r.sim.mute = true;
    r.radar->reqFirmwareVersion(); // no answer -> timeout warning
    CHECK((log.text.find("TimeOut") != std::string::npos) == WARNINGS_COMPILED_IN);
}

TEST(log_level_filters_and_logger_can_be_removed)
{
    Rig r;
    CapturePrint log;
    r.radar->setLogger(&log, R::LOG_ERROR); // warnings are not printed
    r.deliver(Bytes{ 0xF4, 0x22 });
    CHECK(log.text.empty());
    r.radar->setLogger(&log, R::LOG_WARN);
    r.deliver(Bytes{ 0xF4, 0x22 });
    CHECK(!log.text.empty() == WARNINGS_COMPILED_IN);
    log.text.clear();
    r.radar->setLogger(nullptr);
    r.deliver(Bytes{ 0xF4, 0x22 });
    CHECK(log.text.empty());
    CHECK(r.radar->logger() == nullptr);
}

TEST(frame_dumps_only_when_compiled_in_and_enabled)
{
    Rig r;
    CapturePrint log;
    r.radar->setLogger(&log, R::LOG_WARN);
    r.radar->reqFirmwareVersion();
    CHECK(log.text.find(">>[") == std::string::npos); // LOG_WARN: no dumps
    r.radar->setLogger(&log, R::LOG_FRAMES);
    r.radar->reqFirmwareVersion();
#if HLK_LD2410_LOG_LEVEL >= 7
    CHECK(log.text.find(">>[fdfcfbfa0400ff00010004030201]") != std::string::npos); // enable config mode, as sent
    CHECK(log.text.find("<<[fdfcfbfa") != std::string::npos);
#else
    CHECK(log.text.find(">>[") == std::string::npos); // not compiled in (_LOG_LEVEL < 7)
#endif
}

int main()
{
    return testing::runAll();
}
