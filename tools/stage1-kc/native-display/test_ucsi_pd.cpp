// SPDX-License-Identifier: MIT
// Host tests (ASan/UBSan) for UCSI v1.2 USB-C PD contract state machine and
// USB PD 3.0 RDO/PDO adapter decoding (X1EUcsi.h).
#include "X1EUcsi.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace x1e_batt;

static int gFailures = 0;
#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        ++gFailures; \
    } \
} while (0)

static uint32_t makeFixedPdo(uint32_t voltageMv, uint32_t maxCurrentMa)
{
    return (((voltageMv / 50u) & 0x3FFu) << 10) | ((maxCurrentMa / 10u) & 0x3FFu);
}

static uint32_t makeBatteryPdo(uint32_t minMv, uint32_t maxMv, uint32_t maxMw)
{
    return (1u << 30) | (((maxMv / 50u) & 0x3FFu) << 20) |
           (((minMv / 50u) & 0x3FFu) << 10) | ((maxMw / 250u) & 0x3FFu);
}

static uint32_t makeVariablePdo(uint32_t minMv, uint32_t maxMv, uint32_t maxCurrentMa)
{
    return (2u << 30) | (((maxMv / 50u) & 0x3FFu) << 20) |
           (((minMv / 50u) & 0x3FFu) << 10) | ((maxCurrentMa / 10u) & 0x3FFu);
}

static uint32_t makePpsApdo(uint32_t minMv, uint32_t maxMv, uint32_t maxCurrentMa)
{
    return (3u << 30) | (((maxMv / 100u) & 0xFFu) << 17) |
           (((minMv / 100u) & 0xFFu) << 8) | ((maxCurrentMa / 50u) & 0x7Fu);
}

static uint32_t makeFixedRdo(uint32_t objPos, uint32_t opCurrentMa, uint32_t maxCurrentMa)
{
    return ((objPos & 0x0Fu) << 28) | (((opCurrentMa / 10u) & 0x3FFu) << 10) |
           ((maxCurrentMa / 10u) & 0x3FFu);
}

static uint32_t makeBatteryRdo(uint32_t objPos, uint32_t opMw, uint32_t maxMw)
{
    return ((objPos & 0x0Fu) << 28) | (((opMw / 250u) & 0x3FFu) << 10) |
           ((maxMw / 250u) & 0x3FFu);
}

static uint32_t makePpsRdo(uint32_t objPos, uint32_t outVoltageMv, uint32_t opCurrentMa)
{
    return ((objPos & 0x0Fu) << 28) | (((outVoltageMv / 20u) & 0x7FFu) << 9) |
           ((opCurrentMa / 50u) & 0x7Fu);
}

static void putLe16(uint8_t *dst, uint16_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

static void putLe32(uint8_t *dst, uint32_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

struct MockUcsiHarness {
    UcsiSession s{};
    uint8_t pkt[52] = {};

    MockUcsiHarness() {
        pkt[0] = 0x20u;
        pkt[1] = 0x01u;
        s.step = UcsiSession::Version;
    }

    void recv(uint32_t cci, const uint8_t *msg = nullptr, uint32_t msgLen = 0u) {
        std::memset(pkt + 4, 0, sizeof(pkt) - 4u);
        putLe32(pkt + 4, cci | ((msgLen & 0xFFu) << 8));
        if (msg && msgLen) std::memcpy(pkt + 16, msg, msgLen);
        s.writing = false;
        s.reading = true;
        s.received(pkt, sizeof(pkt));
    }

    uint64_t stepSend() {
        UcsiSession::Stage target;
        const uint64_t cmd = s.next(true, target);
        if (cmd) s.sent(target);
        return cmd;
    }

    void bootToStatus(uint8_t numConn, uint32_t capAttr = 0x4046u, uint32_t optFeatures = 0x10u) {
        recv(0u);
        CHECK(stepSend() == 0x01u);
        recv(1u << 27);
        CHECK(stepSend() == 0xdbe70005u);
        recv(UcsiSession::kDone);
        CHECK(stepSend() == UcsiSession::kCommandAck);
        recv(UcsiSession::kAck);
        CHECK(stepSend() == 0x06u);
        uint8_t cap[16] = {};
        putLe32(cap, capAttr);
        cap[4] = numConn;
        cap[5] = static_cast<uint8_t>(optFeatures & 0xFFu);
        cap[6] = static_cast<uint8_t>((optFeatures >> 8) & 0xFFu);
        cap[7] = static_cast<uint8_t>((optFeatures >> 16) & 0xFFu);
        recv(UcsiSession::kDone, cap, 16u);
        CHECK(s.capAttr == capAttr && s.capOptFeatures == optFeatures && s.numConn == numConn);
        CHECK(stepSend() == UcsiSession::kCommandAck);
    }

    static void fillConnStatus(uint8_t out[9], uint16_t change, bool connected,
                               uint8_t pwrOpMode, uint8_t pwrDir, uint32_t rdo,
                               uint8_t partnerType = 1u, uint8_t battChg = 1u) {
        std::memset(out, 0, 9u);
        putLe16(out, change);
        out[2] = static_cast<uint8_t>((pwrOpMode & 0x07u) |
                                      (connected ? 0x08u : 0u) |
                                      ((pwrDir & 1u) << 4));
        out[3] = static_cast<uint8_t>((partnerType & 0x07u) << 5);
        putLe32(out + 4, rdo);
        out[8] = battChg & 0x03u;
    }

    void replyPdos(const uint32_t *pdos, uint32_t count) {
        uint8_t msg[16] = {};
        for (uint32_t i = 0u; i < count && i < 4u; ++i) putLe32(msg + i * 4u, pdos[i]);
        recv(UcsiSession::kDone, msg, count * 4u);
    }
};

static void testPdContractDecoders()
{
    // Fixed 65 W (20 V / 3.25 A)
    const uint32_t pdos65[4] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 3000u),
        makeFixedPdo(15000u, 3000u),
        makeFixedPdo(20000u, 3250u),
    };
    auto c = decodePdContract(makeFixedRdo(4u, 3250u, 3250u), pdos65, 4u);
    CHECK(c.valid && c.isPd && c.voltageMv == 20000u && c.currentMa == 3250u &&
          c.powerMw == 65000u && c.watts == 65u && ucsiPowerTier(c.watts) == 2u);

    // Fixed PDO with sink requesting lower operating current (20 V / 2.25 A = 45 W)
    c = decodePdContract(makeFixedRdo(4u, 2250u, 3250u), pdos65, 4u);
    CHECK(c.valid && c.voltageMv == 20000u && c.currentMa == 2250u &&
          c.maxCurrentMa == 3250u && c.watts == 45u && ucsiPowerTier(c.watts) == 2u);

    // Fixed RDO with 0 operating current falls back to PDO max current
    c = decodePdContract(makeFixedRdo(1u, 0u, 0u), pdos65, 4u);
    CHECK(c.valid && c.voltageMv == 5000u && c.currentMa == 3000u && c.watts == 15u);

    // Battery Supply PDO (12..20 V, 45 W)
    const uint32_t batPdo[1] = { makeBatteryPdo(12000u, 20000u, 60000u) };
    c = decodePdContract(makeBatteryRdo(1u, 45000u, 60000u), batPdo, 1u);
    CHECK(c.valid && c.isPd && c.voltageMv == 20000u && c.powerMw == 45000u &&
          c.currentMa == 2250u && c.watts == 45u);

    // Variable Supply PDO (9..15 V, 3 A)
    const uint32_t varPdo[1] = { makeVariablePdo(9000u, 15000u, 3000u) };
    c = decodePdContract(makeFixedRdo(1u, 2500u, 3000u), varPdo, 1u);
    CHECK(c.valid && c.isPd && c.voltageMv == 15000u && c.currentMa == 2500u && c.watts == 38u);

    // SPR PPS APDO (3.3..21 V, 5 A) requesting 11.00 V / 3.00 A = 33 W
    const uint32_t ppsPdo[5] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 3000u),
        makeFixedPdo(15000u, 3000u),
        makeFixedPdo(20000u, 5000u),
        makePpsApdo(3300u, 21000u, 5000u),
    };
    c = decodePdContract(makePpsRdo(5u, 11000u, 3000u), ppsPdo, 5u);
    CHECK(c.valid && c.isPd && c.voltageMv == 11000u && c.currentMa == 3000u &&
          c.maxCurrentMa == 5000u && c.watts == 33u);

    // Unknown APDO subtype (e.g. subtype=1) is safely rejected
    const uint32_t badApdo[1] = { (3u << 30) | (1u << 28) | 100u };
    CHECK(!decodePdContract(makePpsRdo(1u, 20000u, 3000u), badApdo, 1u).valid);

    // Out-of-range object positions rejected safely
    CHECK(!decodePdContract(makeFixedRdo(0u, 3000u, 3000u), pdos65, 4u).valid);
    CHECK(!decodePdContract(makeFixedRdo(5u, 3000u, 3000u), pdos65, 4u).valid);
    CHECK(!decodePdContract(makeFixedRdo(8u, 3000u, 3000u), pdos65, 4u).valid);

    // Non-PD Sink contracts
    CHECK(decodeNonPdSinkContract(kUcsiPwrOpTc3000).watts == 15u);
    CHECK(decodeNonPdSinkContract(kUcsiPwrOpTc1500).watts == 8u);
    CHECK(decodeNonPdSinkContract(kUcsiPwrOpBc).watts == 8u);
    CHECK(decodeNonPdSinkContract(kUcsiPwrOpDef).watts == 3u);
    CHECK(!decodeNonPdSinkContract(kUcsiPwrOpNone).valid);
}

static void testDualPortBootAndHotplug()
{
    MockUcsiHarness h;
    h.bootToStatus(3u);

    // Port 0: 65 W PD charger (PDO #4 = 20V/3.25A)
    // Port 1: Mac Mini USB4 port (PD 15 W, PDO #1 = 5V/3A)
    // Port 2: Empty
    const uint32_t rdo65 = makeFixedRdo(4u, 3250u, 3250u);
    const uint32_t rdo15 = makeFixedRdo(1u, 3000u, 3000u);
    for (uint8_t p = 0u; p < 3u; ++p) {
        h.recv(UcsiSession::kAck);
        CHECK(h.stepSend() == (0x12u | (uint64_t(p + 1u) << 16)));
        uint8_t st[9] = {};
        if (p == 0u) MockUcsiHarness::fillConnStatus(st, 0u, true, kUcsiPwrOpPd, kUcsiPwrDirSink, rdo65);
        else if (p == 1u) MockUcsiHarness::fillConnStatus(st, 0u, true, kUcsiPwrOpPd, kUcsiPwrDirSink, rdo15);
        h.recv(UcsiSession::kDone, st, 9u);
        CHECK(h.stepSend() == UcsiSession::kCommandAck);
    }

    // Alt modes for connected ports 0 and 1 (2 slots each)
    for (uint8_t p = 0u; p < 2u; ++p) {
        for (uint8_t m = 0u; m < 2u; ++m) {
            h.recv(UcsiSession::kAck);
            CHECK(h.stepSend() == (0x1000cu | (uint64_t(p + 1u) << 24) | (uint64_t(m) << 32)));
            uint8_t modeMsg[6] = {0x01u, 0xFFu, 0x05u, 0x00u, 0x00u, 0x00u};
            h.recv(UcsiSession::kDone, modeMsg, 6u);
            CHECK(h.stepSend() == UcsiSession::kCommandAck);
        }
    }

    // Automatic GET_PDOS for port 0 (offset 0)
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::PdosAck && h.s.index == 0u && h.s.pdoBatch == 0u);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(0u, 0u));
    const uint32_t pdos65[4] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 3000u),
        makeFixedPdo(15000u, 3000u),
        makeFixedPdo(20000u, 3250u),
    };
    h.replyPdos(pdos65, 4u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);

    // Automatic GET_PDOS for port 1 (offset 0, returns 2 PDOs)
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::PdosAck && h.s.index == 1u && h.s.pdoBatch == 0u);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(1u, 0u));
    const uint32_t pdos15[2] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 1500u),
    };
    h.replyPdos(pdos15, 2u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);

    // Done -> Idle
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle);
    CHECK(h.s.pdoQueries == 2u && h.s.pdoErrors == 0u);

    auto table = buildAdapterTable(h.s);
    CHECK(table.count == 2u && table.bestIndex == 0u);
    CHECK(table.entries[0].portIndex == 0u && table.entries[0].voltageMv == 20000u &&
          table.entries[0].currentMa == 3250u && table.entries[0].watts == 65u);
    CHECK(table.entries[1].portIndex == 1u && table.entries[1].voltageMv == 5000u &&
          table.entries[1].currentMa == 3000u && table.entries[1].watts == 15u);

    // Renegotiate port 0 from PDO #4 (20V/3.25A) to PDO #2 (9V/3A = 27W) without re-fetching PDOs
    const uint32_t queriesBefore = h.s.pdoQueries;
    h.recv(UcsiSession::kAck | (1u << 1));
    CHECK(h.stepSend() == (0x12u | (1ULL << 16)));
    uint8_t st[9] = {};
    MockUcsiHarness::fillConnStatus(st, kUcsiChangeNegPowerLevel, true, kUcsiPwrOpPd,
                                    kUcsiPwrDirSink, makeFixedRdo(2u, 3000u, 3000u));
    h.recv(UcsiSession::kDone | (1u << 1), st, 9u);
    CHECK(h.stepSend() == UcsiSession::kChangeAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle && h.s.pdoQueries == queriesBefore);
    auto tableReneg = buildAdapterTable(h.s);
    CHECK(!tableReneg.equals(table));
    CHECK(tableReneg.entries[0].voltageMv == 9000u && tableReneg.entries[0].watts == 27u);

    // Unplug port 0 -> BestAdapterIndex drops cleanly to Mac Mini 15 W on port 1
    h.recv(UcsiSession::kAck | (1u << 1));
    CHECK(h.stepSend() == (0x12u | (1ULL << 16)));
    MockUcsiHarness::fillConnStatus(st, kUcsiChangeConnect, false, kUcsiPwrOpNone, kUcsiPwrDirSink, 0u);
    h.recv(UcsiSession::kDone | (1u << 1), st, 9u);
    CHECK(h.stepSend() == UcsiSession::kChangeAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle);
    auto tableUnplug = buildAdapterTable(h.s);
    CHECK(tableUnplug.count == 1u && tableUnplug.bestIndex == 0u &&
          tableUnplug.entries[0].portIndex == 1u && tableUnplug.entries[0].watts == 15u);

    // Hotplug 100 W GaN charger on port 2 selecting PDO #5 (20V/5A) -> 2 GET_PDOS batches (offset 0 & 4)
    h.recv(UcsiSession::kAck | (3u << 1));
    CHECK(h.stepSend() == (0x12u | (3ULL << 16)));
    MockUcsiHarness::fillConnStatus(st, kUcsiChangeConnect, true, kUcsiPwrOpPd,
                                    kUcsiPwrDirSink, makeFixedRdo(5u, 5000u, 5000u));
    h.recv(UcsiSession::kDone | (3u << 1), st, 9u);
    CHECK(h.stepSend() == UcsiSession::kChangeAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::PdosAck && h.s.index == 2u && h.s.pdoBatch == 0u);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(2u, 0u));
    const uint32_t ganBatch0[4] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 3000u),
        makeFixedPdo(12000u, 3000u),
        makeFixedPdo(15000u, 3000u),
    };
    h.replyPdos(ganBatch0, 4u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::PdosAck && h.s.index == 2u && h.s.pdoBatch == 1u);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(2u, 1u));
    const uint32_t ganBatch1[2] = {
        makeFixedPdo(20000u, 5000u),
        makePpsApdo(3300u, 21000u, 5000u),
    };
    h.replyPdos(ganBatch1, 2u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle);

    auto table100 = buildAdapterTable(h.s);
    CHECK(table100.count == 2u && table100.bestIndex == 1u);
    CHECK(table100.entries[1].portIndex == 2u && table100.entries[1].voltageMv == 20000u &&
          table100.entries[1].currentMa == 5000u && table100.entries[1].watts == 100u &&
          table100.entries[1].powerTier == 3u);
}

static void testNonFatalPdoFailureAndDelayedRetry()
{
    MockUcsiHarness h;
    h.bootToStatus(3u);

    // Port 0: PD Sink (firmware temporarily rejects GET_PDOS -> UCSI_DELAY_DEVICE_PDOS case)
    // Port 1: Source (laptop powering external USB-C SSD -> must NOT query PDOs or list as charger)
    // Port 2: Non-PD Type-C 3.0 A Sink -> 15 W immediately with zero GET_PDOS
    for (uint8_t p = 0u; p < 3u; ++p) {
        h.recv(UcsiSession::kAck);
        CHECK(h.stepSend() == (0x12u | (uint64_t(p + 1u) << 16)));
        uint8_t st[9] = {};
        if (p == 0u) MockUcsiHarness::fillConnStatus(st, 0u, true, kUcsiPwrOpPd, kUcsiPwrDirSink, makeFixedRdo(4u, 3250u, 3250u));
        else if (p == 1u) MockUcsiHarness::fillConnStatus(st, 0u, true, kUcsiPwrOpPd, kUcsiPwrDirSource, makeFixedRdo(1u, 1500u, 1500u));
        else MockUcsiHarness::fillConnStatus(st, 0u, true, kUcsiPwrOpTc3000, kUcsiPwrDirSink, 0u);
        h.recv(UcsiSession::kDone, st, 9u);
        CHECK(h.stepSend() == UcsiSession::kCommandAck);
    }

    // Alt modes for all 3 connected ports
    for (uint8_t p = 0u; p < 3u; ++p) {
        for (uint8_t m = 0u; m < 2u; ++m) {
            h.recv(UcsiSession::kAck);
            CHECK(h.stepSend() == (0x1000cu | (uint64_t(p + 1u) << 24) | (uint64_t(m) << 32)));
            uint8_t modeMsg[6] = {};
            h.recv(UcsiSession::kDone, modeMsg, 6u);
            CHECK(h.stepSend() == UcsiSession::kCommandAck);
        }
    }

    // Port 0 GET_PDOS returns CCI.Error (1<<30): MUST be non-fatal and move cleanly to Idle!
    h.recv(UcsiSession::kAck);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(0u, 0u));
    h.recv(UcsiSession::kDone | (1u << 30));
    CHECK(h.s.step == UcsiSession::Pdos && h.s.conn[0].pdoFailed && h.s.pdoErrors == 1u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle);
    CHECK(h.s.pdoQueries == 1u); // Port 1 (Source) & Port 2 (non-PD) skipped

    // Adapter table still reports Port 2 (15 W Type-C 3.0 A) cleanly and ignores Source Port 1
    auto table = buildAdapterTable(h.s);
    CHECK(table.count == 1u && table.entries[0].portIndex == 2u && !table.entries[0].isPd &&
          table.entries[0].voltageMv == 5000u && table.entries[0].currentMa == 3000u &&
          table.entries[0].watts == 15u);

    // Delayed Negotiated Power Level Change on Port 0 retries GET_PDOS and succeeds!
    h.recv(UcsiSession::kAck | (1u << 1));
    CHECK(h.stepSend() == (0x12u | (1ULL << 16)));
    uint8_t st[9] = {};
    MockUcsiHarness::fillConnStatus(st, kUcsiChangeNegPowerLevel, true, kUcsiPwrOpPd,
                                    kUcsiPwrDirSink, makeFixedRdo(4u, 3250u, 3250u));
    h.recv(UcsiSession::kDone | (1u << 1), st, 9u);
    CHECK(h.stepSend() == UcsiSession::kChangeAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::PdosAck && h.s.index == 0u);
    CHECK(h.stepSend() == UcsiSession::buildGetPdosCmd(0u, 0u));
    const uint32_t pdos65[4] = {
        makeFixedPdo(5000u, 3000u),
        makeFixedPdo(9000u, 3000u),
        makeFixedPdo(15000u, 3000u),
        makeFixedPdo(20000u, 3250u),
    };
    h.replyPdos(pdos65, 4u);
    CHECK(h.stepSend() == UcsiSession::kCommandAck);
    h.recv(UcsiSession::kAck);
    CHECK(h.s.step == UcsiSession::Idle);

    auto tableAfter = buildAdapterTable(h.s);
    CHECK(tableAfter.count == 2u && tableAfter.bestIndex == 0u &&
          tableAfter.entries[0].portIndex == 0u && tableAfter.entries[0].watts == 65u);
}

int main()
{
    testPdContractDecoders();
    testDualPortBootAndHotplug();
    testNonFatalPdoFailureAndDelayedRetry();
    if (gFailures) {
        std::fprintf(stderr, "%d failure(s)\n", gFailures);
        return 1;
    }
    std::printf("ucsi-pd: ok\n");
    return 0;
}
