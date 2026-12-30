// SPDX-License-Identifier: MIT
// Clean-room USB Type-C UCSI v1.2 session state machine and USB PD 3.0 RDO/PDO
// power-contract decoder (UCSI v1.2 §§4.5–4.6, USB PD 3.0 §§6.4.1.2 & 6.4.2).
// Host-tested without IOKit; consumed by X1EBattery.h and X1EGopDisplay.cpp.
#pragma once

#include <stdint.h>

namespace x1e_batt {

static constexpr uint8_t kUcsiPwrOpNone   = 0u;
static constexpr uint8_t kUcsiPwrOpDef    = 1u; // USB Default Current (5 V / 0.5 A)
static constexpr uint8_t kUcsiPwrOpBc     = 2u; // Battery Charging 1.2 (5 V / 1.5 A)
static constexpr uint8_t kUcsiPwrOpPd     = 3u; // USB Power Delivery explicit contract
static constexpr uint8_t kUcsiPwrOpTc1500 = 4u; // USB Type-C Current 1.5 A (5 V / 1.5 A)
static constexpr uint8_t kUcsiPwrOpTc3000 = 5u; // USB Type-C Current 3.0 A (5 V / 3.0 A)

static constexpr uint8_t kUcsiPwrDirSink   = 0u; // Consumer (charging laptop)
static constexpr uint8_t kUcsiPwrDirSource = 1u; // Provider (powering external device)

static constexpr uint16_t kUcsiChangeExtSupply     = 1u << 1;
static constexpr uint16_t kUcsiChangePwrOpMode     = 1u << 2;
static constexpr uint16_t kUcsiChangeProviderCaps  = 1u << 5;
static constexpr uint16_t kUcsiChangeNegPowerLevel = 1u << 6;
static constexpr uint16_t kUcsiChangePwrDir        = 1u << 12;
static constexpr uint16_t kUcsiChangeConnect       = 1u << 14;

static constexpr uint8_t kUcsiMaxPorts = 3u;
static constexpr uint8_t kUcsiMaxPdos  = 7u;

struct UcsiPowerContract {
    bool valid;
    bool isPd;
    uint8_t pwrOpMode;
    uint32_t voltageMv;
    uint32_t currentMa;
    uint32_t maxCurrentMa;
    uint32_t powerMw;
    uint32_t watts;
};

static inline uint32_t ucsiRoundWatts(uint64_t powerMw)
{
    if (powerMw == 0ULL) return 0u;
    const uint64_t rounded = (powerMw + 500ULL) / 1000ULL;
    return rounded == 0ULL ? 1u : static_cast<uint32_t>(rounded);
}

static inline uint8_t ucsiPowerTier(uint32_t watts)
{
    if (watts >= 90u) return 3u;
    if (watts >= 45u) return 2u;
    if (watts >= 15u) return 1u;
    return 0u;
}

// Decode a USB PD 3.0 RDO against the partner's Source Capabilities PDO table.
static inline UcsiPowerContract decodePdContract(uint32_t rdo, const uint32_t *srcPdos, uint8_t srcPdoCount)
{
    UcsiPowerContract out = {};
    out.pwrOpMode = kUcsiPwrOpPd;
    const uint8_t objPos = static_cast<uint8_t>((rdo >> 28) & 0x0Fu);
    if (!srcPdos || objPos < 1u || objPos > srcPdoCount || objPos > kUcsiMaxPdos)
        return out;

    const uint32_t pdo = srcPdos[objPos - 1u];
    const uint32_t pdoType = (pdo >> 30) & 0x03u;
    uint32_t voltageMv = 0u;
    uint32_t currentMa = 0u;
    uint32_t maxCurrentMa = 0u;
    uint64_t powerMw = 0ULL;

    if (pdoType == 0u) {
        // Fixed Supply PDO: voltage [19:10] * 50 mV, max current [9:0] * 10 mA.
        // Fixed RDO: operating current [19:10] * 10 mA, max operating current [9:0] * 10 mA.
        voltageMv = ((pdo >> 10) & 0x3FFu) * 50u;
        const uint32_t pdoMaxMa = (pdo & 0x3FFu) * 10u;
        const uint32_t rdoOpMa  = ((rdo >> 10) & 0x3FFu) * 10u;
        const uint32_t rdoMaxMa = (rdo & 0x3FFu) * 10u;
        currentMa = rdoOpMa ? rdoOpMa : pdoMaxMa;
        maxCurrentMa = rdoMaxMa ? rdoMaxMa : (pdoMaxMa ? pdoMaxMa : currentMa);
        powerMw = (static_cast<uint64_t>(voltageMv) * static_cast<uint64_t>(currentMa)) / 1000ULL;
    } else if (pdoType == 1u) {
        // Battery Supply PDO: minV [19:10] * 50 mV, maxV [29:20] * 50 mV, maxP [9:0] * 250 mW.
        // Battery RDO: operating power [19:10] * 250 mW, max operating power [9:0] * 250 mW.
        const uint32_t minMv = ((pdo >> 10) & 0x3FFu) * 50u;
        const uint32_t maxMv = ((pdo >> 20) & 0x3FFu) * 50u;
        voltageMv = maxMv ? maxMv : minMv;
        const uint64_t rdoOpMw  = static_cast<uint64_t>((rdo >> 10) & 0x3FFu) * 250ULL;
        const uint64_t pdoMaxMw = static_cast<uint64_t>(pdo & 0x3FFu) * 250ULL;
        const uint64_t rdoMaxMw = static_cast<uint64_t>(rdo & 0x3FFu) * 250ULL;
        powerMw = rdoOpMw ? rdoOpMw : pdoMaxMw;
        if (voltageMv > 0u) {
            currentMa = static_cast<uint32_t>((powerMw * 1000ULL) / voltageMv);
            const uint64_t maxMw = rdoMaxMw ? rdoMaxMw : (pdoMaxMw ? pdoMaxMw : powerMw);
            maxCurrentMa = static_cast<uint32_t>((maxMw * 1000ULL) / voltageMv);
        }
    } else if (pdoType == 2u) {
        // Variable Supply (non-Battery) PDO: minV [19:10] * 50 mV, maxV [29:20] * 50 mV, maxI [9:0] * 10 mA.
        const uint32_t minMv = ((pdo >> 10) & 0x3FFu) * 50u;
        const uint32_t maxMv = ((pdo >> 20) & 0x3FFu) * 50u;
        voltageMv = maxMv ? maxMv : minMv;
        const uint32_t pdoMaxMa = (pdo & 0x3FFu) * 10u;
        const uint32_t rdoOpMa  = ((rdo >> 10) & 0x3FFu) * 10u;
        const uint32_t rdoMaxMa = (rdo & 0x3FFu) * 10u;
        currentMa = rdoOpMa ? rdoOpMa : pdoMaxMa;
        maxCurrentMa = rdoMaxMa ? rdoMaxMa : (pdoMaxMa ? pdoMaxMa : currentMa);
        powerMw = (static_cast<uint64_t>(voltageMv) * static_cast<uint64_t>(currentMa)) / 1000ULL;
    } else {
        // Augmented PDO (APDO): subtype [29:28] == 0 is SPR PPS.
        // PPS RDO: output voltage [19:9] * 20 mV, operating current [6:0] * 50 mA.
        const uint32_t apdoSub = (pdo >> 28) & 0x03u;
        if (apdoSub != 0u) return out;
        voltageMv = ((rdo >> 9) & 0x7FFu) * 20u;
        currentMa = (rdo & 0x7Fu) * 50u;
        const uint32_t pdoMaxMa = (pdo & 0x7Fu) * 50u;
        maxCurrentMa = pdoMaxMa ? pdoMaxMa : currentMa;
        powerMw = (static_cast<uint64_t>(voltageMv) * static_cast<uint64_t>(currentMa)) / 1000ULL;
    }

    if (voltageMv == 0u || currentMa == 0u || powerMw == 0ULL)
        return out;

    out.valid = true;
    out.isPd = true;
    out.voltageMv = voltageMv;
    out.currentMa = currentMa;
    out.maxCurrentMa = maxCurrentMa;
    out.powerMw = static_cast<uint32_t>(powerMw > 0xFFFFFFFFULL ? 0xFFFFFFFFULL : powerMw);
    out.watts = ucsiRoundWatts(powerMw);
    return out;
}

static inline UcsiPowerContract decodeNonPdSinkContract(uint8_t pwrOpMode)
{
    UcsiPowerContract out = {};
    out.pwrOpMode = pwrOpMode;
    uint32_t ma = 0u;
    switch (pwrOpMode) {
    case kUcsiPwrOpDef:    ma = 500u;  break;
    case kUcsiPwrOpBc:     ma = 1500u; break;
    case kUcsiPwrOpTc1500: ma = 1500u; break;
    case kUcsiPwrOpTc3000: ma = 3000u; break;
    default: return out;
    }
    out.valid = true;
    out.isPd = false;
    out.voltageMv = 5000u;
    out.currentMa = ma;
    out.maxCurrentMa = ma;
    out.powerMw = (5000u * ma) / 1000u;
    out.watts = ucsiRoundWatts(out.powerMw);
    return out;
}

struct UcsiConnSnap {
    bool connected;
    uint8_t partnerFlags;
    uint8_t partnerType;
    uint8_t pwrOpMode;
    uint8_t pwrDir;
    uint8_t battChgStatus;
    uint8_t srcPdoCount;
    bool pdoFetched;
    bool pdoFailed;
    uint16_t statusChange;
    uint16_t altSvid[2];
    uint32_t altMid[2];
    uint32_t rdo;
    uint32_t srcPdo[kUcsiMaxPdos];
    UcsiPowerContract power;

    uint8_t rdoObjPos() const { return static_cast<uint8_t>((rdo >> 28) & 0x0Fu); }

    bool needsPdoBatch(uint8_t batch) const {
        if (!connected || pwrDir != kUcsiPwrDirSink || pwrOpMode != kUcsiPwrOpPd)
            return false;
        const uint8_t pos = rdoObjPos();
        if (pos < 1u || pos > kUcsiMaxPdos) return false;
        if (pdoFailed || pdoFetched) return false;
        if (batch == 0u) return srcPdoCount == 0u;
        if (batch == 1u) return pos > 4u && srcPdoCount == 4u;
        return false;
    }

    void clearPdos() {
        srcPdoCount = 0u;
        pdoFetched = false;
        pdoFailed = false;
        for (uint8_t i = 0u; i < kUcsiMaxPdos; ++i) srcPdo[i] = 0u;
    }

    void recomputePower() {
        if (!connected || pwrDir != kUcsiPwrDirSink) {
            power = {};
            return;
        }
        if (pwrOpMode == kUcsiPwrOpPd) {
            power = decodePdContract(rdo, srcPdo, srcPdoCount);
        } else {
            power = decodeNonPdSinkContract(pwrOpMode);
        }
    }
};

struct UcsiAdapterEntry {
    uint8_t portIndex;
    uint8_t pwrOpMode;
    uint8_t powerTier;
    bool isPd;
    uint32_t voltageMv;
    uint32_t currentMa;
    uint32_t maxCurrentMa;
    uint32_t powerMw;
    uint32_t watts;

    bool equals(const UcsiAdapterEntry &o) const {
        return portIndex == o.portIndex &&
               pwrOpMode == o.pwrOpMode &&
               powerTier == o.powerTier &&
               isPd == o.isPd &&
               voltageMv == o.voltageMv &&
               currentMa == o.currentMa &&
               maxCurrentMa == o.maxCurrentMa &&
               powerMw == o.powerMw &&
               watts == o.watts;
    }
};

struct UcsiAdapterTable {
    uint8_t count;
    uint8_t bestIndex;
    UcsiAdapterEntry entries[kUcsiMaxPorts];

    bool equals(const UcsiAdapterTable &o) const {
        if (count != o.count || bestIndex != o.bestIndex) return false;
        for (uint8_t i = 0u; i < count && i < kUcsiMaxPorts; ++i) {
            if (!entries[i].equals(o.entries[i])) return false;
        }
        return true;
    }
};

struct UcsiSession {
    enum Stage : uint8_t {
        Start, Version, Reset, Enable, EnableAck, Capability, StatusAck,
        Status, ModesAck, Modes, PdosAck, Pdos, Idle, Failed, Change, ChangeAck
    };
    static constexpr uint32_t kBusy = 1u << 28;
    static constexpr uint32_t kAck = 1u << 29;
    static constexpr uint32_t kDone = 1u << 31;
    static constexpr uint32_t kFailure = (1u << 30) | (1u << 25);
    static constexpr uint64_t kCommandAck = 0x20004;
    static constexpr uint64_t kChangeAck = 0x30004;

    Stage step;
    uint8_t index;
    uint8_t numConn;
    uint8_t pdoBatch;
    bool pdoSingle;
    uint16_t version;
    uint32_t cci;
    uint32_t rxLen;
    uint32_t notifies;
    uint32_t capAttr;
    uint32_t capOptFeatures;
    uint32_t changes;
    uint32_t pdoQueries;
    uint32_t pdoErrors;
    UcsiConnSnap conn[kUcsiMaxPorts];
    bool reading;
    bool writing;
    bool notified;
    uint64_t deadline;

    bool active() const { return step != Idle && step != Failed && step != Start; }
    uint32_t connector() const { return (cci >> 1) & 127u; }
    bool indicated() const { return connector() && connector() <= numConn; }
    bool timedOut(bool enabled, uint64_t now) const {
        return deadline && now >= deadline && (reading || writing || (enabled && active()));
    }

    static uint64_t buildGetPdosCmd(uint8_t portIndex, uint8_t batch) {
        // UCSI v1.2 Table 4-30 GET_PDOS (0x10):
        //   [7:0]=0x10, [22:16]=connector (1-based), [23]=Partner(1),
        //   [31:24]=offset (0 or 4), [33:32]=num_pdos-1 (3 -> up to 4 PDOs), [34]=Source(1).
        return 0x10ULL
            | (static_cast<uint64_t>(portIndex + 1u) << 16)
            | (1ULL << 23)
            | (static_cast<uint64_t>(batch * 4u) << 24)
            | (3ULL << 32)
            | (1ULL << 34);
    }

    void advancePdos() {
        if (pdoSingle) {
            if (index < numConn && conn[index].needsPdoBatch(pdoBatch)) return;
            if (pdoBatch == 0u && index < numConn && conn[index].needsPdoBatch(1u)) {
                pdoBatch = 1u;
                return;
            }
            pdoSingle = false;
            pdoBatch = 0u;
            step = Idle;
            return;
        }
        while (index < numConn) {
            if (conn[index].needsPdoBatch(pdoBatch)) return;
            if (pdoBatch == 0u && conn[index].needsPdoBatch(1u)) {
                pdoBatch = 1u;
                return;
            }
            ++index;
            pdoBatch = 0u;
        }
        step = Idle;
    }

    uint64_t next(bool enabled, Stage &target) const {
        target = step;
        if (!enabled || reading || writing || step == Start || step == Failed || (cci & kBusy))
            return 0;
        const bool done = (cci & kDone) != 0;
        const bool ack = (cci & kAck) != 0;
        switch (step) {
        case Version:
            if (version != 0x120) return 0;
            target = Reset;
            return 0x01;
        case Reset:
            if (!(cci & (1u << 27))) return 0;
            target = Enable;
            return 0xdbe70005u;
        case Enable:
            if (!done) return 0;
            target = EnableAck;
            return kCommandAck;
        case EnableAck:
            if (!ack) return 0;
            target = Capability;
            return 0x06;
        case Capability:
            if (!done) return 0;
            target = numConn ? StatusAck : Failed;
            return kCommandAck;
        case StatusAck:
            if (!ack) return 0;
            target = Status;
            return 0x12u | ((index + 1u) << 16);
        case Status:
        case Change:
            if (!done) return 0;
            target = step == Change ? ChangeAck : (index + 1u < numConn ? StatusAck : ModesAck);
            return connector() == index + 1u ? kChangeAck : kCommandAck;
        case ModesAck:
            if (!ack) return 0;
            target = Modes;
            return 0x1000cu | ((index / 2u + 1u) << 24) | (uint64_t(index % 2u) << 32);
        case Modes:
            if (!done) return 0;
            target = ModesAck;
            return kCommandAck;
        case PdosAck:
            if (!ack || index >= numConn) return 0;
            target = Pdos;
            return buildGetPdosCmd(index, pdoBatch);
        case Pdos:
            if (!done) return 0;
            target = PdosAck;
            return kCommandAck;
        case Idle:
            if (!indicated()) return 0;
            target = Change;
            return 0x12u | (connector() << 16);
        default:
            return 0;
        }
    }

    void sent(Stage target) {
        if (target == Change) index = static_cast<uint8_t>(connector() - 1u);
        if (step == Status) index = target == ModesAck ? 0u : index + 1u;
        if (step == Modes) ++index;
        if (step == Change) ++changes;
        if (target == Pdos) ++pdoQueries;
        step = target;
        cci = 0;
        writing = true;
    }

    void received(const uint8_t *buf, uint32_t length) {
        if (!reading || step == Failed) return;
        reading = false;
        rxLen = length + 12u;
        if (!buf || length != 52u || buf[48] || buf[49] || buf[50] || buf[51]) {
            step = Failed;
            return;
        }
        version = uint16_t(buf[0]) | (uint16_t(buf[1]) << 8);
        cci = uint32_t(buf[4]) | (uint32_t(buf[5]) << 8) | (uint32_t(buf[6]) << 16) | (uint32_t(buf[7]) << 24);
        if (cci & kBusy) {
            if (step == Idle) notified = true;
            return;
        }
        if (step == ModesAck && (cci & kAck)) {
            while (index < 2u * numConn && !conn[index / 2u].connected) index += 2u;
            if (index >= 2u * numConn) {
                step = PdosAck;
                index = 0u;
                pdoBatch = 0u;
                pdoSingle = false;
                advancePdos();
            }
        } else if (step == ChangeAck && (cci & kAck)) {
            step = PdosAck;
            pdoBatch = 0u;
            pdoSingle = true;
            advancePdos();
        } else if (step == PdosAck && (cci & kAck)) {
            advancePdos();
        }
        if (!(cci & kDone)) return;
        if (cci & kFailure) {
            // Non-fatal GET_PDOS rejection: mark port failed so next() ACKs and moves on.
            if (step == Pdos && index < numConn) {
                ++pdoErrors;
                conn[index].pdoFailed = true;
                conn[index].recomputePower();
            }
            return;
        }
        const uint8_t *msg = buf + 16;
        const uint32_t size = (cci >> 8) & 255u;
        if (size > 16u || ((step == Status || step == Change) && size < 4u)) {
            step = Failed;
            return;
        }
        if (step == Capability && size >= 5u) {
            capAttr = uint32_t(msg[0]) | (uint32_t(msg[1]) << 8) | (uint32_t(msg[2]) << 16) | (uint32_t(msg[3]) << 24);
            const uint8_t rawConn = msg[4] & 0x7Fu;
            numConn = rawConn <= kUcsiMaxPorts ? rawConn : 0u;
            if (size >= 8u) {
                capOptFeatures = uint32_t(msg[5]) | (uint32_t(msg[6]) << 8) | (uint32_t(msg[7]) << 16);
            }
        } else if ((step == Status || step == Change) && index < numConn && size >= 4u) {
            auto &port = conn[index];
            const bool wasConnected = port.connected;
            const uint8_t prevMode = port.pwrOpMode;
            const uint8_t prevDir = port.pwrDir;
            const uint16_t statusChange = uint16_t(msg[0]) | (uint16_t(msg[1]) << 8);
            const bool nowConnected = (msg[2] & 8u) != 0u;
            if (!nowConnected) {
                port = {};
                return;
            }
            port.connected = true;
            port.statusChange = statusChange;
            port.pwrOpMode = msg[2] & 0x07u;
            port.pwrDir = (msg[2] >> 4) & 1u;
            port.partnerFlags = static_cast<uint8_t>((msg[2] >> 5) | (msg[3] << 3));
            port.partnerType = msg[3] >> 5;
            if (size >= 8u) {
                port.rdo = uint32_t(msg[4]) | (uint32_t(msg[5]) << 8) |
                           (uint32_t(msg[6]) << 16) | (uint32_t(msg[7]) << 24);
            } else {
                port.rdo = 0u;
            }
            port.battChgStatus = size >= 9u ? (msg[8] & 0x03u) : 0u;

            const bool capChanged = !wasConnected ||
                (statusChange & (kUcsiChangeConnect | kUcsiChangeProviderCaps |
                                 kUcsiChangePwrOpMode | kUcsiChangePwrDir)) != 0u ||
                prevMode != port.pwrOpMode || prevDir != port.pwrDir;
            if (capChanged || (port.pdoFailed && (statusChange & kUcsiChangeNegPowerLevel) != 0u)) {
                port.clearPdos();
            } else if (port.pwrOpMode == kUcsiPwrOpPd && port.pwrDir == kUcsiPwrDirSink &&
                       port.rdoObjPos() > port.srcPdoCount && port.srcPdoCount == 4u) {
                // RDO switched to PDO 5..7 after only batch 0 was cached; allow batch 1 fetch.
                port.pdoFetched = false;
            }
            port.recomputePower();
        } else if (step == Modes && index < 2u * numConn && size >= 6u) {
            auto &port = conn[index / 2u];
            port.altSvid[index % 2u] = uint16_t(msg[0]) | (uint16_t(msg[1]) << 8);
            port.altMid[index % 2u] = uint32_t(msg[2]) | (uint32_t(msg[3]) << 8) |
                                      (uint32_t(msg[4]) << 16) | (uint32_t(msg[5]) << 24);
        } else if (step == Pdos && index < numConn) {
            auto &port = conn[index];
            const uint32_t count = size / 4u;
            const uint8_t base = static_cast<uint8_t>(pdoBatch * 4u);
            for (uint32_t i = 0u; i < count && (base + i) < kUcsiMaxPdos; ++i) {
                const uint32_t off = i * 4u;
                port.srcPdo[base + i] = uint32_t(msg[off]) | (uint32_t(msg[off + 1u]) << 8) |
                                        (uint32_t(msg[off + 2u]) << 16) | (uint32_t(msg[off + 3u]) << 24);
            }
            const uint8_t end = static_cast<uint8_t>(base + count > kUcsiMaxPdos ? kUcsiMaxPdos : base + count);
            if (end > port.srcPdoCount) port.srcPdoCount = end;
            if (pdoBatch >= 1u || count < 4u || port.rdoObjPos() <= 4u) {
                port.pdoFetched = true;
            }
            port.recomputePower();
        }
    }
};

static inline UcsiAdapterTable buildAdapterTable(const UcsiSession &ucsi)
{
    UcsiAdapterTable table = {};
    const uint8_t limit = ucsi.numConn <= kUcsiMaxPorts ? ucsi.numConn : kUcsiMaxPorts;
    for (uint8_t p = 0u; p < limit; ++p) {
        const auto &c = ucsi.conn[p];
        if (!c.connected || c.pwrDir != kUcsiPwrDirSink || !c.power.valid)
            continue;
        auto &e = table.entries[table.count];
        e.portIndex = p;
        e.pwrOpMode = c.power.pwrOpMode;
        e.isPd = c.power.isPd;
        e.voltageMv = c.power.voltageMv;
        e.currentMa = c.power.currentMa;
        e.maxCurrentMa = c.power.maxCurrentMa;
        e.powerMw = c.power.powerMw;
        e.watts = c.power.watts;
        e.powerTier = ucsiPowerTier(e.watts);
        if (table.count == 0u) {
            table.bestIndex = 0u;
        } else {
            const auto &best = table.entries[table.bestIndex];
            if (e.powerMw > best.powerMw || (e.powerMw == best.powerMw && e.isPd && !best.isPd)) {
                table.bestIndex = table.count;
            }
        }
        ++table.count;
    }
    return table;
}

} // namespace x1e_batt
