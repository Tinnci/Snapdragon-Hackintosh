// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for X1EPcieAspmPolicy.h (ASan/UBSan, C++17).
// Exercises capability discovery, PCIe 5.0 timing math, strict register
// write ordering, LTR fallback, PARF LTSSM decoding, and fault-injection
// auto-rollback on simulated 4 KiB RP + 4 KiB EP PCIe config spaces.

#include "X1EPcieAspmPolicy.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <vector>

namespace {

struct WriteRec {
    bool     is_rp;
    uint32_t off;
    uint32_t width;
    uint32_t val;
    bool     aspm_was_enabled;
};

struct MockCfg {
    uint8_t                 buf[X1E_PCI_CFG_SPACE_BYTES] = {};
    bool                    is_rp = false;
    bool                    inject_link_drop_on_ep_l1 = false;
    bool                    inject_ep_dead_on_ep_l1 = false;
    MockCfg                *peer = nullptr;
    std::vector<WriteRec>  *log = nullptr;

    uint32_t r32(uint32_t off) const {
        assert(off + 4u <= sizeof(buf) && (off & 3u) == 0u);
        uint32_t v = 0;
        memcpy(&v, buf + off, 4);
        return v;
    }
    uint16_t r16(uint32_t off) const {
        assert(off + 2u <= sizeof(buf) && (off & 1u) == 0u);
        uint16_t v = 0;
        memcpy(&v, buf + off, 2);
        return v;
    }
    void w32(uint32_t off, uint32_t v) {
        assert(off + 4u <= sizeof(buf) && (off & 3u) == 0u);
        if (log) {
            const uint16_t my_lc = r16(0x70u + X1E_EXP_LNKCTL_OFF);
            const uint16_t peer_lc = peer ? peer->r16(0x70u + X1E_EXP_LNKCTL_OFF) : 0u;
            log->push_back({is_rp, off, 32u, v, ((my_lc | peer_lc) & X1E_LNKCTL_ASPM_MASK) != 0u});
        }
        memcpy(buf + off, &v, 4);
    }
    void w16(uint32_t off, uint16_t v) {
        assert(off + 2u <= sizeof(buf) && (off & 1u) == 0u);
        if (log) {
            const uint16_t my_lc = r16(0x70u + X1E_EXP_LNKCTL_OFF);
            const uint16_t peer_lc = peer ? peer->r16(0x70u + X1E_EXP_LNKCTL_OFF) : 0u;
            log->push_back({is_rp, off, 16u, v, ((my_lc | peer_lc) & X1E_LNKCTL_ASPM_MASK) != 0u});
        }
        memcpy(buf + off, &v, 2);
        // Fault injection: simulate hardware link drop right as EP enables L1.
        if (!is_rp && off == (0x70u + X1E_EXP_LNKCTL_OFF) && (v & X1E_LNKCTL_ASPM_L1)) {
            if (inject_link_drop_on_ep_l1 && peer) {
                uint16_t ls = peer->r16(0x70u + X1E_EXP_LNKSTA_OFF);
                ls = static_cast<uint16_t>(ls & ~X1E_LNKSTA_DL_ACTIVE);
                memcpy(peer->buf + 0x70u + X1E_EXP_LNKSTA_OFF, &ls, 2);
            }
            if (inject_ep_dead_on_ep_l1) {
                uint32_t dead = 0xFFFFFFFFu;
                memcpy(buf + 0u, &dead, 4);
            }
        }
    }
};

uint32_t mock_rd32(void *c, uint32_t off) { return static_cast<MockCfg *>(c)->r32(off); }
void     mock_wr32(void *c, uint32_t off, uint32_t v) { static_cast<MockCfg *>(c)->w32(off, v); }
uint16_t mock_rd16(void *c, uint32_t off) { return static_cast<MockCfg *>(c)->r16(off); }
void     mock_wr16(void *c, uint32_t off, uint16_t v) { static_cast<MockCfg *>(c)->w16(off, v); }

x1e_pcie_reg_ops_t make_ops(MockCfg &m) {
    return {&m, mock_rd32, mock_wr32, mock_rd16, mock_wr16};
}

void seed_x1e_wcn7850_pair(MockCfg &rp, MockCfg &ep, std::vector<WriteRec> &log)
{
    memset(rp.buf, 0, sizeof(rp.buf));
    memset(ep.buf, 0, sizeof(ep.buf));
    log.clear();
    rp.is_rp = true;  rp.peer = &ep; rp.log = &log;
    ep.is_rp = false; ep.peer = &rp; ep.log = &log;
    rp.inject_link_drop_on_ep_l1 = false;
    ep.inject_link_drop_on_ep_l1 = false;
    ep.inject_ep_dead_on_ep_l1 = false;

    auto w32 = [](MockCfg &m, uint32_t o, uint32_t v) { memcpy(m.buf + o, &v, 4); };
    auto w16 = [](MockCfg &m, uint32_t o, uint16_t v) { memcpy(m.buf + o, &v, 2); };

    // RP: Cap list 0x34 -> 0x40 (PM) -> 0x70 (PCIe Exp); Ext cap 0x100 -> 0x158 (L1SS)
    w32(rp, 0x00u, 0x011017CBu);
    w32(rp, 0x34u, 0x40u);
    w32(rp, 0x40u, (0x70u << 8) | 0x01u);
    w32(rp, 0x70u, (0x00u << 8) | X1E_PCI_CAP_ID_EXP);
    w32(rp, 0x70u + X1E_EXP_LNKCAP_OFF, X1E_LNKCAP_ASPM_L1 | 0x23u);
    w16(rp, 0x70u + X1E_EXP_LNKCTL_OFF, 0x0040u); // Common Clock, ASPM=0
    w16(rp, 0x70u + X1E_EXP_LNKSTA_OFF, X1E_LNKSTA_DL_ACTIVE | 0x0023u); // Gen3 x2 DL_Active
    w32(rp, 0x70u + X1E_EXP_DEVCAP2_OFF, X1E_DEVCAP2_LTR_SUP);
    w16(rp, 0x70u + X1E_EXP_DEVCTL2_OFF, 0x0000u);
    w32(rp, 0x100u, (0x158u << 20) | 0x0001u); // AER -> 0x158
    w32(rp, 0x158u, (0x000u << 20) | X1E_PCI_EXT_CAP_ID_L1SS);
    // RP L1SS cap: supports all 4 substates, T_cm = 40 us, T_power_on = 5 * 10 us = 50 us
    w32(rp, 0x158u + X1E_L1SS_CAP_OFF,
        X1E_L1SS_SUPPORTED | X1E_L1SS_ASPM_L11 | X1E_L1SS_ASPM_L12 |
        X1E_L1SS_PCIPM_L11 | X1E_L1SS_PCIPM_L12 |
        (40u << X1E_L1SS_CM_RESTORE_SHIFT) | (1u << X1E_L1SS_TPWR_SCALE_SHIFT) | (5u << X1E_L1SS_TPWR_VAL_SHIFT));

    // EP (WCN7850 17cb:1107): Cap 0x34 -> 0x50 (MSI) -> 0x70 (PCIe Exp); Ext cap 0x100 -> 0x1E0 (L1SS)
    w32(ep, 0x00u, X1E_ASPM_WCN7850_VID_DID);
    w32(ep, 0x34u, 0x50u);
    w32(ep, 0x50u, (0x70u << 8) | 0x05u);
    w32(ep, 0x70u, (0x00u << 8) | X1E_PCI_CAP_ID_EXP);
    w32(ep, 0x70u + X1E_EXP_LNKCAP_OFF, X1E_LNKCAP_ASPM_L1 | X1E_LNKCAP_CLKPM | 0x23u);
    w16(ep, 0x70u + X1E_EXP_LNKCTL_OFF, 0x0040u); // Common Clock, ASPM=0, ClkPM=0
    w16(ep, 0x70u + X1E_EXP_LNKSTA_OFF, 0x0023u);
    w32(ep, 0x70u + X1E_EXP_DEVCAP2_OFF, X1E_DEVCAP2_LTR_SUP);
    w16(ep, 0x70u + X1E_EXP_DEVCTL2_OFF, 0x0000u);
    w32(ep, 0x100u, (0x1E0u << 20) | 0x0001u);
    w32(ep, 0x1E0u, (0x000u << 20) | X1E_PCI_EXT_CAP_ID_L1SS);
    // EP L1SS cap: supports all 4 substates, T_cm = 60 us, T_power_on = 15 * 10 us = 150 us
    w32(ep, 0x1E0u + X1E_L1SS_CAP_OFF,
        X1E_L1SS_SUPPORTED | X1E_L1SS_ASPM_L11 | X1E_L1SS_ASPM_L12 |
        X1E_L1SS_PCIPM_L11 | X1E_L1SS_PCIPM_L12 |
        (60u << X1E_L1SS_CM_RESTORE_SHIFT) | (1u << X1E_L1SS_TPWR_SCALE_SHIFT) | (15u << X1E_L1SS_TPWR_VAL_SHIFT));
}

} // namespace

int main(void)
{
    // 1. Mode & LTSSM & circuit breaker helpers
    assert(x1e_pcie_aspm_mode_valid(0));
    assert(x1e_pcie_aspm_mode_valid(1));
    assert(x1e_pcie_aspm_mode_valid(2));
    assert(!x1e_pcie_aspm_mode_valid(-1));
    assert(!x1e_pcie_aspm_mode_valid(3));

    assert(x1e_pcie_ltssm_is_l0(0x111u));
    assert(!x1e_pcie_ltssm_is_l1(0x111u));
    assert(x1e_pcie_ltssm_is_l1(0x114u));
    assert(x1e_pcie_ltssm_is_l1(0x115u));
    assert(!x1e_pcie_ltssm_is_l0(0x115u));

    assert(!x1e_pcie_aspm_should_trip(0u, false, false));
    assert(!x1e_pcie_aspm_should_trip(1u, false, false));
    assert(x1e_pcie_aspm_should_trip(2u, false, false));
    assert(x1e_pcie_aspm_should_trip(0u, true, false));
    assert(x1e_pcie_aspm_should_trip(0u, false, true));

    // 2. T_POWER_ON & LTR timing math
    assert(x1e_pcie_encode_tpwr_ctl2(0u) == 0u);
    assert(x1e_pcie_encode_tpwr_ctl2(10u) == ((5u << 3) | 0u));    // 5 * 2us
    assert(x1e_pcie_encode_tpwr_ctl2(150u) == ((15u << 3) | 1u));  // 15 * 10us
    assert(x1e_pcie_encode_tpwr_ctl2(400u) == ((4u << 3) | 2u));   // 4 * 100us
    const uint32_t ltr220 = x1e_pcie_encode_ltr_thresh(220u);
    assert(((ltr220 & X1E_L1SS_CTL1_LTR_SCL_MASK) >> X1E_L1SS_CTL1_LTR_SCL_SHIFT) == 2u);
    assert(((ltr220 & X1E_L1SS_CTL1_LTR_VAL_MASK) >> X1E_L1SS_CTL1_LTR_VAL_SHIFT) == 215u); // ceil(220000/1024)=215

    // 3. Capability discovery & Mode 1 (L1 + ClockPM)
    MockCfg rp{}, ep{};
    std::vector<WriteRec> log;
    seed_x1e_wcn7850_pair(rp, ep, log);
    auto rp_ops = make_ops(rp);
    auto ep_ops = make_ops(ep);

    x1e_pcie_port_caps_t rc{}, ec{};
    assert(x1e_pcie_read_port_caps(&rp_ops, &rc));
    assert(x1e_pcie_read_port_caps(&ep_ops, &ec));
    assert(rc.exp_cap == 0x70u && rc.l1ss_cap_off == 0x158u);
    assert(ec.exp_cap == 0x70u && ec.l1ss_cap_off == 0x1E0u);

    auto p1 = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_L1, &rc, &ec);
    assert(p1.valid && p1.enable_l1 && p1.enable_clkpm && !p1.enable_l1ss && !p1.enable_ltr);
    assert(x1e_pcie_apply_aspm_plan(&rp_ops, &ep_ops, &rc, &ec, &p1, X1E_ASPM_WCN7850_VID_DID) == 0);
    assert((rp.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == X1E_LNKCTL_ASPM_L1);
    assert((ep.r16(0x80u) & (X1E_LNKCTL_ASPM_MASK | X1E_LNKCTL_CLKPM)) == (X1E_LNKCTL_ASPM_L1 | X1E_LNKCTL_CLKPM));
    assert((rp.r32(0x158u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);
    assert((ep.r32(0x1E0u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);
    // Verify RP L1 enabled strictly BEFORE EP L1
    int rp_l1_idx = -1, ep_l1_idx = -1;
    for (int i = 0; i < (int)log.size(); ++i) {
        if (log[i].off == 0x80u && (log[i].val & X1E_LNKCTL_ASPM_L1)) {
            if (log[i].is_rp) rp_l1_idx = i; else ep_l1_idx = i;
        }
    }
    assert(rp_l1_idx >= 0 && ep_l1_idx > rp_l1_idx);

    // 4. Mode 2 (L1 + L1.1 + L1.2 L1SS + LTR) strict PCIe 5.0 §5.5.4 ordering
    log.clear();
    assert(x1e_pcie_read_port_caps(&rp_ops, &rc));
    assert(x1e_pcie_read_port_caps(&ep_ops, &ec));
    auto p2 = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_L1SS, &rc, &ec);
    assert(p2.valid && p2.enable_l1 && p2.enable_clkpm && p2.enable_l1ss && p2.enable_ltr);
    assert(p2.cm_restore_us == 60u); // max(40, 60)
    assert(p2.tpwr_us == 150u);      // max(50, 150)
    assert(p2.ltr_thresh_us == 220u); // 60 + 150 + 10
    assert(p2.l1ss_en_bits == 0xFu);

    assert(x1e_pcie_apply_aspm_plan(&rp_ops, &ep_ops, &rc, &ec, &p2, X1E_ASPM_WCN7850_VID_DID) == 0);
    // Every L1SS_CTL1/CTL2 write MUST have occurred while ASPM was disabled on both ports!
    for (const auto &w : log) {
        if (w.off == 0x158u + X1E_L1SS_CTL1_OFF || w.off == 0x158u + X1E_L1SS_CTL2_OFF ||
            w.off == 0x1E0u + X1E_L1SS_CTL1_OFF || w.off == 0x1E0u + X1E_L1SS_CTL2_OFF) {
            assert(!w.aspm_was_enabled);
        }
    }
    assert((rp.r16(0x70u + X1E_EXP_DEVCTL2_OFF) & X1E_DEVCTL2_LTR_EN) != 0u);
    assert((ep.r16(0x70u + X1E_EXP_DEVCTL2_OFF) & X1E_DEVCTL2_LTR_EN) != 0u);
    assert((rp.r32(0x158u + X1E_L1SS_CTL2_OFF) & 0xFFu) == ((15u << 3) | 1u));
    assert((ep.r32(0x1E0u + X1E_L1SS_CTL2_OFF) & 0xFFu) == ((15u << 3) | 1u));
    assert(((rp.r32(0x158u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_CM_RESTORE_MASK) >> 8) == 60u);
    assert((rp.r32(0x158u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0xFu);
    assert((ep.r32(0x1E0u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0xFu);
    assert((rp.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == X1E_LNKCTL_ASPM_L1);
    assert((ep.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == X1E_LNKCTL_ASPM_L1);

    // 5. Mode 0 clean rollback (EP disabled before RP, L1SS cleared, ClockPM cleared)
    log.clear();
    auto p0 = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_OFF, &rc, &ec);
    assert(p0.valid && !p0.enable_l1 && !p0.enable_l1ss);
    assert(x1e_pcie_apply_aspm_plan(&rp_ops, &ep_ops, &rc, &ec, &p0, X1E_ASPM_WCN7850_VID_DID) == 0);
    assert((rp.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == 0u);
    assert((ep.r16(0x80u) & (X1E_LNKCTL_ASPM_MASK | X1E_LNKCTL_CLKPM)) == 0u);
    assert((rp.r32(0x158u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);
    assert((ep.r32(0x1E0u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);
    assert(log.size() >= 2u && !log[0].is_rp && log[0].off == 0x80u); // EP ASPM off first
    assert(log[1].is_rp && log[1].off == 0x80u);                     // RP ASPM off second

    // 6. Missing LTR on EP -> automatically drops ASPM L1.2 while retaining L1.1
    ec.devcap2 &= ~X1E_DEVCAP2_LTR_SUP;
    auto p2_noltr = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_L1SS, &rc, &ec);
    assert(p2_noltr.valid && p2_noltr.enable_l1ss && !p2_noltr.enable_ltr);
    assert((p2_noltr.l1ss_en_bits & X1E_L1SS_ASPM_L12) == 0u);
    assert((p2_noltr.l1ss_en_bits & X1E_L1SS_ASPM_L11) != 0u);

    // 7. Fault-injection: DL_Active drop on EP L1 enable -> returns -5 and auto-rolls back to L0!
    seed_x1e_wcn7850_pair(rp, ep, log);
    ep.inject_link_drop_on_ep_l1 = true;
    assert(x1e_pcie_read_port_caps(&rp_ops, &rc));
    assert(x1e_pcie_read_port_caps(&ep_ops, &ec));
    p2 = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_L1SS, &rc, &ec);
    assert(x1e_pcie_apply_aspm_plan(&rp_ops, &ep_ops, &rc, &ec, &p2, X1E_ASPM_WCN7850_VID_DID) == -5);
    assert((rp.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == 0u);
    assert((ep.r16(0x80u) & (X1E_LNKCTL_ASPM_MASK | X1E_LNKCTL_CLKPM)) == 0u);
    assert((rp.r32(0x158u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);
    assert((ep.r32(0x1E0u + X1E_L1SS_CTL1_OFF) & X1E_L1SS_EN_MASK) == 0u);

    // 8. Fault-injection: EP returns 0xFFFFFFFF after L1 enable -> returns -5 and auto-rolls back!
    seed_x1e_wcn7850_pair(rp, ep, log);
    ep.inject_ep_dead_on_ep_l1 = true;
    assert(x1e_pcie_read_port_caps(&rp_ops, &rc));
    assert(x1e_pcie_read_port_caps(&ep_ops, &ec));
    p1 = x1e_pcie_compute_aspm_plan(X1E_ASPM_MODE_L1, &rc, &ec);
    assert(x1e_pcie_apply_aspm_plan(&rp_ops, &ep_ops, &rc, &ec, &p1, X1E_ASPM_WCN7850_VID_DID) == -5);
    assert((rp.r16(0x80u) & X1E_LNKCTL_ASPM_MASK) == 0u);

    // 9. Malformed self-looping capability list terminates cleanly without hanging
    MockCfg bad{};
    uint32_t self_cap = (0x40u << 8) | 0x05u;
    uint32_t ptr = 0x40u;
    memcpy(bad.buf + 0x34u, &ptr, 4);
    memcpy(bad.buf + 0x40u, &self_cap, 4);
    auto bad_ops = make_ops(bad);
    assert(x1e_pcie_find_cap(&bad_ops, X1E_PCI_CAP_ID_EXP) == 0u);
    assert(!x1e_pcie_read_port_caps(&bad_ops, &rc));

    puts("test_pcie_aspm_policy: all assertions passed");
    return 0;
}
