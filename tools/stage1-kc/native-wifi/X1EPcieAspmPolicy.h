/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * X1EPcieAspmPolicy.h: Clean-room opt-in PCIe ASPM L1 / L1.1 / L1.2 (L1SS)
 * capability parser, timing calculator, programming-order state machine, and
 * PARF LTSSM / circuit-breaker policy for X1E80100 PCIe4 + WCN7850.
 *
 * References PCI Express Base Specification 5.0 (§§5.4.1.2, 5.5.4, 7.5.3, 7.8.3)
 * only. Shared between X1EWifi.cpp and standalone C11/C++17 host ASan/UBSan tests.
 */

#ifndef X1E_PCIE_ASPM_POLICY_H
#define X1E_PCIE_ASPM_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Operating modes for debug.x1e_wifi_aspm / x1e-wifi-aspm */
typedef enum {
    X1E_ASPM_MODE_OFF   = 0, /* L0 only (exact mainline default) */
    X1E_ASPM_MODE_L1    = 1, /* ASPM L1 + ClockPM (CLKREQ#) */
    X1E_ASPM_MODE_L1SS  = 2, /* ASPM L1 + L1.1 + L1.2 (L1SS + LTR + ClockPM) */
} x1e_aspm_mode_t;

/* PCIe Standard & Extended Capability IDs (PCIe Base Spec 5.0 §§7.5, 7.8) */
#define X1E_PCI_CAP_PTR_OFF          0x34u
#define X1E_PCI_CAP_ID_EXP           0x10u
#define X1E_PCI_EXT_CAP_START        0x100u
#define X1E_PCI_EXT_CAP_ID_L1SS      0x001Eu
#define X1E_PCI_CAP_WALK_MAX         48u
#define X1E_PCI_CFG_SPACE_BYTES      0x1000u

/* PCIe Express Capability offsets (relative to PCIe Cap base) */
#define X1E_EXP_LNKCAP_OFF           0x0Cu
#define X1E_EXP_LNKCTL_OFF           0x10u
#define X1E_EXP_LNKSTA_OFF           0x12u
#define X1E_EXP_DEVCAP2_OFF          0x24u
#define X1E_EXP_DEVCTL2_OFF          0x28u

/* PCIe Express Capability bitfields */
#define X1E_LNKCAP_ASPM_L0S          (1u << 10)
#define X1E_LNKCAP_ASPM_L1           (1u << 11)
#define X1E_LNKCAP_CLKPM             (1u << 18)

#define X1E_LNKCTL_ASPM_MASK         0x0003u
#define X1E_LNKCTL_ASPM_L1           0x0002u
#define X1E_LNKCTL_CLKPM             (1u << 8)

#define X1E_LNKSTA_DL_ACTIVE         (1u << 13)

#define X1E_DEVCAP2_LTR_SUP          (1u << 11)
#define X1E_DEVCTL2_LTR_EN           (1u << 10)

/* L1 PM Substates Extended Capability offsets (relative to L1SS Cap base) */
#define X1E_L1SS_CAP_OFF             0x04u
#define X1E_L1SS_CTL1_OFF            0x08u
#define X1E_L1SS_CTL2_OFF            0x0Cu

/* L1SS_CAP / L1SS_CTL1 bitfields */
#define X1E_L1SS_PCIPM_L12           (1u << 0)
#define X1E_L1SS_PCIPM_L11           (1u << 1)
#define X1E_L1SS_ASPM_L12            (1u << 2)
#define X1E_L1SS_ASPM_L11            (1u << 3)
#define X1E_L1SS_SUPPORTED           (1u << 4)
#define X1E_L1SS_EN_MASK             0x0000000Fu
#define X1E_L1SS_CM_RESTORE_SHIFT    8u
#define X1E_L1SS_CM_RESTORE_MASK     (0xFFu << 8)
#define X1E_L1SS_TPWR_SCALE_SHIFT    16u
#define X1E_L1SS_TPWR_SCALE_MASK     (0x3u << 16)
#define X1E_L1SS_TPWR_VAL_SHIFT      19u
#define X1E_L1SS_TPWR_VAL_MASK       (0x1Fu << 19)

#define X1E_L1SS_CTL1_LTR_VAL_SHIFT  16u
#define X1E_L1SS_CTL1_LTR_VAL_MASK   (0x3FFu << 16)
#define X1E_L1SS_CTL1_LTR_SCL_SHIFT  29u
#define X1E_L1SS_CTL1_LTR_SCL_MASK   (0x7u << 29)

#define X1E_L1SS_CTL2_TPWR_SCL_MASK  0x03u
#define X1E_L1SS_CTL2_TPWR_VAL_SHIFT 3u
#define X1E_L1SS_CTL2_TPWR_VAL_MASK  (0x1Fu << 3)

/* Qualcomm DWC PCIe PARF LTSSM state codes (bits [5:0] of PARF_LTSSM @ 0x1B0) */
#define X1E_PARF_LTSSM_STATE_MASK    0x3Fu
#define X1E_PARF_LTSSM_LINK_UP_BIT   (1u << 8)
#define X1E_LTSSM_L0                 0x11u
#define X1E_LTSSM_L1_IDLE            0x14u
#define X1E_LTSSM_L1_SUB             0x15u

#define X1E_ASPM_MAX_CONSEC_ERRS     2u
#define X1E_ASPM_WCN7850_VID_DID     0x110717CBu

typedef uint32_t (*x1e_pcie_rd32_fn)(void *ctx, uint32_t off);
typedef void     (*x1e_pcie_wr32_fn)(void *ctx, uint32_t off, uint32_t val);
typedef uint16_t (*x1e_pcie_rd16_fn)(void *ctx, uint32_t off);
typedef void     (*x1e_pcie_wr16_fn)(void *ctx, uint32_t off, uint16_t val);

typedef struct {
    void             *ctx;
    x1e_pcie_rd32_fn  rd32;
    x1e_pcie_wr32_fn  wr32;
    x1e_pcie_rd16_fn  rd16;
    x1e_pcie_wr16_fn  wr16;
} x1e_pcie_reg_ops_t;

typedef struct {
    uint16_t exp_cap;
    uint16_t l1ss_cap_off;
    uint32_t lnkcap;
    uint16_t lnkctl;
    uint16_t lnksta;
    uint32_t devcap2;
    uint16_t devctl2;
    uint32_t l1ss_cap;
    uint32_t l1ss_ctl1;
    uint32_t l1ss_ctl2;
} x1e_pcie_port_caps_t;

typedef struct {
    bool     valid;
    bool     enable_l1;
    bool     enable_clkpm;
    bool     enable_ltr;
    bool     enable_l1ss;
    uint32_t l1ss_en_bits;    /* subset of bits [3:0] */
    uint8_t  cm_restore_us;   /* Common_Mode_Restore_Time for RP L1SS_CTL1[15:8] */
    uint8_t  tpwr_ctl2;       /* encoded L1SS_CTL2 byte (scale[1:0] | val[7:3]) */
    uint32_t ltr_thresh_bits; /* encoded L1SS_CTL1[31:29 | 25:16] */
    uint32_t tpwr_us;         /* decoded max T_POWER_ON in us (for diagnostics) */
    uint32_t ltr_thresh_us;   /* decoded LTR L1.2 threshold in us (for diagnostics) */
} x1e_pcie_aspm_plan_t;

static inline bool x1e_pcie_aspm_mode_valid(int mode)
{
    return mode >= X1E_ASPM_MODE_OFF && mode <= X1E_ASPM_MODE_L1SS;
}

static inline bool x1e_pcie_ltssm_is_l1(uint32_t parf_ltssm)
{
    const uint32_t st = parf_ltssm & X1E_PARF_LTSSM_STATE_MASK;
    return (st == X1E_LTSSM_L1_IDLE) || (st == X1E_LTSSM_L1_SUB);
}

static inline bool x1e_pcie_ltssm_is_l0(uint32_t parf_ltssm)
{
    return (parf_ltssm & X1E_PARF_LTSSM_STATE_MASK) == X1E_LTSSM_L0;
}

static inline bool x1e_pcie_aspm_should_trip(uint32_t consec_errs, bool link_lost, bool dma_or_fw_fault)
{
    return link_lost || dma_or_fw_fault || (consec_errs >= X1E_ASPM_MAX_CONSEC_ERRS);
}

/* Decode L1SS T_POWER_ON (scale + 5-bit value) into microseconds (PCIe 5.0 §7.8.3.2). */
static inline uint32_t x1e_pcie_decode_tpwr_us(uint32_t l1ss_cap)
{
    const uint32_t scale = (l1ss_cap & X1E_L1SS_TPWR_SCALE_MASK) >> X1E_L1SS_TPWR_SCALE_SHIFT;
    const uint32_t val   = (l1ss_cap & X1E_L1SS_TPWR_VAL_MASK) >> X1E_L1SS_TPWR_VAL_SHIFT;
    uint32_t mult = 0u;
    if (scale == 0u)      mult = 2u;
    else if (scale == 1u) mult = 10u;
    else if (scale == 2u) mult = 100u;
    else                  return 0u; /* reserved scale */
    return val * mult;
}

/* Encode microseconds (>= tpwr_us) into L1SS_CTL2 (scale[1:0] | val[7:3]). */
static inline uint8_t x1e_pcie_encode_tpwr_ctl2(uint32_t tpwr_us)
{
    if (tpwr_us == 0u)
        return 0u;
    if (tpwr_us <= 31u * 2u) {
        uint32_t val = (tpwr_us + 1u) / 2u;
        return (uint8_t)((val << X1E_L1SS_CTL2_TPWR_VAL_SHIFT) | 0u);
    }
    if (tpwr_us <= 31u * 10u) {
        uint32_t val = (tpwr_us + 9u) / 10u;
        return (uint8_t)((val << X1E_L1SS_CTL2_TPWR_VAL_SHIFT) | 1u);
    }
    uint32_t val = (tpwr_us + 99u) / 100u;
    if (val > 31u) val = 31u;
    return (uint8_t)((val << X1E_L1SS_CTL2_TPWR_VAL_SHIFT) | 2u);
}

/* Encode LTR L1.2 threshold in microseconds using scale=2 (1024 ns ticks) or scale=3 (32768 ns). */
static inline uint32_t x1e_pcie_encode_ltr_thresh(uint32_t thresh_us)
{
    const uint64_t ns = (uint64_t)thresh_us * 1000ULL;
    uint32_t scale = 2u; /* 1024 ns */
    uint64_t ticks = (ns + 1023ULL) / 1024ULL;
    if (ticks > 0x3FFu) {
        scale = 3u; /* 32768 ns */
        ticks = (ns + 32767ULL) / 32768ULL;
        if (ticks > 0x3FFu)
            ticks = 0x3FFu;
    }
    return ((scale << X1E_L1SS_CTL1_LTR_SCL_SHIFT) & X1E_L1SS_CTL1_LTR_SCL_MASK) |
           (((uint32_t)ticks << X1E_L1SS_CTL1_LTR_VAL_SHIFT) & X1E_L1SS_CTL1_LTR_VAL_MASK);
}

/* Walk standard PCI capability list (starting at 0x34) to find cap_id. Returns 0 if not found. */
static inline uint16_t x1e_pcie_find_cap(const x1e_pcie_reg_ops_t *ops, uint8_t cap_id)
{
    if (!ops || !ops->rd32)
        return 0u;
    uint32_t ptr = ops->rd32(ops->ctx, X1E_PCI_CAP_PTR_OFF) & 0xFCu;
    for (uint32_t i = 0u; i < X1E_PCI_CAP_WALK_MAX && ptr >= 0x40u && ptr <= 0xFCu; ++i) {
        const uint32_t hdr = ops->rd32(ops->ctx, ptr);
        if (hdr == 0xFFFFFFFFu || hdr == 0u)
            break;
        if ((hdr & 0xFFu) == cap_id)
            return (uint16_t)ptr;
        const uint32_t next = (hdr >> 8) & 0xFCu;
        if (next == ptr)
            break;
        ptr = next;
    }
    return 0u;
}

/* Walk PCIe extended capability list (0x100..0xFFC) to find ext_cap_id. Returns 0 if not found. */
static inline uint16_t x1e_pcie_find_ext_cap(const x1e_pcie_reg_ops_t *ops, uint16_t ext_cap_id)
{
    if (!ops || !ops->rd32)
        return 0u;
    uint32_t off = X1E_PCI_EXT_CAP_START;
    for (uint32_t i = 0u; i < X1E_PCI_CAP_WALK_MAX && off >= 0x100u && off <= 0xFFCu; ++i) {
        const uint32_t hdr = ops->rd32(ops->ctx, off);
        if (hdr == 0xFFFFFFFFu || hdr == 0u)
            break;
        if ((uint16_t)(hdr & 0xFFFFu) == ext_cap_id)
            return (uint16_t)off;
        const uint32_t next = (hdr >> 20) & 0xFFCu;
        if (next == 0u || next == off)
            break;
        off = next;
    }
    return 0u;
}

/* Read a complete capability & control snapshot for one PCIe port (RP or EP). */
static inline bool x1e_pcie_read_port_caps(const x1e_pcie_reg_ops_t *ops, x1e_pcie_port_caps_t *out)
{
    if (!ops || !ops->rd32 || !ops->rd16 || !out)
        return false;
    out->exp_cap      = x1e_pcie_find_cap(ops, X1E_PCI_CAP_ID_EXP);
    out->l1ss_cap_off = x1e_pcie_find_ext_cap(ops, X1E_PCI_EXT_CAP_ID_L1SS);
    out->lnkcap       = 0u;
    out->lnkctl       = 0u;
    out->lnksta       = 0u;
    out->devcap2      = 0u;
    out->devctl2      = 0u;
    out->l1ss_cap     = 0u;
    out->l1ss_ctl1    = 0u;
    out->l1ss_ctl2    = 0u;

    if (out->exp_cap == 0u || (uint32_t)out->exp_cap + X1E_EXP_DEVCTL2_OFF + 2u > X1E_PCI_CFG_SPACE_BYTES)
        return false;

    out->lnkcap  = ops->rd32(ops->ctx, (uint32_t)out->exp_cap + X1E_EXP_LNKCAP_OFF);
    out->lnkctl  = ops->rd16(ops->ctx, (uint32_t)out->exp_cap + X1E_EXP_LNKCTL_OFF);
    out->lnksta  = ops->rd16(ops->ctx, (uint32_t)out->exp_cap + X1E_EXP_LNKSTA_OFF);
    out->devcap2 = ops->rd32(ops->ctx, (uint32_t)out->exp_cap + X1E_EXP_DEVCAP2_OFF);
    out->devctl2 = ops->rd16(ops->ctx, (uint32_t)out->exp_cap + X1E_EXP_DEVCTL2_OFF);

    if (out->l1ss_cap_off != 0u &&
        (uint32_t)out->l1ss_cap_off + X1E_L1SS_CTL2_OFF + 4u <= X1E_PCI_CFG_SPACE_BYTES) {
        out->l1ss_cap  = ops->rd32(ops->ctx, (uint32_t)out->l1ss_cap_off + X1E_L1SS_CAP_OFF);
        out->l1ss_ctl1 = ops->rd32(ops->ctx, (uint32_t)out->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
        out->l1ss_ctl2 = ops->rd32(ops->ctx, (uint32_t)out->l1ss_cap_off + X1E_L1SS_CTL2_OFF);
    }
    return true;
}

/* Compute validated ASPM programming plan from RP + EP capabilities and requested mode. */
static inline x1e_pcie_aspm_plan_t x1e_pcie_compute_aspm_plan(int mode,
                                                              const x1e_pcie_port_caps_t *rp,
                                                              const x1e_pcie_port_caps_t *ep)
{
    x1e_pcie_aspm_plan_t plan;
    plan.valid           = false;
    plan.enable_l1       = false;
    plan.enable_clkpm    = false;
    plan.enable_ltr      = false;
    plan.enable_l1ss     = false;
    plan.l1ss_en_bits    = 0u;
    plan.cm_restore_us   = 0u;
    plan.tpwr_ctl2       = 0u;
    plan.ltr_thresh_bits = 0u;
    plan.tpwr_us         = 0u;
    plan.ltr_thresh_us   = 0u;

    if (!rp || !ep || !x1e_pcie_aspm_mode_valid(mode))
        return plan;
    if (rp->exp_cap == 0u || ep->exp_cap == 0u)
        return plan;

    if (mode == X1E_ASPM_MODE_OFF) {
        plan.valid = true;
        return plan;
    }

    /* Link must be active and both ends must advertise ASPM L1 support. */
    if ((rp->lnksta & X1E_LNKSTA_DL_ACTIVE) == 0u)
        return plan;
    if ((rp->lnkcap & X1E_LNKCAP_ASPM_L1) == 0u || (ep->lnkcap & X1E_LNKCAP_ASPM_L1) == 0u)
        return plan;

    plan.enable_l1    = true;
    plan.enable_clkpm = ((ep->lnkcap & X1E_LNKCAP_CLKPM) != 0u);

    if (mode == X1E_ASPM_MODE_L1) {
        plan.valid = true;
        return plan;
    }

    /* Mode L1SS: requires both ports to have L1SS Cap ID 0x001E with Supported bit set. */
    if (rp->l1ss_cap_off == 0u || ep->l1ss_cap_off == 0u)
        return plan;
    if ((rp->l1ss_cap & X1E_L1SS_SUPPORTED) == 0u || (ep->l1ss_cap & X1E_L1SS_SUPPORTED) == 0u)
        return plan;

    uint32_t common_bits = (rp->l1ss_cap & ep->l1ss_cap) & X1E_L1SS_EN_MASK;
    const bool ltr_both = ((rp->devcap2 & X1E_DEVCAP2_LTR_SUP) != 0u) &&
                          ((ep->devcap2 & X1E_DEVCAP2_LTR_SUP) != 0u);
    if (!ltr_both) {
        /* PCIe 5.0 §5.5.4: ASPM L1.2 requires LTR; drop ASPM L1.2 if LTR is absent. */
        common_bits &= ~X1E_L1SS_ASPM_L12;
    }
    if (common_bits == 0u)
        return plan;

    const uint32_t rp_cm   = (rp->l1ss_cap & X1E_L1SS_CM_RESTORE_MASK) >> X1E_L1SS_CM_RESTORE_SHIFT;
    const uint32_t ep_cm   = (ep->l1ss_cap & X1E_L1SS_CM_RESTORE_MASK) >> X1E_L1SS_CM_RESTORE_SHIFT;
    const uint32_t max_cm  = (rp_cm > ep_cm) ? rp_cm : ep_cm;

    const uint32_t rp_tpwr = x1e_pcie_decode_tpwr_us(rp->l1ss_cap);
    const uint32_t ep_tpwr = x1e_pcie_decode_tpwr_us(ep->l1ss_cap);
    const uint32_t max_tp  = (rp_tpwr > ep_tpwr) ? rp_tpwr : ep_tpwr;

    /* Conservative L1.2 LTR threshold >= T_cm + T_power_on + 10 us (min 150 us). */
    uint32_t thresh_us = max_cm + max_tp + 10u;
    if (thresh_us < 150u)
        thresh_us = 150u;

    plan.valid           = true;
    plan.enable_l1ss     = true;
    plan.enable_ltr      = ltr_both && ((common_bits & X1E_L1SS_ASPM_L12) != 0u);
    plan.l1ss_en_bits    = common_bits;
    plan.cm_restore_us   = (uint8_t)(max_cm > 255u ? 255u : max_cm);
    plan.tpwr_ctl2       = x1e_pcie_encode_tpwr_ctl2(max_tp);
    plan.ltr_thresh_bits = x1e_pcie_encode_ltr_thresh(thresh_us);
    plan.tpwr_us         = max_tp;
    plan.ltr_thresh_us   = thresh_us;
    return plan;
}

/*
 * Disable ASPM & L1SS in strict PCIe 5.0 reverse order:
 *   1. Disable ASPM on EP, then RP
 *   2. Disable L1SS enable bits on EP, then RP
 *   3. Disable ClockPM on EP
 */
static inline void x1e_pcie_disable_aspm(const x1e_pcie_reg_ops_t *rp_ops,
                                         const x1e_pcie_reg_ops_t *ep_ops,
                                         const x1e_pcie_port_caps_t *rp,
                                         const x1e_pcie_port_caps_t *ep)
{
    if (!rp_ops || !ep_ops || !rp || !ep || !rp_ops->rd16 || !rp_ops->wr16 ||
        !ep_ops->rd16 || !ep_ops->wr16 || !rp_ops->rd32 || !rp_ops->wr32 ||
        !ep_ops->rd32 || !ep_ops->wr32)
        return;

    if (ep->exp_cap != 0u) {
        uint16_t v = ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
        v = (uint16_t)(v & ~X1E_LNKCTL_ASPM_MASK);
        ep_ops->wr16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF, v);
        (void)ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
    }
    if (rp->exp_cap != 0u) {
        uint16_t v = rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF);
        v = (uint16_t)(v & ~X1E_LNKCTL_ASPM_MASK);
        rp_ops->wr16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF, v);
        (void)rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF);
    }

    if (ep->l1ss_cap_off != 0u) {
        uint32_t v = ep_ops->rd32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
        v &= ~X1E_L1SS_EN_MASK;
        ep_ops->wr32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL1_OFF, v);
        (void)ep_ops->rd32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
    }
    if (rp->l1ss_cap_off != 0u) {
        uint32_t v = rp_ops->rd32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
        v &= ~X1E_L1SS_EN_MASK;
        rp_ops->wr32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL1_OFF, v);
        (void)rp_ops->rd32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
    }

    if (ep->exp_cap != 0u) {
        uint16_t v = ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
        v = (uint16_t)(v & ~X1E_LNKCTL_CLKPM);
        ep_ops->wr16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF, v);
        (void)ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
    }
}

/*
 * Apply a validated x1e_pcie_aspm_plan_t in strict PCIe Base Spec 5.0 order.
 * Returns 0 on success, -22 (-EINVAL) on invalid plan, -5 (-EIO) if post-apply
 * link/ID verification fails (after automatically rolling back to L0).
 */
static inline int x1e_pcie_apply_aspm_plan(const x1e_pcie_reg_ops_t *rp_ops,
                                           const x1e_pcie_reg_ops_t *ep_ops,
                                           const x1e_pcie_port_caps_t *rp,
                                           const x1e_pcie_port_caps_t *ep,
                                           const x1e_pcie_aspm_plan_t *plan,
                                           uint32_t expected_ep_vid_did)
{
    if (!rp_ops || !ep_ops || !rp || !ep || !plan || !plan->valid)
        return -22;

    /* Always start from clean L0 with L1SS disabled (PCIe 5.0 §5.5.4). */
    x1e_pcie_disable_aspm(rp_ops, ep_ops, rp, ep);

    if (!plan->enable_l1)
        return 0;

    if (plan->enable_l1ss) {
        /* 1. Enable LTR on RP then EP before L1.2 (PCIe 5.0 §5.5.4). */
        if (plan->enable_ltr) {
            uint16_t r_dc2 = rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_DEVCTL2_OFF);
            rp_ops->wr16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_DEVCTL2_OFF,
                         (uint16_t)(r_dc2 | X1E_DEVCTL2_LTR_EN));
            uint16_t e_dc2 = ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_DEVCTL2_OFF);
            ep_ops->wr16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_DEVCTL2_OFF,
                         (uint16_t)(e_dc2 | X1E_DEVCTL2_LTR_EN));
        }

        /* 2. Program T_POWER_ON (L1SS_CTL2) on RP then EP. */
        uint32_t r_ctl2 = rp_ops->rd32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL2_OFF);
        r_ctl2 = (r_ctl2 & ~0xFFu) | (uint32_t)plan->tpwr_ctl2;
        rp_ops->wr32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL2_OFF, r_ctl2);

        uint32_t e_ctl2 = ep_ops->rd32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL2_OFF);
        e_ctl2 = (e_ctl2 & ~0xFFu) | (uint32_t)plan->tpwr_ctl2;
        ep_ops->wr32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL2_OFF, e_ctl2);

        /* 3. Program L1SS_CTL1 timing + enable bits on RP then EP. */
        uint32_t r_ctl1 = rp_ops->rd32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
        r_ctl1 &= ~(X1E_L1SS_EN_MASK | X1E_L1SS_CM_RESTORE_MASK |
                    X1E_L1SS_CTL1_LTR_VAL_MASK | X1E_L1SS_CTL1_LTR_SCL_MASK);
        r_ctl1 |= ((uint32_t)plan->cm_restore_us << X1E_L1SS_CM_RESTORE_SHIFT);
        r_ctl1 |= plan->ltr_thresh_bits;
        r_ctl1 |= (plan->l1ss_en_bits & X1E_L1SS_EN_MASK);
        rp_ops->wr32(rp_ops->ctx, (uint32_t)rp->l1ss_cap_off + X1E_L1SS_CTL1_OFF, r_ctl1);

        uint32_t e_ctl1 = ep_ops->rd32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL1_OFF);
        e_ctl1 &= ~(X1E_L1SS_EN_MASK | X1E_L1SS_CTL1_LTR_VAL_MASK | X1E_L1SS_CTL1_LTR_SCL_MASK);
        e_ctl1 |= plan->ltr_thresh_bits;
        e_ctl1 |= (plan->l1ss_en_bits & X1E_L1SS_EN_MASK);
        ep_ops->wr32(ep_ops->ctx, (uint32_t)ep->l1ss_cap_off + X1E_L1SS_CTL1_OFF, e_ctl1);
    }

    /* 4. Enable ClockPM (CLKREQ#) on EP if supported. */
    if (plan->enable_clkpm) {
        uint16_t e_lc = ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
        ep_ops->wr16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF,
                     (uint16_t)(e_lc | X1E_LNKCTL_CLKPM));
    }

    /* 5. Enable ASPM L1 on RP first, then EP (PCIe 5.0 §5.4.1.2). */
    uint16_t r_lc = rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF);
    r_lc = (uint16_t)((r_lc & ~X1E_LNKCTL_ASPM_MASK) | X1E_LNKCTL_ASPM_L1);
    rp_ops->wr16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF, r_lc);
    (void)rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKCTL_OFF);

    uint16_t e_lc = ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);
    e_lc = (uint16_t)((e_lc & ~X1E_LNKCTL_ASPM_MASK) | X1E_LNKCTL_ASPM_L1);
    ep_ops->wr16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF, e_lc);
    (void)ep_ops->rd16(ep_ops->ctx, (uint32_t)ep->exp_cap + X1E_EXP_LNKCTL_OFF);

    /* 6. Post-apply link & endpoint liveness verification; auto-rollback on fault. */
    const uint16_t r_ls = rp_ops->rd16(rp_ops->ctx, (uint32_t)rp->exp_cap + X1E_EXP_LNKSTA_OFF);
    const uint32_t ep_id = ep_ops->rd32(ep_ops->ctx, 0x0u);
    if ((r_ls & X1E_LNKSTA_DL_ACTIVE) == 0u ||
        (expected_ep_vid_did != 0u && ep_id != expected_ep_vid_did)) {
        x1e_pcie_disable_aspm(rp_ops, ep_ops, rp, ep);
        return -5;
    }

    return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* X1E_PCIE_ASPM_POLICY_H */
