/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * X1EStaPsPolicy.h: Clean-room opt-in 802.11 STA dynamic Power Save policy
 * and circuit-breaker guards for WCN7850 (en0).
 *
 * Shared between X1EWifi.cpp and standalone C11/C++17 host ASan/UBSan tests.
 */

#ifndef X1E_STA_PS_POLICY_H
#define X1E_STA_PS_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define X1E_STA_PS_OFF              0
#define X1E_STA_PS_DEFAULT_ON       1
#define X1E_STA_PS_DEFAULT_TMO_MS   100
#define X1E_STA_PS_MIN_TMO_MS       25
#define X1E_STA_PS_MAX_TMO_MS       1000
#define X1E_STA_PS_MAX_ERRS         3u
#define X1E_STA_PS_DISC_WINDOW_MS   60000ULL
#define X1E_STA_PS_MAX_UNEXP_DISC   2u

typedef struct {
    bool valid;
    bool enable;
    int  timeout_ms;
} x1e_sta_ps_mode_t;

/*
 * Parse debug.x1e_wifi_sta_ps / x1e-wifi-sta-ps mode value:
 *   0           -> disabled (mainline default)
 *   1           -> enabled with 100 ms dynamic PS inactivity timeout
 *   25 .. 1000  -> enabled with explicit dynamic PS inactivity timeout (ms)
 *   anything else -> invalid (-EINVAL)
 */
static inline x1e_sta_ps_mode_t x1e_sta_ps_parse_mode(int mode)
{
    x1e_sta_ps_mode_t out;
    out.valid = false;
    out.enable = false;
    out.timeout_ms = -1;

    if (mode == X1E_STA_PS_OFF) {
        out.valid = true;
        out.enable = false;
        out.timeout_ms = -1;
        return out;
    }
    if (mode == X1E_STA_PS_DEFAULT_ON) {
        out.valid = true;
        out.enable = true;
        out.timeout_ms = X1E_STA_PS_DEFAULT_TMO_MS;
        return out;
    }
    if (mode >= X1E_STA_PS_MIN_TMO_MS && mode <= X1E_STA_PS_MAX_TMO_MS) {
        out.valid = true;
        out.enable = true;
        out.timeout_ms = mode;
        return out;
    }
    return out;
}

/*
 * Update sliding-window unexpected-disconnect counter while STA PS is active.
 * Returns true iff the circuit breaker should trip back to PS OFF.
 */
static inline bool x1e_sta_ps_record_unexp_disconnect(uint64_t now_ms,
                                                      uint64_t *window_start_ms,
                                                      uint32_t *disc_in_window)
{
    if (!window_start_ms || !disc_in_window)
        return false;
    if (*window_start_ms == 0ULL || now_ms < *window_start_ms ||
        (now_ms - *window_start_ms) > X1E_STA_PS_DISC_WINDOW_MS) {
        *window_start_ms = (now_ms == 0ULL) ? 1ULL : now_ms;
        *disc_in_window = 1u;
        return false;
    }
    (*disc_in_window)++;
    return (*disc_in_window >= X1E_STA_PS_MAX_UNEXP_DISC);
}

static inline bool x1e_sta_ps_should_trip_errs(uint32_t errs)
{
    return errs >= X1E_STA_PS_MAX_ERRS;
}

#ifdef __cplusplus
}
#endif

#endif /* X1E_STA_PS_POLICY_H */
