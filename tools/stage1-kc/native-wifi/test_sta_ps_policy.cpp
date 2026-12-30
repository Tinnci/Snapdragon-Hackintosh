// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for X1EStaPsPolicy.h (ASan/UBSan, C++17).

#include "X1EStaPsPolicy.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    // Valid modes
    auto m = x1e_sta_ps_parse_mode(0);
    assert(m.valid && !m.enable && m.timeout_ms == -1);

    m = x1e_sta_ps_parse_mode(1);
    assert(m.valid && m.enable && m.timeout_ms == 100);

    m = x1e_sta_ps_parse_mode(25);
    assert(m.valid && m.enable && m.timeout_ms == 25);

    m = x1e_sta_ps_parse_mode(250);
    assert(m.valid && m.enable && m.timeout_ms == 250);

    m = x1e_sta_ps_parse_mode(1000);
    assert(m.valid && m.enable && m.timeout_ms == 1000);

    // Invalid modes rejected
    const int bads[] = {-10, -1, 2, 10, 24, 1001, 5000};
    for (int bad : bads) {
        m = x1e_sta_ps_parse_mode(bad);
        assert(!m.valid && !m.enable);
    }

    // Error circuit breaker
    assert(!x1e_sta_ps_should_trip_errs(0u));
    assert(!x1e_sta_ps_should_trip_errs(2u));
    assert(x1e_sta_ps_should_trip_errs(3u));

    // Unexpected disconnect sliding window (2 within 60 s trips)
    uint64_t win = 0ULL;
    uint32_t cnt = 0u;
    assert(!x1e_sta_ps_record_unexp_disconnect(10000ULL, &win, &cnt));
    assert(win == 10000ULL && cnt == 1u);

    // Second disconnect 70 s later resets window -> does not trip
    assert(!x1e_sta_ps_record_unexp_disconnect(80001ULL, &win, &cnt));
    assert(win == 80001ULL && cnt == 1u);

    // Second disconnect 30 s later within window -> trips
    assert(x1e_sta_ps_record_unexp_disconnect(110000ULL, &win, &cnt));
    assert(cnt == 2u);

    // Null guards
    assert(!x1e_sta_ps_record_unexp_disconnect(1000ULL, nullptr, &cnt));
    assert(!x1e_sta_ps_record_unexp_disconnect(1000ULL, &win, nullptr));

    puts("test_sta_ps_policy: all assertions passed");
    return 0;
}
