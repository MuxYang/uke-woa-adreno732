#include <assert.h>
#include <stdio.h>
#include "a740_busy.h"

int main(void)
{
    assert(A740BusyElapsedUs(19200, 1000) == 1000);
    assert(A740BusyElapsedUs(19200, 150) == 150);
    assert(A740BusyElapsedUs(UINT64_MAX, UINT64_MAX) == 50000);
    assert(A740BusyElapsedUs(0, 1000) == 0);
    assert(A740BusyAccumulateDebt(58000, 5000) == 60000);
    assert(A740BusyAccumulateDebt(11000, 12000) == 23000);
    assert(A740BusyAccumulateDebt(UINT32_MAX, UINT32_MAX) == 60000);
    assert(A740BusyAccumulateDebt(-750, 250) == -500);
    assert(A740BusyAccumulateDebt(-750, 750) == 0);
    assert(A740BusyAccumulateDebt(-750, 1000) == 250);
    assert(A740BusyAccumulateDebt(300, -900) == -600);
    assert(A740BusyAccumulateDebt(-20000, -20000) == -30000);
    assert(A740BusyAccumulateDebt(INT32_MIN, INT32_MIN) == -30000);
    uint64_t a = A740BusyShare(1000, 0, 1, 7, 0);
    uint64_t b = A740BusyShare(1000, a, 2, 7, 0);
    uint64_t c = A740BusyShare(1000, a + b, 4, 7, 1);
    assert(a == 142 && b == 285 && c == 573 && a + b + c == 1000);
    assert(A740BusyShare(1000, 0, 0, 0, 0) == 0);
    assert(A740BusyUnusedUs(15000, 5000) == 10000);
    assert(A740BusyUnusedUs(15000, 15001) == 0);
    assert(A740IsTelemetry(0, 0, 0, 32));
    assert(!A740IsTelemetry(0, 0, 0, 0)); /* Legacy UMD empty render. */
    assert(!A740IsTelemetry(0, 0, 1, 32));
    assert(!A740IsTelemetry(2, 0, 0, 32));
    assert(!A740IsTelemetry(0, 32, 0, 32));
    puts("PASS: TELM classification, XO accounting, PID weighting/debt and budget refund");
    return 0;
}
