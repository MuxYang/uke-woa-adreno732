#pragma once

/* POWER_ACTION values are part of the Windows driver interface. The host
 * tests use these values without including the WDK headers. */
enum {
    A740_POWER_HIBERNATE = 3,
    A740_POWER_SHUTDOWN = 4,
    A740_POWER_SHUTDOWN_RESET = 5,
    A740_POWER_SHUTDOWN_OFF = 6
};

static inline int A740PowerIsSystemDown(unsigned action)
{
    return action == A740_POWER_HIBERNATE || action == A740_POWER_SHUTDOWN ||
           action == A740_POWER_SHUTDOWN_RESET || action == A740_POWER_SHUTDOWN_OFF;
}

enum {
    A740_IOCTL_CALLER = 1,
    A740_IOCTL_WORKER = 2,
    A740_IOCTL_OWNERS = A740_IOCTL_CALLER | A740_IOCTL_WORKER
};

/* previous is the value returned by the atomic removal of owner. */
static inline int A740IoctlLastOwner(unsigned previous, unsigned owner)
{
    return previous == owner;
}

/* StopDevice invalidates callers that were waiting for the endpoint.
 * A timed-out worker owns its events until its final access to the slot. */
static inline int A740IoctlCanQueue(unsigned acquired, unsigned current, int stopping,
                                    int hasThread, int workerActive)
{
    return acquired == current && !stopping && (hasThread || !workerActive);
}
