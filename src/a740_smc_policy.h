#ifndef A740_SMC_POLICY_H
#define A740_SMC_POLICY_H

#include <stdint.h>

#define A740_SCM_GPU_INIT_REGS_FID  0x42002801u
#define A740_SCM_CP_APERTURE_FID    0x42000C1Bu

/* PAS owns any shared metadata until the call returns a terminal result. */
typedef enum {
    A740_ZAP_OFF,
    A740_ZAP_RUNNING,
    A740_ZAP_PENDING
} A740_ZAP_STATE;

static inline int A740PasPending(uint64_t result)
{
    return result == 1u || result == 2u || result == 3u;
}

static inline int A740PasWakeAck(uint64_t *regs, unsigned count)
{
    if (regs[0] != 3u || count >= 16u) return 0;
    uint32_t call = (uint32_t)regs[2];
    regs[0] = 0x42002401u;
    regs[1] = 1u;
    regs[2] = call;
    for (unsigned i = 3; i < 8; ++i) regs[i] = 0;
    return 1;
}

typedef enum {
    A740_SCM_APERTURE_FAILED,
    A740_SCM_APERTURE_PROGRAMMED,
    A740_SCM_APERTURE_UNSUPPORTED
} A740_SCM_APERTURE_RESULT;

static inline int A740ScmSkipAllowed(uint32_t fid)
{
#ifdef ADRENO_TARGET_UKE
    return fid == A740_SCM_GPU_INIT_REGS_FID || fid == A740_SCM_CP_APERTURE_FID;
#else
    (void)fid;
    return 0;
#endif
}

static inline int A740ScmShouldSkip(uint32_t fid, uint32_t first, uint32_t second)
{
    return A740ScmSkipAllowed(fid) && (fid == first || fid == second);
}

static inline A740_SCM_APERTURE_RESULT A740ScmApertureResult(int completed, uint64_t r0, uint64_t r1)
{
    if (!completed || r1 != 0u) return A740_SCM_APERTURE_FAILED;
    if (r0 == 0u) return A740_SCM_APERTURE_PROGRAMMED;
#ifdef ADRENO_TARGET_UKE
    /* SMCCC NOT_SUPPORTED may be sign-extended or written through w0. */
    if (r0 == UINT64_MAX || r0 == UINT32_MAX) return A740_SCM_APERTURE_UNSUPPORTED;
#endif
    return A740_SCM_APERTURE_FAILED;
}

#endif
