#pragma once
/*
 * uke_a732_cfg.h - Qualcomm SM7675 (Cliffs) / Adreno 732 (0x43030B00) Hardware Configuration
 *
 * Verified against:
 *   - Xiaomi Pad 7 (uke) live DT dump (uke-gpu-inputs.json, uke-cliffs7p.dts)
 *   - Xiaomi_Kernel_OpenSource-uke (drivers/clk/qcom/gcc-cliffs.c, gpucc-cliffs.c, gdsc.c)
 *   - senemos-uke-kernel-mainline patch 0036-uke-adreno732-render.patch
 *   - UniXNU Sm7675Platform (ShengGmuCommandDb.c, ShengGmuVotes.c, AdrenoHfiVotes.c, AdrenoHfiStartup.c)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#ifdef ADRENO_TARGET_UKE

/* GPU0 _CRS order and SM7675 DPU 10.1 MDP_SSPP_TOP0_INTR (MDP base 0x0ae01000).
 * The catalog's INTF_1 VSync is bit 27. INTF_0 follows the SM8650/SM8550 TOP0
 * layout at bit 25; verify it against advancing INTF_0 frames before handoff. */
#define UKE_KGSL_GSI            0x14Cu
#define UKE_DPU_GSI             0x073u
#define UKE_DPU_INTR_ENABLE     0x010u
#define UKE_DPU_INTR_STATUS     0x014u
#define UKE_DPU_INTR_CLEAR      0x018u
#define UKE_DPU_INTF0_VSYNC     (1u << 25)
#define UKE_DPU_INTF1_VSYNC     (1u << 27)

#define UKE_A732_CHIP_ID        0x43030B00ULL
#define UKE_A732_GPU_ID         732ULL
#define UKE_A732_GMU_CHIP_ID    0x070B0000U
#define UKE_A732_GMEM_BASE      0x01000000ULL
#define UKE_A732_GMEM_SIZE      0x00180000ULL   /* 1.5 MiB GMEM */
#define UKE_A732_MAX_FREQ_HZ    950000000ULL
#define UKE_A732_PREEMPT_REC_SZ (2196u * 1024u)

#define UKE_PA_ZAP_REGION       0x9899A000ULL
#define UKE_PA_TSENS_GPU_TM     0x0C229000ULL   /* SM7675 TSENS1 TM (sensors 8..11 = gpuss-0..3) */
#define UKE_TSENS_GPU_FIRST_CH  8u
#define UKE_TSENS_GPU_COUNT     4u

#define UKE_GMU_ICACHE_END      0x00018000u     /* gen71100_gmu.bin: 0x00004000..0x0001781c (20 pages) */
#define UKE_GMU_POOL_PAGES      119u            /* 6 PT pages + 113 data pages */
#define UKE_GMU_HFI_DATA_OFF    109u            /* Page offset of HFI inside dataVa */

/* QCOM SCM GPU init SMC (drivers/firmware/qcom/qcom_scm.h) */
#define UKE_QCOM_SCM_GPU_ALWAYS_EN_REQ   (1ULL << 0)
#define UKE_QCOM_SCM_GPU_BCL_EN_REQ      (1ULL << 1)

typedef struct _UKE_GPU_OPP_ENTRY {
    ULONGLONG Hz;
    ULONG     Level;
    ULONG     Kbps;
    ULONG     BwIdx;
    ULONG     AcdPresent;
    ULONG     AcdVal;
} UKE_GPU_OPP_ENTRY;

/* Exact live uke-gpu-inputs.json OPP table (10 entries: index 0 is zero/off, 1..9 are active 255..950 MHz) */
static const UKE_GPU_OPP_ENTRY kUkeGpuOpps[10] = {
    {         0ULL,   0u,        0u, 0u, 0u,          0u },
    { 255000000ULL,  56u,  2136718u, 1u, 1u, 2284806141u },
    { 353000000ULL,  64u,  6074218u, 2u, 1u, 2284609533u },
    { 500000000ULL, 128u,  6671875u, 3u, 1u, 2821283837u },
    { 633000000ULL, 192u, 12449218u, 4u, 1u, 2284412925u },
    { 684000000ULL, 224u, 12449218u, 4u, 1u, 2284412925u },
    { 736000000ULL, 256u, 12449218u, 4u, 1u, 2284412925u },
    { 835000000ULL, 320u, 14398437u, 5u, 1u, 2821218301u },
    { 900000000ULL, 384u, 16500000u, 6u, 1u, 2821218301u },
    { 950000000ULL, 400u, 16500000u, 6u, 1u, 2821218301u },
};

static const ULONGLONG kUkeGmuOppHz[3]  = { 0ULL, 220000000ULL, 550000000ULL };
static const ULONG     kUkeGmuOppLvl[3] = { 0u, 64u, 128u };
static const ULONG     kUkeBwKbps[7]    = { 0u, 2136718u, 6074218u, 6671875u, 12449218u, 14398437u, 16500000u };

typedef struct _UKE_CMDDB_RAW_ENTRY {
    ULONG  Addr;
    USHORT AuxLen;
    UCHAR  Aux[256];
} UKE_CMDDB_RAW_ENTRY;

static __inline BOOLEAN UkeCmdDbLookupRaw(const volatile UCHAR *CmdDb, SIZE_T CmdDbSize,
                                          PCSTR Name, UKE_CMDDB_RAW_ENTRY *Out)
{
    if (CmdDb == NULL || Out == NULL || CmdDbSize < 144u) {
        return FALSE;
    }
    RtlZeroMemory(Out, sizeof(*Out));
    if (CmdDb[4] != 0xDB || CmdDb[5] != 0x30 || CmdDb[6] != 0x03 || CmdDb[7] != 0x0C) {
        return FALSE;
    }
    SIZE_T nlen = strlen(Name);
    if (nlen > 8u) {
        nlen = 8u;
    }
    for (ULONG i = 0u; i < 8u; i++) {
        const volatile UCHAR *r = CmdDb + 8u + 16u * i;
        USHORT slv  = *(const volatile USHORT *)(r + 0);
        USHORT hOff = *(const volatile USHORT *)(r + 2);
        USHORT dOff = *(const volatile USHORT *)(r + 4);
        USHORT cnt  = *(const volatile USHORT *)(r + 6);
        if (slv == 0u) {
            break;
        }
        if (144u + (SIZE_T)hOff + 24u * (SIZE_T)cnt > CmdDbSize) {
            continue;
        }
        const volatile UCHAR *e = CmdDb + 144u + hOff;
        for (ULONG j = 0u; j < cnt; j++, e += 24u) {
            BOOLEAN match = TRUE;
            for (ULONG k = 0u; k < 8u; k++) {
                UCHAR c = (k < nlen) ? (UCHAR)Name[k] : 0;
                if (e[k] != c) {
                    match = FALSE;
                    break;
                }
            }
            if (match) {
                Out->Addr = *(const volatile ULONG *)(e + 16);
                USHORT alen = *(const volatile USHORT *)(e + 20);
                USHORT aoff = *(const volatile USHORT *)(e + 22);
                ULONG absOff = 144u + (ULONG)dOff + (ULONG)aoff;
                if (alen > 0u && absOff + alen <= CmdDbSize) {
                    USHORT copyLen = (alen <= sizeof(Out->Aux)) ? alen : (USHORT)sizeof(Out->Aux);
                    for (USHORT b = 0u; b < copyLen; b++) {
                        Out->Aux[b] = CmdDb[absOff + b];
                    }
                    Out->AuxLen = copyLen;
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

static __inline USHORT UkeReadLe16(const UCHAR *P)
{
    return (USHORT)(P[0] | ((USHORT)P[1] << 8));
}

static __inline ULONG UkeReadLe32(const UCHAR *P)
{
    return (ULONG)P[0] | ((ULONG)P[1] << 8) | ((ULONG)P[2] << 16) | ((ULONG)P[3] << 24);
}

/* Exact AdrenoHfiArcVotes() logic from UniXNU/kits/AdrenoFirmware/AdrenoHfiVotes.c */
static __inline BOOLEAN UkeComputeArcVotes(const ULONG *Levels, ULONG Count,
                                  const UKE_CMDDB_RAW_ENTRY *Primary,
                                  const UKE_CMDDB_RAW_ENTRY *Secondary,
                                  ULONG *OutVotes)
{
    if (Levels == NULL || Primary == NULL || Secondary == NULL || OutVotes == NULL ||
        Count == 0u || Count > 16u || Primary->AuxLen < 2u || Secondary->AuxLen < 2u) {
        return FALSE;
    }
    ULONG pCount = Primary->AuxLen / 2u;
    ULONG sCount = Secondary->AuxLen / 2u;
    for (ULONG i = 0u; i < Count; i++) {
        ULONG lvl = Levels[i];
        ULONG p = 0u;
        ULONG s = 0u;
        while (p < pCount && (ULONG)UkeReadLe16(Primary->Aux + 2u * p) < lvl) {
            p++;
        }
        if (p >= pCount) {
            return FALSE;
        }
        for (ULONG j = 0u; j < sCount; j++) {
            USHORT v = UkeReadLe16(Secondary->Aux + 2u * j);
            if ((ULONG)v >= lvl) {
                s = j;
                break;
            }
            if (v != 0u) {
                s = j;
            }
        }
        OutVotes[i] = ((ULONG)UkeReadLe16(Primary->Aux + 2u * p) << 16) | (s << 8) | p;
    }
    return TRUE;
}

typedef struct _UKE_BCM_POLICY {
    ULONG Address;
    ULONG Unit;
    ULONG Width;
    ULONG Vcd;
    ULONG BusWidth;
    ULONG Fixed;
    ULONG PerfMode;
    ULONG PerfModeKbps;
} UKE_BCM_POLICY;

/* Exact AdrenoHfiBuildBandwidth() logic from UniXNU/kits/AdrenoFirmware/AdrenoHfiVotes.c */
static __inline BOOLEAN UkeBuildBcmPolicy(const volatile UCHAR *CmdDb, SIZE_T CmdDbSize,
                                 PCSTR Name, ULONG BusWidth, ULONG Fixed,
                                 ULONG PerfMode, ULONG PerfModeKbps,
                                 UKE_BCM_POLICY *Out)
{
    UKE_CMDDB_RAW_ENTRY raw;
    if (!UkeCmdDbLookupRaw(CmdDb, CmdDbSize, Name, &raw) || raw.Addr == 0u || raw.AuxLen != 8u) {
        return FALSE;
    }
    Out->Address      = raw.Addr;
    Out->Unit         = UkeReadLe32(raw.Aux);
    Out->Width        = UkeReadLe16(raw.Aux + 4u);
    Out->Vcd          = raw.Aux[6];
    Out->BusWidth     = BusWidth;
    Out->Fixed        = Fixed;
    Out->PerfMode     = PerfMode;
    Out->PerfModeKbps = PerfModeKbps;
    if (!Fixed && (Out->Unit == 0u || Out->Width == 0u || Out->BusWidth == 0u)) {
        return FALSE;
    }
    return TRUE;
}

#endif /* ADRENO_TARGET_UKE */
