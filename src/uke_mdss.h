/*
 * Cliffs MDSS power domain. Included by disp.c for the Uke target only.
 * The image is the quiescent, single-plane splash configuration. Never
 * restore a client IOVA, trigger, W1C register, interrupt status or counter.
 * All offsets are byte offsets from the indicated block, not physical PAs.
 */
#pragma once

#define UKE_PHY_BASE       0x1000u
#define UKE_PLL_BASE       0x1500u
#define UKE_PHY_CLOCK      0x014u
#define UKE_PHY_POWER      0x024u
#define UKE_PHY_PLL_ENABLE 0x03cu
#define UKE_PHY_LANES      0x0a0u
#define UKE_PHY_STATUS     0x140u
#define UKE_PLL_LOCK       0x1b0u
#define UKE_DSI_CLOCK      0x11cu
#define UKE_DSI_SOFT_RESET 0x118u
#define UKE_DSC_ACTIVE     0x0e8u
#define UKE_DSC_FLUSH      0x104u

/* Parents before children. Byte and pixel clocks consume the PHY PLL. */
static const USHORT kMdssCore[] = {
    SHENG_CC_AHB_CBCR, SHENG_CC_MDP_CBCR, 0x8018, 0x8024, SHENG_CC_ESC0_CBCR, 0x803c
};
static const USHORT kMdssLink[] = { 0x8028, 0x8030, 0x802c, 0x8034, 0x8004, 0x8008 };

/* PHY 5.2 common configuration, lane wiring, timing and pad strengths.
 * CTRL_0, CLK_CFG1, LANE_CTRL0 and PLL_CNTRL need explicit sequencing. */
static const USHORT kPhyCfg[] = {
    0x020,0x110,0x028,0x02c,0x030,0x114,0x010,0x018,0x01c,0x034,0x038,0x040,
    0x0b4,0x0b8,0x0bc,0x0c0,0x0c4,0x0c8,0x0cc,0x0d0,0x0d4,0x0d8,0x0dc,0x0e0,0x0e4,0x0e8,
    0x0ec,0x0f0,0x0f4,0x0f8,0x0fc,0x100,0x104,0x108,0x10c,0x1ac
};
static const USHORT kLaneCfg[] = { 0,4,8,0x10,0x14,0x18 };
/* 4 nm PLL analog loop, calibration, frequency detectors, dividers,
 * SSC, band-specific gain, lock delay, bias and VCO controls. */
static const USHORT kPllCfg[] = {
    0x000,0x004,0x008,0x00c,0x010,0x014,0x018,0x01c,0x020,0x024,0x028,0x030,0x034,0x038,0x03c,
    0x040,0x044,0x048,0x04c,0x050,0x054,0x058,0x05c,0x060,0x064,0x068,0x06c,0x070,0x074,
    0x078,0x07c,0x080,0x084,0x088,0x08c,0x090,0x094,0x098,0x09c,0x0a0,0x0a4,0x0a8,0x0ac,
    0x0c4,0x0c8,0x0cc,0x0d0,0x0d4,0x0d8,0x0dc,0x0e0,0x0e4,0x0e8,0x0ec,0x0f0,0x0f4,0x0f8,0x0fc,
    0x100,0x104,0x108,0x10c,0x110,0x114,0x118,0x11c,0x120,0x124,0x128,0x12c,0x130,0x134,
    0x138,0x13c,0x140,0x144,0x148,0x14c,0x150,0x154,0x158,0x15c,0x160,0x164,0x168,0x16c,
    0x170,0x174,0x178,0x17c,0x180,0x194,0x198,0x19c,0x1a4,0x1a8,0x1d0,0x1d4,0x1d8,
    0x1dc,0x1e0,0x1e4,0x1e8,0x1f0,0x214,0x234,0x238,0x23c
};
static const USHORT kDsiCfg[] = {
    0x010,0x014,0x018,0x01c,0x020,0x024,0x028,0x030,0x034,0x038,0x03c,0x040,0x044,
    0x050,0x084,0x088,0x0b0,0x0b8,0x0bc,0x0c4,0x0cc,0x100,0x104,0x10c,0x194,0x1b8,0x1cc,
    0x2a0,0x2a4,0x2bc,0x2c0,0x2d8,0x310,0x330,0x1e8
};
static const USHORT kTopCfg[] = { 0x004,0x2f8,0x3f0,0x3f4,0x2f4 };
static const USHORT kPipeCfg[] = {
    0x000,0x008,0x00c,0x010,0x014,0x024,0x028,0x030,0x034,0x038,0x040,
    0x060,0x064,0x06c,0x074,0x078,0x0b4,0x100,0x104,0x108,0x110,0x114,0x118,
    0x120,0x124,0x128,0x134,0x170
};
static const USHORT kMixerCfg[] = { 0,4,8,0x10,0x20,0x24,0x38,0x3c,0x50,0x54,0x68,0x6c };
static const USHORT kDitherCfg[] = { 0xe0,0xe4,0xe8,0xec,0xf0,0xf4 };
static const USHORT kDscEncoder[] = {
    0x00,0x18,0x30,0x34,0x38,0x3c,0x40,0x44,0x48,0x4c,0x50,0x54,0x58,0x5c,0x60,0x64,
    0x68,0x6c,0x70,0x74,0x78,0x7c,0x80,0x84,0x88,0x8c,0x90,0x94,0x98
};
static const USHORT kDscCtl[] = { 0x04,0x08,0x0c,0x10,0x14,0x00 };
static const USHORT kIntfCfg[] = {
    0x004,0x008,0x00c,0x014,0x01c,0x024,0x02c,0x034,0x03c,0x040,
    0x044,0x048,0x04c,0x050,0x060,0x064,0x068,0x090,0x0a8,0x170,0x25c
};
static const USHORT kCtlCfg[] = {
    0x000,0x004,0x014,0x040,0x044,0x070,0x074,0x0a0,0x0a4,0x0b8,0x0bc,
    0x0e4,UKE_DSC_ACTIVE,0x0f4,0x0fc,0x134
};

typedef struct {
    ULONG Phy[RTL_NUMBER_OF(kPhyCfg)], Lane[5][RTL_NUMBER_OF(kLaneCfg)];
    ULONG Pll[RTL_NUMBER_OF(kPllCfg)], Dsi[RTL_NUMBER_OF(kDsiCfg)];
    ULONG Power, Clock, Lanes, PllEnable, ControllerClock, Irq, LaneControl, VidTotal;
    ULONG Pipe[RTL_NUMBER_OF(kPipeCfg)], Mixer[RTL_NUMBER_OF(kMixerCfg)];
    ULONG Dither[RTL_NUMBER_OF(kDitherCfg)], Encoder[RTL_NUMBER_OF(kDscEncoder)];
    ULONG Dsc[RTL_NUMBER_OF(kDscCtl)], Intf[RTL_NUMBER_OF(kIntfCfg)];
} UKE_MDSS_HALF;

static struct {
    ULONG Core[RTL_NUMBER_OF(kMdssCore)], Link[RTL_NUMBER_OF(kMdssLink)];
    ULONG Top[RTL_NUMBER_OF(kTopCfg)], Ctl[RTL_NUMBER_OF(kCtlCfg)];
    ULONG Gdsc, DscMask, DscCommon, MergeMask, MergeMode;
    BOOLEAN PoweredDown;
    UKE_MDSS_HALF Half[2];
} g_MdssImage;

static VOID UkeRegisters(volatile UCHAR *Base, const USHORT *Offsets, ULONG *Image,
                         ULONG Count, BOOLEAN Restore)
{
    for (ULONG i = 0; i < Count; ++i) {
        if (Restore) DispWriteReg(Base, Offsets[i], Image[i]);
        else Image[i] = DispReadReg(Base, Offsets[i]);
    }
}

#define UKE_REGS(base, table, image, restore) \
    UkeRegisters((base), (table), (image), RTL_NUMBER_OF(table), (restore))

static VOID UkePipelineImage(BOOLEAN Restore)
{
    volatile UCHAR *mdp = g_MdpVa;
    UKE_REGS(mdp, kTopCfg, g_MdssImage.Top, Restore);
    for (ULONG i = 0; i < 2; ++i) {
        UKE_MDSS_HALF *h = &g_MdssImage.Half[i];
        UKE_REGS(mdp + (i ? g_RightSsppOff : g_LeftSsppOff), kPipeCfg, h->Pipe, Restore);
        UKE_REGS(mdp + (i ? DPU9_MPO_LM1_OFF : DPU9_MPO_LM0_OFF), kMixerCfg, h->Mixer, Restore);
        UKE_REGS(mdp + 0x69000 + 0x1000*i, kDitherCfg, h->Dither, Restore);
        if (g_MdssImage.DscMask & (1u << i)) {
            UKE_REGS(mdp + 0x80100 + 0x100*i, kDscEncoder, h->Encoder, Restore);
            UKE_REGS(mdp + 0x80f00 + 0x80*i, kDscCtl, h->Dsc, Restore);
        }
        UKE_REGS(mdp + kPanelIntf[i], kIntfCfg, h->Intf, Restore);
    }
    if (g_MdssImage.DscMask) {
        if (Restore) DispWriteReg(mdp, 0x80000, g_MdssImage.DscCommon);
        else g_MdssImage.DscCommon = DispReadReg(mdp, 0x80000);
    }
    if (g_MdssImage.MergeMask) {
        if (Restore) DispWriteReg(mdp, 0x4e000, g_MdssImage.MergeMode);
        else g_MdssImage.MergeMode = DispReadReg(mdp, 0x4e000);
    }
    UKE_REGS(mdp + g_ActiveCtlOff, kCtlCfg, g_MdssImage.Ctl, Restore);
}

static VOID UkePhyImage(ULONG Index, BOOLEAN Restore)
{
    UKE_MDSS_HALF *h = &g_MdssImage.Half[Index];
    volatile UCHAR *phy = g_Panel.Dsi[Index] + UKE_PHY_BASE;
    UKE_REGS(phy, kPhyCfg, h->Phy, Restore);
    for (ULONG lane = 0; lane < 5; ++lane)
        UKE_REGS(phy + 0x200 + lane*0x80, kLaneCfg, h->Lane[lane], Restore);
    UKE_REGS(g_Panel.Dsi[Index] + UKE_PLL_BASE, kPllCfg, h->Pll, Restore);
}

/* Both the sleep image and a fresh S4 firmware handoff must reference
 * the reserved framebuffer before switching SMMU ownership. The power
 * owner checks the domain and holds the scan lock before reading it. */
static BOOLEAN UkeSplashAddressesValid(VOID)
{
    ULONG fb = (ULONG)g_PostInfo.PhysicAddress.QuadPart;
    ULONG right = DispReadReg(g_MdpVa, g_RightSsppOff + DPU9_SSPP_SRC0_ADDR);
    return DispReadReg(g_MdpVa, g_LeftSsppOff + DPU9_SSPP_SRC0_ADDR) == fb &&
           (right == fb || right == fb + mdp_compute_dual_dsi_right_offset(g_PostInfo.Width, 4));
}

static NTSTATUS UkeSaveMdss(VOID)
{
    if (!g_ZeroCopyHwVerified || !g_MpoTopologyVerified || !IsG116GateOpen(g_DispCcVa, TRUE))
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    g_MdssImage.DscMask = MmioR32(g_MdpVa, g_ActiveCtlOff + UKE_DSC_ACTIVE);
    g_MdssImage.MergeMask = MmioR32(g_MdpVa, g_ActiveCtlOff + DPU9_CTL_MERGE_3D_ACTIVE);
    if (g_MdssImage.DscMask & ~3u || g_MdssImage.MergeMask & ~1u ||
        MmioR32(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_FETCH_PIPE_ACT) != (3u << 16) ||
        MmioR32(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE) != 6u)
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    if (!UkeSplashAddressesValid()) return STATUS_DEVICE_BUSY;

    g_MdssImage.Gdsc = MmioR32(g_DispCcVa, SHENG_CC_CORE_GDSCR) & ~0x80000000u;
    UKE_REGS(g_DispCcVa, kMdssCore, g_MdssImage.Core, FALSE);
    UKE_REGS(g_DispCcVa, kMdssLink, g_MdssImage.Link, FALSE);
    for (ULONG i = 0; i < 2; ++i) {
        volatile UCHAR *dsi = g_Panel.Dsi[i], *phy = dsi + UKE_PHY_BASE;
        UKE_MDSS_HALF *h = &g_MdssImage.Half[i];
        h->Power = MmioR32(phy, UKE_PHY_POWER);
        h->Clock = MmioR32(phy, UKE_PHY_CLOCK);
        h->Lanes = MmioR32(phy, UKE_PHY_LANES);
        h->PllEnable = MmioR32(phy, UKE_PHY_PLL_ENABLE);
        h->ControllerClock = MmioR32(dsi, UKE_DSI_CLOCK);
        h->VidTotal = MmioR32(dsi, DSI6G_VID_TOTAL);
        h->Irq = MmioR32(dsi, DSI6G_INT_CTRL) & UKE_DSI_IRQ_MASK;
        h->LaneControl = MmioR32(dsi, 0xac) & (1u << 28); /* force clock HS */
        if (!h->Power || h->Power == MAXULONG || h->PllEnable > 1u ||
            h->Clock == MAXULONG || h->Lanes == MAXULONG || h->ControllerClock == MAXULONG ||
            !h->VidTotal || h->VidTotal == MAXULONG ||
            !(h->Lanes & 0x1fu) || !UkeWaitBits(phy, UKE_PHY_STATUS, 1, 1) ||
            (h->PllEnable && !UkeWaitBits(dsi + UKE_PLL_BASE, UKE_PLL_LOCK, 1, 1)))
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        UkePhyImage(i, FALSE);
        UKE_REGS(dsi, kDsiCfg, h->Dsi, FALSE);
    }
    if (!g_MdssImage.Half[0].PllEnable) return STATUS_DEVICE_CONFIGURATION_ERROR;
    UkePipelineImage(FALSE);
    return STATUS_SUCCESS;
}

static BOOLEAN UkeBranches(const USHORT *Offsets, const ULONG *Saved, ULONG Count, BOOLEAN On)
{
    for (ULONG n = 0; n < Count; ++n) {
        ULONG i = On ? n : Count - 1 - n;
        if (!(Saved[i] & 1u)) continue;
        ULONG value = MmioR32(g_DispCcVa, Offsets[i]);
        if (value == MAXULONG) return FALSE;
        MmioW32(g_DispCcVa, Offsets[i], On ? value | 1u : value & ~1u);
        if (!UkeWaitBits(g_DispCcVa, Offsets[i], 0x80000001u, On ? 1u : 0x80000000u))
            return FALSE;
    }
    return TRUE;
}

/* Stop children before parents. On a failed restart the controllers
 * might still be unclocked, so skip controller MMIO in that case. */
static NTSTATUS UkeMdssPowerDown(BOOLEAN ControllersLive)
{
    if (ControllersLive) {
        for (LONG i = 1; i >= 0; --i) {
            MmioW32(g_Panel.Dsi[i], DSI6G_CTRL, 0);
            MmioW32(g_Panel.Dsi[i], UKE_DSI_CLOCK, 0);
        }
    }
    if (!UkeBranches(kMdssLink, g_MdssImage.Link, RTL_NUMBER_OF(kMdssLink), FALSE))
        return STATUS_IO_TIMEOUT;
    for (LONG i = 1; i >= 0; --i) {
        volatile UCHAR *phy = g_Panel.Dsi[i] + UKE_PHY_BASE;
        MmioW32(phy, UKE_PHY_CLOCK, g_MdssImage.Half[i].Clock & ~0x20u);
        MmioW32(phy, UKE_PHY_PLL_ENABLE, 0);
        if (g_MdssImage.Half[i].PllEnable &&
            !UkeWaitBits(g_Panel.Dsi[i] + UKE_PLL_BASE, UKE_PLL_LOCK, 1, 0)) return STATUS_IO_TIMEOUT;
        MmioW32(phy, UKE_PHY_LANES, 0);
        MmioW32(phy, UKE_PHY_POWER, 0);
        if (!UkeWaitBits(phy, UKE_PHY_POWER, 0xff, 0)) return STATUS_IO_TIMEOUT;
    }
    if (!UkeBranches(kMdssCore, g_MdssImage.Core, RTL_NUMBER_OF(kMdssCore), FALSE))
        return STATUS_IO_TIMEOUT;
    __dsb(_ARM64_BARRIER_SY);
    MmioW32(g_DispCcVa, SHENG_CC_CORE_GDSCR, g_MdssImage.Gdsc | 1u);
    if (!UkeWaitBits(g_DispCcVa, SHENG_CC_CFG_GDSCR, 0x18000, 0x8000) ||
        !UkeWaitBits(g_DispCcVa, SHENG_CC_CORE_GDSCR, 0x80000001u, 1u))
        return STATUS_IO_TIMEOUT;
    g_MdssImage.PoweredDown = TRUE;
    return STATUS_SUCCESS;
}

/* g_ScanLock and PowerLock held. Keep public MDP access shut on any
 * failure so another D0 can retry from the same immutable image. */
static NTSTATUS UkeRestoreMdssLocked(VOID)
{
    if (!g_Panel.MmioBlocked) return STATUS_SUCCESS;
    g_MdssImage.PoweredDown = FALSE;
    MmioW32(g_DispCcVa, SHENG_CC_CORE_GDSCR, g_MdssImage.Gdsc);
    if (!UkeWaitBits(g_DispCcVa, SHENG_CC_CFG_GDSCR, 0x18000, 0x10000) ||
        !UkeWaitBits(g_DispCcVa, SHENG_CC_CORE_GDSCR, 0x80000007u, 0x80000000u) ||
        !UkeBranches(kMdssCore, g_MdssImage.Core, RTL_NUMBER_OF(kMdssCore), TRUE) ||
        !IsG116GateOpen(g_DispCcVa, TRUE)) return STATUS_IO_TIMEOUT;
    for (ULONG i = 0; i < 2; ++i) {
        UKE_MDSS_HALF *h = &g_MdssImage.Half[i];
        volatile UCHAR *phy = g_Panel.Dsi[i] + UKE_PHY_BASE;
        MmioW32(phy, UKE_PHY_PLL_ENABLE, 0);
        MmioW32(phy, UKE_PHY_POWER, h->Power);
        KeStallExecutionProcessor(10);
        if (!UkeWaitBits(phy, UKE_PHY_STATUS, 1, 1)) return STATUS_IO_TIMEOUT;
        MmioW32(phy, UKE_PHY_CLOCK, h->Clock & ~0x20u);
        UkePhyImage(i, TRUE);
        MmioW32(phy, UKE_PHY_LANES, h->Lanes);
    }
    __dsb(_ARM64_BARRIER_SY);
    for (ULONG i = 0; i < 2; ++i) {
        if (!g_MdssImage.Half[i].PllEnable) continue;
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        MmioW32(dsi + UKE_PHY_BASE, UKE_PHY_PLL_ENABLE, 1);
        if (!UkeWaitBits(dsi + UKE_PLL_BASE, UKE_PLL_LOCK, 1, 1)) return STATUS_IO_TIMEOUT;
    }
    for (ULONG i = 0; i < 2; ++i)
        MmioW32(g_Panel.Dsi[i] + UKE_PHY_BASE, UKE_PHY_CLOCK, g_MdssImage.Half[i].Clock);
    if (!UkeBranches(kMdssLink, g_MdssImage.Link, RTL_NUMBER_OF(kMdssLink), TRUE))
        return STATUS_IO_TIMEOUT;
    for (LONG i = 1; i >= 0; --i) {
        UKE_MDSS_HALF *h = &g_MdssImage.Half[i];
        volatile UCHAR *dsi = g_Panel.Dsi[i];
        MmioW32(dsi, UKE_DSI_CLOCK, h->ControllerClock);
        MmioW32(dsi, UKE_DSI_SOFT_RESET, 1);
        KeStallExecutionProcessor(10);
        MmioW32(dsi, UKE_DSI_SOFT_RESET, 0);
        UKE_REGS(dsi, kDsiCfg, h->Dsi, TRUE);
        MmioW32(dsi, DSI6G_VID_TOTAL, h->VidTotal);
        MmioW32(dsi, 0xac, h->LaneControl);
        MmioW32(dsi, DSI6G_INT_CTRL, h->Irq);
        MmioW32(dsi, DSI6G_CTRL, (g_Panel.Video[i] & ~2u) | 4u);
        if (MmioR32(dsi, DSI6G_VID_TOTAL) != h->VidTotal ||
            MmioR32(dsi, DSI6G_CTRL) != ((g_Panel.Video[i] & ~2u) | 4u))
            return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    UkePipelineImage(TRUE);
    __dsb(_ARM64_BARRIER_SY);
    if (DispReadReg(g_MdpVa, g_ActiveCtlOff + DPU_CTL_INTF_ACTIVE) != 6u ||
        DispReadReg(g_MdpVa, g_ActiveCtlOff + DPU9_MPO_CTL_FETCH_PIPE_ACT) != (3u << 16) ||
        DispReadReg(g_MdpVa, g_ActiveCtlOff + UKE_DSC_ACTIVE) != g_MdssImage.DscMask ||
        DispReadReg(g_MdpVa, g_LeftSsppOff + DPU9_SSPP_SRC0_ADDR) != (ULONG)g_PostInfo.PhysicAddress.QuadPart)
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    InterlockedExchange(&g_Panel.MmioBlocked, 0);
    return STATUS_SUCCESS;
}

static NTSTATUS UkeCollapseMdssLocked(VOID)
{
    if (g_Panel.MmioBlocked) {
        if (g_MdssImage.PoweredDown) return STATUS_SUCCESS;
        if (!IsG116GateOpen(g_DispCcVa, TRUE)) return STATUS_DEVICE_NOT_READY;
        return UkeMdssPowerDown(FALSE);
    }
    if (!g_Panel.Asleep || g_DpActive || !g_DpNeedResumeResync ||
        g_WaveOwned || g_WaveDeferredMask) return STATUS_DEVICE_BUSY;
    NTSTATUS st = UkeSaveMdss();
    if (!NT_SUCCESS(st)) return st;
    InterlockedExchange(&g_Panel.MmioBlocked, 1);
    ULONGLONG deadline = KeQueryInterruptTime() + 300000ULL;
    while (InterlockedCompareExchange(&g_Panel.MmioUsers, 0, 0)) {
        if (KeQueryInterruptTime() >= deadline) {
            InterlockedExchange(&g_Panel.MmioBlocked, 0);
            return STATUS_DEVICE_BUSY;
        }
        UkePanelDelay(1);
    }
    st = UkeMdssPowerDown(TRUE);
    if (!NT_SUCCESS(st)) return st;
    ++g_Panel.CollapseCount;
    return STATUS_SUCCESS;
}
#undef UKE_REGS
