/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T6020 (M2 Pro, J414s). Included by sleep.c. UNTESTED on integration/aurora:
 * deep sleep is offered only with apple_sleep.deep=1, and a sleep refuses at
 * .begin before any SMC slpa unless apple_sleep.untested_commit=1.
 *
 * Structure follows T6030 (sleep-t6030.h) on the shared early_context path:
 * the whole entry runs inside cpu_suspend() on saved boot-core context, with
 * T6020's register map, M2 Avalanche/Blizzard CYC_OVRD + ACC_OVRD deep WFI,
 * commit_regs, post_timer double commit write, and wake restore.
 *
 * Hardware addresses and verified quiesce/wake order come from
 * JJRPF/Aurora-DeepIdle (J414s runs R56A..R61R, macOS 13.5 / 14.8.9 traces)
 * and Ante042/linux (t600x-s2r-reference):
 *  - CPU topology: E cluster (aff1=0, cores 0..3), P0 (aff1=1, cores 0..3),
 *    P1 (aff1=2, cores 0..3); cpu-start stride is 4 at 0x28e0a8000.
 *  - Full PMGR quiesce at commit: held display/USB domains + all 110 macOS-OFF
 *    PMGR domains (clearing AUTO_ENABLE in 2 reverse passes), leaving
 *    apcie_gp* domains powered so Wi-Fi/BT and the SD reader relink on wake.
 *  - Coprocessor ASC halt, PCIe RC teardown, AMCC error-enable clear across
 *    all 4 planes, cluster DVFS APSC_DIS, ClkGen/PLL park, and MCC/SLC drain.
 *  - WD0 and WD1 are disarmed before commit (WD2 acts as the 60 s commit
 *    safety watchdog); secondaries stay held until apple_sleep_commit()
 *    releases them after commit 1 -> AIC mask-all -> 520 us -> commit 2.
 *  - On wake: restore PLL/ClkGen/clusters/CPM/DVFS/AMCC, restore all active
 *    PMGR domains in multi-pass order before touching pinctrl, restore SEP
 *    power word (clearing DEV_DISABLE), then restore AP GPIO pins.
 *  - Maverick PMU scratch (0x6004..0x6007 on nub-spmi0 USID 0xb) records
 *    single-byte stage breadcrumbs for post-reset diagnostics.
 */

#include "sleep-t6020-tables.h"

/* "ps" (pmgr 0x28e080000) */
#define T6020_PS_CPU(cl, core)		(0x20 * (cl) + 8 * (core))
#define T6020_PS_ECPM			0x060
#define T6020_PS_PCPM0			0x068
#define T6020_PS_PCPM1			0x070
#define T6020_PS_GPIO			0x120
#define T6020_PS_AFNC1_LW2		0x210
#define T6020_PS_ATC0_COMMON		0x228
#define T6020_PS_ATC1_COMMON		0x230
#define T6020_PS_ATC2_COMMON		0x238
#define T6020_PS_ATC3_COMMON		0x240
#define T6020_PS_DISPEXT1_SYS		0x248
#define T6020_PS_DISPEXT0_SYS		0x258
#define T6020_PS_ATC0_PCIE		0x278
#define T6020_PS_ATC1_PCIE		0x288
#define T6020_PS_ATC2_PCIE		0x298
#define T6020_PS_ATC3_PCIE		0x2a8
#define T6020_PS_DISPEXT1_FE		0x2b0
#define T6020_PS_DISPEXT1_CPU0		0x2b8
#define T6020_PS_DISPEXT0_FE		0x2c0
#define T6020_PS_PMP			0x2c8
#define T6020_PS_PMS_SRAM		0x2d0
#define T6020_PS_DISPEXT0_CPU0		0x2d8

/* "ps-east" (pmgr_east 0x290280000) */
#define T6020_PSE_AFNC2_LW1		0x178
#define T6020_PSE_AFNC2_IOA		0x160
#define T6020_PSE_AFNC2_LS		0x168
#define T6020_PSE_APCIE_GP		0x198
#define T6020_PSE_ANS2			0x1a8
#define T6020_PSE_DISP0_SYS		0x1b0
#define T6020_PSE_SIO			0x1c0
#define T6020_PSE_DISP0_FE		0x1d0
#define T6020_PSE_DISP0_CPU0		0x1d8
#define T6020_PSE_SIO_CPU		0x1e0
#define T6020_PSE_APCIE_GPSHR_SYS	0x3f8
#define T6020_PSE_APCIE_ST_SYS		0x408
#define T6020_PSE_APCIE_GP_SYS		0x418
#define T6020_PSE_SEP			0xc00

/* "ps-mini" (pmgr_mini 0x29e280000) */
#define T6020_PSM_MSG			0x078
#define T6020_PSM_ATC1_USB_AON		0x098
#define T6020_PSM_ATC2_USB_AON		0x0a0
#define T6020_PSM_ATC3_USB_AON		0x0a8
#define T6020_PSM_ATC0_USB		0x0c8
#define T6020_PSM_ATC1_USB		0x0d0
#define T6020_PSM_ATC2_USB		0x0d8

/* "ps-gfx" (pmgr_gfx 0x404e80000) */
#define T6020_PSG_AFR			0x100
#define T6020_PSG_GFX			0x108

/* "cluster" (0x28e088000): EACC, PACC0, PACC1, ANE0, DISPLAY, AVEMSR */
#define T6020_CLUSTER_EACC		0x00
#define T6020_CLUSTER_PACC0		0x04
#define T6020_CLUSTER_PACC1		0x08
#define T6020_CLUSTER_ANE0		0x0c
#define T6020_CLUSTER_DISPLAY		0x10
#define T6020_CLUSTER_AVEMSR		0x18
#define T6020_CLUSTER_NIBBLE		GENMASK(3, 0)

/* "pwrgate" (0x28e08c000): CPM gating words (macOS trace: 0x80000000) */
#define T6020_PWRGATE_CPM0		0x30
#define T6020_PWRGATE_CPM1		0x34
#define T6020_PWRGATE_CPM2		0x38

/* "clkgen" (0x28e038000) & "plloff" (0x28e224000) */
#define T6020_CLKGEN_CLEAR_MASK		0x70ffffffU
#define T6020_CLKGEN_PARK_BIT		BIT(31)
#define T6020_CLKGEN_BUSY_BIT		BIT(30)

/* "mini-cfg" (0x29e2cd010): AFR power-off guard bits */
#define T6020_MINI_AFR_GUARD		0xc0000U

/* Maverick PMU on nub-spmi0 (gen < 4 FIFO layout) */
#define T6020_PMU_USID			0xb
#define T6020_PMU_CRUMB_REG		0x6004
#define T6020_SPMI_STATUS		0x00
#define T6020_SPMI_CMD			0x04
#define T6020_SPMI_RSP			0x08
#define T6020_SPMI_TX_EMPTY		BIT(8)
#define T6020_SPMI_RX_EMPTY		BIT(24)
#define T6020_SPMI_VEC_ENABLE		0x20
#define T6020_SPMI_VEC_ACK		0x60
#define T6020_SPMI_VEC_WORDS		8
#define T6020_SPMI_VEC_RTC		BIT(2)
#define T6020_SPMI_NOTIFY_SLEEP		0x2000001U

/* AP wake block valid mask on word 8 (sources 256..262) */
#define T6020_WAKE_LAST_WORD		0x0000007fU

/* AMCC error enable words across the 4 T6020 planes */
#define T6020_AMCC_PLANES		4
#define T6020_AMCC_DSID_AGE_OUT		BIT(26)
#define T6020_AMCC_UNEXP_RT_HIT_DIR	BIT(8)

/* Power-word clear mask used when forcing domains down */
#define T6020_PS_CLEAR			(BIT(31) | PS_AUTO_ENABLE | PS_UNLATCH | \
					 BIT(11) | PS_DEV_DISABLE | PS_FLAGS | PS_TARGET)
#define T6020_PS_RESTORE_CLEAR		(BIT(11) | PS_FLAGS)
#define T6020_FABRIC_SLEEP_VAL		0x1000030fU
#define T6020_SEP_WAIT_US		500000
#define T6020_POST_TIMER_US		520

/* M2 Avalanche/Blizzard CPU deep sleep controls & cache-maintenance chicken bits */
#define SYS_APL_HID4_T6020		sys_reg(3, 0, 15, 4, 0)
#define SYS_APL_EHID4_T6020		sys_reg(3, 0, 15, 4, 1)
#define T6020_HID4_DISABLE_DC_MVA	BIT_ULL(11)
#define T6020_HID4_DISABLE_DC_SW_L2	BIT_ULL(44)
#define T6020_HID4_DC_MASK		(T6020_HID4_DISABLE_DC_MVA | T6020_HID4_DISABLE_DC_SW_L2)
#define T6020_MPIDR_P_CORE		BIT_ULL(16)

#define SYS_APL_PMCR0_T6020		sys_reg(3, 1, 15, 0, 0)
#define SYS_APL_APCTL_EL1_T6020		sys_reg(3, 4, 15, 0, 4)
#define SYS_APL_APCTL_EL2_T6020		sys_reg(3, 6, 15, 12, 2)

/* External debug blocks: 0x210010000 + cluster * 0x1000000 + core * 0x100000 */
#define T6020_ED_BASE			0x210010000ULL
#define T6020_ED_CLUSTER_STRIDE		0x1000000ULL
#define T6020_ED_CORE_STRIDE		0x100000ULL

#define SYS_APL_CYC_OVRD_T6020		sys_reg(3, 5, 15, 5, 0)
#define T6020_CYC_OVRD_DISABLE_WFI_RET	BIT_ULL(0)
#define T6020_CYC_OVRD_FIQ_MODE		GENMASK_ULL(21, 20)
#define T6020_CYC_OVRD_IRQ_MODE		GENMASK_ULL(23, 22)
#define T6020_CYC_OVRD_WFI_MODE		GENMASK_ULL(25, 24)

#define SYS_APL_ACC_OVRD_T6020		sys_reg(3, 5, 15, 6, 0)
#define T6020_ACC_OVRD_PWR_DN_SRM	GENMASK_ULL(14, 13)
#define T6020_ACC_OVRD_DIS_L2_FLUSH	GENMASK_ULL(16, 15)
#define T6020_ACC_OVRD_TRAIN_DOWN_LINK	GENMASK_ULL(18, 17)
#define T6020_ACC_OVRD_POWER_DOWN_CPM	GENMASK_ULL(26, 25)
#define T6020_ACC_OVRD_DIS_PIO_ON_WFI	BIT_ULL(32)
#define T6020_ACC_OVRD_DEEP_SLEEP	BIT_ULL(34)

/* WD1 / WD2 offsets in "wdt" (0x29e2c4000), T6020 apple_wdt layout */
#define T6020_WDT_WD2_BITE		0x24
/* 50 s: a reset timing fingerprint distinct from aura's 30 s PCIe guard and WD2's 60 s */
#define T6020_WDT_RESUME_SECS		50

static const u32 t6020_clkgen_offs[] = { 0x160, 0x168, 0x164, 0x158, 0x16c };
static const u32 t6020_cluster_offs[] = {
	T6020_CLUSTER_PACC0,
	T6020_CLUSTER_PACC1,
	T6020_CLUSTER_ANE0,
	T6020_CLUSTER_AVEMSR,
	T6020_CLUSTER_DISPLAY,
};
/* Held display & USB domains lowered children-first before AFR/clocks */
static const struct { u8 bank; u16 off; } t6020_held_ps[] = {
	/* dispext0 leaves before cpu0/fe/sys */
	{ T6020_BANK_PS,      0x398 }, /* DISPEXT0_DSC */
	{ T6020_BANK_PS,      0x388 }, /* DISPEXT0_DP */
	{ T6020_BANK_PS,      0x370 }, /* DISPEXT0_PPP */
	{ T6020_BANK_PS,      0x368 }, /* DISPEXT0_GP2 */
	{ T6020_BANK_PS,      0x360 }, /* DISPEXT0_GP1 */
	{ T6020_BANK_PS,      0x358 }, /* DISPEXT0_GP0 */
	{ T6020_BANK_PS,      0x350 }, /* DISPEXT0_BE */
	{ T6020_BANK_PS,      T6020_PS_DISPEXT0_CPU0 },
	{ T6020_BANK_PS,      T6020_PS_DISPEXT0_FE },
	{ T6020_BANK_PS,      T6020_PS_DISPEXT0_SYS },
	/* dispext1 leaves before cpu0/fe/sys */
	{ T6020_BANK_PS,      0x380 }, /* DISPEXT1_DSC */
	{ T6020_BANK_PS,      0x378 }, /* DISPEXT1_DP */
	{ T6020_BANK_PS,      0x348 }, /* DISPEXT1_PPP */
	{ T6020_BANK_PS,      0x340 }, /* DISPEXT1_GP2 */
	{ T6020_BANK_PS,      0x338 }, /* DISPEXT1_GP1 */
	{ T6020_BANK_PS,      0x330 }, /* DISPEXT1_GP0 */
	{ T6020_BANK_PS,      0x328 }, /* DISPEXT1_BE */
	{ T6020_BANK_PS,      T6020_PS_DISPEXT1_CPU0 },
	{ T6020_BANK_PS,      T6020_PS_DISPEXT1_FE },
	{ T6020_BANK_PS,      T6020_PS_DISPEXT1_SYS },
	/* disp0 leaves before cpu0/fe/sys */
	{ T6020_BANK_PS_EAST, 0x2d0 }, /* DISP0_BRC */
	{ T6020_BANK_PS_EAST, 0x2c8 }, /* DISP0_BLC */
	{ T6020_BANK_PS_EAST, 0x2c0 }, /* DISP0_PPP */
	{ T6020_BANK_PS_EAST, 0x2b8 }, /* DISP0_GP2 */
	{ T6020_BANK_PS_EAST, 0x2b0 }, /* DISP0_GP1 */
	{ T6020_BANK_PS_EAST, 0x2a8 }, /* DISP0_GP0 */
	{ T6020_BANK_PS_EAST, 0x2a0 }, /* DISP0_SPMI */
	{ T6020_BANK_PS_EAST, 0x298 }, /* DISP0_SPI */
	{ T6020_BANK_PS_EAST, 0x290 }, /* DISP0_BE */
	{ T6020_BANK_PS_EAST, T6020_PSE_DISP0_CPU0 },
	{ T6020_BANK_PS_EAST, T6020_PSE_DISP0_FE },
	{ T6020_BANK_PS_EAST, T6020_PSE_DISP0_SYS },
	{ T6020_BANK_PS_MINI, T6020_PSM_ATC0_USB },
	{ T6020_BANK_PS_MINI, T6020_PSM_ATC1_USB },
	{ T6020_BANK_PS_MINI, T6020_PSM_ATC2_USB },
};
/* Children before parents: atc0..3_pcie then atc0..3_common in "ps" */
static const u32 t6020_atc_ps_offs[] = {
	T6020_PS_ATC0_PCIE, T6020_PS_ATC1_PCIE, T6020_PS_ATC2_PCIE, T6020_PS_ATC3_PCIE,
	T6020_PS_ATC0_COMMON, T6020_PS_ATC1_COMMON, T6020_PS_ATC2_COMMON, T6020_PS_ATC3_COMMON,
};
static const u32 t6020_aon_mini_offs[] = {
	T6020_PSM_ATC1_USB_AON, T6020_PSM_ATC2_USB_AON, T6020_PSM_ATC3_USB_AON, T6020_PSM_MSG,
};
static const u32 t6020_pmp_ps_offs[] = { T6020_PS_PMP, T6020_PS_PMS_SRAM };

static const phys_addr_t t6020_amcc_phys[T6020_AMCC_PLANES] = {
	0x200021000ULL,
	0x201021000ULL,
	0x202021000ULL,
	0x203021000ULL,
};

static const struct {
	phys_addr_t base;
	u32 outbox_ctrl;
	u8 ps_bank;
	u16 ps_off;
} t6020_asc_info[5] = {
	{ 0x406400000ULL, 0x21100, T6020_BANK_PS_GFX,  T6020_PSG_GFX },       /* gfx-asc */
	{ 0x347400000ULL, 0x24400, T6020_BANK_PS_EAST, T6020_PSE_ANS2 },      /* ans */
	{ 0x39bc00000ULL, 0x29900, T6020_BANK_PS_EAST, T6020_PSE_SIO },       /* sio */
	{ 0x28ec00000ULL, 0x21100, T6020_BANK_PS,      T6020_PS_PMP },        /* pmp */
	{ 0x389c00000ULL, 0,       T6020_BANK_PS_EAST, T6020_PSE_DISP0_CPU0 }, /* disp0 */
};

#include "sleep-t6020-macos-off.h"
#include "sleep-t6020-macos-ps.h"

struct t6020_sleep {
	struct device *dev;
	void __iomem *moff[ARRAY_SIZE(t6020_macos_off_pages)];
	void __iomem *ps_east;
	void __iomem *ps_mini;
	void __iomem *ps_gfx;
	void __iomem *spmi;
	void __iomem *spmi1;
	void __iomem *clkgen;
	void __iomem *plloff;
	void __iomem *mini_cfg;
	void __iomem *pmp_req; /* 0x28e3c2000: PMP request (+0) / ack (+0x80) */
	void __iomem *ed[3][4];
	void __iomem *amcc[T6020_AMCC_PLANES];
	void __iomem *asc_ctl[ARRAY_SIZE(t6020_asc_info)];
	void __iomem *asc_outbox[ARRAY_SIZE(t6020_asc_info)];
	void __iomem *pcie_rc0; /* 0x59e008000 */
	void __iomem *pcie_rc1; /* 0x59c000400 */
	void __iomem *apq;      /* 0x59c008000: PCIe APQ (+0x14, +0x2bc) */
	void __iomem *aon;       /* 0x29e5c0000: MPMGR_AON S2R state machine */
	void __iomem *state_cnt; /* 0x29e2c8000: PMGR AON state counters (+0x100) */
	void __iomem *mem_pages[ARRAY_SIZE(t6020_mem_pages)];
	u32 apq_saved[2];
	bool apq_done;

	/* Saved pre-commit state for wake restoration */
	u32 ps_snap[ARRAY_SIZE(t6020_ps_table)];
	u32 eacc_saved;
	u32 cluster_saved[ARRAY_SIZE(t6020_cluster_offs)];
	u32 cluster_woke[3];
	u32 clk_saved[ARRAY_SIZE(t6020_clkgen_offs)];
	u32 pll_saved;
	u32 amcc_saved[T6020_AMCC_PLANES][2];
	u32 afr_saved, sio_saved, sio_cpu_saved;
	u32 fabric_saved[3]; /* AFNC1_LW2 (ps), AFNC2_LW1 (ps_east), APCIE_GP_SYS (ps_east) */
	u32 afnc2_saved[2];  /* AFNC2_IOA, AFNC2_LS (t6020_fabric_extra) */
	bool afnc2_done;
	u32 atc_saved[ARRAY_SIZE(t6020_atc_ps_offs)];
	u32 aon_saved[ARRAY_SIZE(t6020_aon_mini_offs)];
	u32 pmp_saved[ARRAY_SIZE(t6020_pmp_ps_offs)];
	u32 sep_saved, sep_found, sep_after;
	u32 ps_restored, ps_left;
	int sep_ret;
	u32 wd2_found[3];
	u32 spmi_vec_saved[T6020_SPMI_VEC_WORDS];
	bool spmi_vec_armed;
	bool pmu_stage_written;
	u8 commit_diag[4];
	u8 commit_diag2[4];

	bool returned;
	bool dry_ran;
	u32 dry_words[12];
};

static struct t6020_sleep *t6020_sleep;

/* Per-cluster last-core edge barrier (one 64B cache line per CPU to avoid false sharing). */
struct t6020_edge_slot {
	atomic_t v;
} __aligned(64);
static struct t6020_edge_slot t6020_edge_ready[16];
static atomic_t t6020_boot_at_wfi __aligned(64);
static u32 t6020_expected_mask;

/*
 * Bring-up knobs, settable per test run through /sys/module/apple_sleep/parameters:
 *  t6020_observe_ms: after releasing the secondaries the boot core waits this long,
 *    then records which cores reached their deep WFI and the CPU complex, cluster
 *    and commit states in PMU scratch 0x600c/0x6018/0x601c/0x6020 (crumb 0x75)
 *    before taking its own WFI. The SPMI traffic may spoil the sleep itself.
 *  t6020_p1_observe_ms: keeps P1 core 0 (mpidr 0x10200, slot 8) awake for this many ms
 *    AFTER CPU0 enters its final deep WFI, sampling MPMGR_AON S2R state-machine regs,
 *    PMGR state counters (SLP_DDR..SYS_SLP_DDR), EACC/ECPM/PCPM0/ECPU0..3, wake_status,
 *    PMU RTC ctrl/event, and WD2 countdown into safe persistent PMU scratch (stage 0x7a).
 *  t6020_p1_fast_reset: with t6020_p1_observe_ms > 0, arm WD1 for 1 s immediately after
 *    writing the 0x7a telemetry packet so diagnostic runs reset in ~4 s instead of 60 s.
 *  t6020_commit_wd1_secs: 0 disarms WD1 at the commit (macOS); N keeps WD1 armed
 *    for N s through it, as Aura's PSCI suspend dog in Aurora-DeepIdle R56C..R61R.
 *  t6020_boot_irq0: the boot core keeps CYC_OVRD IRQ/FIQ_MODE 0 (DeepIdle image 102).
 */
static unsigned int t6020_observe_ms;
module_param(t6020_observe_ms, uint, 0644);
static unsigned int t6020_p1_observe_ms;
module_param(t6020_p1_observe_ms, uint, 0644);
static bool t6020_p1_fast_reset;
module_param(t6020_p1_fast_reset, bool, 0644);
static unsigned int t6020_commit_wd1_secs;
module_param(t6020_commit_wd1_secs, uint, 0644);
static bool t6020_boot_irq0 = true;
module_param(t6020_boot_irq0, bool, 0644);
/* AFNC2_IOA and AFNC2_LS to auto power-gating too (macOS: 0x30f, actual 0 at its commit) */
static bool t6020_fabric_extra;
module_param(t6020_fabric_extra, bool, 0644);
/* ms the boot core idles (no MMIO) before the pre-commit check, for auto power-gating to settle */
static unsigned int t6020_fabric_wait_ms;
module_param(t6020_fabric_wait_ms, uint, 0644);
/*
 * >= 0: right before the commit, compare bits 7:0 (actual, target) of every PMGR power word
 * with macOS's at its commit (sleep-t6020-macos-ps.h), from this table index on. 0x600c =
 * mismatches from there on (capped at 255), 0x600f = 0x0e, 0x6018..0x6023 = the first twelve
 * as index - start (ff: none); with t6020_diff_vals, six pairs of (index - start, our byte).
 */
/* As Aurora-DeepIdle's working mask (0xc16dcb3f): no SPMI notify enable write, only the acks */
/*
 * WD1 over the kernel's wake path, in seconds. Set well apart from t6020_commit_wd1_secs and
 * WD2's 60 s, the time to the reset tells which dog fired: the commit's WD1 (the SoC never
 * left the awake state), this one (the kernel's wake path ran), or WD2.
 */
static unsigned int t6020_resume_wd1_secs = T6020_WDT_RESUME_SECS;
module_param(t6020_resume_wd1_secs, uint, 0644);
static bool t6020_no_spmi_notify = true;
module_param(t6020_no_spmi_notify, bool, 0644);
/* Skip t6020_held_ps pre-lowering (default false so disp0/dispext* power off cleanly) */
static bool t6020_skip_held_ps;
module_param(t6020_skip_held_ps, bool, 0644);
/* C42 / DJ T6030 two-way PMGR parity (ruled out alone in C42; keep off by default) */
static bool t6020_raise_on;
module_param(t6020_raise_on, bool, 0644);
/* ATC0_USB stays on, as macOS has it at its commit (0xff) */
static bool t6020_keep_atc0_usb;
module_param(t6020_keep_atc0_usb, bool, 0644);
/* Aura 130 image 125: quiesce PCIe APQ (0x59c008014/0x59c0082bc) before AON/PMP */
static bool t6020_apq;
module_param(t6020_apq, bool, 0644);
/* Write Maverick PMU boot-stage (0x6001) = 0x50 at commit, 0x51 at wake, 0x30 at finish */
static bool t6020_pmu_stage;
module_param(t6020_pmu_stage, bool, 0644);
static int t6020_diff_start = -1;
module_param(t6020_diff_start, int, 0644);
static bool t6020_diff_vals;
module_param(t6020_diff_vals, bool, 0644);
static u32 t6020_cluster_last_mask;

static DEFINE_PER_CPU(u64, t6020_cyc_saved);
static DEFINE_PER_CPU(u64, t6020_acc_saved);
static DEFINE_PER_CPU(bool, t6020_cpu_saved);

static bool t6020_sleep_dry(const struct apple_sleep *c)
{
	return c->soc->untested && !READ_ONCE(sleep_untested_commit);
}

static void __iomem *t6020_ps_bank_base(const struct apple_sleep *c,
					const struct t6020_sleep *t, u8 bank)
{
	switch (bank) {
	case T6020_BANK_PS:
		return c->ps;
	case T6020_BANK_PS_EAST:
		return t->ps_east;
	case T6020_BANK_PS_MINI:
		return t->ps_mini;
	case T6020_BANK_PS_GFX:
		return t->ps_gfx;
	default:
		return NULL;
	}
}

static void t6020_iounmap(void *p)
{
	iounmap((void __iomem *)p);
}

static void __iomem *t6020_ioremap_phys(struct device *dev, phys_addr_t addr, size_t size)
{
	void __iomem *p = ioremap_np(addr, size);

	if (!p || devm_add_action_or_reset(dev, t6020_iounmap, (void __force *)p))
		return NULL;
	return p;
}

static void __iomem *t6020_sleep_map(struct device *dev, const char *name, size_t min)
{
	struct device_node *np = dev->of_node;
	struct resource res;
	int index;

	index = of_property_match_string(np, "reg-names", name);
	if (index < 0 || of_address_to_resource(np, index, &res) || resource_size(&res) < min)
		return NULL;
	return t6020_ioremap_phys(dev, res.start, resource_size(&res));
}

/*
 * Maverick PMU scratch breadcrumb helpers (nub-spmi0 USID 0xb, reg 0x6004..0x6007).
 * Masks SPMI_NOTIFY_REPLY around each exchange (like apple_sleep_pmu_write) so
 * spmi-apple-controller's IRQ handler cannot race with probe/begin accesses,
 * uses a bounded 5 ms cntpct_el0 wait, and W1C-acks SPMI_NOTIFY_ACK afterwards.
 */
static DEFINE_RAW_SPINLOCK(t6020_spmi_lock);

static int t6020_pmu_spmi_write(struct t6020_sleep *t, u16 reg, const u8 *buf, unsigned int len)
{
	void __iomem *b = t->spmi;
	unsigned long flags;
	u64 t0, lim = 120000; /* ~5 ms at 24 MHz */
	u32 data = 0, enable;
	unsigned int i;
	int ret = -ETIMEDOUT;

	if (!b || !READ_ONCE(sleep_pmu_notes) || len < 1 || len > 4)
		return -EINVAL;

	raw_spin_lock_irqsave(&t6020_spmi_lock, flags);
	enable = readl(b + SPMI_NOTIFY_ENABLE);
	writel(enable & ~SPMI_NOTIFY_REPLY, b + SPMI_NOTIFY_ENABLE);

	t0 = read_sysreg(cntpct_el0);
	while (!(readl(b + T6020_SPMI_STATUS) & T6020_SPMI_TX_EMPTY)) {
		if (read_sysreg(cntpct_el0) - t0 >= lim)
			goto out;
	}
	for (i = 0; i < 16 && !(readl(b + T6020_SPMI_STATUS) & T6020_SPMI_RX_EMPTY); i++)
		(void)readl(b + T6020_SPMI_RSP);

	for (i = 0; i < len; i++)
		data |= (u32)buf[i] << (8 * i);
	writel(((u32)reg << 16) | BIT(15) | (T6020_PMU_USID << 8) | 0x30U | (len - 1),
	       b + T6020_SPMI_CMD);
	writel(data, b + T6020_SPMI_CMD);

	t0 = read_sysreg(cntpct_el0);
	do {
		if (!(readl(b + T6020_SPMI_STATUS) & T6020_SPMI_RX_EMPTY)) {
			(void)readl(b + T6020_SPMI_RSP);
			ret = 0;
			break;
		}
	} while (read_sysreg(cntpct_el0) - t0 < lim);

out:
	writel(1, b + SPMI_NOTIFY_ACK);
	(void)readl(b + SPMI_NOTIFY_ACK);
	writel(enable, b + SPMI_NOTIFY_ENABLE);
	raw_spin_unlock_irqrestore(&t6020_spmi_lock, flags);
	return ret;
}

static int t6020_pmu_spmi_read(struct t6020_sleep *t, u16 reg, u8 *buf, unsigned int len)
{
	void __iomem *b = t->spmi;
	unsigned long flags;
	u64 t0, lim = 120000;
	u32 rsp, enable;
	unsigned int i;
	int ret = -ETIMEDOUT;

	if (!b || len < 1 || len > 4)
		return -EINVAL;

	raw_spin_lock_irqsave(&t6020_spmi_lock, flags);
	enable = readl(b + SPMI_NOTIFY_ENABLE);
	writel(enable & ~SPMI_NOTIFY_REPLY, b + SPMI_NOTIFY_ENABLE);

	t0 = read_sysreg(cntpct_el0);
	while (!(readl(b + T6020_SPMI_STATUS) & T6020_SPMI_TX_EMPTY)) {
		if (read_sysreg(cntpct_el0) - t0 >= lim)
			goto out;
	}
	for (i = 0; i < 16 && !(readl(b + T6020_SPMI_STATUS) & T6020_SPMI_RX_EMPTY); i++)
		(void)readl(b + T6020_SPMI_RSP);

	writel(((u32)reg << 16) | BIT(15) | (T6020_PMU_USID << 8) | 0x38U | (len - 1),
	       b + T6020_SPMI_CMD);

	t0 = read_sysreg(cntpct_el0);
	while (readl(b + T6020_SPMI_STATUS) & T6020_SPMI_RX_EMPTY) {
		if (read_sysreg(cntpct_el0) - t0 >= lim)
			goto out;
	}
	(void)readl(b + T6020_SPMI_RSP); /* reply header */
	while (readl(b + T6020_SPMI_STATUS) & T6020_SPMI_RX_EMPTY) {
		if (read_sysreg(cntpct_el0) - t0 >= lim)
			goto out;
	}
	rsp = readl(b + T6020_SPMI_RSP);
	for (i = 0; i < len; i++)
		buf[i] = (rsp >> (8 * i)) & 0xff;
	ret = 0;

out:
	writel(1, b + SPMI_NOTIFY_ACK);
	(void)readl(b + SPMI_NOTIFY_ACK);
	writel(enable, b + SPMI_NOTIFY_ENABLE);
	raw_spin_unlock_irqrestore(&t6020_spmi_lock, flags);
	return ret;
}

static void t6020_sleep_note(struct apple_sleep *c, u8 off, u8 val)
{
	if (off < 4)
		t6020_pmu_spmi_write(t6020_sleep, T6020_PMU_CRUMB_REG + off, &val, 1);
	else if (off == 4) {	/* apple_sleep_note_sub(): a peer driver's own step */
		/* Avoid iBoot-wiped 0x600d; write to safe persistent 0x600c. */
		t6020_pmu_spmi_write(t6020_sleep, 0x600c, &val, 1);
	} else if ((off >= 0x10 && off < 0x18) || (off >= 0x1c && off < 0x28))
		t6020_pmu_spmi_write(t6020_sleep, 0x6000U + off, &val, 1);
}

static void t6020_crumb(struct t6020_sleep *t, u8 stage)
{
	t6020_pmu_spmi_write(t, T6020_PMU_CRUMB_REG + 1, &stage, 1);
}

static int t6020_sleep_map_regs(struct apple_sleep *c)
{
	struct device *dev = c->dev;
	struct t6020_sleep *t;
	u8 prev[4] = { 0 };
	unsigned int i;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	/* Bring-up check only: the PMGR pages holding macOS's commit-time OFF words */
	for (i = 0; i < ARRAY_SIZE(t6020_macos_off_pages); i++)
		t->moff[i] = devm_ioremap(dev, t6020_macos_off_pages[i], 0x4000);

	c->ps = t6020_sleep_map(dev, "ps", 0x400);
	t->ps_east = t6020_sleep_map(dev, "ps-east", T6020_PSE_SEP + 4);
	t->ps_mini = t6020_sleep_map(dev, "ps-mini", T6020_PSM_ATC2_USB + 4);
	t->ps_gfx = t6020_sleep_map(dev, "ps-gfx", T6020_PSG_GFX + 4);
	c->pwrgate = t6020_sleep_map(dev, "pwrgate", T6020_PWRGATE_CPM2 + 4);
	c->cpu_start = t6020_sleep_map(dev, "cpu-start", CPU_START_CLUSTER(2) + 4);
	c->cluster = t6020_sleep_map(dev, "cluster", T6020_CLUSTER_AVEMSR + 4);
	c->commit = t6020_sleep_map(dev, "commit", 4);
	c->wdt = t6020_sleep_map(dev, "wdt", WDT_WD2_CTL + 4);
	c->wake = t6020_sleep_map(dev, "wake", 0x30 + 9 * 4);
	/* Kept private so Abbey PMU notes (0x8308) are not written to Maverick PMU. */
	t->spmi = t6020_sleep_map(dev, "spmi", SPMI_NOTIFY_ACK + 4);
	t->clkgen = t6020_sleep_map(dev, "clkgen", 0x170);
	t->plloff = t6020_sleep_map(dev, "plloff", 4);
	t->mini_cfg = t6020_sleep_map(dev, "mini-cfg", 4);

	if (!c->ps || !t->ps_east || !t->ps_mini || !t->ps_gfx || !c->pwrgate ||
	    !c->cpu_start || !c->cluster || !c->commit || !c->wdt || !c->wake ||
	    !t->spmi || !t->clkgen || !t->plloff || !t->mini_cfg)
		return dev_err_probe(dev, -ENODEV, "a T6020 sleep register block is missing\n");

	/* Optional second SPMI controller (nub-spmi1). */
	t->spmi1 = t6020_sleep_map(dev, "spmi1", SPMI_NOTIFY_ACK + 4);

	/* Map PMP request/ack, external debug, AMCC error-enables, coprocessor ASCs, PCIe RC, and MCC drain pages. */
	t->pmp_req = t6020_ioremap_phys(dev, 0x28e3c2000ULL, 0x84);
	for (i = 0; i < 3; i++) {
		unsigned int core;

		for (core = 0; core < 4; core++)
			t->ed[i][core] = t6020_ioremap_phys(dev,
				T6020_ED_BASE + i * T6020_ED_CLUSTER_STRIDE +
				core * T6020_ED_CORE_STRIDE, 0x1000);
	}
	for (i = 0; i < T6020_AMCC_PLANES; i++) {
		t->amcc[i] = t6020_ioremap_phys(dev, t6020_amcc_phys[i], 0x10);
		if (!t->amcc[i])
			return -ENOMEM;
	}
	for (i = 0; i < ARRAY_SIZE(t6020_asc_info); i++) {
		t->asc_ctl[i] = t6020_ioremap_phys(dev, t6020_asc_info[i].base + 0x44, 4);
		t->asc_outbox[i] = t6020_ioremap_phys(dev, t6020_asc_info[i].base + 0x8114, 4);
		if (!t->asc_ctl[i] || !t->asc_outbox[i])
			return -ENOMEM;
	}
	t->pcie_rc0 = t6020_ioremap_phys(dev, 0x59e008000ULL, 8);
	t->pcie_rc1 = t6020_ioremap_phys(dev, 0x59c000400ULL, 4);
	if (!t->pcie_rc0 || !t->pcie_rc1)
		return -ENOMEM;
	t->apq = t6020_ioremap_phys(dev, 0x59c008000ULL, 0x300);
	/* Diagnostic-only mappings for the P1-core-0 in-flight observer (non-fatal if absent) */
	t->aon = t6020_ioremap_phys(dev, 0x29e5c0000ULL, 0x5000);
	t->state_cnt = t6020_ioremap_phys(dev, 0x29e2c8000ULL, 0x1000);

	for (i = 0; i < ARRAY_SIZE(t6020_mem_pages); i++) {
		t->mem_pages[i] = t6020_ioremap_phys(dev, t6020_mem_pages[i], SZ_16K);
		if (!t->mem_pages[i])
			return -ENOMEM;
	}

	/* Read and clear any previous sleep breadcrumb left in Maverick PMU scratch. */
	if (READ_ONCE(sleep_pmu_notes)) {
		int pmu_ret = t6020_pmu_spmi_read(t, T6020_PMU_CRUMB_REG, prev, sizeof(prev));

		if (pmu_ret) {
			dev_warn(dev, "Maverick PMU scratch read failed: %d\n", pmu_ret);
		} else if (prev[0] || prev[1] || prev[2] || prev[3]) {
			static const u8 zero[4] = { 0 };

			dev_info(dev, "previous sleep PMU breadcrumb: stage=%#02x aux=%#02x %#02x %#02x\n",
				 prev[0], prev[1], prev[2], prev[3]);
			t6020_pmu_spmi_write(t, T6020_PMU_CRUMB_REG, zero, sizeof(zero));
		} else {
			dev_info(dev, "Maverick PMU scratch 0x6004 read OK (0x00)\n");
		}
	}

	t6020_sleep = t;

	/*
	 * Keep the AP pin controller powered through suspend_noirq so ps_gpio
	 * stays on until SEP's commit-time SLEEP completes (as on T8103).
	 */
	{
		struct device_node *pnp = of_parse_phandle(dev->of_node, "apple,pinctrl", 0);

		if (pnp) {
			struct platform_device *pctl = of_find_device_by_node(pnp);

			if (pctl) {
				dev_pm_syscore_device(&pctl->dev, true);
				put_device(&pctl->dev);
			}
			of_node_put(pnp);
		}
	}

	return apple_sleep_read_wake_sources(c);
}

static void t6020_capture_dry(struct apple_sleep *c, struct t6020_sleep *t)
{
	int i;

	t->dry_words[0] = readl(c->cluster + T6020_CLUSTER_EACC);
	t->dry_words[1] = readl(c->cluster + T6020_CLUSTER_PACC0);
	t->dry_words[2] = readl(c->cluster + T6020_CLUSTER_PACC1);
	t->dry_words[3] = readl(c->pwrgate + T6020_PWRGATE_CPM0);
	t->dry_words[4] = readl(c->pwrgate + T6020_PWRGATE_CPM1);
	t->dry_words[5] = readl(c->pwrgate + T6020_PWRGATE_CPM2);
	t->dry_words[6] = readl(c->commit);
	t->dry_words[7] = readl(t->ps_east + T6020_PSE_SEP);
	t->dry_words[8] = readl(c->ps + T6020_PS_PMP);
	t->dry_words[9] = readl(t->ps_east + T6020_PSE_APCIE_GP_SYS);
	t->dry_words[10] = readl(t->ps_gfx + T6020_PSG_AFR);
	t->dry_words[11] = 0;
	for (i = 0; i < c->soc->wake_words; i++)
		if (readl(c->wake + c->soc->wake_status + 4 * i))
			t->dry_words[11] |= BIT(i);
	t->dry_ran = true;
}

/*
 * Refuse a dry run at .begin before macsmc sends MBSE = slpa, which on T6020
 * cuts ANS storage power and cannot be undone without a real power cut.
 */
static int t6020_sleep_begin(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;

	t->returned = false;
	t->dry_ran = false;
	t->ps_restored = 0;
	t->ps_left = 0;
	if (t6020_sleep_dry(c)) {
		t6020_capture_dry(c, t);
		dev_info(c->dev,
			 "dry run refused at .begin (set apple_sleep.untested_commit=1 to commit): clusters E %#x P0 %#x P1 %#x, pwrgate %#x %#x %#x, commit %#x, ps sep=%#x pmp=%#x apcie_gp_sys=%#x afr=%#x, wake_status_words=%#x\n",
			 t->dry_words[0], t->dry_words[1], t->dry_words[2],
			 t->dry_words[3], t->dry_words[4], t->dry_words[5],
			 t->dry_words[6], t->dry_words[7], t->dry_words[8],
			 t->dry_words[9], t->dry_words[10], t->dry_words[11]);
		return -EBUSY;
	}
	/* Record magic in +0, clear 0x6008..0x6023 diagnostics/tag/observer, and stage 0x01. */
	{
		static const u8 z[4] = { 0 };
		u16 r;

		for (r = 0x6008; r <= 0x6024; r += 4)
			t6020_pmu_spmi_write(t, r, z, 4);
	}
	t6020_sleep_note(c, 0, PMU_NOTE_MAGIC);
	t6020_sleep_note(c, 2, (u8)FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_GPIO)));
	t6020_crumb(t, 0x01);
	return 0;
}

static int t6020_sleep_display_off(struct apple_sleep *c)
{
	if (!t6020_sleep_dry(c))
		t6020_crumb(t6020_sleep, 0x3a);
	/* TODO(t6020): wire DCP cold-stop / iBoot disp0 restart (R61M6). */
	return 0;
}

static int t6020_sleep_final_check(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;

	if (!t6020_sleep_dry(c)) {
		t6020_crumb(t, 0x3b);
		return 0;
	}
	t6020_capture_dry(c, t);
	return -EAGAIN;
}

static void t6020_sleep_prepare_regs(struct apple_sleep *c)
{
	t6020_crumb(t6020_sleep, 0x3c);
}

static void t6020_sleep_undo_regs(struct apple_sleep *c)
{
}

static int t6020_sleep_cpu_prepare(u64 mpidr)
{
	return 0;
}

static void t6020_sleep_cpu_restore(u64 mpidr)
{
	if (this_cpu_read(t6020_cpu_saved)) {
		write_sysreg_s(this_cpu_read(t6020_acc_saved), SYS_APL_ACC_OVRD_T6020);
		write_sysreg_s(this_cpu_read(t6020_cyc_saved), SYS_APL_CYC_OVRD_T6020);
		this_cpu_write(t6020_cpu_saved, false);
		isb();
	}
}

/*
 * M2 Avalanche/Blizzard cache-maintenance chicken bits: aura sets DISABLE_DC_MVA
 * and DISABLE_DC_SW_L2_OPS on every M2 core, which turns dc cvac and L2 set/way
 * cleans into hardware no-ops until temporarily cleared.
 */
static __always_inline bool t6020_is_pcore(void)
{
	return !!(read_sysreg(mpidr_el1) & T6020_MPIDR_P_CORE);
}

static __always_inline u64 t6020_read_hid4(bool pcore)
{
	return pcore ? read_sysreg_s(SYS_APL_HID4_T6020)
		     : read_sysreg_s(SYS_APL_EHID4_T6020);
}

static __always_inline void t6020_write_hid4(bool pcore, u64 val)
{
	if (pcore)
		write_sysreg_s(val, SYS_APL_HID4_T6020);
	else
		write_sysreg_s(val, SYS_APL_EHID4_T6020);
	isb();
}

/*
 * void t6020_cpu_off(u64 cyc_ovrd, u64 acc_ovrd, u64 cluster_last):
 * A core's last instructions (Aura 130 parity: keep SCTLR.C=1 and EHID4/HID4
 * untouched, clean+invalidate L1 via dc cisw, let cluster-wide ACC_OVRD
 * DIS_L2_FLUSH=2 hardware-flush L2 on the last core in each cluster).
 * Stops timers, writes ACC_OVRD (last core only) and CYC_OVRD, clears IPI_SR,
 * and enters WFI. Never returns.
 */
asm(
"	.pushsection .text, \"ax\"\n"
"	.type	t6020_cpu_off, %function\n"
"t6020_cpu_off:\n"
"	msr	daifset, #0xf\n"
"	dsb	sy\n"
"	mrs	x12, id_aa64mmfr2_el1\n"
"	ubfx	x12, x12, #20, #4\n"	/* CCIDX */
/* L1 D-cache clean + invalidate by set/way */
"	msr	csselr_el1, xzr\n"
"	isb\n"
"	mrs	x3, ccsidr_el1\n"
"	and	x4, x3, #7\n"
"	add	x4, x4, #4\n"
"	cbnz	x12, 12f\n"
"	ubfx	x5, x3, #3, #10\n"
"	ubfx	x6, x3, #13, #15\n"
"	b	13f\n"
"12:	ubfx	x5, x3, #3, #21\n"
"	ubfx	x6, x3, #32, #24\n"
"13:	clz	w7, w5\n"
"1:	mov	x8, x6\n"
"2:	lsl	x9, x5, x7\n"
"	lsl	x10, x8, x4\n"
"	orr	x9, x9, x10\n"
"	dc	cisw, x9\n"
"	subs	x8, x8, #1\n"
"	b.ge	2b\n"
"	subs	x5, x5, #1\n"
"	b.ge	1b\n"
"	dsb	sy\n"
"	isb\n"
"16:	msr	cntp_ctl_el0, xzr\n"
"	msr	cntv_ctl_el0, xzr\n"
"	mrs	x3, CurrentEL\n"
"	cmp	x3, #(2 << 2)\n"
"	b.ne	3f\n"
"	msr	s3_5_c14_c2_1, xzr\n"	/* CNTP_CTL_EL02 */
"	msr	s3_5_c14_c3_1, xzr\n"	/* CNTV_CTL_EL02 */
"	msr	s3_4_c14_c2_1, xzr\n"	/* CNTHP_CTL_EL2 */
"	msr	s3_4_c14_c3_1, xzr\n"	/* CNTHV_CTL_EL2 */
"3:	cbz	x2, 17f\n"
"	msr	s3_5_c15_c6_0, x1\n"	/* ACC_OVRD (cluster-wide: last core only) */
"17:	msr	s3_5_c15_c5_0, x0\n"	/* CYC_OVRD */
"	isb\n"
"	mov	x9, #1\n"
"4:	msr	s3_5_c15_c1_1, x9\n"	/* IPI_SR: clear any pending fast IPI */
"	dsb	sy\n"
"	isb\n"
"	wfi\n"
"	b	4b\n"
"	.size	t6020_cpu_off, . - t6020_cpu_off\n"
"	.popsection\n"
);
void t6020_cpu_off(u64 cyc_ovrd, u64 acc_ovrd, u64 cluster_last);

/*
 * First instructions Linux runs after RVBAR wake, MMU off and no stack: restore
 * Apple PAC controls (APCTL_EL1, APCTL_EL2) before cpu_resume authenticates
 * kernel return addresses (as on T8103).
 */
asm(
"	.pushsection .text, \"ax\"\n"
"	.type	t6020_resume_stub, %function\n"
"t6020_resume_stub:\n"
"	adrp	x0, t6020_pac_saved\n"
"	add	x0, x0, :lo12:t6020_pac_saved\n"
"	ldr	x1, [x0, #16]\n"
"	cbz	x1, 8f\n"
"	ldr	x2, [x0]\n"
"	msr	s3_4_c15_c0_4, x2\n"	/* APCTL_EL1 */
"	cmp	x1, #2\n"
"	b.lo	7f\n"
"	ldr	x2, [x0, #8]\n"
"	msr	s3_6_c15_c12_2, x2\n"	/* APCTL_EL2 */
"7:	isb\n"
"8:	b	cpu_resume\n"
"	.size	t6020_resume_stub, . - t6020_resume_stub\n"
"	.popsection\n"
);
void t6020_resume_stub(void);

u64 t6020_pac_saved[3] __aligned(64);

static void t6020_edge_wait(u32 mask, unsigned int timeout_ms)
{
	u64 t0 = read_sysreg(cntpct_el0);
	u64 lim = (u64)timeout_ms * (arch_timer_get_cntfrq() / 1000ULL);
	unsigned int j;

	while (read_sysreg(cntpct_el0) - t0 < lim) {
		bool all = true;

		for (j = 0; j < 16; j++) {
			if (!(mask & BIT(j)))
				continue;
			if (!atomic_read_acquire(&t6020_edge_ready[j].v)) {
				all = false;
				break;
			}
		}
		if (all)
			break;
		sev();
		cpu_relax();
	}
}

static u8 t6020_p1_obs_flags(struct apple_sleep *c, u8 *wake_cnt, u8 *first_wake)
{
	u32 eacc = readl(c->cluster + T6020_CLUSTER_EACC);
	u32 pacc0 = readl(c->cluster + T6020_CLUSTER_PACC0);
	u8 f = 0, cnt = 0, first = 0xff;
	unsigned int i;

	if (readl(c->commit))
		f |= BIT(0);
	if (eacc & CLUSTER_ON)
		f |= BIT(1);
	if (eacc & BIT(4))
		f |= BIT(2);
	if (pacc0 & CLUSTER_ON)
		f |= BIT(3);
	if (pacc0 & BIT(4))
		f |= BIT(4);
	if (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_ECPM)))
		f |= BIT(5);
	for (i = 0; i < c->soc->wake_words; i++) {
		u32 st = readl(c->wake + c->soc->wake_status + 4 * i);
		u32 mk = readl(c->wake + c->soc->wake_mask + 4 * i);
		u32 act = st & ~mk;

		if (i + 1 == c->soc->wake_words)
			act &= T6020_WAKE_LAST_WORD;
		if (!act)
			continue;
		f |= BIT(6);
		if (first == 0xff) {
			unsigned int bit = __ffs(act);
			unsigned int id = i * 32 + bit;

			first = id < 255 ? id : 254;
		}
		cnt = min(255U, (unsigned int)cnt + hweight32(act));
	}
	if (atomic_read_acquire(&t6020_boot_at_wfi))
		f |= BIT(7);
	if (wake_cnt)
		*wake_cnt = cnt;
	if (first_wake)
		*first_wake = first;
	return f;
}

/*
 * P1-core-0 (mpidr 0x10200, slot 8) in-flight hardware observer:
 * Waits until CPU0 enters its final deep WFI after commit, samples the live SoC
 * state across +50 ms, +300 ms, and +ms, dumps a structured 31-byte telemetry
 * packet strictly into safe persistent Maverick PMU scratch addresses (skipping
 * iBoot-wiped 0x600d, 0x600e, and 0x601b), and writes stage 0x7a last.
 * If t6020_p1_fast_reset is set, arms WD1 for 1 s for an immediate ~1 s reset.
 */
static void t6020_p1_observe(struct apple_sleep *c, struct t6020_sleep *t, unsigned int ms)
{
	u64 freq = arch_timer_get_cntfrq();
	u64 t0 = read_sysreg(cntpct_el0);
	u64 wait_ms = clamp(ms, 500U, 15000U);
	u32 cnt0[7] = { 0 };
	u32 wd1_cnt0, wd1_cnt1, wd1_delta;
	u8 f0, f1, f2, wake_cnt = 0, first_wake = 0xff;
	u8 state_mask = 0x80, ecore_mask = 0, rtc_ctrl = 0xff, rtc_ev = 0xff;
	u8 wd1_ctl, wd2_ctl, wd2_left, macoff_on = 0;
	u16 ready = 0;
	u32 wd2_cnt, wd2_bite, aon_4008 = 0;
	u8 b[4];
	unsigned int i;

	if (!c || !t)
		return;

	/* Wait up to 5 s for CPU0 to reach its final deep WFI */
	while (!atomic_read_acquire(&t6020_boot_at_wfi) &&
	       read_sysreg(cntpct_el0) - t0 < 5ULL * freq)
		cpu_relax();

	t0 = read_sysreg(cntpct_el0);
	while (read_sysreg(cntpct_el0) - t0 < (50ULL * freq) / 1000ULL)
		cpu_relax();
	f0 = t6020_p1_obs_flags(c, NULL, NULL);
	wd1_cnt0 = readl(c->wdt + WDT_WD1_COUNT);
	if (t->state_cnt) {
		for (i = 0; i < 7; i++) {
			void __iomem *cfg = t->state_cnt + 0x100 + 16 * (42 + 2 * i);

			writel(readl(cfg) | 0x4U, cfg);
			cnt0[i] = readl(cfg + 8);
		}
	}

	while (read_sysreg(cntpct_el0) - t0 < (300ULL * freq) / 1000ULL)
		cpu_relax();
	f1 = t6020_p1_obs_flags(c, NULL, NULL);

	while (read_sysreg(cntpct_el0) - t0 < (wait_ms * freq) / 1000ULL)
		cpu_relax();
	f2 = t6020_p1_obs_flags(c, &wake_cnt, &first_wake);
	wd1_ctl = readl(c->wdt + WDT_WD1_CTL);
	wd1_cnt1 = readl(c->wdt + WDT_WD1_COUNT);
	wd1_delta = (wd1_cnt1 - wd1_cnt0) >> 19; /* ~45.8 ticks/sec at 24 MHz */

	if (t->state_cnt) {
		for (i = 0; i < 7; i++) {
			u32 v = readl(t->state_cnt + 0x100 + 16 * (42 + 2 * i) + 8);

			if (v != cnt0[i])
				state_mask |= BIT(i);
		}
	}

	if (atomic_read_acquire(&t6020_boot_at_wfi))
		ready |= BIT(0);
	for (i = 1; i < 16; i++)
		if (atomic_read_acquire(&t6020_edge_ready[i].v))
			ready |= BIT(i);

	for (i = 0; i < 4; i++)
		if (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_CPU(0, i))))
			ecore_mask |= BIT(i);
	if (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_ECPM)))
		ecore_mask |= BIT(4);
	if (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM0)))
		ecore_mask |= BIT(5);
	if (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM1)))
		ecore_mask |= BIT(6);
	if (t->aon)
		ecore_mask |= BIT(7);

	for (i = 0; i < ARRAY_SIZE(t6020_macos_off); i++) {
		void __iomem *base = t->moff[t6020_macos_off[i].page];

		if (base && (readl(base + t6020_macos_off[i].off) & 0xf0) && macoff_on < 255)
			macoff_on++;
	}

	wd2_ctl = readl(c->wdt + WDT_WD2_CTL);
	wd2_cnt = readl(c->wdt + WDT_WD2_COUNT);
	wd2_bite = readl(c->wdt + T6020_WDT_WD2_BITE);
	if (wd2_bite > wd2_cnt) {
		u32 s = (wd2_bite - wd2_cnt) / 24000000U;

		wd2_left = s > 254 ? 254 : (u8)s;
	} else {
		wd2_left = 0xff;
	}

	if (t6020_pmu_spmi_read(t, 0x1401, &rtc_ctrl, 1))
		rtc_ctrl = 0xee;
	if (t6020_pmu_spmi_read(t, 0x14c0, &rtc_ev, 1))
		rtc_ev = 0xee;

	/* 0x6006..0x600c (7 safe bytes) */
	b[0] = ready & 0xff;
	b[1] = ready >> 8;
	t6020_pmu_spmi_write(t, 0x6006, b, 2);
	b[0] = f0; b[1] = f1; b[2] = f2; b[3] = state_mask;
	t6020_pmu_spmi_write(t, 0x6008, b, 4);
	t6020_pmu_spmi_write(t, 0x600c, &ecore_mask, 1);

	/* Skip iBoot-wiped 0x600d..0x600e; write 0x600f..0x601a (12 safe bytes) */
	b[0] = readl(c->cluster + T6020_CLUSTER_EACC);
	b[1] = readl(c->cluster + T6020_CLUSTER_PACC0);
	b[2] = readl(c->cluster + T6020_CLUSTER_PACC1);
	b[3] = t->aon ? readl(t->aon + 0x14) : 0xee;
	t6020_pmu_spmi_write(t, 0x600f, b, 4);

	if (t->aon) {
		aon_4008 = readl(t->aon + 0x4008);
		b[0] = readl(t->aon + 0x100);
		b[1] = readl(t->aon + 0x4000);
		b[2] = aon_4008;
		b[3] = aon_4008 >> 8;
	} else {
		b[0] = b[1] = b[2] = b[3] = 0xee;
	}
	t6020_pmu_spmi_write(t, 0x6013, b, 4);

	b[0] = t->aon ? readl(t->aon + 0x400c) : 0xee;
	b[1] = t->pmp_req ? (u8)(readl(t->pmp_req) >> 8) : 0xee;
	b[2] = t->pmp_req ? (u8)(readl(t->pmp_req + 0x80) >> 8) : 0xee;
	b[3] = readl(t->ps_east + T6020_PSE_SEP);
	t6020_pmu_spmi_write(t, 0x6017, b, 4);

	/* Skip iBoot-wiped 0x601b; write 0x601c..0x6027 (12 safe bytes) */
	b[0] = wake_cnt;
	b[1] = first_wake;
	b[2] = readl(t->spmi + T6020_SPMI_VEC_ACK);
	b[3] = rtc_ctrl;
	t6020_pmu_spmi_write(t, 0x601c, b, 4);

	b[0] = rtc_ev;
	b[1] = wd2_ctl;
	b[2] = wd2_left;
	b[3] = readl(c->commit);
	t6020_pmu_spmi_write(t, 0x6020, b, 4);

	b[0] = wd1_ctl;
	b[1] = wd1_delta > 255U ? 255U : (u8)wd1_delta;
	b[2] = macoff_on;
	b[3] = 0x7a;
	t6020_pmu_spmi_write(t, 0x6024, b, 4);

	/* Stage 0x7a written last to prove the full telemetry packet landed */
	t6020_crumb(t, 0x7a);

	if (READ_ONCE(t6020_p1_fast_reset)) {
		mdelay(20);
		apple_sleep_set_wd2(c, 1);
		while (true) {
			dsb(sy);
			isb();
			wfi();
		}
	}
}

/*
 * M2 Avalanche/Blizzard deep WFI with per-cluster last-core ACC_OVRD barrier:
 * non-last cores flush L1 only and enter CYC_OVRD-only WFI; only the last core
 * in each cluster (highest present core in P0/P1, boot core CPU0 in E) waits
 * for its siblings + 3 ms settle, flushes L1+L2, writes cluster-wide ACC_OVRD,
 * and enters WFI. CPU0 waits for all 9 secondaries before taking E-cluster down.
 */
static void t6020_deep_wfi_arm(void)
{
	u64 mpidr = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);
	unsigned int slot = cluster * 4 + core;
	bool is_boot = (mpidr == 0);
	bool is_p1_obs = (slot == 8 && READ_ONCE(t6020_p1_observe_ms) > 0);
	bool cluster_last = (slot < 16) && !!(READ_ONCE(t6020_cluster_last_mask) & BIT(slot));
	u64 acc = read_sysreg_s(SYS_APL_ACC_OVRD_T6020);
	u64 cyc = read_sysreg_s(SYS_APL_CYC_OVRD_T6020);

	this_cpu_write(t6020_acc_saved, acc);
	this_cpu_write(t6020_cyc_saved, cyc);
	this_cpu_write(t6020_cpu_saved, true);

	if (is_p1_obs)
		t6020_p1_observe(apple_sleep, t6020_sleep, READ_ONCE(t6020_p1_observe_ms));

	/*
	 * Aura 130 parity (0xc16dcb3f: PSCI_S2R_EDPRCR=0): strictly zero MMIO
	 * (no EDLAR/EDPRCR writes) after Commit 2.
	 */
	write_sysreg_s(0, SYS_APL_PMCR0_T6020);

	acc &= ~(T6020_ACC_OVRD_PWR_DN_SRM | T6020_ACC_OVRD_DIS_L2_FLUSH |
		 T6020_ACC_OVRD_TRAIN_DOWN_LINK | T6020_ACC_OVRD_POWER_DOWN_CPM);
	acc |= FIELD_PREP(T6020_ACC_OVRD_PWR_DN_SRM, 3) |
	       FIELD_PREP(T6020_ACC_OVRD_DIS_L2_FLUSH, 2) |
	       FIELD_PREP(T6020_ACC_OVRD_TRAIN_DOWN_LINK, 3) |
	       FIELD_PREP(T6020_ACC_OVRD_POWER_DOWN_CPM, 3) |
	       T6020_ACC_OVRD_DIS_PIO_ON_WFI |
	       T6020_ACC_OVRD_DEEP_SLEEP;

	cyc &= ~(T6020_CYC_OVRD_WFI_MODE | T6020_CYC_OVRD_DISABLE_WFI_RET |
		 T6020_CYC_OVRD_FIQ_MODE | T6020_CYC_OVRD_IRQ_MODE);
	cyc |= FIELD_PREP(T6020_CYC_OVRD_WFI_MODE, 3) |
	       T6020_CYC_OVRD_DISABLE_WFI_RET |
	       FIELD_PREP(T6020_CYC_OVRD_FIQ_MODE, 2) |
	       FIELD_PREP(T6020_CYC_OVRD_IRQ_MODE, 2);
	if (is_boot && READ_ONCE(t6020_boot_irq0))
		cyc &= ~(T6020_CYC_OVRD_FIQ_MODE | T6020_CYC_OVRD_IRQ_MODE);

	if (is_boot) {
		t6020_edge_wait(READ_ONCE(t6020_expected_mask), 20);
		udelay(3000);
		atomic_set_release(&t6020_boot_at_wfi, 1);
		dsb(sy);
		sev();
	} else if (cluster_last) {
		u32 sibs = READ_ONCE(t6020_expected_mask) & (0xfU << (cluster * 4)) & ~BIT(slot);

		if (sibs)
			t6020_edge_wait(sibs, 10);
		udelay(3000);
		if (slot < 16) {
			atomic_set_release(&t6020_edge_ready[slot].v, 1);
			dsb(sy);
			sev();
		}
	} else {
		if (slot < 16) {
			atomic_set_release(&t6020_edge_ready[slot].v, 1);
			dsb(sy);
			sev();
		}
	}

	t6020_cpu_off(cyc, acc, cluster_last ? 1 : 0);
	unreachable();
}

static void t6020_ps_lower_list(void __iomem *base, const u32 *offs, u32 *saved, unsigned int n)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < n; i++) {
		saved[i] = readl(base + offs[i]);
		writel(saved[i] & ~T6020_PS_CLEAR, base + offs[i]);
		readl_poll_timeout_atomic(base + offs[i], v, !FIELD_GET(PS_ACTUAL, v), 1, 10000);
	}
}

/*
 * Irreversible T6020 commit steps, following AppleT6020PMGR::quiesceHW and
 * JJRPF/Aurora-DeepIdle R56C..R61R:
 *  - Snapshot all 213 PMGR words for multi-pass wake restoration.
 *  - Halt active coprocessor ASCs, lower held display/USB domains, lower AFR/SIO,
 *    ATC, PCIe RC teardown, AON mini, PMP/PMS_SRAM, and all 110 macOS-OFF PMGR
 *    domains (clearing BIT(28) AUTO_ENABLE in two reverse passes) while leaving
 *    apcie_gp* powered so Wi-Fi/BT and the SD reader relink on wake.
 *  - Park fabric, SoC clusters (incl. EACC), ClkGen/PLL, AMCC error enables,
 *    cluster DVFS APSC_DIS, and replay MCC/SLC drain + AOP GPIO IRQ clear.
 *  - Disarm WD0 & WD1 (WD2 remains armed as the commit safety watchdog), leave
 *    secondary CPUs held until apple_sleep_commit() releases them after the
 *    two-write S2R timer commit, quiet SPMI0/SPMI1, and clean RAM.
 */
static void t6020_sleep_commit_regs(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;
	unsigned int i, cpu;
	int pass, idx;
	u32 v, expected = 0, last_mask = BIT(0);
	u8 held_stuck = 0, ps_stuck = 0, disp0_halted = 0, cl_stuck = 0;

	t6020_crumb(t, 0x70);
	t->sep_saved = readl(t->ps_east + T6020_PSE_SEP);

	/* Prepare per-cluster last-core barrier masks for post-commit deep WFI */
	for (i = 0; i < 16; i++)
		atomic_set(&t6020_edge_ready[i].v, 0);
	atomic_set(&t6020_boot_at_wfi, 0);
	for_each_present_cpu(cpu) {
		u64 mp = cpu_logical_map(cpu) & MPIDR_HWID_BITMASK;
		unsigned int cl = MPIDR_AFFINITY_LEVEL(mp, 1);
		unsigned int co = MPIDR_AFFINITY_LEVEL(mp, 0);

		if (mp == 0 || cl >= 3 || co >= 4)
			continue;
		expected |= BIT(cl * 4 + co);
	}
	for (i = 1; i < 3; i++) {
		int last = -1;
		unsigned int co;

		for (co = 0; co < 4; co++)
			if (expected & BIT(i * 4 + co))
				last = i * 4 + co;
		if (last >= 0)
			last_mask |= BIT(last);
	}
	/*
	 * When the P1-core-0 observer is armed, exclude slot 8 from CPU0's wait mask
	 * and make slot 8 P1's cluster_last so P1 siblings leave shared L2 and ACC_OVRD
	 * untouched while P1 core 0 observes the SoC after CPU0 enters WFI.
	 */
	if (READ_ONCE(t6020_p1_observe_ms) > 0 && (expected & BIT(8))) {
		expected &= ~BIT(8);
		last_mask = (last_mask & ~(0xfU << 8)) | BIT(8);
	}
	WRITE_ONCE(t6020_expected_mask, expected);
	WRITE_ONCE(t6020_cluster_last_mask, last_mask);
	dsb(ish);

	/* 0. Snapshot every T6020 PMGR power word before lowering anything */
	for (i = 0; i < ARRAY_SIZE(t6020_ps_table); i++) {
		void __iomem *base = t6020_ps_bank_base(c, t, t6020_ps_table[i].bank);

		t->ps_snap[i] = readl(base + t6020_ps_table[i].off);
	}

	/* 1. Halt active coprocessor ASCs (incl. unbound disp0) before lowering domains */
	for (i = 0; i < ARRAY_SIZE(t6020_asc_info); i++) {
		void __iomem *psb = t6020_ps_bank_base(c, t, t6020_asc_info[i].ps_bank);
		u32 ps = readl(psb + t6020_asc_info[i].ps_off);

		if (FIELD_GET(PS_ACTUAL, ps) != 0xf)
			continue;
		if (t6020_asc_info[i].outbox_ctrl)
			writel(t6020_asc_info[i].outbox_ctrl, t->asc_outbox[i]);
		else
			writel(readl(t->asc_outbox[i]) & ~1U, t->asc_outbox[i]);
		writel(0, t->asc_ctl[i]);
		dsb(sy);
		if (i == 4)
			disp0_halted = 1;
	}

	/* 2. Lower held display (dispext0/1, disp0) and USB (atc0..2_usb) domains (optional; OFF in Aura 130 0xc16dcb3f) */
	if (!READ_ONCE(t6020_skip_held_ps)) {
		for (i = 0; i < ARRAY_SIZE(t6020_held_ps); i++) {
			void __iomem *base = t6020_ps_bank_base(c, t, t6020_held_ps[i].bank);
			u32 cur = readl(base + t6020_held_ps[i].off);

			if ((cur & 0xff) == 0)
				continue;
			if (READ_ONCE(t6020_keep_atc0_usb) && t6020_held_ps[i].bank == T6020_BANK_PS_MINI &&
			    t6020_held_ps[i].off == T6020_PSM_ATC0_USB)
				continue;
			writel(cur & ~T6020_PS_CLEAR, base + t6020_held_ps[i].off);
			if (readl_poll_timeout_atomic(base + t6020_held_ps[i].off, v,
						      !FIELD_GET(PS_ACTUAL, v), 1, 10000) &&
			    held_stuck < 15)
				held_stuck++;
		}
	}

	/* 3. AFR & SIO domains (AppleT6020PMGR::quiesceHW) */
	t->afr_saved = readl(t->ps_gfx + T6020_PSG_AFR);
	t->sio_saved = readl(t->ps_east + T6020_PSE_SIO);
	t->sio_cpu_saved = readl(t->ps_east + T6020_PSE_SIO_CPU);
	if ((~readl(t->mini_cfg) & T6020_MINI_AFR_GUARD) != 0) {
		writel(0, t->ps_gfx + T6020_PSG_AFR);
		readl_poll_timeout_atomic(t->ps_gfx + T6020_PSG_AFR, v,
					  !FIELD_GET(PS_ACTUAL, v), 1, 10000);
	}
	writel(t->sio_saved & ~PS_AUTO_ENABLE, t->ps_east + T6020_PSE_SIO);
	readl_poll_timeout_atomic(t->ps_east + T6020_PSE_SIO, v,
				  FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, t->sio_saved),
				  1, 10000);
	writel(t->sio_cpu_saved & ~PS_AUTO_ENABLE, t->ps_east + T6020_PSE_SIO_CPU);
	readl_poll_timeout_atomic(t->ps_east + T6020_PSE_SIO_CPU, v,
				  FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, t->sio_cpu_saved),
				  1, 10000);

	/* 4. ATC complexes, PCIe RC teardown, AON USB/MSG, and PMP/PMS_SRAM */
	t6020_ps_lower_list(c->ps, t6020_atc_ps_offs, t->atc_saved,
			    ARRAY_SIZE(t6020_atc_ps_offs));
	if (FIELD_GET(PS_ACTUAL, readl(t->ps_east + T6020_PSE_APCIE_GP_SYS)) == 0xf) {
		writel(0x1f0c383U, t->pcie_rc0);
		writel(0x1f0c381U, t->pcie_rc0);
		writel(0x1f0c380U, t->pcie_rc0);
		writel(0x1f0c080U, t->pcie_rc0);
		writel(1U, t->pcie_rc0 + 4);
		writel(0U, t->pcie_rc0 + 4);
		writel(0xc0f00010U, t->pcie_rc1);
		dsb(sy);
	}
	t->apq_done = false;
	if (READ_ONCE(t6020_apq) && t->apq) {
		t->apq_saved[0] = readl(t->apq + 0x14);
		t->apq_saved[1] = readl(t->apq + 0x2bc);
		writel(1, t->apq + 0x14);
		writel(1, t->apq + 0x2bc);
		writel(2, t->apq + 0x2bc);
		writel(4, t->apq + 0x2bc);
		dsb(sy);
		t->apq_done = true;
	}
	t6020_ps_lower_list(t->ps_mini, t6020_aon_mini_offs, t->aon_saved,
			    ARRAY_SIZE(t6020_aon_mini_offs));
	/* Sample PMP request/ack while PMS_SRAM is still powered */
	if (t->pmp_req) {
		t->commit_diag2[1] = (u8)(readl(t->pmp_req) >> 8);
		t->commit_diag2[2] = (u8)(readl(t->pmp_req + 0x80) >> 8);
	} else {
		t->commit_diag2[1] = 0xff;
		t->commit_diag2[2] = 0xff;
	}
	t6020_ps_lower_list(c->ps, t6020_pmp_ps_offs, t->pmp_saved,
			    ARRAY_SIZE(t6020_pmp_ps_offs));

	t6020_crumb(t, 0x71);

	/*
	 * 5. Lower all remaining macOS-OFF PMGR domains (clearing AUTO_ENABLE)
	 *    in two reverse passes so children precede parents. apcie_gp* is
	 *    absent from macOS-OFF and stays powered (R61P..R61R).
	 */
	for (pass = 0; pass < 2; pass++) {
		ps_stuck = 0;
		for (idx = (int)ARRAY_SIZE(t6020_ps_table) - 1; idx >= 0; idx--) {
			void __iomem *base;
			u32 cur;

			if (!t6020_ps_table[idx].macos_off)
				continue;
			base = t6020_ps_bank_base(c, t, t6020_ps_table[idx].bank);
			cur = readl(base + t6020_ps_table[idx].off);
			if ((cur & 0xff) == 0)
				continue;
			writel(cur & ~T6020_PS_CLEAR, base + t6020_ps_table[idx].off);
			if (readl_poll_timeout_atomic(base + t6020_ps_table[idx].off, v,
						      !FIELD_GET(PS_ACTUAL, v), 1, 2000) &&
			    ps_stuck < 255)
				ps_stuck++;
		}
	}

	/*
	 * 5b. C42 / DJ T6030 two-way PMGR parity: raise every word macOS has ON at
	 *     the commit that Linux left off or lowered (two ascending passes so
	 *     parents precede children). Clears PS_AUTO_ENABLE, sets PS_TARGET to
	 *     macOS's target, and polls PS_ACTUAL when macOS has actual == target.
	 */
	if (READ_ONCE(t6020_raise_on)) {
		for (pass = 0; pass < 2; pass++) {
			for (i = 0; i < ARRAY_SIZE(t6020_macos_ps); i++) {
				void __iomem *b = t->moff[t6020_macos_ps[i].page];
				u8 mac_lo = t6020_macos_ps[i].val;
				void __iomem *reg;
				u32 cur, nv;

				if (!b || !mac_lo)
					continue;
				reg = b + t6020_macos_ps[i].off;
				cur = readl(reg);
				if ((cur & 0xff) == mac_lo)
					continue;
				nv = (cur & ~(PS_TARGET | PS_AUTO_ENABLE)) | (mac_lo & PS_TARGET);
				writel(nv, reg);
				if ((mac_lo & 0xf0) == ((mac_lo & 0xf) << 4))
					readl_poll_timeout_atomic(reg, v,
								  (v & PS_ACTUAL) == (mac_lo & PS_ACTUAL),
								  1, 2000);
			}
		}
		dsb(sy);
	}

	/* 6. Fabric domains: set AUTO_ENABLE on AFNC1_LW2, AFNC2_LW1, and APCIE_GP_SYS (R61P..R61R) */
	t->fabric_saved[0] = readl(c->ps + T6020_PS_AFNC1_LW2);
	t->fabric_saved[1] = readl(t->ps_east + T6020_PSE_AFNC2_LW1);
	t->fabric_saved[2] = readl(t->ps_east + T6020_PSE_APCIE_GP_SYS);
	writel(T6020_FABRIC_SLEEP_VAL, c->ps + T6020_PS_AFNC1_LW2);
	writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_AFNC2_LW1);
	writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_APCIE_GP_SYS);
	t->afnc2_done = READ_ONCE(t6020_fabric_extra);
	if (t->afnc2_done) {
		t->afnc2_saved[0] = readl(t->ps_east + T6020_PSE_AFNC2_IOA);
		t->afnc2_saved[1] = readl(t->ps_east + T6020_PSE_AFNC2_LS);
		writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_AFNC2_LS);
		writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_AFNC2_IOA);
	}
	/* Once SEP has dropped its PS_AUTO floor (0x1000070f), write macOS's 0x1000030f */
	v = readl(t->ps_east + T6020_PSE_SEP);
	if ((v >> 24) == 0x10) {
		writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_SEP);
		v = readl(t->ps_east + T6020_PSE_SEP);
	}
	t->commit_diag[2] = (u8)(v >> 24);
	t->commit_diag[3] = (u8)(v & 0xff);

	/* 7. SoC clusters off: PACC0, PACC1, ANE0, AVEMSR, DISPLAY, then EACC */
	for (i = 0; i < ARRAY_SIZE(t6020_cluster_offs); i++) {
		u32 off = t6020_cluster_offs[i];

		t->cluster_saved[i] = readl(c->cluster + off);
		writel(t->cluster_saved[i] & ~T6020_CLUSTER_NIBBLE, c->cluster + off);
		if (i >= 3 &&
		    readl_poll_timeout_atomic(c->cluster + off, v, !(v & CLUSTER_PENDING),
					      1, 10000))
			cl_stuck |= BIT(i - 3);
	}
	t->eacc_saved = readl(c->cluster + T6020_CLUSTER_EACC);
	writel(t->eacc_saved & ~T6020_CLUSTER_NIBBLE, c->cluster + T6020_CLUSTER_EACC);
	t->commit_diag[0] = (held_stuck & 0x0f) | (disp0_halted << 4) | ((cl_stuck & 0x07) << 5);
	t->commit_diag[1] = ps_stuck;
	t->commit_diag2[0] = (u8)readl(c->cluster + T6020_CLUSTER_DISPLAY);
	t->commit_diag2[3] = (u8)(FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM0)) |
				  (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM1)) << 4));

	/* 8. ClkGen-SOC park and PLL off mode */
	for (i = 0; i < ARRAY_SIZE(t6020_clkgen_offs); i++) {
		u32 off = t6020_clkgen_offs[i];

		t->clk_saved[i] = readl(t->clkgen + off);
		writel((t->clk_saved[i] & T6020_CLKGEN_CLEAR_MASK) | T6020_CLKGEN_PARK_BIT,
		       t->clkgen + off);
		readl_poll_timeout_atomic(t->clkgen + off, v, !(v & T6020_CLKGEN_BUSY_BIT),
					  1, 10000);
	}
	t->pll_saved = readl(t->plloff);
	v = (t->pll_saved & ~GENMASK(5, 3)) | FIELD_PREP(GENMASK(5, 3), 3);
	writel(v, t->plloff);
	writel(readl(t->plloff) | BIT(1), t->plloff);
	writel(readl(t->plloff) & ~BIT(0), t->plloff);
	readl_poll_timeout_atomic(t->plloff, v, !(v & BIT(31)), 1, 10000);

	/* 9. Mask spurious AMCC errors across all 4 planes */
	for (i = 0; i < T6020_AMCC_PLANES; i++) {
		t->amcc_saved[i][0] = readl(t->amcc[i]);
		t->amcc_saved[i][1] = readl(t->amcc[i] + 8);
		writel(t->amcc_saved[i][0] & ~T6020_AMCC_DSID_AGE_OUT, t->amcc[i]);
		writel(t->amcc_saved[i][1] & ~T6020_AMCC_UNEXP_RT_HIT_DIR, t->amcc[i] + 8);
	}

	/*
	 * Note: do NOT set DVFS APSC_DIS before secondaries sleep — on T6020
	 * (Aurora-DeepIdle R20) disabling cluster APSC freezes non-lead cores
	 * and breaks the S2R commit / WD2 reset machinery (R56A..R61R keep it off).
	 */

	t6020_crumb(t, 0x72);

	/*
	 * Emit all pre-commit PMU scratch diagnostics and quiet nub-spmi0/1 BEFORE
	 * t6020_mem_writes() so zero SPMI traffic occurs after the MCC/SLC drain
	 * (Aura 130 / Aurora-DeepIdle C34 commit parity).
	 */
	t6020_pmu_spmi_write(t, 0x6008, t->commit_diag, 4);
	t6020_pmu_spmi_write(t, 0x6014, t->commit_diag2, 4);
	{
		u8 idx[10], hdr[4] = { 0, 0xff, 0xff, 0x0c };
		unsigned int n = 0, k;

		if (READ_ONCE(t6020_fabric_wait_ms))
			mdelay(min(READ_ONCE(t6020_fabric_wait_ms), 1000U));
		memset(idx, 0xff, sizeof(idx));
		for (k = 0; k < ARRAY_SIZE(t6020_macos_off); k++) {
			void __iomem *b = t->moff[t6020_macos_off[k].page];

			if (!b || !(readl(b + t6020_macos_off[k].off) & 0xf0))
				continue;
			if (n < 2)
				hdr[1 + n] = k;
			else if (n < 12)
				idx[n - 2] = k;
			n++;
		}
		hdr[0] = min(n, 255U);
		t6020_pmu_spmi_write(t, 0x6024, hdr, 4);
		if (READ_ONCE(t6020_diff_start) >= 0) {
			unsigned int start = READ_ONCE(t6020_diff_start), m = 0, slot = 0;
			bool vals = READ_ONCE(t6020_diff_vals);
			/* Marker 0x05 (bit 3 MUST be 0: 0x600f bit 3 is Maverick PMU shutdown-flag!) */
			u8 list[12], head[4] = { 0, 0, 0, 0x05 };

			memset(list, 0xff, sizeof(list));
			for (k = start; k < ARRAY_SIZE(t6020_macos_ps); k++) {
				void __iomem *b = t->moff[t6020_macos_ps[k].page];
				u8 ours;

				if (!b)
					continue;
				ours = readl(b + t6020_macos_ps[k].off);
				if (ours == t6020_macos_ps[k].val)
					continue;
				m++;
				if (k - start >= 0xff)
					continue;
				if (vals && slot + 1 < sizeof(list)) {
					list[slot++] = k - start;
					list[slot++] = ours;
				} else if (!vals && slot < sizeof(list)) {
					list[slot++] = k - start;
				}
			}
			head[0] = min(m, 255U);
			t6020_pmu_spmi_write(t, 0x600c, head, 4);
			t6020_pmu_spmi_write(t, 0x6018, list, 4);
			t6020_pmu_spmi_write(t, 0x601c, list + 4, 4);
			t6020_pmu_spmi_write(t, 0x6020, list + 8, 4);
		} else if (!READ_ONCE(t6020_observe_ms)) {
			unsigned int n_on = 0;
			u8 first_on_idx = 0xff, first_on_val = 0xff;
			u8 flags = (READ_ONCE(t6020_fabric_extra) ? BIT(0) : 0) |
				   (READ_ONCE(t6020_skip_held_ps) ? BIT(1) : 0) |
				   (READ_ONCE(t6020_no_spmi_notify) ? BIT(2) : 0) |
				   (READ_ONCE(t6020_raise_on) ? BIT(3) : 0);
			u8 raw[8];

			for (k = 0; k < ARRAY_SIZE(t6020_macos_ps); k++) {
				void __iomem *b = t->moff[t6020_macos_ps[k].page];
				u8 mac_lo = t6020_macos_ps[k].val, ours;

				if (!b || !mac_lo)
					continue;
				ours = readl(b + t6020_macos_ps[k].off);
				if (ours == mac_lo)
					continue;
				if (!n_on) {
					first_on_idx = k;
					first_on_val = ours;
				}
				n_on++;
			}
			raw[0] = min(n_on, 255U);
			raw[1] = first_on_idx;
			raw[2] = first_on_val;
			raw[3] = 0x05;
			raw[4] = (u8)readl(t->ps_east + T6020_PSE_AFNC2_IOA);
			raw[5] = (u8)readl(t->ps_east + T6020_PSE_AFNC2_LW1);
			raw[6] = flags;
			raw[7] = 0x0d;

			t6020_pmu_spmi_write(t, 0x6018, idx, 4);
			/* 0x601c: n_on, first_on_idx, first_on_val, 0x05 | 0x6020: afnc2_ioa, afnc2_lw1, flags, 0x0d */
			t6020_pmu_spmi_write(t, 0x601c, raw, 4);
			t6020_pmu_spmi_write(t, 0x6020, raw + 4, 4);
		}
	}
	t6020_crumb(t, 0x74);
	t->pmu_stage_written = false;
	if (READ_ONCE(t6020_pmu_stage)) {
		u8 stage = 0x50;

		t6020_pmu_spmi_write(t, 0x6001, &stage, 1);
		t->pmu_stage_written = true;
	}

	/*
	 * Save Apple PAC controls and flush kernel .data/.bss, per-CPU areas,
	 * current task/stack, and sleep structs to PoC BEFORE t6020_mem_writes()
	 * drains MCC/SLC/DCS so no bulk cache-clean traffic crosses MCC afterwards.
	 */
	t6020_pac_saved[0] = read_sysreg_s(SYS_APL_APCTL_EL1_T6020);
	if (is_kernel_in_hyp_mode()) {
		t6020_pac_saved[1] = read_sysreg_s(SYS_APL_APCTL_EL2_T6020);
		t6020_pac_saved[2] = 2;
	} else {
		t6020_pac_saved[1] = 0;
		t6020_pac_saved[2] = 1;
	}
	{
		bool pcore = t6020_is_pcore();
		u64 hid4_orig = t6020_read_hid4(pcore);

		t6020_write_hid4(pcore, hid4_orig & ~T6020_HID4_DC_MASK);
		t8132_clean_ram();
		dcache_clean_poc((unsigned long)t6020_pac_saved,
				 (unsigned long)t6020_pac_saved + sizeof(t6020_pac_saved));
		dcache_clean_poc((unsigned long)current, (unsigned long)current + sizeof(*current));
		dcache_clean_poc((unsigned long)task_stack_page(current),
				 (unsigned long)task_stack_page(current) + THREAD_SIZE);
		dcache_clean_poc((unsigned long)c, (unsigned long)(c + 1));
		dcache_clean_poc((unsigned long)t6020_sleep, (unsigned long)(t6020_sleep + 1));
		dsb(sy);
		t6020_write_hid4(pcore, hid4_orig);
	}

	/* 10. Filtered MCC/SLC drain, PMP DVFS idle, AOP GPIO IRQ clear, error-handler zeros */
	for (i = 0; i < ARRAY_SIZE(t6020_mem_writes); i++) {
		void __iomem *reg = t->mem_pages[t6020_mem_writes[i].page] +
				    t6020_mem_writes[i].off;

		if (t6020_mem_writes[i].size == 8)
			writeq(t6020_mem_writes[i].val, reg);
		else
			writel((u32)t6020_mem_writes[i].val, reg);
	}
	dsb(sy);

	/*
	 * 11. Issue CPU_START_STOP to the held secondaries right after mem_writes
	 *     (matching Aura 130 psci.c:2048).
	 */
	c->cpus_stop_ret = spin_table_stop_parked();
	udelay(2000);

	/*
	 * 12. Ack/enable PMU RTC SPMI vector (bit 2) and quiet nub-spmi0/1 notify
	 *     IRQs right before WD disarm and commit (matching Aura 130 psci.c:2119).
	 */
	for (i = 0; i < T6020_SPMI_VEC_WORDS; i++)
		t->spmi_vec_saved[i] = readl(t->spmi + T6020_SPMI_VEC_ENABLE + 4 * i);
	writel(T6020_SPMI_VEC_RTC, t->spmi + T6020_SPMI_VEC_ACK);
	writel(t->spmi_vec_saved[0] | T6020_SPMI_VEC_RTC, t->spmi + T6020_SPMI_VEC_ENABLE);
	t->spmi_vec_armed = true;

	writel(U32_MAX, t->spmi + SPMI_NOTIFY_ACK);
	(void)readl(t->spmi + SPMI_NOTIFY_ACK);
	if (!READ_ONCE(t6020_no_spmi_notify))
		writel(T6020_SPMI_NOTIFY_SLEEP, t->spmi + SPMI_NOTIFY_ENABLE);
	writel(U32_MAX, t->spmi + SPMI_NOTIFY_ACK);
	(void)readl(t->spmi + SPMI_NOTIFY_ACK);
	if (t->spmi1) {
		writel(U32_MAX, t->spmi1 + SPMI_NOTIFY_ACK);
		(void)readl(t->spmi1 + SPMI_NOTIFY_ACK);
		if (!READ_ONCE(t6020_no_spmi_notify))
			writel(T6020_SPMI_NOTIFY_SLEEP, t->spmi1 + SPMI_NOTIFY_ENABLE);
		writel(U32_MAX, t->spmi1 + SPMI_NOTIFY_ACK);
		(void)readl(t->spmi1 + SPMI_NOTIFY_ACK);
	}
	dsb(sy);

	/*
	 * 13. Disarm both WD0 and WD1 right before commit (Aura 130 psci.c:2134):
	 *     the S2R timer write automatically loads hardware WD2 (60 s) as
	 *     the commit safety net, and aura's wdt_s2r_guard_enter() borrows
	 *     WD1 again on RVBAR wake until t6020_sleep_wake() arms it.
	 */
	writel(0, c->wdt + WDT_WD0_CTL);
	writel(0, c->wdt + WDT_WD0_COUNT);
	if (READ_ONCE(t6020_commit_wd1_secs)) {
		apple_sleep_set_wd2(c, min(READ_ONCE(t6020_commit_wd1_secs), 170U));
	} else {
		writel(0, c->wdt + WDT_WD1_CTL);
		writel(0, c->wdt + WDT_WD1_COUNT);
	}
}

/*
 * Clean only the single s2r-mailbox cache line just updated by apple_sleep_commit()
 * (resume_pa) with HID4/EHID4 DISABLE_DC_MVA cleared. All bulk cleans already ran
 * before t6020_mem_writes().
 */
static void t6020_sleep_pre_commit(struct apple_sleep *c)
{
	bool pcore = t6020_is_pcore();
	u64 hid4_orig = t6020_read_hid4(pcore);

	if (!c->mbox)
		return;
	t6020_write_hid4(pcore, hid4_orig & ~T6020_HID4_DC_MASK);
	dcache_clean_poc((unsigned long)c->mbox, (unsigned long)(c->mbox + 1));
	dsb(sy);
	t6020_write_hid4(pcore, hid4_orig);
}

/* Second commit write 520 us after AIC mask-all (verified T6020 order, R61R). */
static void t6020_sleep_post_timer(struct apple_sleep *c)
{
	udelay(T6020_POST_TIMER_US);
	writel(1, c->commit);
	dsb(sy);
}

static void t6020_sleep_post_release(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;
	unsigned int ms = READ_ONCE(t6020_observe_ms);
	u32 ready = 0, exp = READ_ONCE(t6020_expected_mask);
	u8 b[4];
	int i;

	if (!ms)
		return;
	mdelay(min(ms, 2000U));
	for (i = 0; i < 16; i++)
		if (atomic_read_acquire(&t6020_edge_ready[i].v))
			ready |= BIT(i);

	/* 0x600c: secondaries at their WFI edge, against those expected (cluster*4+core) */
	b[0] = ready; b[1] = ready >> 8; b[2] = exp; b[3] = exp >> 8;
	t6020_pmu_spmi_write(t, 0x600c, b, 4);
	/* 0x6018: ECPM | PCPM0 << 4 actual, PCPM1 actual, commit word, EACC cluster */
	b[0] = FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_ECPM)) |
	       (FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM0)) << 4);
	b[1] = FIELD_GET(PS_ACTUAL, readl(c->ps + T6020_PS_PCPM1));
	b[2] = readl(c->commit);
	b[3] = readl(c->cluster + T6020_CLUSTER_EACC);
	t6020_pmu_spmi_write(t, 0x6018, b, 4);
	/* 0x601c: PACC0, PACC1 clusters, CPM0/CPM1 power gates (low bytes) */
	b[0] = readl(c->cluster + T6020_CLUSTER_PACC0);
	b[1] = readl(c->cluster + T6020_CLUSTER_PACC1);
	b[2] = readl(c->pwrgate + T6020_PWRGATE_CPM0);
	b[3] = readl(c->pwrgate + T6020_PWRGATE_CPM1);
	t6020_pmu_spmi_write(t, 0x601c, b, 4);
	/* 0x6020: CPM2 gate, the wait, knobs (wd1 secs, boot_irq0), observer magic */
	b[0] = readl(c->pwrgate + T6020_PWRGATE_CPM2);
	b[1] = min(ms, 255U);
	b[2] = min(READ_ONCE(t6020_commit_wd1_secs), 127U) | (READ_ONCE(t6020_boot_irq0) ? 0x80 : 0);
	b[3] = 0x0b;
	t6020_pmu_spmi_write(t, 0x6020, b, 4);
	t6020_crumb(t, 0x75);
}

static void t6020_sleep_wake(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;
	int i, pass;
	u32 v, w;

	/* First Linux C on the wake path: proves aura handed back and cpu_resume ran */
	t6020_crumb(t, 0x80);
	if (t->pmu_stage_written) {
		u8 stage = 0x51;

		t6020_pmu_spmi_write(t, 0x6001, &stage, 1);
	}
	t6020_sleep_cpu_restore(0);

	t->wd2_found[0] = readl(c->wdt + WDT_WD2_CTL);
	t->wd2_found[1] = readl(c->wdt + WDT_WD2_COUNT);
	t->wd2_found[2] = readl(c->wdt + T6020_WDT_WD2_BITE);

	/* Re-arm WD1 (50 s) over device resume until .end puts apple_wdt's back */
	apple_sleep_set_wd2(c, clamp(READ_ONCE(t6020_resume_wd1_secs), 5U, 170U));
	t6020_crumb(t, 0x81);

	if (t->spmi_vec_armed) {
		for (i = 0; i < T6020_SPMI_VEC_WORDS; i++)
			writel(t->spmi_vec_saved[i], t->spmi + T6020_SPMI_VEC_ENABLE + 4 * i);
		t->spmi_vec_armed = false;
	}

	/* 1. Restore PLL & ClkGen */
	writel(t->pll_saved, t->plloff);
	for (i = ARRAY_SIZE(t6020_clkgen_offs) - 1; i >= 0; i--)
		writel(t->clk_saved[i], t->clkgen + t6020_clkgen_offs[i]);

	/* 2. Restore SoC clusters (EACC first, then PACC0/PACC1/ANE0/AVEMSR/DISPLAY) */
	writel((t->eacc_saved & ~T6020_CLUSTER_NIBBLE) | CLUSTER_ON,
	       c->cluster + T6020_CLUSTER_EACC);
	for (i = 0; i < ARRAY_SIZE(t6020_cluster_offs); i++)
		writel(t->cluster_saved[i], c->cluster + t6020_cluster_offs[i]);
	dsb(sy);
	t->cluster_woke[0] = readl(c->cluster + T6020_CLUSTER_EACC);
	t->cluster_woke[1] = readl(c->cluster + T6020_CLUSTER_PACC0);
	t->cluster_woke[2] = readl(c->cluster + T6020_CLUSTER_PACC1);

	/* 3. CPM power gates and AMCC error enables */
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM0);
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM1);
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM2);
	dsb(sy);
	for (i = 0; i < T6020_AMCC_PLANES; i++) {
		writel(t->amcc_saved[i][0], t->amcc[i]);
		writel(t->amcc_saved[i][1], t->amcc[i] + 8);
	}

	t6020_crumb(t, 0x82);

	/*
	 * 4. Multi-pass restore of every PMGR domain that was fully ON before
	 *    commit (parents before children), before any peripheral or pinctrl
	 *    register is touched.
	 */
	t->ps_restored = 0;
	t->ps_left = 0;
	for (pass = 0; pass < 6; pass++) {
		u32 progressed = 0;

		t->ps_left = 0;
		for (i = 0; i < ARRAY_SIZE(t6020_ps_table); i++) {
			void __iomem *base;
			u32 sv = t->ps_snap[i], cur;

			if (FIELD_GET(PS_TARGET, sv) != 0xf || FIELD_GET(PS_ACTUAL, sv) != 0xf)
				continue;
			base = t6020_ps_bank_base(c, t, t6020_ps_table[i].bank);
			cur = readl(base + t6020_ps_table[i].off);
			if (FIELD_GET(PS_ACTUAL, cur) == 0xf)
				continue;
			if (FIELD_GET(PS_TARGET, cur) != 0xf) {
				writel((cur & ~PS_TARGET) | 0xf, base + t6020_ps_table[i].off);
				progressed++;
				if (!pass)
					t->ps_restored++;
			}
			if (readl_poll_timeout_atomic(base + t6020_ps_table[i].off, v,
						      FIELD_GET(PS_ACTUAL, v) == 0xf, 5, 1000))
				t->ps_left++;
			else
				progressed++;
		}
		if (!t->ps_left || !progressed)
			break;
	}

	/* Restore fabric, AFR, SIO and SIO_CPU saved words */
	writel(t->fabric_saved[0] & ~PS_FLAGS, c->ps + T6020_PS_AFNC1_LW2);
	writel(t->fabric_saved[1] & ~PS_FLAGS, t->ps_east + T6020_PSE_AFNC2_LW1);
	if (t->afnc2_done) {
		writel(t->afnc2_saved[0] & ~PS_FLAGS, t->ps_east + T6020_PSE_AFNC2_IOA);
		writel(t->afnc2_saved[1] & ~PS_FLAGS, t->ps_east + T6020_PSE_AFNC2_LS);
	}
	writel(t->fabric_saved[2] & ~PS_FLAGS, t->ps_east + T6020_PSE_APCIE_GP_SYS);
	writel(t->afr_saved & ~T6020_PS_RESTORE_CLEAR, t->ps_gfx + T6020_PSG_AFR);
	writel(t->sio_saved & ~T6020_PS_RESTORE_CLEAR, t->ps_east + T6020_PSE_SIO);
	writel(t->sio_cpu_saved & ~T6020_PS_RESTORE_CLEAR, t->ps_east + T6020_PSE_SIO_CPU);
	if (t->apq_done && t->apq) {
		writel(t->apq_saved[1], t->apq + 0x2bc);
		writel(t->apq_saved[0], t->apq + 0x14);
		dsb(sy);
		t->apq_done = false;
	}

	/* 5. Restore SEP power word (clears DEV_DISABLE left by real power cut) */
	t->sep_found = readl(t->ps_east + T6020_PSE_SEP);
	w = ((t->sep_saved ?: t->sep_found) & ~(BIT(31) | PS_DEV_DISABLE | PS_TARGET)) |
	    PS_TARGET;
	writel(w, t->ps_east + T6020_PSE_SEP);
	t->sep_ret = readl_poll_timeout_atomic(t->ps_east + T6020_PSE_SEP, v,
					       FIELD_GET(PS_ACTUAL, v) == 0xf,
					       10, T6020_SEP_WAIT_US);
	t->sep_after = v;

	t6020_crumb(t, 0x83);

	/* 6. Restore AP GPIO pins now that peripheral PMGR domains are back on */
	c->pins_lost = c->pins_saved_valid;
	apple_sleep_restore_pins();
	apple_sleep_set_wd2(c, clamp(READ_ONCE(t6020_resume_wd1_secs), 5U, 170U));
	t6020_crumb(t, 0x84);
	t->returned = true;
}

static void t6020_sleep_finish(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;

	if (t->dry_ran) {
		t->dry_ran = false;
		dev_info(c->dev,
			 "dry run complete: clusters E %#x P0 %#x P1 %#x, pwrgate %#x %#x %#x, commit %#x, ps sep=%#x pmp=%#x apcie_gp_sys=%#x afr=%#x, wake_status_words=%#x\n",
			 t->dry_words[0], t->dry_words[1], t->dry_words[2],
			 t->dry_words[3], t->dry_words[4], t->dry_words[5],
			 t->dry_words[6], t->dry_words[7], t->dry_words[8],
			 t->dry_words[9], t->dry_words[10], t->dry_words[11]);
	}
	if (!t->returned)
		return;
	t->returned = false;
	t6020_crumb(t, 0x85);
	if (t->pmu_stage_written) {
		u8 stage = 0x30;

		t6020_pmu_spmi_write(t, 0x6001, &stage, 1);
		t->pmu_stage_written = false;
	}
	dev_info(c->dev,
		 "wake complete: clusters E %#x P0 %#x P1 %#x, ps restored %u (left %u), sep %#x -> %#x (%d), wd2 ctl=%#x cnt=%#x alarm=%#x\n",
		 t->cluster_woke[0], t->cluster_woke[1], t->cluster_woke[2],
		 t->ps_restored, t->ps_left, t->sep_found, t->sep_after, t->sep_ret,
		 t->wd2_found[0], t->wd2_found[1], t->wd2_found[2]);
}

/* E: 0.0.0-3, P0: 1.1.0-3, P1: 1.2.0-3 (t602x-common.dtsi / J414s) */
static bool t6020_sleep_cpu_valid(u64 mpidr)
{
	unsigned int aff2 = MPIDR_AFFINITY_LEVEL(mpidr, 2);
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);

	if (core >= 4)
		return false;
	if (cluster == 0)
		return aff2 == 0;
	return (cluster == 1 || cluster == 2) && aff2 == 1;
}

static const struct apple_sleep_ops t6020_sleep_ops = {
	.deep_wfi_arm = t6020_deep_wfi_arm,
	.resume = t6020_resume_stub,
	.aic_mask_all = aic_sleep_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
	.map_regs = t6020_sleep_map_regs,
	.begin = t6020_sleep_begin,
	.display_off = t6020_sleep_display_off,
	.final_check = t6020_sleep_final_check,
	.prepare_regs = t6020_sleep_prepare_regs,
	.undo_regs = t6020_sleep_undo_regs,
	.commit_regs = t6020_sleep_commit_regs,
	.pre_commit = t6020_sleep_pre_commit,
	.post_timer = t6020_sleep_post_timer,
	.post_release = t6020_sleep_post_release,
	.wake = t6020_sleep_wake,
	.finish = t6020_sleep_finish,
	.cpu_prepare = t6020_sleep_cpu_prepare,
	.cpu_restore = t6020_sleep_cpu_restore,
	.note = t6020_sleep_note,
};

static const struct apple_sleep_soc t6020_sleep_soc = {
	.ps = {
		.gpio = T6020_PS_GPIO,
	},
	.early_context = true,
	.untested = true,
	.wdt_wd1 = true,
	.smc_gen1_keys = true,
	.commit_stops_cpus = true,
	.boot_wfi_delay_ms = 0,
	.ops = &t6020_sleep_ops,
	/* No machine: J414s/J416s come in 10-core and 12-core M2 Pro bins. */
	.boot_mpidr = 0x0,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 3,
	.cpu_cores_per_cluster = 4,
	.cpu_start_stride = 4,
	.cpu_valid = t6020_sleep_cpu_valid,
	.pmu_usid = T6020_PMU_USID,
	.wake_mask = 0x0c,
	.wake_status = 0x30,
	.wake_words = 9,
	.wake_last_word = T6020_WAKE_LAST_WORD,
	.pwrgate_wake = { T6020_PWRGATE_CPM0, T6020_PWRGATE_CPM1 },
	.pwrgate_cpm = { T6020_PWRGATE_CPM1, T6020_PWRGATE_CPM2 },
	.cluster_cpu = { T6020_CLUSTER_EACC, T6020_CLUSTER_PACC0, T6020_CLUSTER_PACC1 },
	.ncluster_cpu = 3,
};
