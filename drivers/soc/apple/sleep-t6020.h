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
 * Hardware addresses and verified quiesce order come from JJRPF/Aurora-DeepIdle
 * (J414s runs R57AL..R61R, macOS 13.5 / 14.8.9 traces) and Ante042/linux
 * (t600x-s2r-reference):
 *  - CPU topology: E cluster (aff1=0, cores 0..3), P0 (aff1=1, cores 0..3),
 *    P1 (aff1=2, cores 0..3); cpu-start stride is 4 at 0x28e0a8000.
 *  - Leaving apcie_gp_sys / apcie_gpshr_sys / apcie_gp powered through the
 *    commit (R61P..R61R) allows Wi-Fi/BT and the SD reader to relink after wake.
 *  - Double commit write to MPMGR_AON_S2R_TIMER (0x29e5c4000): first write in
 *    apple_sleep_commit(), AIC mask-all, 520 us delay, second write in
 *    post_timer (R61R / nekolyanich order).
 *  - AP wake block is at 0x29e004000 (mask +0x0c, status +0x30, 9 words,
 *    word 8 valid mask 0x7f).
 *  - Watchdog block is at 0x29e2c4000 (WD0 +0x00, WD1 +0x10, WD2 +0x20).
 */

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

/* Maverick PMU on nub-spmi0 */
#define T6020_PMU_USID			0xb
#define T6020_SPMI_NOTIFY_SLEEP		0x2000001U

/* AP wake block valid mask on word 8 (sources 256..262) */
#define T6020_WAKE_LAST_WORD		0x0000007fU

/* Power-word clear mask used when forcing domains down */
#define T6020_PS_CLEAR			(BIT(31) | PS_AUTO_ENABLE | PS_UNLATCH | \
					 BIT(11) | PS_DEV_DISABLE | PS_FLAGS | PS_TARGET)
#define T6020_PS_RESTORE_CLEAR		(BIT(11) | PS_FLAGS)
#define T6020_FABRIC_SLEEP_VAL		0x1000030fU
#define T6020_SEP_WAIT_US		500000
#define T6020_POST_TIMER_US		520

/* M2 Avalanche/Blizzard CPU deep sleep controls */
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

/* WD1 offsets in "wdt" (0x29e2c4000), dead-man watchdog across sleep */
#define T6020_WDT_WD1_CUR		0x10
#define T6020_WDT_WD1_BITE		0x14
#define T6020_WDT_WD1_CTL		0x1c
#define T6020_WDT_WD1_RESET_EN		BIT(2)

static const u32 t6020_clkgen_offs[] = { 0x160, 0x168, 0x164, 0x158, 0x16c };
static const u32 t6020_cluster_offs[] = {
	T6020_CLUSTER_PACC0,
	T6020_CLUSTER_PACC1,
	T6020_CLUSTER_ANE0,
	T6020_CLUSTER_AVEMSR,
	T6020_CLUSTER_DISPLAY,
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

struct t6020_sleep {
	struct device *dev;
	void __iomem *ps_east;
	void __iomem *ps_mini;
	void __iomem *ps_gfx;
	void __iomem *spmi;
	void __iomem *spmi1;
	void __iomem *clkgen;
	void __iomem *plloff;
	void __iomem *mini_cfg;

	/* Saved pre-commit state for wake restoration */
	u32 eacc_saved;
	u32 cluster_saved[ARRAY_SIZE(t6020_cluster_offs)];
	u32 cluster_woke[3];
	u32 clk_saved[ARRAY_SIZE(t6020_clkgen_offs)];
	u32 pll_saved;
	u32 afr_saved, sio_saved, sio_cpu_saved;
	u32 fabric_saved[2]; /* AFNC1_LW2 (ps), AFNC2_LW1 (ps_east) */
	u32 atc_saved[ARRAY_SIZE(t6020_atc_ps_offs)];
	u32 aon_saved[ARRAY_SIZE(t6020_aon_mini_offs)];
	u32 pmp_saved[ARRAY_SIZE(t6020_pmp_ps_offs)];
	u32 sep_saved, sep_found, sep_after;
	int sep_ret;
	u32 sec_left;
	u32 wd2_found[3];

	bool returned;
	bool dry_ran;
	u32 dry_words[12];
};

static struct t6020_sleep *t6020_sleep;

static DEFINE_PER_CPU(u64, t6020_cyc_saved);
static DEFINE_PER_CPU(u64, t6020_acc_saved);
static DEFINE_PER_CPU(bool, t6020_cpu_saved);

static bool t6020_sleep_dry(const struct apple_sleep *c)
{
	return c->soc->untested && !READ_ONCE(sleep_untested_commit);
}

static void t6020_iounmap(void *p)
{
	iounmap((void __iomem *)p);
}

static void __iomem *t6020_sleep_map(struct device *dev, const char *name, size_t min)
{
	struct device_node *np = dev->of_node;
	struct resource res;
	void __iomem *p;
	int index;

	index = of_property_match_string(np, "reg-names", name);
	if (index < 0 || of_address_to_resource(np, index, &res) || resource_size(&res) < min)
		return NULL;
	p = ioremap_np(res.start, resource_size(&res));
	if (!p || devm_add_action_or_reset(dev, t6020_iounmap, (void __force *)p))
		return NULL;
	return p;
}

static int t6020_sleep_map_regs(struct apple_sleep *c)
{
	struct device *dev = c->dev;
	struct t6020_sleep *t;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;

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
	/* Kept private so untested PMU notes (0x8308) are not written to Maverick PMU. */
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
	t6020_sleep = t;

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
	t->sec_left = 0;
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
	return 0;
}

static int t6020_sleep_display_off(struct apple_sleep *c)
{
	/* TODO(t6020): wire DCP cold-stop / iBoot disp0 restart (R61M6). */
	return 0;
}

static int t6020_sleep_final_check(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;

	if (!t6020_sleep_dry(c))
		return 0;
	t6020_capture_dry(c, t);
	return -EAGAIN;
}

static void t6020_sleep_prepare_regs(struct apple_sleep *c)
{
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
 * M2 Avalanche/Blizzard deep WFI: ACC_OVRD global deep sleep + CYC_OVRD
 * WFI_MODE=3 with WFI retention disabled (as in aura cpu_sleep(true) and
 * Ante042's t600x s2r).
 */
static void t6020_deep_wfi_arm(void)
{
	u64 acc = read_sysreg_s(SYS_APL_ACC_OVRD_T6020);
	u64 cyc = read_sysreg_s(SYS_APL_CYC_OVRD_T6020);

	this_cpu_write(t6020_acc_saved, acc);
	this_cpu_write(t6020_cyc_saved, cyc);
	this_cpu_write(t6020_cpu_saved, true);

	acc &= ~T6020_ACC_OVRD_DIS_L2_FLUSH;
	acc |= FIELD_PREP(T6020_ACC_OVRD_PWR_DN_SRM, 3) |
	       FIELD_PREP(T6020_ACC_OVRD_DIS_L2_FLUSH, 2) |
	       FIELD_PREP(T6020_ACC_OVRD_TRAIN_DOWN_LINK, 3) |
	       FIELD_PREP(T6020_ACC_OVRD_POWER_DOWN_CPM, 3) |
	       T6020_ACC_OVRD_DIS_PIO_ON_WFI |
	       T6020_ACC_OVRD_DEEP_SLEEP;
	write_sysreg_s(acc, SYS_APL_ACC_OVRD_T6020);

	cyc &= ~(T6020_CYC_OVRD_WFI_MODE | T6020_CYC_OVRD_DISABLE_WFI_RET);
	cyc |= FIELD_PREP(T6020_CYC_OVRD_WFI_MODE, 3) | T6020_CYC_OVRD_DISABLE_WFI_RET;
	write_sysreg_s(cyc, SYS_APL_CYC_OVRD_T6020);
	isb();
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

static void t6020_ps_restore_list_rev(void __iomem *base, const u32 *offs,
				      const u32 *saved, unsigned int n)
{
	int i;
	u32 v, want;

	for (i = (int)n - 1; i >= 0; i--) {
		want = saved[i] & ~T6020_PS_RESTORE_CLEAR;
		writel(want, base + offs[i]);
		if (FIELD_GET(PS_TARGET, want))
			readl_poll_timeout_atomic(base + offs[i], v,
						  FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, want),
						  1, 5000);
	}
}

static void t6020_secondaries_off(struct apple_sleep *c, struct t6020_sleep *t)
{
	u64 self = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;
	unsigned int cpu;
	u32 v;

	for_each_present_cpu(cpu) {
		u64 mpidr = cpu_logical_map(cpu);
		unsigned int cl = MPIDR_AFFINITY_LEVEL(mpidr, 1);
		unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);

		if (mpidr == self || cl >= 3 || core >= 4)
			continue;
		if (readl_poll_timeout_atomic(c->ps + T6020_PS_CPU(cl, core), v,
					      !FIELD_GET(PS_ACTUAL, v), 1, 10000))
			t->sec_left |= BIT(4 * cl + core);
	}
}

static void t6020_arm_wd1(struct apple_sleep *c, unsigned int secs)
{
	writel(0, c->wdt + T6020_WDT_WD1_CTL);
	writel(0, c->wdt + T6020_WDT_WD1_CUR);
	writel(secs * WDT_TICKS_PER_S, c->wdt + T6020_WDT_WD1_BITE);
	writel(T6020_WDT_WD1_RESET_EN, c->wdt + T6020_WDT_WD1_CTL);
}

/*
 * Irreversible T6020 commit steps, following AppleT6020PMGR::quiesceHW and
 * JJRPF/Aurora-DeepIdle R61R. Importantly, apcie_gp* domains are left powered
 * through the commit so Wi-Fi/BT and the SD reader come back after wake.
 */
static void t6020_sleep_commit_regs(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;
	unsigned int i;
	u32 v;

	t->sep_saved = readl(t->ps_east + T6020_PSE_SEP);

	/* 1. AFR & SIO domains (AppleT6020PMGR::quiesceHW) */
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

	/* 2. ATC complexes (children first), AON USB/MSG, and PMP/PMS_SRAM */
	t6020_ps_lower_list(c->ps, t6020_atc_ps_offs, t->atc_saved,
			    ARRAY_SIZE(t6020_atc_ps_offs));
	t6020_ps_lower_list(t->ps_mini, t6020_aon_mini_offs, t->aon_saved,
			    ARRAY_SIZE(t6020_aon_mini_offs));
	t6020_ps_lower_list(c->ps, t6020_pmp_ps_offs, t->pmp_saved,
			    ARRAY_SIZE(t6020_pmp_ps_offs));

	/* 3. Fabric domains (leave apcie_gp_sys untouched per R61P..R61R) */
	t->fabric_saved[0] = readl(c->ps + T6020_PS_AFNC1_LW2);
	t->fabric_saved[1] = readl(t->ps_east + T6020_PSE_AFNC2_LW1);
	writel(T6020_FABRIC_SLEEP_VAL, c->ps + T6020_PS_AFNC1_LW2);
	writel(T6020_FABRIC_SLEEP_VAL, t->ps_east + T6020_PSE_AFNC2_LW1);

	/* 4. Release secondaries into deep WFI and poll their power words off */
	spin_table_release_stopped();
	t6020_secondaries_off(c, t);

	/* 5. SoC clusters off: PACC0, PACC1, ANE0, AVEMSR, DISPLAY, then EACC */
	for (i = 0; i < ARRAY_SIZE(t6020_cluster_offs); i++) {
		u32 off = t6020_cluster_offs[i];

		t->cluster_saved[i] = readl(c->cluster + off);
		writel(t->cluster_saved[i] & ~T6020_CLUSTER_NIBBLE, c->cluster + off);
		if (i >= 3)
			readl_poll_timeout_atomic(c->cluster + off, v, !(v & CLUSTER_PENDING),
						  1, 10000);
	}
	t->eacc_saved = readl(c->cluster + T6020_CLUSTER_EACC);
	writel(t->eacc_saved & ~T6020_CLUSTER_NIBBLE, c->cluster + T6020_CLUSTER_EACC);

	/* 6. ClkGen-SOC park and PLL off mode */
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

	/* 7. Watchdogs: WD0 off, WD1 armed as dead-man across commit */
	writel(0, c->wdt + WDT_WD0_CTL);
	writel(0, c->wdt + WDT_WD0_COUNT);
	t6020_arm_wd1(c, WDT_SUSPEND_SECS);

	/* 8. Quiet nub-spmi0 (and optional nub-spmi1) before the commit write */
	writel(U32_MAX, t->spmi + SPMI_NOTIFY_ACK);
	(void)readl(t->spmi + SPMI_NOTIFY_ACK);
	writel(T6020_SPMI_NOTIFY_SLEEP, t->spmi + SPMI_NOTIFY_ENABLE);
	writel(U32_MAX, t->spmi + SPMI_NOTIFY_ACK);
	(void)readl(t->spmi + SPMI_NOTIFY_ACK);
	if (t->spmi1) {
		writel(U32_MAX, t->spmi1 + SPMI_NOTIFY_ACK);
		(void)readl(t->spmi1 + SPMI_NOTIFY_ACK);
		writel(T6020_SPMI_NOTIFY_SLEEP, t->spmi1 + SPMI_NOTIFY_ENABLE);
		writel(U32_MAX, t->spmi1 + SPMI_NOTIFY_ACK);
		(void)readl(t->spmi1 + SPMI_NOTIFY_ACK);
	}

	/* 9. Clean kernel RAM so warm resume sees up-to-date data with MMU off */
	t8132_clean_ram();
}

static void t6020_sleep_pre_commit(struct apple_sleep *c)
{
	dcache_clean_poc((unsigned long)task_stack_page(current),
			 (unsigned long)task_stack_page(current) + THREAD_SIZE);
	dcache_clean_poc((unsigned long)c, (unsigned long)(c + 1));
	dcache_clean_poc((unsigned long)t6020_sleep, (unsigned long)(t6020_sleep + 1));
}

/* Second commit write 520 us after AIC mask-all (verified T6020 order, R61R). */
static void t6020_sleep_post_timer(struct apple_sleep *c)
{
	udelay(T6020_POST_TIMER_US);
	writel(1, c->commit);
	dsb(sy);
}

static void t6020_sleep_wake(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;
	int i;
	u32 v, w;

	t6020_sleep_cpu_restore(0);

	t->wd2_found[0] = readl(c->wdt + WDT_WD2_CTL);
	t->wd2_found[1] = readl(c->wdt + WDT_WD2_COUNT);
	t->wd2_found[2] = readl(c->wdt + WDT_WD2_ALARM);

	/* Re-arm WD1 over device resume until .end */
	t6020_arm_wd1(c, WDT_SUSPEND_SECS);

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

	/* 3. CPM power gates */
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM0);
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM1);
	writel(PWRGATE_ON, c->pwrgate + T6020_PWRGATE_CPM2);
	dsb(sy);

	/* 4. Restore PMGR domains (parents before children) */
	writel(t->fabric_saved[0] & ~PS_FLAGS, c->ps + T6020_PS_AFNC1_LW2);
	writel(t->fabric_saved[1] & ~PS_FLAGS, t->ps_east + T6020_PSE_AFNC2_LW1);
	t6020_ps_restore_list_rev(c->ps, t6020_pmp_ps_offs, t->pmp_saved,
				  ARRAY_SIZE(t6020_pmp_ps_offs));
	t6020_ps_restore_list_rev(t->ps_mini, t6020_aon_mini_offs, t->aon_saved,
				  ARRAY_SIZE(t6020_aon_mini_offs));
	t6020_ps_restore_list_rev(c->ps, t6020_atc_ps_offs, t->atc_saved,
				  ARRAY_SIZE(t6020_atc_ps_offs));
	writel(t->afr_saved, t->ps_gfx + T6020_PSG_AFR);
	writel(t->sio_saved, t->ps_east + T6020_PSE_SIO);
	writel(t->sio_cpu_saved, t->ps_east + T6020_PSE_SIO_CPU);

	/* 5. Restore SEP power word (clears DEV_DISABLE left by real power cut) */
	t->sep_found = readl(t->ps_east + T6020_PSE_SEP);
	w = ((t->sep_saved ?: t->sep_found) & ~(BIT(31) | PS_DEV_DISABLE | PS_TARGET)) |
	    PS_TARGET;
	writel(w, t->ps_east + T6020_PSE_SEP);
	t->sep_ret = readl_poll_timeout_atomic(t->ps_east + T6020_PSE_SEP, v,
					       FIELD_GET(PS_ACTUAL, v) == 0xf,
					       10, T6020_SEP_WAIT_US);
	t->sep_after = v;

	c->pins_lost = c->pins_saved_valid;
	apple_sleep_restore_pins();
	apple_sleep_set_wd2(c, WDT_SUSPEND_SECS);
	t->returned = true;
}

static void t6020_sleep_finish(struct apple_sleep *c)
{
	struct t6020_sleep *t = t6020_sleep;

	/* Disarm WD1 once resume finishes */
	writel(0, c->wdt + T6020_WDT_WD1_CTL);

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
	dev_info(c->dev,
		 "wake: clusters E %#x P0 %#x P1 %#x (saved %#x %#x %#x); secondaries not off %#x; WD2 %#x/%#x/%#x; SEP %#x -> %#x (%d)\n",
		 t->cluster_woke[0], t->cluster_woke[1], t->cluster_woke[2],
		 t->eacc_saved, t->cluster_saved[0], t->cluster_saved[1],
		 t->sec_left, t->wd2_found[0], t->wd2_found[1], t->wd2_found[2],
		 t->sep_found, t->sep_after, t->sep_ret);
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

/*
 * TODO(t6020), before full desktop suspend can be qualified:
 *  - ANS2 (nvme-apple): cold-start & SART replay after S2R (Aurora-DeepIdle 0002).
 *  - PCIe (pcie-apple): redo conventional per-port setup / relink after S2R (0001).
 *  - GPU (G14X): firmware park & restart in drivers/gpu/drm/asahi/driver.rs.
 *  - DCP (appledrm): internal display cold restart on macOS 13.5 firmware (R61M6).
 *  - Memory controller (AMCC/MCC): macOS sleep drain replay if needed on commit.
 */
static const struct apple_sleep_ops t6020_sleep_ops = {
	.deep_wfi_arm = t6020_deep_wfi_arm,
	.resume = cpu_resume,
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
	.wake = t6020_sleep_wake,
	.finish = t6020_sleep_finish,
	.cpu_prepare = t6020_sleep_cpu_prepare,
	.cpu_restore = t6020_sleep_cpu_restore,
};

static const struct apple_sleep_soc t6020_sleep_soc = {
	.ps = {
		.gpio = T6020_PS_GPIO,
	},
	.early_context = true,
	.untested = true,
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
