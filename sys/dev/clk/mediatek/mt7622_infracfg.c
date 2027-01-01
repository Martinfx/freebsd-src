/*
 * Copyright (c) 2027 Martin Filla <freebsd@sysctl.cz>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/rman.h>

#include <machine/bus.h>

#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/clk/mediatek/mtk_clk.h>
#include <dev/hwreset/hwreset.h>

#include <dt-bindings/clock/mt7622-clk.h>

#include "hwreset_if.h"

#define	INFRA_CPU_CKMUX		0x00

/* Clock gates: set (gate) at the base, clear at +4, status at +8. */
#define	INFRA_CG		0x40

#define	INFRA_GATE(_id, _name, _parent, _bit)				\
	{ .type = MTK_CLK_GATE, .gate = {				\
	    .clkdef = { .name = (_name), .id = (_id),			\
		.parent_names = (const char *[]){ _parent },		\
		.parent_cnt = 1 },					\
	    .reg = INFRA_CG + 8, .set_reg = INFRA_CG,			\
	    .clr_reg = INFRA_CG + 4,					\
	    .bit = (_bit), .flags = MTK_GATE_SETCLR } }

static const char *infra_mux1_parents[] = {
	"clkxtal", "armpll", "main_core_en", "armpll"
};

static struct mtk_clk_def mt7622_infracfg_clks[] = {
	/* Inputs from the crystal, APMIXEDSYS and TOPCKGEN */
	MTK_LINK("clkxtal"),
	MTK_LINK("armpll"),
	MTK_LINK("main_core_en"),
	MTK_LINK("axi_sel"),
	MTK_LINK("aud_intbus_sel"),
	MTK_LINK("irrx_sel"),
	MTK_LINK("f10m_ref_sel"),
	MTK_LINK("pmicspi_sel"),

	/* The CPUs run from this clock: it may never stop. */
	{ .type = MTK_CLK_MUX, .mux = {
	    .clkdef = { .name = "infra_mux1_sel", .id = CLK_INFRA_MUX1_SEL,
		.parent_names = infra_mux1_parents,
		.parent_cnt = nitems(infra_mux1_parents),
		.flags = CLK_NODE_CANNOT_STOP },
	    .reg = INFRA_CPU_CKMUX, .shift = 2, .width = 2,
	    .gate_bit = -1, .upd_bit = -1 } },

	INFRA_GATE(CLK_INFRA_DBGCLK_PD, "infra_dbgclk_pd", "axi_sel", 0),
	INFRA_GATE(CLK_INFRA_TRNG, "trng_ck", "axi_sel", 2),
	INFRA_GATE(CLK_INFRA_AUDIO_PD, "infra_audio_pd", "aud_intbus_sel", 5),
	INFRA_GATE(CLK_INFRA_IRRX_PD, "infra_irrx_pd", "irrx_sel", 16),
	INFRA_GATE(CLK_INFRA_APXGPT_PD, "infra_apxgpt_pd", "f10m_ref_sel", 18),
	INFRA_GATE(CLK_INFRA_PMIC_PD, "infra_pmic_pd", "pmicspi_sel", 22),
};

/*
 * Software reset banks, one read-write register each: a set bit asserts the
 * reset.  The common driver only knows banks with set and clear registers.
 */
static const bus_size_t mt7622_infracfg_reset_banks[] = { 0x30 };

static const struct mtk_clk_desc mt7622_infracfg_desc = {
	.clks = mt7622_infracfg_clks,
	.nclks = nitems(mt7622_infracfg_clks),
};

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7622-infracfg",	1 },
	{ NULL,				0 }
};

static int
mt7622_infracfg_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek MT7622 infrastructure clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
mt7622_infracfg_reset_assert(device_t dev, intptr_t id, bool reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	bus_size_t reg;
	uint32_t mask, val;

	if (id < 0 ||
	    (size_t)(id / 32) >= nitems(mt7622_infracfg_reset_banks))
		return (EINVAL);
	reg = mt7622_infracfg_reset_banks[id / 32];
	mask = 1u << (id % 32);

	mtx_lock(&sc->mtx);
	val = bus_read_4(sc->res, reg);
	if (reset)
		val |= mask;
	else
		val &= ~mask;
	bus_write_4(sc->res, reg, val);
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_infracfg_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	bus_size_t reg;

	if (id < 0 ||
	    (size_t)(id / 32) >= nitems(mt7622_infracfg_reset_banks))
		return (EINVAL);
	reg = mt7622_infracfg_reset_banks[id / 32];

	mtx_lock(&sc->mtx);
	*reset = (bus_read_4(sc->res, reg) & (1u << (id % 32))) != 0;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_infracfg_attach(device_t dev)
{
	int rv;

	rv = mtk_clk_attach(dev, &mt7622_infracfg_desc);
	if (rv != 0)
		return (rv);
	hwreset_register_ofw_provider(dev);
	return (0);
}

static device_method_t mt7622_infracfg_methods[] = {
	DEVMETHOD(device_probe,		mt7622_infracfg_probe),
	DEVMETHOD(device_attach,	mt7622_infracfg_attach),

	DEVMETHOD(hwreset_assert,	mt7622_infracfg_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	mt7622_infracfg_reset_is_asserted),

	DEVMETHOD_END
};

DEFINE_CLASS_1(mt7622_infracfg, mt7622_infracfg_driver,
    mt7622_infracfg_methods, sizeof(struct mtk_clk_softc), mtk_clk_driver);

/* After TOPCKGEN, which provides the parents of these clocks. */
EARLY_DRIVER_MODULE(mt7622_infracfg, simplebus, mt7622_infracfg_driver,
    NULL, NULL, BUS_PASS_BUS + BUS_PASS_ORDER_MIDDLE + 3);
