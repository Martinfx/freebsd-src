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

#define	PCIE_CG			0x30	/* read-write, set means enabled */
#define	PCIE_RST		0x34	/* read-write, set means in reset */
#define	PCIE_NRESETS		32

#define	PCIE_GATE(_id, _name, _parent, _bit)				\
	{ .type = MTK_CLK_GATE, .gate = {				\
	    .clkdef = { .name = (_name), .id = (_id),			\
		.parent_names = (const char *[]){ _parent },		\
		.parent_cnt = 1 },					\
	    .reg = PCIE_CG, .bit = (_bit), .flags = MTK_GATE_INVERTED } }

static struct mtk_clk_def mt7622_pciesys_clks[] = {
	/* Inputs from TOPCKGEN */
	MTK_LINK("p1_1mhz"),
	MTK_LINK("free_run_4mhz"),
	MTK_LINK("axi_sel"),
	MTK_LINK("hif_sel"),
	MTK_LINK("pcie1_mac_en"),
	MTK_LINK("pcie1_pipe_en"),
	MTK_LINK("p0_1mhz"),
	MTK_LINK("pcie0_mac_en"),
	MTK_LINK("pcie0_pipe_en"),
	MTK_LINK("sata_asic"),
	MTK_LINK("sata_rbc"),
	MTK_LINK("univpll2_d4"),

	PCIE_GATE(CLK_PCIE_P1_AUX_EN, "pcie_p1_aux_en", "p1_1mhz", 12),
	PCIE_GATE(CLK_PCIE_P1_OBFF_EN, "pcie_p1_obff_en", "free_run_4mhz", 13),
	PCIE_GATE(CLK_PCIE_P1_AHB_EN, "pcie_p1_ahb_en", "axi_sel", 14),
	PCIE_GATE(CLK_PCIE_P1_AXI_EN, "pcie_p1_axi_en", "hif_sel", 15),
	PCIE_GATE(CLK_PCIE_P1_MAC_EN, "pcie_p1_mac_en", "pcie1_mac_en", 16),
	PCIE_GATE(CLK_PCIE_P1_PIPE_EN, "pcie_p1_pipe_en", "pcie1_pipe_en", 17),
	PCIE_GATE(CLK_PCIE_P0_AUX_EN, "pcie_p0_aux_en", "p0_1mhz", 18),
	PCIE_GATE(CLK_PCIE_P0_OBFF_EN, "pcie_p0_obff_en", "free_run_4mhz", 19),
	PCIE_GATE(CLK_PCIE_P0_AHB_EN, "pcie_p0_ahb_en", "axi_sel", 20),
	PCIE_GATE(CLK_PCIE_P0_AXI_EN, "pcie_p0_axi_en", "hif_sel", 21),
	PCIE_GATE(CLK_PCIE_P0_MAC_EN, "pcie_p0_mac_en", "pcie0_mac_en", 22),
	PCIE_GATE(CLK_PCIE_P0_PIPE_EN, "pcie_p0_pipe_en", "pcie0_pipe_en", 23),
	PCIE_GATE(CLK_SATA_AHB_EN, "sata_ahb_en", "axi_sel", 26),
	PCIE_GATE(CLK_SATA_AXI_EN, "sata_axi_en", "hif_sel", 27),
	PCIE_GATE(CLK_SATA_ASIC_EN, "sata_asic_en", "sata_asic", 28),
	PCIE_GATE(CLK_SATA_RBC_EN, "sata_rbc_en", "sata_rbc", 29),
	PCIE_GATE(CLK_SATA_PM_EN, "sata_pm_en", "univpll2_d4", 30),
};

static const struct mtk_clk_desc mt7622_pciesys_desc = {
	.clks = mt7622_pciesys_clks,
	.nclks = nitems(mt7622_pciesys_clks),
};

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7622-pciesys",	1 },
	{ NULL,				0 }
};

static int
mt7622_pciesys_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek MT7622 PCIe and SATA clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
mt7622_pciesys_reset_assert(device_t dev, intptr_t id, bool reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	uint32_t mask, val;

	if (id < 0 || id >= PCIE_NRESETS)
		return (EINVAL);
	mask = 1u << id;

	mtx_lock(&sc->mtx);
	val = bus_read_4(sc->res, PCIE_RST);
	if (reset)
		val |= mask;
	else
		val &= ~mask;
	bus_write_4(sc->res, PCIE_RST, val);
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_pciesys_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);

	if (id < 0 || id >= PCIE_NRESETS)
		return (EINVAL);

	mtx_lock(&sc->mtx);
	*reset = (bus_read_4(sc->res, PCIE_RST) & (1u << id)) != 0;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_pciesys_attach(device_t dev)
{
	int rv;

	rv = mtk_clk_attach(dev, &mt7622_pciesys_desc);
	if (rv != 0)
		return (rv);
	hwreset_register_ofw_provider(dev);
	return (0);
}

static device_method_t mt7622_pciesys_methods[] = {
	DEVMETHOD(device_probe,		mt7622_pciesys_probe),
	DEVMETHOD(device_attach,	mt7622_pciesys_attach),

	DEVMETHOD(hwreset_assert,	mt7622_pciesys_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	mt7622_pciesys_reset_is_asserted),

	DEVMETHOD_END
};

DEFINE_CLASS_1(mt7622_pciesys, mt7622_pciesys_driver,
    mt7622_pciesys_methods, sizeof(struct mtk_clk_softc), mtk_clk_driver);

/* After TOPCKGEN, which provides the parents of these clocks. */
EARLY_DRIVER_MODULE(mt7622_pciesys, simplebus, mt7622_pciesys_driver,
    NULL, NULL, BUS_PASS_BUS + BUS_PASS_ORDER_MIDDLE + 3);
