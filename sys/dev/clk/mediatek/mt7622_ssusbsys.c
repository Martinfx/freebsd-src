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

#define	SSUSB_CG		0x30	/* read-write, set means enabled */
#define	SSUSB_RST		0x34	/* read-write, set means in reset */
#define	SSUSB_NRESETS		32

#define	SSUSB_GATE(_id, _name, _parent, _bit)				\
	{ .type = MTK_CLK_GATE, .gate = {				\
	    .clkdef = { .name = (_name), .id = (_id),			\
		.parent_names = (const char *[]){ _parent },		\
		.parent_cnt = 1 },					\
	    .reg = SSUSB_CG, .bit = (_bit), .flags = MTK_GATE_INVERTED } }

static struct mtk_clk_def mt7622_ssusbsys_clks[] = {
	/* Inputs from TOPCKGEN */
	MTK_LINK("to_u2_phy_1p"),
	MTK_LINK("to_u2_phy"),
	MTK_LINK("to_usb3_ref"),
	MTK_LINK("to_usb3_sys"),
	MTK_LINK("axi_sel"),
	MTK_LINK("hif_sel"),

	SSUSB_GATE(CLK_SSUSB_U2_PHY_1P_EN, "ssusb_u2_phy_1p", "to_u2_phy_1p",
	    0),
	SSUSB_GATE(CLK_SSUSB_U2_PHY_EN, "ssusb_u2_phy_en", "to_u2_phy", 1),
	SSUSB_GATE(CLK_SSUSB_REF_EN, "ssusb_ref_en", "to_usb3_ref", 5),
	SSUSB_GATE(CLK_SSUSB_SYS_EN, "ssusb_sys_en", "to_usb3_sys", 6),
	SSUSB_GATE(CLK_SSUSB_MCU_EN, "ssusb_mcu_en", "axi_sel", 7),
	SSUSB_GATE(CLK_SSUSB_DMA_EN, "ssusb_dma_en", "hif_sel", 8),
};

static const struct mtk_clk_desc mt7622_ssusbsys_desc = {
	.clks = mt7622_ssusbsys_clks,
	.nclks = nitems(mt7622_ssusbsys_clks),
};

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7622-ssusbsys",	1 },
	{ NULL,				0 }
};

static int
mt7622_ssusbsys_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek MT7622 USB clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
mt7622_ssusbsys_reset_assert(device_t dev, intptr_t id, bool reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	uint32_t mask, val;

	if (id < 0 || id >= SSUSB_NRESETS)
		return (EINVAL);
	mask = 1u << id;

	mtx_lock(&sc->mtx);
	val = bus_read_4(sc->res, SSUSB_RST);
	if (reset)
		val |= mask;
	else
		val &= ~mask;
	bus_write_4(sc->res, SSUSB_RST, val);
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_ssusbsys_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);

	if (id < 0 || id >= SSUSB_NRESETS)
		return (EINVAL);

	mtx_lock(&sc->mtx);
	*reset = (bus_read_4(sc->res, SSUSB_RST) & (1u << id)) != 0;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_ssusbsys_attach(device_t dev)
{
	int rv;

	rv = mtk_clk_attach(dev, &mt7622_ssusbsys_desc);
	if (rv != 0)
		return (rv);
	hwreset_register_ofw_provider(dev);
	return (0);
}

static device_method_t mt7622_ssusbsys_methods[] = {
	DEVMETHOD(device_probe,		mt7622_ssusbsys_probe),
	DEVMETHOD(device_attach,	mt7622_ssusbsys_attach),

	DEVMETHOD(hwreset_assert,	mt7622_ssusbsys_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	mt7622_ssusbsys_reset_is_asserted),

	DEVMETHOD_END
};

DEFINE_CLASS_1(mt7622_ssusbsys, mt7622_ssusbsys_driver,
    mt7622_ssusbsys_methods, sizeof(struct mtk_clk_softc), mtk_clk_driver);

/* After TOPCKGEN, which provides the parents of these clocks. */
EARLY_DRIVER_MODULE(mt7622_ssusbsys, simplebus, mt7622_ssusbsys_driver,
    NULL, NULL, BUS_PASS_BUS + BUS_PASS_ORDER_MIDDLE + 3);
