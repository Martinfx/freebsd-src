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

/* Clock gate banks: set (gate) at the base, clear at +8, status at +0x10. */
#define	PERI_CG0		0x08
#define	PERI_CG1		0x0c
#define	PERI_GLOBALCON_CKSEL	0x5c

#define	PERI_GATE_F(_id, _name, _parent, _base, _bit, _flags)		\
	{ .type = MTK_CLK_GATE, .gate = {				\
	    .clkdef = { .name = (_name), .id = (_id),			\
		.parent_names = (const char *[]){ _parent },		\
		.parent_cnt = 1, .flags = (_flags) },			\
	    .reg = (_base) + 0x10, .set_reg = (_base),			\
	    .clr_reg = (_base) + 8,					\
	    .bit = (_bit), .flags = MTK_GATE_SETCLR } }
#define	PERI_GATE(_id, _name, _parent, _base, _bit)			\
	PERI_GATE_F(_id, _name, _parent, _base, _bit, 0)

static const char *peribus_ck_parents[] = { "syspll1_d8", "syspll1_d4" };

static struct mtk_clk_def mt7622_pericfg_clks[] = {
	/* Inputs from the crystal and from TOPCKGEN */
	MTK_LINK("clkxtal"),
	MTK_LINK("syspll1_d8"),
	MTK_LINK("syspll1_d4"),
	MTK_LINK("axi_sel"),
	MTK_LINK("msdc30_0_sel"),
	MTK_LINK("msdc30_1_sel"),
	MTK_LINK("spi0_sel"),
	MTK_LINK("spi1_sel"),
	MTK_LINK("nfi_infra_sel"),
	MTK_LINK("flash_sel"),
	MTK_LINK("irtx_sel"),

	/* The bus clock may never stop. */
	{ .type = MTK_CLK_MUX, .mux = {
	    .clkdef = { .name = "peribus_ck_sel", .id = CLK_PERIBUS_SEL,
		.parent_names = peribus_ck_parents,
		.parent_cnt = nitems(peribus_ck_parents),
		.flags = CLK_NODE_CANNOT_STOP },
	    .reg = PERI_GLOBALCON_CKSEL, .shift = 0, .width = 1,
	    .gate_bit = -1, .upd_bit = -1 } },

	/* Bank 0 */
	PERI_GATE(CLK_PERI_THERM_PD, "peri_therm_pd", "axi_sel",
	    PERI_CG0, 1),
	PERI_GATE(CLK_PERI_PWM1_PD, "peri_pwm1_pd", "clkxtal",
	    PERI_CG0, 2),
	PERI_GATE(CLK_PERI_PWM2_PD, "peri_pwm2_pd", "clkxtal",
	    PERI_CG0, 3),
	PERI_GATE(CLK_PERI_PWM3_PD, "peri_pwm3_pd", "clkxtal",
	    PERI_CG0, 4),
	PERI_GATE(CLK_PERI_PWM4_PD, "peri_pwm4_pd", "clkxtal",
	    PERI_CG0, 5),
	PERI_GATE(CLK_PERI_PWM5_PD, "peri_pwm5_pd", "clkxtal",
	    PERI_CG0, 6),
	PERI_GATE(CLK_PERI_PWM6_PD, "peri_pwm6_pd", "clkxtal",
	    PERI_CG0, 7),
	PERI_GATE(CLK_PERI_PWM7_PD, "peri_pwm7_pd", "clkxtal",
	    PERI_CG0, 8),
	PERI_GATE(CLK_PERI_PWM_PD, "peri_pwm_pd", "clkxtal",
	    PERI_CG0, 9),
	PERI_GATE(CLK_PERI_AP_DMA_PD, "peri_ap_dma_pd", "axi_sel",
	    PERI_CG0, 12),
	PERI_GATE(CLK_PERI_MSDC30_0_PD, "peri_msdc30_0", "msdc30_0_sel",
	    PERI_CG0, 13),
	PERI_GATE(CLK_PERI_MSDC30_1_PD, "peri_msdc30_1", "msdc30_1_sel",
	    PERI_CG0, 14),
	/* The console, critical in Linux. */
	PERI_GATE_F(CLK_PERI_UART0_PD, "peri_uart0_pd", "axi_sel",
	    PERI_CG0, 17, CLK_NODE_CANNOT_STOP),
	PERI_GATE(CLK_PERI_UART1_PD, "peri_uart1_pd", "axi_sel",
	    PERI_CG0, 18),
	PERI_GATE(CLK_PERI_UART2_PD, "peri_uart2_pd", "axi_sel",
	    PERI_CG0, 19),
	PERI_GATE(CLK_PERI_UART3_PD, "peri_uart3_pd", "axi_sel",
	    PERI_CG0, 20),
	PERI_GATE(CLK_PERI_UART4_PD, "peri_uart4_pd", "axi_sel",
	    PERI_CG0, 21),
	PERI_GATE(CLK_PERI_BTIF_PD, "peri_btif_pd", "axi_sel",
	    PERI_CG0, 22),
	PERI_GATE(CLK_PERI_I2C0_PD, "peri_i2c0_pd", "axi_sel",
	    PERI_CG0, 23),
	PERI_GATE(CLK_PERI_I2C1_PD, "peri_i2c1_pd", "axi_sel",
	    PERI_CG0, 24),
	PERI_GATE(CLK_PERI_I2C2_PD, "peri_i2c2_pd", "axi_sel",
	    PERI_CG0, 25),
	PERI_GATE(CLK_PERI_SPI1_PD, "peri_spi1_pd", "spi1_sel",
	    PERI_CG0, 26),
	PERI_GATE(CLK_PERI_AUXADC_PD, "peri_auxadc_pd", "clkxtal",
	    PERI_CG0, 27),
	PERI_GATE(CLK_PERI_SPI0_PD, "peri_spi0_pd", "spi0_sel",
	    PERI_CG0, 28),
	PERI_GATE(CLK_PERI_SNFI_PD, "peri_snfi_pd", "nfi_infra_sel",
	    PERI_CG0, 29),
	PERI_GATE(CLK_PERI_NFI_PD, "peri_nfi_pd", "axi_sel",
	    PERI_CG0, 30),
	PERI_GATE(CLK_PERI_NFIECC_PD, "peri_nfiecc_pd", "axi_sel",
	    PERI_CG0, 31),

	/* Bank 1 */
	PERI_GATE(CLK_PERI_FLASH_PD, "peri_flash_pd", "flash_sel",
	    PERI_CG1, 1),
	PERI_GATE(CLK_PERI_IRTX_PD, "peri_irtx_pd", "irtx_sel",
	    PERI_CG1, 2),
};

/*
 * Software reset banks, one read-write register each: a set bit asserts the
 * reset.  The common driver only knows banks with set and clear registers.
 */
static const bus_size_t mt7622_pericfg_reset_banks[] = { 0x00, 0x04 };

static const struct mtk_clk_desc mt7622_pericfg_desc = {
	.clks = mt7622_pericfg_clks,
	.nclks = nitems(mt7622_pericfg_clks),
};

static struct ofw_compat_data compat_data[] = {
	{ "mediatek,mt7622-pericfg",	1 },
	{ NULL,				0 }
};

static int
mt7622_pericfg_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);
	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data == 0)
		return (ENXIO);
	device_set_desc(dev, "MediaTek MT7622 peripheral clock controller");
	return (BUS_PROBE_DEFAULT);
}

static int
mt7622_pericfg_reset_assert(device_t dev, intptr_t id, bool reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	bus_size_t reg;
	uint32_t mask, val;

	if (id < 0 ||
	    (size_t)(id / 32) >= nitems(mt7622_pericfg_reset_banks))
		return (EINVAL);
	reg = mt7622_pericfg_reset_banks[id / 32];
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
mt7622_pericfg_reset_is_asserted(device_t dev, intptr_t id, bool *reset)
{
	struct mtk_clk_softc *sc = device_get_softc(dev);
	bus_size_t reg;

	if (id < 0 ||
	    (size_t)(id / 32) >= nitems(mt7622_pericfg_reset_banks))
		return (EINVAL);
	reg = mt7622_pericfg_reset_banks[id / 32];

	mtx_lock(&sc->mtx);
	*reset = (bus_read_4(sc->res, reg) & (1u << (id % 32))) != 0;
	mtx_unlock(&sc->mtx);
	return (0);
}

static int
mt7622_pericfg_attach(device_t dev)
{
	int rv;

	rv = mtk_clk_attach(dev, &mt7622_pericfg_desc);
	if (rv != 0)
		return (rv);
	hwreset_register_ofw_provider(dev);
	return (0);
}

static device_method_t mt7622_pericfg_methods[] = {
	DEVMETHOD(device_probe,		mt7622_pericfg_probe),
	DEVMETHOD(device_attach,	mt7622_pericfg_attach),

	DEVMETHOD(hwreset_assert,	mt7622_pericfg_reset_assert),
	DEVMETHOD(hwreset_is_asserted,	mt7622_pericfg_reset_is_asserted),

	DEVMETHOD_END
};

DEFINE_CLASS_1(mt7622_pericfg, mt7622_pericfg_driver,
    mt7622_pericfg_methods, sizeof(struct mtk_clk_softc), mtk_clk_driver);

/* After TOPCKGEN, which provides the parents of these clocks. */
EARLY_DRIVER_MODULE(mt7622_pericfg, simplebus, mt7622_pericfg_driver,
    NULL, NULL, BUS_PASS_BUS + BUS_PASS_ORDER_MIDDLE + 3);
