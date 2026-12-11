// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2016-2026 Technologic Systems, Inc. dba embeddedTS
 */
#include <image.h>
#include <init.h>
#include <asm/arch/clock.h>
#include <asm/arch/imx-regs.h>
#include <asm/arch/iomux.h>
#include <asm/arch/mx6-pins.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/mach-imx/spi.h>
#include <asm/sections.h>
#include <env.h>
#include <extension_board.h>
#include <i2c.h>
#include <led.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/delay.h>
#include <asm/gpio.h>
#include <asm/mach-imx/mxc_i2c.h>
#include <asm/mach-imx/boot_mode.h>
#include <asm/mach-imx/iomux-v3.h>
#include <asm/mach-imx/spi.h>
#include <asm/mach-imx/video.h>
#include <mmc.h>
#include <fsl_esdhc_imx.h>
#include <miiphy.h>
#include <micrel.h>
#include <asm/arch/mxc_hdmi.h>
#include <asm/arch/crm_regs.h>
#include <asm/io.h>
#include <asm/arch/sys_proto.h>
#include <input.h>
#include <usb.h>
#include <usb/ehci-ci.h>

#include "strap_decode.h"
#include "../common/fdt_board_info.h"
#include "../common/parse_gpio_straps.h"

DECLARE_GLOBAL_DATA_PTR;

int dram_init(void)
{
	gd->ram_size = imx_ddr_size();
	return 0;
}

/* We need to control some of the MII pins as GPIO prior to PHY unreset in
 * order to configure copper straps.
 */
/* XXX: May still be needed for A B rev */
#if 0
static const iomux_v3_cfg_t enet_pads[] = {
	/* pin 35 - 1 (PHY_AD2) on reset */
	IOMUX_PADS(PAD_RGMII_RXC__GPIO6_IO30            | MUX_PAD_CTRL(NO_PAD_CTRL)),
	/* pin 32 - 1 - (MODE0) all */
	IOMUX_PADS(PAD_RGMII_RD0__GPIO6_IO25            | MUX_PAD_CTRL(NO_PAD_CTRL)),
	/* pin 31 - 1 - (MODE1) all */
	IOMUX_PADS(PAD_RGMII_RD1__GPIO6_IO27            | MUX_PAD_CTRL(NO_PAD_CTRL)),
	/* pin 28 - 1 - (MODE2) all */
	IOMUX_PADS(PAD_RGMII_RD2__GPIO6_IO28            | MUX_PAD_CTRL(NO_PAD_CTRL)),
	/* pin 27 - 1 - (MODE3) all */
	IOMUX_PADS(PAD_RGMII_RD3__GPIO6_IO29            | MUX_PAD_CTRL(NO_PAD_CTRL)),
	/* pin 33 - 1 - (CLK125_EN) 125Mhz clockout enabled */
	IOMUX_PADS(PAD_RGMII_RX_CTL__GPIO6_IO24 | MUX_PAD_CTRL(NO_PAD_CTRL)),

	// PHY RESET
	IOMUX_PADS(PAD_DI0_PIN4__GPIO4_IO20             | MUX_PAD_CTRL(NO_PAD_CTRL)),
};
#endif

/* Option strap handling */
static const char * const strap_pins[] = {
	"REV_STRAP_B",
	"REV_STRAP_D",
	"REV_STRAP_G",
	"REV_STRAP_H",
};

static void setup_usb(void)
{
	/*
	 * set daisy chain for otg_pin_id on 6q.
	 * for 6dl, this bit is reserved
	 */
	imx_iomux_set_gpr_register(1, 13, 1, 0);
}

#if 0
/* NOTE: not needed for marvell phy, may be needed for micrel phy! */
int board_phy_config(struct phy_device *phydev)
{
	int ret;

#if 0
	/* Set up GMII Clock Pad Skew */
	ksz9031_phy_extended_write(phydev, 0x2, 0x8, 0x4000, 0x3EF);
	/* Set AN FLP Burst Transmit LO -- 16 ms */
	ksz9031_phy_extended_write(phydev, 0x0, 0x3, 0x4000, 0x1A80);
	/* Set AN FLP Burst Transmit HI -- 16 ms */
	ksz9031_phy_extended_write(phydev, 0x0, 0x4, 0x4000, 0x0006);


	/* Only advertize 100 Mbit or lower to reduce link time. */
	ret = phy_set_supported(phydev, SPEED_100);
	if (ret)
		return ret;

	if (phydev->drv->config) {
		ret = phydev->drv->config(phydev);
		if (ret)
			return ret;
	}
#endif


	return 0;
}
#endif

/* XXX: This may still be needed for rev A and B boards? May be worth circling
 * back to 4900 and seeing if its possible to have the driver handle the strapping
 * properly?
 */
#if 0
static const char * const names[] = {
	/* We do lump reset in here, for ease of iteration, but its
	 * starting value of 1 matches the value we want to set everything
	 * else to so it works out nicely.
	 */
	"ENET_PHY_RST",
	"RGMII_RXC",
	"RGMII_RD0",
	"RGMII_RD1",
	"RGMII_RD2",
	"RGMII_RD3",
	"RGMII_RX_CTL",
};

/* Must be called early in boot, either late_init() or misc_init_r(), before
 * calls to eth_init() are ultimately made. We rely on the devicetree to set
 * the real final ethernet MAC/MDIO/MII IOMUX settings, but, need to control
 * these pins as GPIO to force a proper bootstrapping when un-resetting the
 * PHYs
 */
/* This could also be done in SPL, this would make this dance a little more
 * simple, however, with it not being necessary for boot and other PHY config
 * happening at this stage, its a bit more clean to leave it here.
 */
static int early_phy_strap_reset(void)
{
	struct gpio_desc descs[ARRAY_SIZE(names)];
	int i;

	SETUP_IOMUX_PADS(enet_pads);

	/* Get all of our pins in the required states, this includes setting
	 * specific pins to a high state while PHY reset is asserted.
	 */
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (gpio_request_by_line_name(NULL, names[i], &descs[i],
					      (GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE)) < 0)
			return -1;
	}
	/* Datasheet calls out 10 ms of stable supply voltage to de-assertion
	 * of reset. Lets just wait that 10 ms since its not clear if that is
	 * the reset assertion time. No specific reset assertion time is called
	 * out.
	 */
	udelay(10000);

	/* De-assert reset */
	dm_gpio_set_value(&descs[0], 0);

	/* Datasheet calls out 6 ns from de-assertion of reset to strap pin
	 * output time.
	 */
	udelay(1);

	/* It is safe to free all of the pins at this point */
	for (i = 0; i < ARRAY_SIZE(names); i++)
		dm_gpio_free(NULL, &descs[i]);

	return 0;
}
#endif

static int peripheral_init(void)
{
	struct gpio_desc vusb, hub_rst, usb_sel, fpga_rst;

	/* This follows the same pattern as the stock U-Boot init */

	/* Start resetting FPGA */
	if (gpio_request_by_line_name(NULL, "FPGA_RESET", &fpga_rst,
				      (GPIOD_IS_OUT | GPIOD_IS_OUT_ACTIVE)) < 0)
		return -1;

	/* Disable USB 5 V downstream power */
	if (gpio_request_by_line_name(NULL, "EN_USB_5V", &vusb, GPIOD_IS_OUT) < 0)
		return -1;

	/* Default the USB to USB A port */
	if (gpio_request_by_line_name(NULL, "SEL_DC_USB#", &usb_sel,
				      GPIOD_IS_OUT) < 0)
		return -1;

	/* USB HUB reset needs 1 us assert, 500 us deassert*/
	if (gpio_request_by_line_name(NULL, "USB_HUB_RESET#", &hub_rst,
				      GPIOD_IS_OUT) < 0)
		return -1;
	udelay(1);
	if (dm_gpio_set_value(&hub_rst, 1) < 0)
		return -1;
	udelay(500);

	/* Re-enable USB 5 V, hub should be ready to accept upstream negotiation
	 * and connect to downstream ports.
	 */
	if (dm_gpio_set_value(&vusb, 1) < 0)
		return -1;

	/* Un-reset FPGA */
	if (dm_gpio_set_value(&fpga_rst, 0) < 0)
		return -1;
	
	/* We intentionally don't free the GPIO since we want these states to
	 * be retained through the rest of U-Boot.
	 */
	return 0;
};

int board_init(void)
{

	if (peripheral_init() < 0)
		printf("\nERROR RESETTING FPGA AND USB PERIPHERALS!\n");

	if (IS_ENABLED(CONFIG_USB_ECHI_MX6))
		setup_usb();

	return 0;
}

int checkboard(void)
{
	u8 fpga_rev;
	struct udevice *i2c_dev;

	if (i2c_get_chip_for_busnum(0, 0x28, 2, &i2c_dev) < 0)
		printf("\nERROR SETTING UP FPGA REV READ\n");

	if (dm_i2c_read(i2c_dev, 51, &fpga_rev, 1) < 0)
		printf("FPGA:  -1\n");
	else
		printf("FPGA:  %d\n", FIELD_GET(0xF0, fpga_rev));

	/* TODO: uC rev */
	printf("Wiz:   XXX\n");

	return 0;
}

int board_late_init(void)
{
	s32 straps;
	u8 val;
	struct udevice *i2c_dev;
	char rev[2] = {0};

	/* We don't need to create our own custom struct boot_mode structure
	 * since calling this will add a custom struct and then the default
	 * bmodes defined in mx6/soc.c.
	 * The two modes we need on this platform are ecspi1:1 and usb.
	 * If a customer wanted to boot from SD or eMMC for some special
	 * recovery mode, that is still possible with the default esdhc*
	 * modes.
	 */
	if (IS_ENABLED(CONFIG_CMD_BMODE))
		add_board_boot_modes(NULL);

#if 0
	if (early_phy_strap_reset() < 0)
		printf("\nERROR STRAPPING ENET PHY!\n");
#endif

	if (IS_ENABLED(CONFIG_ENV_VARS_UBOOT_RUNTIME_CONFIG)) {
		env_set("board_name", "TS-7970");

		if (is_mx6dq())
			env_set("cpu", "q");
		if (is_mx6sdl())
			env_set("cpu", "dl");

		straps = parse_gpio_straps(strap_pins, ARRAY_SIZE(strap_pins));
		if (straps < 0)
			printf("\nERROR READING CPU STRAP IO\n");
		rev[0] = ts7970_pcb_rev_char(straps);
		env_set("board_rev", rev);

		/* The FPGA register strap order and the order we present them
		 * to the user differ. The FPGA order is:
		 * [3:0] = {R39, R34, R36, R37}
		 *
		 * The order they are presented in is:
		 * [3:0] = {R39, R37, R36, R34}
		 */
		if (i2c_get_chip_for_busnum(0, 0x28, 2, &i2c_dev) < 0)
			printf("\nERROR SETTING UP FPGA STRAP READ\n");

		if (dm_i2c_read(i2c_dev, 51, &val, 1) < 0) {
			printf("\nERROR READING FPGA STRAPS\n");
			env_set_hex("bom_options", -1);
		} else {
			/* Match the bit order emitted by tshwctl */
			val = (((val & BIT(3))) |
			       ((val & BIT(0)) << 2) |
			       ((val & BIT(1))) |
			       ((val & BIT(2)) >> 2));
			env_set_hex("bom_options", val);
		}
	}

	return 0;
}

int ft_board_setup(void *blob, struct bd_info *bd)
{
	const char *env_conf = "ts7970-v1";

	if (ets_fdt_set_bom_options(blob, (u32)env_get_hex("bom_options", -1)) < 0)
		goto ft_out;

	if (ets_fdt_set_pcb_revision(blob, env_get("board_rev")) < 0)
		goto ft_out;

	if (fdt_find_and_setprop(blob, "/chosen", "u-boot,env-config",
				 env_conf, strlen(env_conf) + 1, 1) < 0)
		goto ft_out;

	return 0;

ft_out:
	printf("Could not set all FDT properties!\n");
	return -1;
}
