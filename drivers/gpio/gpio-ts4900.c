// SPDX-License-Identifier: GPL-2.0
/*
 * GPIO driver for embeddedTS I2C FPGA GPIO core
 * Based on kernel driver gpio-ts4900.c
 *
 * Copyright (C) 2015, 2018, 2026 Technologic Systems, Inc. dba embeddedTS
 *
 */

#include <asm/gpio.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <i2c.h>
#include <linux/bitops.h>

#define TS4900_GPIO_DATA	BIT(1)
#define TS4900_GPIO_OE		BIT(0)

/* There are a number of platforms that use this driver, however, some of them
 * have some quirks. While most registers are a standard format, using 2 or 3
 * bits for OE, data, and sometimes a separate input bit. Some platforms try to
 * save space and mix and match these formats. For example, the TS-7970 uses
 * 2 bits (no separate input bit), but breaks this for the input-only push switch.
 *
 * The TS-4900 is the baseline standard. For every pin that can be controlled
 * as GPIO, every pin has its own register with the 3 LSBs for GPIO control,
 * and the upper 5 bits as crossbar mux selection.
 *
 * For every other platform, we do some remapping of registers and bits
 */
struct gpio_field {
	u16 reg;
	u8 bit;
};

struct gpio_exception {
	int gpio_num; // offset that we are setting up an exception for
	struct gpio_field input; // The real input is at this register and bit
};

struct gpio_map {
	int ngpios; // Number of GPIOs present on this platform
	const struct gpio_exception *def_map;
	const struct gpio_exception *exceptions;
	int num_exceptions;
};

#define GPIO_FIELD(_reg, _bit) \
	{ .reg = _reg, .bit = BIT(_bit) }

#define IN_EXCEPTION(_num, _i_reg, _i_bit) \
	{ \
		.gpio_num = _num, \
		.input = GPIO_FIELD(_i_reg, _i_bit), \
	}

#define IN_EXCEPTION_SAME_REG(_num, _i_bit) \
	IN_EXCEPTION(_num, _num, _i_bit)

#define DEFAULT_INPUT IN_EXCEPTION_SAME_REG

/* Default maps
 * These use a value of 0 for the reg/offset, this gets filled in later by the
 * exception lookup process.
 */
/* 2-bit registers have input and output on the same bit, OE unchanged */
static const struct gpio_exception twobit_def = DEFAULT_INPUT(0, 1);

/* 3-bit registers have separate bits for all 3 */
static const struct gpio_exception threebit_def = DEFAULT_INPUT(0, 2);

static const struct gpio_exception ts7970_exceptions[] = {
	IN_EXCEPTION_SAME_REG(31, 2), // Push switch
	/* Note that, while LS_OUT and DIO in the manual read like they are
	 * split between multiple registers, the FPGA has these pads read when
	 * reading data bit.
	 */
};

static const struct gpio_map ts4900_gpio_map = {
	.ngpios		= 32, // placeholder
	.def_map	= &threebit_def,
	.exceptions	= NULL,
	.num_exceptions	= 0,
};

static const struct gpio_map ts7970_gpio_map = {
	.ngpios		= 62,
	.def_map	= &twobit_def,
	.exceptions	= ts7970_exceptions,
	.num_exceptions	= ARRAY_SIZE(ts7970_exceptions),
};

static bool input_exception_lookup(const struct gpio_map *map,
				   const struct gpio_exception **exception,
				   int offset)
{
	int i;

	for (i = 0; i < map->num_exceptions; i++) {
		if (offset == map->exceptions[i].gpio_num) {
			*exception = &map->exceptions[i];
			return true;
		};
	}

	return false;
}

/* This may be called when the pin is either an input or an output. In either
 * case, we want to return the input state if we can.
 */
static int ts4900_gpio_get_value(struct udevice *dev, unsigned int offset)
{
	const struct gpio_map *map = (const struct gpio_map *)dev_get_driver_data(dev);
	const struct gpio_exception *gpio = map->def_map;
	int rc;

	/* Adjust local offset to match the input exception if needed. */
	if (input_exception_lookup(map, &gpio, offset))
		offset = gpio->input.reg;

	dev_dbg(dev, "reading offs %d\n", offset);

	dev_dbg(dev, "%x {%x %x}\n",
		offset,
		gpio->input.reg, gpio->input.bit);

	rc = dm_i2c_reg_read(dev, offset);
	dev_dbg(dev, "ret %d\n", rc);
	if (rc < 0)
		return rc;

	return !!(rc & gpio->input.bit);
}

/* Since this is specifically returning if the pin is an input or an output,
 * we only need to read the OE bit and therefore don't need to deal with the
 * input exception mapping.
 */
static int ts4900_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	int rc;

	rc = dm_i2c_reg_read(dev, offset);
	if (rc < 0)
		return rc;

	if (rc & TS4900_GPIO_OE)
		return GPIOF_OUTPUT;
	else
		return GPIOF_INPUT;
};

static int ts4900_gpio_set_flags(struct udevice *dev, unsigned int offset, ulong flags)
{
	int rc;
	u8 reg_val;
	bool is_output;

	/* With the move to the new GPIO uclass driver, the uclass layer itself
	 * does not currently handle open-drain / open-source emulation if a
	 * driver implements set_flags(). This means it would be up to the end
	 * driver to implement this emulation if wanted.
	 *
	 * Currently, we don't do that, and instead just reject any requests to
	 * set these flags.
	 */
	if (flags & (GPIOD_OPEN_DRAIN | GPIOD_OPEN_SOURCE | GPIOD_PULL_UP |
		     GPIOD_PULL_DOWN | GPIOD_IS_AF))
		return -EINVAL;

	/* The hardware may cause a glitch on the output line if both the OE and
	 * data bits are changed at the same time. e.g. if the line is an input
	 * with a pullup, data and OE bits are both zero, setting both data and
	 * OE in the same write may cause a brief glitch where the line is driven
	 * to a logical 0. Therefore, we write the updated output data first, and
	 * then complete a second write to update OE if we are changing to an
	 * output.
	 */

	/* First, check the OE bit and see if we need to change direction.
	 * If we are changing from an output to an input, we can just do one
	 * additional write and then return as a fast shortcut.
	 */
	rc = dm_i2c_reg_read(dev, offset);
	if (rc < 0) {
		dev_err(dev, "Unable to read register state\n");
		return rc;
	}

	reg_val = rc;
	is_output = !!(reg_val & TS4900_GPIO_OE);

	if (is_output && (flags & GPIOD_IS_IN)) {
		dev_dbg(dev, "Changing from output to input\n");
		reg_val &= ~TS4900_GPIO_OE;
		rc = dm_i2c_reg_write(dev, offset, reg_val);
		if (rc < 0) {
			dev_err(dev, "Unable to clear OE\n");
			return rc;
		}

		return 0;
	}

	/* If the pin is to be an output, no matter is previous hardware state,
	 * write the data bit that we got passed from GPIOD_IS_OUT_ACTIVE.
	 */
	if (flags & GPIOD_IS_OUT) {
		dev_dbg(dev, "Setting data bit\n");
		dev_dbg(dev, "reg prev: %x\n", reg_val);

		if (flags & GPIOD_IS_OUT_ACTIVE)
			reg_val |= TS4900_GPIO_DATA;
		else
			reg_val &= ~TS4900_GPIO_DATA;

		dev_dbg(dev, "reg next: %x\n", reg_val);

		rc = dm_i2c_reg_write(dev, offset, reg_val);
		if (rc < 0) {
			dev_err(dev, "Unable to write output value\n");
			return rc;
		}
	}

	/* Last, if the pin was an input and is changing to an output, now we
	 * want to update the OE bits.
	 */
	if (!is_output && (flags & GPIOD_IS_OUT)) {
		dev_dbg(dev, "Changing from input to output\n");
		dev_dbg(dev, "reg prev: %x\n", reg_val);
		reg_val |= TS4900_GPIO_OE;
		dev_dbg(dev, "reg next: %x\n", reg_val);

		rc = dm_i2c_reg_write(dev, offset, reg_val);
		if (rc < 0) {
			dev_err(dev, "Unable to write OE change\n");
			return rc;
		}
	}

	return 0;
}

/* get_function() is not implemented at the moment to save on space or time.
 * The correct way is to query the hardware, which, with some platforms having
 * up to 128 GPIO pins on the expander, it would generate a read of each
 * register. The next best way would be a local state tracking buffer to cache
 * every direction state and report on that.
 */
static const struct dm_gpio_ops ts4900_gpio_ops = {
	.get_value	= ts4900_gpio_get_value,
	.get_function	= ts4900_gpio_get_function,
	.set_flags	= ts4900_gpio_set_flags,
};

static int ts4900_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	const struct gpio_map *map = (const struct gpio_map *)dev_get_driver_data(dev);
	int addr;
	char name[32];
	char *str;
	int rc;
	u8 val;

	addr = dev_read_addr(dev);
	if (addr == 0)
		return -EINVAL;

	uc_priv->gpio_count = dev_read_u32_default(dev, "ngpios", map->ngpios);
	if (!uc_priv->gpio_count)
		return -EINVAL;

	/* Uses 16-bit register addresses */
	rc = i2c_set_chip_offset_len(dev, 2);
	if (rc < 0)
		return rc;

	/* Do a sanity check that the device is present */
	rc = dm_i2c_read(dev, 0, &val, 1);
	if (rc < 0) {
		dev_err(dev, "Failed to read from I2C device\n");
		return rc;
	}

	snprintf(name, sizeof(name), "gpio@%x_", addr);

	str = strdup(name);
	if (!str)
		return -ENOMEM;

	uc_priv->bank_name = str;
	uc_priv->gpio_count = map->ngpios;

	return 0;
}

static const struct udevice_id ts4900_gpio_ids[] = {
	{ .compatible = "technologic,ts4900-gpio", .data = (ulong)&ts4900_gpio_map, },
	{ .compatible = "technologic,ts7970-gpio", .data = (ulong)&ts7970_gpio_map, },
	{ },
};

U_BOOT_DRIVER(ts4900_gpio) = {
	.name		= "ts4900-gpio",
	.id		= UCLASS_GPIO,
	.ops		= &ts4900_gpio_ops,
	.probe		= ts4900_gpio_probe,
	.of_match	= ts4900_gpio_ids,
};
