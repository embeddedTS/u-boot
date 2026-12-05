// SPDX-License-Identifier: GPL-2.0
/*
 * GPIO driver for embeddedTS I2C FPGA GPIO core
 * Based on kernel driver gpio-ts4900.c
 *
 * Copyright (C) 2015, 2018, 2026 Technologic Systems, Inc. dba embeddedTS
 *
 */

#define DEBUG 1

#include <asm/gpio.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <i2c.h>
#include <linux/bitops.h>

/* Since we are tracking state with a bitmap array, have a defined max number
 * of GPIOs. It is the responsibility of probe() to ensure that the number of
 * GPIOs actually present is equal to or less than this. But currently, no plats
 * actually exceed this number at this time.
 */
#define TS4900_MAX_GPIOS	128
#define TS4900_DEFAULT_GPIOS	32

/* Per-GPIO bitmap
 * Some platforms, such as the TS-7970, do not have a separate input bit
 * and instead reuse the value bit.
 *
 * Note that crossbar MUX is also per-GPIO, however, this driver does not
 * manipulate those bits and this just assumes the whole space is configured as
 * GPIO.
 */
#define TS4900_GPIO_OE		BIT(0)
#define TS4900_GPIO_OUT		BIT(1)
#define TS4900_GPIO_IN		BIT(2)
#define TS7970_GPIO_IN		BIT(1)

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
	struct gpio_field output; // The real output is at this register and bit
	struct gpio_field oe; // The real output enable is at this register and bit
};

struct gpio_map {
	int ngpios; // Number of GPIOs present on this platform
	const struct gpio_exception *def_map;
	const struct gpio_exception *exceptions;
	int num_exceptions;
};

#define GPIO_FIELD(_reg, _bit) \
	{ .reg = _reg, .bit = BIT(_bit) }

#define EXCEPTION(_num, _i_reg, _i_bit, _o_reg, _o_bit, _oe_reg, _oe_bit) \
	{ \
		.gpio_num = _num, \
		.input = GPIO_FIELD(_i_reg, _i_bit), \
		.output = GPIO_FIELD(_o_reg, _o_bit), \
		.oe = GPIO_FIELD(_oe_reg, _oe_bit), \
	}

#define EXCEPTION_SAME_REG(_num, _i_bit, _o_bit, _oe_bit) \
	EXCEPTION(_num, _num, _i_bit, _num, _o_bit, _num, _oe_bit)

/* Default maps
 * These use a value of 0 for the reg/offset, this gets filled in later by the
 * exception lookup process.
 */
/* 2-bit registers have input and output on the same bit, OE unchanged */
static struct gpio_exception twobit_def = EXCEPTION_SAME_REG(0, 1, 1, 0);

/* 3-bit registers have separate bits for all 3 */
static struct gpio_exception threebit_def = EXCEPTION_SAME_REG(0, 2, 1, 0);

static struct gpio_exception ts7970_exceptions[] = {
	EXCEPTION_SAME_REG(15, 2, 1, 0), // BT_RTS
	EXCEPTION_SAME_REG(31, 2, 1, 0), // Push switch
	/* TODO: This might have another mapping for DIO1 and DIO1 which appear
	 * to be LS DIO like the 7680 has. */
};

static const struct gpio_map ts4900_gpio_map = {
	.ngpios		= 32, // placeholder
	.def_map	= &threebit_def,
	.exceptions	= NULL,
	.num_exceptions	= 0,
};

static const struct gpio_map ts7970_gpio_map = {
	.ngpios		= 32,
	.def_map	= &twobit_def,
	.exceptions	= ts7970_exceptions,
	.num_exceptions	= ARRAY_SIZE(ts7970_exceptions),
};

static void map_exception_lookup(const struct gpio_map *map,
				 struct gpio_exception *exception,
				 int offset)
{
	int i;

	for (i = 0; i < map->num_exceptions; i++) {
		if (offset == map->exceptions[i].gpio_num) {
			memcpy(exception, &map->exceptions[i], sizeof(*exception));
			break;
		};
	}

	/* TODO:
	 * Figure out if there is a cleaner way to shortcut this, so that
	 * the most common case, a match miss, doesn't have a whole lot of data
	 * needing to be copied around.
	 */
	if (i == map->num_exceptions) {
		memcpy(exception, map->def_map, sizeof(*exception));
		exception->gpio_num = offset;
		exception->input.reg = offset;
		exception->output.reg = offset;
		exception->oe.reg = offset;
	}
}


/* This may be called when the pin is either an input or an output. In either
 * case, we want to return the input state if we can.
 */
static int ts4900_gpio_get_value(struct udevice *dev, unsigned offset)
{
	struct gpio_map *map = (struct gpio_map *)dev_get_driver_data(dev);
	struct gpio_exception gpio;
	int rc;

	dev_dbg(dev, "reading offs %d\n", offset);

	map_exception_lookup(map, &gpio, offset);
	dev_dbg(dev, "%x {%x %x} {%x %x} {%x %x}\n",
		gpio.gpio_num,
		gpio.input.reg, gpio.input.bit,
		gpio.output.reg, gpio.output.bit,
		gpio.oe.reg, gpio.oe.bit);

	rc = dm_i2c_reg_read(dev, gpio.input.reg);
	dev_dbg(dev, "ret %d\n", rc);
	if (rc < 0)
		return rc;

	return !!(rc & gpio.input.bit);
}

int ts4900_gpio_set_flags(struct udevice *dev, unsigned int offset, ulong flags)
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

	/* TODO:
	 * With the register remap in effect, we can't take the same shortcuts
	 * anymore. Meaning when updating the output and output enable regs,
	 * we have to do a read/modify/write of each of those regs rather than
	 * relying on the same state being present on the same register.
	 * In general, output and output enable will be on the same reg, though.
	 * it ends up being the input path that differs, so, we may still be able
	 * to take that shortcut for now unless we stumble on another problem.
	 *
	 * It may be worth using dm_i2c_reg_clrset() in these cases. And actually,
	 * in thinking about it, that may be more clean...
	 */

	/* We may get both an output enable and output state change in a single
	 * call to this function. In order to prevent glitching on the line,
	 * if we are transitioning from an input to an output with set state
	 * we need to first set the output state then set output enable.
	 * 
	 * If we are transitioning from an output to an input, then we can
	 * safely change just the output enable.
	 *
	 * If we are remaining in the same output enable state, then just set
	 * the output flag.
	 */
	rc = dm_i2c_reg_read(dev, offset);
	if (rc < 0) {
		dev_err(dev, "Unable to read register state\n");
		return rc;
	}

	reg_val = rc;
	is_output = (reg_val & TS4900_GPIO_OE);

	if (is_output && (flags & GPIOD_IS_IN)) {
		reg_val &= ~TS4900_GPIO_OE;
		rc = dm_i2c_reg_write(dev, offset, reg_val);
		if (rc < 0) {
			dev_err(dev, "Unable to write output enable\n");
			return rc;
		}

		/* If we transitioned from an output to an input, we can safely
		 * return with no additional work needed.
		 */
		return 0;
	}

	/* Set up our register state to set the correct output value.
	 */
	if (flags & GPIOD_IS_OUT_ACTIVE)
		reg_val |= TS4900_GPIO_OUT;
	else
		reg_val &= ~TS4900_GPIO_OUT;

	/* If we are transitioning from an input to an output, we need to set
	 * the output value first in order to prevent a glitch on the output
	 * line.
	 */
	if (!is_output && (flags & GPIOD_IS_OUT)) {
		rc = dm_i2c_reg_write(dev, offset, reg_val);
		if (rc < 0) {
			dev_err(dev, "Unable to write output value\n");
			return rc;
		}
	}

	/* At this point, we can write both the output enable and output value
	 * safely to fully update the output line.
	 */
	if (flags & GPIOD_IS_OUT)
		reg_val |= TS4900_GPIO_OE;
	if (flags & GPIOD_IS_IN)
		reg_val &= ~TS4900_GPIO_OE;

	rc = dm_i2c_reg_write(dev, offset, reg_val);
	if (rc < 0) {
		dev_err(dev, "Unable to write final reg value\n");
		return rc;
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
	.set_flags	= ts4900_gpio_set_flags,
};

static int ts4900_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	int addr;
	char name[32];
	char *str;
	int rc;
	u8 *val;

	addr = dev_read_addr(dev);
	if (addr == 0)
		return -EINVAL;

	uc_priv->gpio_count = dev_read_u32_default(dev, "ngpios", TS4900_DEFAULT_GPIOS);
	if (!uc_priv->gpio_count)
		return -EINVAL;

	snprintf(name, sizeof(name), "gpio@%x_", addr);
	str = strdup(name);
	if (!str)
		return -ENOMEM;
	uc_priv->bank_name = str;

	/* Registers of this peripheral are 16 bit wide */
	rc = i2c_set_chip_offset_len(dev, 2);

	/* Do a final sanity check that the device is present */
	rc = dm_i2c_read(dev, 0, val, 1);
	if (rc < 0) {
		dev_err(dev, "Failed to read from I2C device\n");
		return rc;
	}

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
