/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SX937x capacitive proximity controller driver.
 *
 * Copyright (c) 2018 Semtech Corp
 */
#define DRIVER_NAME "sx937x"

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/notifier.h>
#include <linux/power_supply.h>
#include <linux/sensors.h>
#include <linux/sysfs.h>

#include "sx937x.h"
#include "base.h"

#define LOG_TAG "SX937x"

#define LOG_INFO(fmt, ...) \
	pr_info(LOG_TAG ": %s:%d: " fmt, __func__, __LINE__, ##__VA_ARGS__)
#define LOG_DBG(fmt, ...) \
	pr_debug(LOG_TAG " DBG: %s:%d: " fmt, __func__, __LINE__, ##__VA_ARGS__)
#define LOG_ERR(fmt, ...) \
	pr_err(LOG_TAG " ERR: %s:%d: " fmt, __func__, __LINE__, ##__VA_ARGS__)

/* Failure codes reported through failStatusCode */
#define SX937x_ID_ERROR		1
#define SX937x_NIRQ_ERROR	2
#define SX937x_CONN_ERROR	3
#define SX937x_I2C_ERROR	4

#define SX937X_I2C_WATCHDOG_TIME	10000
#define SX937X_I2C_WATCHDOG_TIME_ERR	2000
#define NUM_RETRY_ON_I2C_ERR		5
#define SLEEP_BETWEEN_RETRY		10

#define SX937X_RESET_VALUE		0xDE
#define SX937X_RESET_RETRIES		10
#define SX937X_RESET_RETRY_DELAY_MS	10
#define SX937X_RESET_SETTLE_MS		100
#define SX937X_MAX_REG_INIT		256

/* ENABLE/DISABLE of the phase-enable byte in SX937X_GENERAL_SETUP. */
#define SX937X_PHASE_ENABLE_MASK	0xFF

#if defined(CONFIG_CAPSENSE_USB_CAL) || defined(CONFIG_CAPSENSE_FLIP_CAL)
#define SX937X_HAS_CAL_WORK
#endif

typedef struct sx937x {
	pbuttonInformation_t pbuttonInformation;
	psx937x_platform_data_t hw;
} sx937x_t, *psx937x_t;

/*
 * The NIRQ callback provided by platform data has no context argument, so a
 * file-scope gpio number is unavoidable with this ABI.  There is only one
 * SX937x per system in all supported Designs.
 */
static int irq_gpio_num;
static psx93XX_t global_sx937x;

/* One entry per physical channel. */
static struct _buttonInfo psmtcButtons[] = {
	{ .ProxMask = 1U << 24, .BodyMask = 1U << 16,
	  .name = "Moto CapSense Ch0", .offset = 0 },
	{ .ProxMask = 1U << 25, .BodyMask = 1U << 17,
	  .name = "Moto CapSense Ch1", .offset = 1 },
	{ .ProxMask = 1U << 26, .BodyMask = 1U << 18,
	  .name = "Moto CapSense Ch2", .offset = 2 },
	{ .ProxMask = 1U << 27, .BodyMask = 1U << 19,
	  .name = "Moto CapSense Ch3", .offset = 3 },
	{ .ProxMask = 1U << 28, .BodyMask = 1U << 20,
	  .name = "Moto CapSense Ch4", .offset = 4 },
	{ .ProxMask = 1U << 29, .BodyMask = 1U << 21,
	  .name = "Moto CapSense Ch5", .offset = 5 },
	{ .ProxMask = 1U << 30, .BodyMask = 1U << 22,
	  .name = "Moto CapSense Ch6", .offset = 6 },
	{ .ProxMask = 1U << 31, .BodyMask = 1U << 23,
	  .name = "Moto CapSense Ch7", .offset = 7 },
};

static psx937x_platform_data_t sx937x_get_pdata(psx93XX_t this)
{
	psx937x_t pDevice = this ? this->pDevice : NULL;

	return pDevice ? pDevice->hw : NULL;
}

static pbuttonInformation_t sx937x_get_button_info(psx93XX_t this)
{
	psx937x_t pDevice = this ? this->pDevice : NULL;

	return pDevice ? pDevice->pbuttonInformation : NULL;
}

static void sx93XX_schedule_work(psx93XX_t this, unsigned long delay);
static void sx937x_reinitialize(psx93XX_t this);
static void sx937x_i2c_watchdog_work(struct work_struct *work);
static int sx937x_power_on(psx937x_platform_data_t pdata, struct device *dev);
static int manual_offset_calibration(psx93XX_t this);
static int sx937x_read_reg(psx93XX_t this, u16 reg, u32 *value);
static int sx937x_write_reg(psx93XX_t this, u16 reg, u32 value);
static int read_regStat(psx93XX_t this);
static void sx937x_reg_init(psx93XX_t this);
static void touchProcess(psx93XX_t this);
static void read_rawData(psx93XX_t this);

static int sx937x_get_nirq_state(void)
{
	return !gpio_get_value(irq_gpio_num);
}

/* --- I/O --- */

/*
 * Single retrying transfer helper.  Returns 0 on success and a negative
 * errno on failure; i2c_transfer()'s "number of messages" return value is an
 * implementation detail that should not leak into the rest of the driver.
 */
static int sx937x_i2c_xfer(psx93XX_t this, struct i2c_msg *msgs, int num)
{
	struct i2c_client *client;
	int ret;
	int retry;

	if (!this || !this->bus || !msgs || num <= 0)
		return -EINVAL;

	client = this->bus;
	mutex_lock(&this->i2c_lock);

	for (retry = 0; retry <= NUM_RETRY_ON_I2C_ERR; retry++) {
		ret = i2c_transfer(client->adapter, msgs, num);
		if (ret == num) {
			ret = 0;
			break;
		}
		if (ret >= 0)
			ret = -EIO;

		if (retry < NUM_RETRY_ON_I2C_ERR) {
			LOG_ERR("i2c error %d, retry %d/%d",
				ret, retry + 1, NUM_RETRY_ON_I2C_ERR);
			if (SLEEP_BETWEEN_RETRY)
				msleep(SLEEP_BETWEEN_RETRY);
		}
	}

	mutex_unlock(&this->i2c_lock);
	return ret;
}

static int sx937x_read_reg(psx93XX_t this, u16 reg, u32 *value)
{
	u8 tx_buf[2];
	u8 rx_buf[4];
	struct i2c_client *client;
	struct i2c_msg msg[2];
	int ret;

	if (!this || !this->bus || !value)
		return -EINVAL;

	client = this->bus;
	tx_buf[0] = (u8)(reg >> 8);
	tx_buf[1] = (u8)reg;

	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].len = sizeof(tx_buf);
	msg[0].buf = tx_buf;

	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = sizeof(rx_buf);
	msg[1].buf = rx_buf;

	ret = sx937x_i2c_xfer(this, msg, 2);
	if (ret)
		return ret;

	*value = ((u32)rx_buf[0] << 24) | ((u32)rx_buf[1] << 16) |
		 ((u32)rx_buf[2] << 8) | (u32)rx_buf[3];
	return 0;
}

static int sx937x_write_reg(psx93XX_t this, u16 reg, u32 value)
{
	u8 buf[6];
	struct i2c_client *client;
	struct i2c_msg msg;

	if (!this || !this->bus)
		return -EINVAL;

	client = this->bus;
	buf[0] = (u8)(reg >> 8);
	buf[1] = (u8)reg;
	buf[2] = (u8)(value >> 24);
	buf[3] = (u8)(value >> 16);
	buf[4] = (u8)(value >> 8);
	buf[5] = (u8)value;

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = sizeof(buf);
	msg.buf = buf;

	return sx937x_i2c_xfer(this, &msg, 1);
}

/* Read the register(s) describing why the interrupt fired. */
static int read_regStat(psx93XX_t this)
{
	u32 data = 0;

	if (!this)
		return 0;
	if (sx937x_read_reg(this, SX937X_IRQ_SOURCE, &data))
		return 0;

	return (int)(data & 0x00FF);
}

/* --- Sample decoding (shared by all raw/debug/sysfs dump paths) --- */
struct sx937x_phase_sample {
	s32 useful;
	s32 average;
	s32 diff;
	u16 offset;
	u32 raw_useful;
	u32 raw_average;
	u32 raw_diff;
};

/* Registers store a 22-bit signed value in the top 22 bits. */
static s32 sx937x_decode_signed22(u32 raw)
{
	return ((s32)raw) >> 10;
}

static int sx937x_read_phase_sample(psx93XX_t this, u8 phase,
				    struct sx937x_phase_sample *out)
{
	u32 raw;
	int ret;

	if (!out || phase >= SX937X_NUM_PHASES)
		return -EINVAL;

	ret = sx937x_read_reg(this, SX937X_USEFUL_PH0 + phase * 4, &raw);
	if (ret)
		return ret;
	out->raw_useful = raw;
	out->useful = sx937x_decode_signed22(raw);

	ret = sx937x_read_reg(this, SX937X_AVERAGE_PH0 + phase * 4, &raw);
	if (ret)
		return ret;
	out->raw_average = raw;
	out->average = sx937x_decode_signed22(raw);

	ret = sx937x_read_reg(this, SX937X_DIFF_PH0 + phase * 4, &raw);
	if (ret)
		return ret;
	out->raw_diff = raw;
	out->diff = sx937x_decode_signed22(raw);

	ret = sx937x_read_reg(this, SX937X_OFFSET_PH0 + phase * 12, &raw);
	if (ret)
		return ret;
	out->offset = (u16)(raw & 0x3FFF);

	return 0;
}

static void sx937x_read_ref_uses(psx93XX_t this, psx937x_platform_data_t pdata,
				 s32 refs[3])
{
	const int phases[3] = {
		pdata->ref_phase_a,
		pdata->ref_phase_b,
		pdata->ref_phase_c,
	};
	u32 raw;
	int i;

	for (i = 0; i < 3; i++) {
		refs[i] = 0;
		if (phases[i] < 0 || phases[i] >= SX937X_NUM_PHASES)
			continue;
		if (!sx937x_read_reg(this,
				SX937X_USEFUL_PH0 + phases[i] * 4, &raw))
			refs[i] = sx937x_decode_signed22(raw);
	}
}

static void read_dbg_raw(psx93XX_t this)
{
	psx937x_platform_data_t pdata;
	struct sx937x_phase_sample sample;
	u32 uData, ph_sel;
	s32 adc_min, adc_max, use_flt_dlt_var;
	s32 refs[3];
	u8 ph;

	if (!(pdata = sx937x_get_pdata(this)))
		return;

	if (sx937x_read_reg(this, SX937X_DEVICE_STATUS_A, &uData))
		return;
	LOG_DBG("SX937X_DEVICE_STATUS_A = 0x%X", uData);

	sx937x_read_ref_uses(this, pdata, refs);

	if (sx937x_read_reg(this, SX937X_DEBUG_SETUP, &ph_sel) ||
	    sx937x_read_reg(this, SX937X_DEBUG_READBACK_0, &uData))
		return;
	adc_min = sx937x_decode_signed22(uData);

	if (sx937x_read_reg(this, SX937X_DEBUG_READBACK_1, &uData))
		return;
	adc_max = sx937x_decode_signed22(uData);

	if (sx937x_read_reg(this, SX937X_DEBUG_READBACK_2, &uData))
		return;

	if (sx937x_read_reg(this, SX937X_DEBUG_READBACK_3, &uData))
		return;
	use_flt_dlt_var = (s32)uData >> 4;

	ph = (ph_sel >> 3) & 0x7;
	if (sx937x_read_phase_sample(this, ph, &sample))
		return;

	LOG_DBG("SMTC_DBG PH=%d USE=%d PH%d_USE=%d PH%d_USE=%d PH%d_USE=%d "
		"STATE=%d AVG=%d DIFF=%d OFF=%d ADC_MIN=%d ADC_MAX=%d DLT=%d "
		"SMTC_END",
		ph, sample.useful,
		pdata->ref_phase_a, refs[0],
		pdata->ref_phase_b, refs[1],
		pdata->ref_phase_c, refs[2],
		psmtcButtons[ph].state, sample.average, sample.diff,
		sample.offset, adc_min, adc_max, use_flt_dlt_var);
}

static void read_rawData(psx93XX_t this)
{
	psx937x_platform_data_t pdata;
	struct sx937x_phase_sample sample;
	s32 refs[3];
	u32 status, dbg_ph, dlt_hex;
	u8 csx;

	if (!(pdata = sx937x_get_pdata(this)))
		return;

	LOG_DBG("ref phases: a=%d b=%d c=%d",
		pdata->ref_phase_a, pdata->ref_phase_b, pdata->ref_phase_c);

	if (sx937x_read_reg(this, SX937X_DEVICE_STATUS_A, &status))
		return;
	LOG_DBG("SX937X_DEVICE_STATUS_A = 0x%X", status);

	if (sx937x_read_reg(this, SX937X_DEBUG_SETUP, &dbg_ph) ||
	    sx937x_read_reg(this, SX937X_DEBUG_READBACK_3, &dlt_hex))
		return;
	dbg_ph = (dbg_ph >> 3) & 0x7;

	sx937x_read_ref_uses(this, pdata, refs);

	for (csx = 0; csx < SX937X_NUM_PHASES; csx++) {
		if (sx937x_read_phase_sample(this, csx, &sample))
			continue;

		LOG_DBG("SMTC_DAT PH=%d DIFF=%d USE=%d PH%d_USE=%d PH%d_USE=%d "
			"PH%d_USE=%d STATE=%d OFF=%d AVG=%d SMTC_END",
			csx, sample.diff, sample.useful,
			pdata->ref_phase_a, refs[0],
			pdata->ref_phase_b, refs[1],
			pdata->ref_phase_c, refs[2],
			psmtcButtons[csx].state, sample.offset, sample.average);

		LOG_DBG("SMTC_HEX PH=%d USE=0x%X AVG=0x%X DIF=0x%X PH%d_DLT=0x%X "
			"SMTC_END",
			csx, sample.raw_useful, sample.raw_average,
			sample.raw_diff, dbg_ph, dlt_hex);
	}

	read_dbg_raw(this);
}

/* --- Hardware initialisation --- */
static int sx937x_hardware_check(psx93XX_t this)
{
	u32 id_code = 0;
	int ret;
	int loop;

	if (!this)
		return -EINVAL;

	this->failStatusCode = 0;

	/* If NIRQ is stuck low the device is not in a usable state. */
	if (this->get_nirq_low) {
		for (loop = 0; loop < 10 && this->get_nirq_low(); loop++) {
			read_regStat(this);
			msleep(100);
		}
		if (this->get_nirq_low()) {
			this->failStatusCode = SX937x_NIRQ_ERROR;
			LOG_ERR("NIRQ stuck low");
			return (int)this->failStatusCode;
		}
	}

	ret = sx937x_read_reg(this, SX937X_DEVICE_INFO, &id_code);
	if (ret) {
		this->failStatusCode = SX937x_I2C_ERROR;
		LOG_ERR("failed to read device info (%d)", ret);
		return ret;
	}

	/* Compare the 12-bit WHOAMI field (0x937) in the upper bits. */
	if ((id_code >> 12) != (SX937X_WHOAMI_VALUE >> 4))
		this->failStatusCode = SX937x_ID_ERROR;

	LOG_INFO("idcode=0x%x failcode=0x%x", id_code, this->failStatusCode);
	return (int)this->failStatusCode;
}

static void sx937x_global_variable_init(psx93XX_t this)
{
	this->failStatusCode = 0;
}

static int manual_offset_calibration(psx93XX_t this)
{
	return sx937x_write_reg(this, SX937X_COMMAND,
				SX937X_COMPENSATION_CONTROL);
}

static void sx937x_write_reg_table(psx93XX_t this,
				   const struct smtc_reg_data *regs, int num)
{
	int i;

	if (!regs || num <= 0)
		return;

	for (i = 0; i < num; i++) {
		LOG_DBG("write reg 0x%x = 0x%x", regs[i].reg, regs[i].val);
		if (sx937x_write_reg(this, regs[i].reg, regs[i].val))
			LOG_ERR("failed to write reg 0x%x", regs[i].reg);
	}
}

static void sx937x_reg_init(psx93XX_t this)
{
	psx937x_t pDevice;
	psx937x_platform_data_t pdata;

	pDevice = this ? this->pDevice : NULL;
	if (!pDevice || !(pdata = pDevice->hw)) {
		LOG_ERR("missing device/platform data");
		return;
	}

	sx937x_write_reg_table(this, pdata->pi2c_reg, pdata->i2c_reg_num);

#ifdef CONFIG_CAPSENSE_HEADSET_STATE
	{
		int i;

		/* Snapshot the current values so headset-out can restore them. */
		for (i = 0; i < pdata->headset_operate_reg_num; i++) {
			sx937x_read_reg(this, pdata->headset_operate_reg_bck[i].reg,
					&pdata->headset_operate_reg_bck[i].val);
			LOG_DBG("headset backup reg 0x%x = 0x%x",
				pdata->headset_operate_reg_bck[i].reg,
				pdata->headset_operate_reg_bck[i].val);
		}
	}
#endif

	sx937x_write_reg(this, SX937X_COMMAND, SX937X_PHASE_CONTROL);
}

/* Common reset + register setup used by probe and by the I2C watchdog. */
static void sx937x_reset_and_init(psx93XX_t this)
{
	int retry;

	for (retry = 0; retry < SX937X_RESET_RETRIES; retry++) {
		if (!sx937x_write_reg(this, SX937X_DEVICE_RESET,
					SX937X_RESET_VALUE))
			break;
		LOG_INFO("reset write retry %d/%d",
			 retry + 1, SX937X_RESET_RETRIES);
		msleep(SX937X_RESET_RETRY_DELAY_MS);
	}

	/* Wait for the device to come back from reset. */
	msleep(SX937X_RESET_SETTLE_MS);

	sx937x_global_variable_init(this);
	sx937x_reg_init(this);
}

static int initialize(psx93XX_t this)
{
	if (!this)
		return -EINVAL;

	LOG_INFO("initialising");
	disable_irq(this->irq);

	sx937x_reset_and_init(this);

	enable_irq(this->irq);

	/* Enabling an IRQ only takes effect on the next falling edge. */
	read_regStat(this);
	return 0;
}

/* --- Button state --- */
static void sx937x_report_button_state(struct _buttonInfo *button,
				       enum sx937x_button_state state,
				       int distance)
{
	if (!button || !button->input_dev || button->state == state)
		return;

	input_report_abs(button->input_dev, ABS_DISTANCE, distance);
	input_sync(button->input_dev);
	button->state = state;
}

static void touchProcess(psx93XX_t this)
{
	psx937x_t pDevice;
	struct _buttonInfo *buttons;
	struct _buttonInfo *button;
	u32 status = 0;
	int n, count;

	if (!this || !(pDevice = this->pDevice))
		return;
	if (sx937x_read_reg(this, SX937X_DEVICE_STATUS_A, &status))
		return;

	LOG_DBG("status=0x%08x", status);

	if (!pDevice->pbuttonInformation ||
	    !(buttons = pDevice->pbuttonInformation->buttons)) {
		LOG_ERR("button information missing");
		return;
	}

	count = pDevice->pbuttonInformation->buttonSize;
	mutex_lock(&this->state_lock);
	for (n = 0; n < count; n++) {
		button = &buttons[n];
		if (!button->enabled || !button->used)
			continue;

		/* BODY implies touch; PROX alone is the near state. */
		if (status & button->BodyMask)
			sx937x_report_button_state(button, SX937X_BUTTON_BODY, 2);
		else if (status & button->ProxMask)
			sx937x_report_button_state(button, SX937X_BUTTON_PROX, 1);
		else
			sx937x_report_button_state(button, SX937X_BUTTON_IDLE, 0);
	}
	mutex_unlock(&this->state_lock);
}

/* --- Sysfs interface --- */
static ssize_t capsense_reset_store(struct class *class,
				    struct class_attribute *attr,
				    const char *buf, size_t count)
{
	psx93XX_t this = global_sx937x;
	u32 reg = 0;

	if (!count)
		return -EINVAL;
	if (!sysfs_streq(buf, "reset") && !sysfs_streq(buf, "1"))
		return count;
	if (!this)
		return -ENODEV;

	if (!sx937x_read_reg(this, SX937X_GENERAL_SETUP, &reg) &&
	    (reg & 0xFF)) {
		LOG_DBG("refreshing baseline");
		manual_offset_calibration(this);
	}
	return count;
}

#ifdef CONFIG_CAPSENSE_HEADSET_STATE
static ssize_t capsense_headset_store(struct class *class,
				      struct class_attribute *attr,
				      const char *buf, size_t count)
{
	psx93XX_t this = global_sx937x;
	psx937x_platform_data_t pdata;
	const struct smtc_reg_data *regs;
	u32 reg = 0;
	int i;

	if (!count)
		return -EINVAL;
	if (!(pdata = sx937x_get_pdata(this)))
		return -ENODEV;

	if (sysfs_streq(buf, "1")) {
		LOG_INFO("headset in, %d regs", pdata->headset_operate_reg_num);
		regs = pdata->headset_operate_reg;
	} else if (sysfs_streq(buf, "0")) {
		LOG_INFO("headset out, %d regs", pdata->headset_operate_reg_num);
		regs = pdata->headset_operate_reg_bck;
	} else {
		return count;
	}

	sx937x_write_reg_table(this, regs, pdata->headset_operate_reg_num);
	for (i = 0; i < pdata->headset_operate_reg_num; i++)
		LOG_INFO("set reg 0x%x = 0x%x", regs[i].reg, regs[i].val);

	if (!sx937x_read_reg(this, SX937X_GENERAL_SETUP, &reg) && (reg & 0xFF))
		manual_offset_calibration(this);

	return count;
}
#endif

static ssize_t capsense_raw_data_show(struct class *class,
				      struct class_attribute *attr, char *buf)
{
	psx93XX_t this = global_sx937x;
	struct sx937x_phase_sample sample;
	char *p = buf;
	size_t remain;
	u8 csx;

	if (!this)
		return 0;

	for (csx = 0; csx < SX937X_NUM_PHASES; csx++) {
		remain = PAGE_SIZE - (size_t)(p - buf);
		if (remain == 0)
			break;
		if (sx937x_read_phase_sample(this, csx, &sample)) {
			p += scnprintf(p, remain, "PH=%d read failed\n", csx);
			continue;
		}
		p += scnprintf(p, remain,
			       "PH= %d Useful = %d Average = %d DIFF = %d "
			       "Offset = %d\n",
			       csx, sample.useful, sample.average,
			       sample.diff, sample.offset);
	}
	return (ssize_t)(p - buf);
}


static struct class_attribute class_attr_reset =
	__ATTR(reset, 0660, NULL, capsense_reset_store);
#ifdef CONFIG_CAPSENSE_HEADSET_STATE
static struct class_attribute class_attr_headset =
	__ATTR(headset, 0660, NULL, capsense_headset_store);
#endif
static struct class_attribute class_attr_raw_data =
	__ATTR(raw_data, 0660, capsense_raw_data_show, NULL);

static struct attribute *capsense_class_attrs[] = {
	&class_attr_reset.attr,
#ifdef CONFIG_CAPSENSE_HEADSET_STATE
	&class_attr_headset.attr,
#endif
	&class_attr_raw_data.attr,
	NULL,
};
ATTRIBUTE_GROUPS(capsense_class);

struct class capsense_class = {
	.name		= "capsense",
	.owner		= THIS_MODULE,
	.class_groups	= capsense_class_groups,
};

/* --- Device-tree parsing --- */
static const char *get_dsi_display_name(void)
{
	static char display[64];
	const char *bootargs;
	const char *start;
	const char *end;
	struct device_node *np;
	size_t len;

	if (display[0])
		return display;

	np = of_find_node_by_path("/chosen");
	if (!np)
		return NULL;

	if (of_property_read_string(np, "bootargs", &bootargs))
		goto out;

	start = strstr(bootargs, "msm_drm.dsi_display0=");
	if (start) {
		start += strlen("msm_drm.dsi_display0=");
		end = strpbrk(start, " \t\n");
		if (!end)
			end = start + strlen(start);
		len = min_t(size_t, end - start, sizeof(display) - 1);
		memcpy(display, start, len);
		display[len] = '\0';
	}

out:
	of_node_put(np);
	return display[0] ? display : NULL;
}

/* Reads an array of {register, value} pairs from DT.
 * Returns 0 on success, 1 if the property is absent, negative on error.
 */
static int sx937x_dt_read_regs(struct device *dev, const char *prop,
			       int *num_regs, struct smtc_reg_data **regs)
{
	struct device_node *node = dev->of_node;
	int byte_len;
	int rc;

	*num_regs = 0;
	*regs = NULL;

	if (!node || !of_find_property(node, prop, &byte_len))
		return 1;
	if (byte_len <= 0 || byte_len % sizeof(struct smtc_reg_data))
		return -EINVAL;

	*regs = devm_kzalloc(dev, byte_len, GFP_KERNEL);
	if (!*regs)
		return -ENOMEM;

	*num_regs = byte_len / sizeof(struct smtc_reg_data);
	rc = of_property_read_u32_array(node, prop, (u32 *)*regs,
					byte_len / sizeof(u32));
	if (rc) {
		LOG_ERR("could not read %s (%d)", prop, rc);
		*regs = NULL;
		*num_regs = 0;
		return rc;
	}
	return 0;
}

#ifdef CONFIG_CAPSENSE_FLIP_CAL
static bool parse_flip_dt_params(struct sx937x_platform_data *pdata,
				 struct device *dev)
{
	if (of_property_read_u32(dev->of_node, "flip-gpio-when-open",
				 &pdata->phone_flip_open_val))
		return false;
	if (sx937x_dt_read_regs(dev, "flip-open-regs",
				&pdata->num_flip_open_regs,
				&pdata->flip_open_regs) <= 0)
		return false;
	if (sx937x_dt_read_regs(dev, "flip-closed-regs",
				&pdata->num_flip_closed_regs,
				&pdata->flip_closed_regs) <= 0)
		return false;

	LOG_INFO("parsed flip open/close regs");
	return true;
}
#endif

static int sx937x_parse_dt(struct sx937x_platform_data *pdata,
			   struct device *dev)
{
	struct device_node *dNode = dev->of_node;
	const char *reg_group_name = "Semtech,reg-init";
	const char *panel_name;
	const char *current_dsi;
	enum of_gpio_flags flags;
	int support_panel_num;
	int ref_phases[3];
	int *ref_fields[3];
	static const char *const ref_props[3] = {
		"Semtech,ref-phases-a",
		"Semtech,ref-phases-b",
		"Semtech,ref-phases-c",
	};
	u32 tmp;
	int i;
	int rc;

	if (!dNode)
		return -ENODEV;

	tmp = SX937X_POWER_SUPPLY_TYPE_PMIC_LDO;
	(void)of_property_read_u32(dNode, "Semtech,power-supply-type", &tmp);
	if (tmp >= SX937X_POWER_SUPPLY_TYPE_EXTERNAL_LDO + 1) {
		LOG_ERR("invalid power-supply-type %u", tmp);
		return -EINVAL;
	}
	pdata->power_supply_type = (enum sx937x_power_supply_type)tmp;

	switch (pdata->power_supply_type) {
	case SX937X_POWER_SUPPLY_TYPE_PMIC_LDO:
	case SX937X_POWER_SUPPLY_TYPE_ALWAYS_ON:
		break;
	case SX937X_POWER_SUPPLY_TYPE_EXTERNAL_LDO:
		pdata->eldo_gpio = of_get_named_gpio_flags(dNode,
					"Semtech,eldo-gpio", 0, &flags);
		if (!gpio_is_valid(pdata->eldo_gpio)) {
			LOG_ERR("invalid eLDO gpio %d", pdata->eldo_gpio);
			return -ENODEV;
		}
		LOG_INFO("eLDO gpio %d", pdata->eldo_gpio);
		break;
	}

	pdata->irq_gpio = of_get_named_gpio_flags(dNode,
					"Semtech,nirq-gpio", 0, &flags);
	irq_gpio_num = pdata->irq_gpio;
	if (!gpio_is_valid(pdata->irq_gpio)) {
		LOG_ERR("invalid irq gpio %d", pdata->irq_gpio);
		return -ENODEV;
	}

	(void)of_property_read_u32(dNode, "Semtech,button-flag",
				   &pdata->button_used_flag);
	LOG_INFO("button flag 0x%x", pdata->button_used_flag);

	ref_fields[0] = &pdata->ref_phase_a;
	ref_fields[1] = &pdata->ref_phase_b;
	ref_fields[2] = &pdata->ref_phase_c;
	for (i = 0; i < 3; i++) {
		rc = of_property_read_u32(dNode, ref_props[i], &tmp);
		if (rc) {
			LOG_ERR("missing %s", ref_props[i]);
			return -ENODEV;
		}
		/* DT uses 0xff to mean "not used". */
		ref_phases[i] = (tmp == 0xff) ? -1 : (int)tmp;
		if (ref_phases[i] >= SX937X_NUM_PHASES)
			ref_phases[i] = -1;
		*ref_fields[i] = ref_phases[i];
	}
	LOG_INFO("ref phases a=%d b=%d c=%d",
		 pdata->ref_phase_a, pdata->ref_phase_b, pdata->ref_phase_c);

	if (!of_property_read_u32(dNode, "support-panel-num",
				  &support_panel_num) && support_panel_num > 0) {
		current_dsi = get_dsi_display_name();
		for (i = 0; i < support_panel_num; i++) {
			if (of_property_read_string_index(dNode,
					"support-panel-names", i, &panel_name))
				return -ENODEV;
			if (current_dsi && strstr(current_dsi, panel_name)) {
				if (of_property_read_string_index(dNode,
						"reg-groups-names", i,
						&reg_group_name))
					return -ENODEV;
				LOG_INFO("panel %s -> reg group %s",
					 panel_name, reg_group_name);
				break;
			}
		}
	}

	rc = sx937x_dt_read_regs(dev, reg_group_name,
				 &pdata->i2c_reg_num, &pdata->pi2c_reg);
	if (rc < 0)
		return rc;
	if (pdata->i2c_reg_num > SX937X_MAX_REG_INIT) {
		LOG_ERR("too many init registers (%d)", pdata->i2c_reg_num);
		return -EINVAL;
	}

#ifdef CONFIG_CAPSENSE_HEADSET_STATE
	rc = sx937x_dt_read_regs(dev, "Semtech,headset-reg",
				 &pdata->headset_operate_reg_num,
				 &pdata->headset_operate_reg);
	if (rc < 0)
		return rc;
	if (rc == 0) {
		pdata->headset_operate_reg_bck =
			devm_kzalloc(dev, sizeof(struct smtc_reg_data) *
				 pdata->headset_operate_reg_num, GFP_KERNEL);
		if (!pdata->headset_operate_reg_bck)
			return -ENOMEM;
		/* Keep the register addresses; the values are snapshotted from
		 * the hardware in sx937x_reg_init().
		 */
		memcpy(pdata->headset_operate_reg_bck,
		       pdata->headset_operate_reg,
		       sizeof(struct smtc_reg_data) *
		       pdata->headset_operate_reg_num);
	}
	LOG_INFO("%d headset registers", pdata->headset_operate_reg_num);
#endif

#ifdef CONFIG_CAPSENSE_FLIP_CAL
	pdata->phone_flip_update_regs = parse_flip_dt_params(pdata, dev);
#endif

	pdata->reinit_on_i2c_failure =
		of_property_read_bool(dNode, "reinit-on-i2c-failure");

	LOG_INFO("parse_dt complete (irq gpio %d)", pdata->irq_gpio);
	return 0;
}

/* --- Power and GPIO --- */
static int sx937x_power_on(psx937x_platform_data_t pdata, struct device *dev)
{
	int err;

	/* The sysfs reg handlers also call this; do not request the same
	 * regulator/GPIO twice (the second gpio_request would return -EBUSY).
	 */
	if (pdata->cap_vdd_en || pdata->eldo_vdd_en)
		return 0;

	switch (pdata->power_supply_type) {
	case SX937X_POWER_SUPPLY_TYPE_PMIC_LDO:
		pdata->cap_vdd = regulator_get(dev, "cap_vdd");
		if (IS_ERR(pdata->cap_vdd)) {
			err = PTR_ERR(pdata->cap_vdd);
			pdata->cap_vdd = NULL;
			if (err == -EPROBE_DEFER)
				return err;
			LOG_INFO("no cap_vdd regulator; assuming always on");
			break;
		}
		err = regulator_enable(pdata->cap_vdd);
		if (err) {
			regulator_put(pdata->cap_vdd);
			pdata->cap_vdd = NULL;
			LOG_ERR("failed to enable regulator (%d)", err);
			return err;
		}
		pdata->cap_vdd_en = true;
		LOG_INFO("cap_vdd is %s",
			 regulator_is_enabled(pdata->cap_vdd) ? "on" : "off");
		msleep(10);
		break;

	case SX937X_POWER_SUPPLY_TYPE_ALWAYS_ON:
		LOG_INFO("using always-on power supply");
		break;

	case SX937X_POWER_SUPPLY_TYPE_EXTERNAL_LDO:
		err = gpio_request(pdata->eldo_gpio, "sx937x_eldo_gpio");
		if (err) {
			LOG_ERR("eLDO gpio request failed (%d)", err);
			return err;
		}
		err = gpio_direction_output(pdata->eldo_gpio, 1);
		if (err) {
			gpio_free(pdata->eldo_gpio);
			LOG_ERR("failed to enable eLDO (%d)", err);
			return err;
		}
		pdata->eldo_vdd_en = true;
		msleep(20);
		break;

	default:
		return -EINVAL;
	}
	return 0;
}

static void sx937x_power_off(psx937x_platform_data_t pdata)
{
	if (pdata->cap_vdd_en) {
		regulator_disable(pdata->cap_vdd);
		regulator_put(pdata->cap_vdd);
		pdata->cap_vdd = NULL;
		pdata->cap_vdd_en = false;
	}
	if (pdata->eldo_vdd_en) {
		gpio_direction_output(pdata->eldo_gpio, 0);
		gpio_free(pdata->eldo_gpio);
		pdata->eldo_vdd_en = false;
	}
}

static int sx937x_init_platform_hw(struct i2c_client *client)
{
	psx93XX_t this = i2c_get_clientdata(client);
	psx937x_platform_data_t pdata;
	int rc;

	if (!(pdata = sx937x_get_pdata(this)))
		return -EINVAL;

	if (!gpio_is_valid(pdata->irq_gpio)) {
		LOG_ERR("invalid irq gpio (init)");
		return -ENODEV;
	}

	rc = gpio_request(pdata->irq_gpio, "sx937x_irq_gpio");
	if (rc) {
		LOG_ERR("irq gpio request failed (%d)", rc);
		return rc;
	}
	rc = gpio_direction_input(pdata->irq_gpio);
	if (rc) {
		gpio_free(pdata->irq_gpio);
		LOG_ERR("irq gpio direction failed (%d)", rc);
		return rc;
	}

	this->irq = client->irq = gpio_to_irq(pdata->irq_gpio);
	if (this->irq < 0) {
		gpio_free(pdata->irq_gpio);
		LOG_ERR("gpio_to_irq failed (%d)", this->irq);
		return this->irq;
	}
	return 0;
}

static void sx937x_exit_platform_hw(struct i2c_client *client)
{
	psx93XX_t this = i2c_get_clientdata(client);
	psx937x_platform_data_t pdata;

	if (!(pdata = sx937x_get_pdata(this)))
		return;
	if (gpio_is_valid(pdata->irq_gpio))
		gpio_free(pdata->irq_gpio);
}

/* --- Sensor enable / notifiers --- */
static int sx937x_set_phase_enable(psx93XX_t this, bool enable)
{
	u32 reg;
	int ret;

	ret = sx937x_read_reg(this, SX937X_GENERAL_SETUP, &reg);
	if (ret)
		return ret;

	if (enable)
		reg |= SX937X_PHASE_ENABLE_MASK;
	else
		reg &= ~SX937X_PHASE_ENABLE_MASK;

	return sx937x_write_reg(this, SX937X_GENERAL_SETUP, reg);
}

static int capsensor_set_enable(struct sensors_classdev *sensors_cdev,
				unsigned int enable)
{
	psx93XX_t this = global_sx937x;
	struct _buttonInfo *buttons;
	pbuttonInformation_t btn_info;
	int i;
	int found = -1;
	bool any_enabled;
	bool update_hw = false;
	int ret;

	btn_info = sx937x_get_button_info(this);
	if (!btn_info || !(buttons = btn_info->buttons))
		return -ENODEV;

	if (enable > 1) {
		LOG_ERR("unknown enable value %u", enable);
		return -EINVAL;
	}

	mutex_lock(&this->state_lock);
	for (i = 0; i < ARRAY_SIZE(psmtcButtons); i++) {
		if (!strcmp(sensors_cdev->name, psmtcButtons[i].name)) {
			found = i;
			break;
		}
	}
	if (found < 0) {
		mutex_unlock(&this->state_lock);
		return -ENODEV;
	}

	LOG_INFO("%s sensor %s", enable ? "enable" : "disable",
		 sensors_cdev->name);

	if (enable && !buttons[found].enabled) {
		buttons[found].enabled = true;
		sx937x_report_button_state(&buttons[found],
					   SX937X_BUTTON_IDLE, 0);
		update_hw = true;
	} else if (!enable && buttons[found].enabled) {
		buttons[found].enabled = false;
		/* Report the out-of-range value before the sensor is disabled. */
		if (buttons[found].input_dev) {
			input_report_abs(buttons[found].input_dev,
					 ABS_DISTANCE, -1);
			input_sync(buttons[found].input_dev);
		}
		buttons[found].state = SX937X_BUTTON_IDLE;
		update_hw = true;
	}

	any_enabled = false;
	for (i = 0; i < ARRAY_SIZE(psmtcButtons); i++) {
		if (buttons[i].enabled) {
			any_enabled = true;
			break;
		}
	}
	mutex_unlock(&this->state_lock);

	if (!update_hw)
		return 0;

	/* The hardware enables all phases as a group; individual channels are
	 * gated in software by button->enabled above.
	 */
	ret = sx937x_set_phase_enable(this, any_enabled);
	if (ret)
		return ret;
	if (any_enabled)
		manual_offset_calibration(this);
	return 0;
}

#ifdef SX937X_HAS_CAL_WORK
static void sx937x_calibration_work(struct work_struct *work)
{
	psx93XX_t this = global_sx937x;
	u32 reg = 0;

	if (!this)
		return;
	if (!sx937x_read_reg(this, SX937X_GENERAL_SETUP, &reg) &&
	    (reg & SX937X_PHASE_ENABLE_MASK)) {
		LOG_DBG("force calibration");
		manual_offset_calibration(this);
	}
}
#endif

#ifdef CONFIG_CAPSENSE_USB_CAL
static int ps_get_state(struct power_supply *psy, bool *present)
{
	union power_supply_propval pval = { 0 };
	int retval;

	if (!psy || !psy->desc || !present)
		return -EINVAL;

#ifdef CONFIG_USE_POWER_SUPPLY_ONLINE
	retval = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &pval);
#else
	retval = power_supply_get_property(psy, POWER_SUPPLY_PROP_PRESENT, &pval);
#endif
	if (retval) {
		LOG_DBG("%s get property failed (%d)", psy->desc->name, retval);
		return retval;
	}

	*present = !!pval.intval;
	LOG_DBG("%s is %s", psy->desc->name,
#ifdef CONFIG_USE_POWER_SUPPLY_ONLINE
		*present ? "online" : "not online");
#else
		*present ? "present" : "not present");
#endif
	return 0;
}

static int ps_notify_callback(struct notifier_block *self,
			      unsigned long event, void *p)
{
	struct sx937x_platform_data *data =
		container_of(self, struct sx937x_platform_data, ps_notif);
	struct power_supply *psy = p;
	bool present;
	int retval;

	if (!psy || !psy->desc || !psy->desc->name || !data)
		return 0;

	if (event != PSY_EVENT_PROP_CHANGED)
		return 0;

	if (!strncmp(psy->desc->name, "usb", sizeof("usb")) &&
	    psy->desc->get_property) {
		retval = ps_get_state(psy, &present);
		if (retval)
			return retval;
		if (event == PSY_EVENT_PROP_CHANGED &&
		    data->ps_is_present == present) {
			LOG_DBG("USB presence unchanged");
			return 0;
		}
		data->ps_is_present = present;
		schedule_work(&data->cal_work);
	}

#ifdef CONFIG_CAPSENSE_ATTACH_CAL
	if (!strncmp(psy->desc->name, "phone", sizeof("phone")) &&
	    psy->desc->get_property) {
		retval = ps_get_state(psy, &present);
		if (retval)
			return retval;
		if (data->phone_is_present != present) {
			data->phone_is_present = present;
			schedule_work(&data->cal_work);
		}
	}
#endif
	return 0;
}
#endif /* CONFIG_CAPSENSE_USB_CAL */

#ifdef CONFIG_CAPSENSE_FLIP_CAL
static void sx937x_update_flip_regs(struct sx937x_platform_data *data,
				    unsigned long state)
{
	if (!data->phone_flip_update_regs)
		return;

	if (state == data->phone_flip_open_val) {
		LOG_DBG("writing %d regs on flip open",
			data->num_flip_open_regs);
		sx937x_write_reg_table(global_sx937x, data->flip_open_regs,
				       data->num_flip_open_regs);
	} else {
		LOG_DBG("writing %d regs on flip close",
			data->num_flip_closed_regs);
		sx937x_write_reg_table(global_sx937x, data->flip_closed_regs,
				       data->num_flip_closed_regs);
	}
}

static int flip_notify_callback(struct notifier_block *self,
				unsigned long state, void *p)
{
	struct sx937x_platform_data *data =
		container_of(self, struct sx937x_platform_data, flip_notif);
	struct extcon_dev *edev = p;

	if (data->ext_flip_det == edev && data->phone_flip_state != state) {
		sx937x_update_flip_regs(data, state);
		data->phone_flip_state = state;
		schedule_work(&data->cal_work);
	}
	return 0;
}
#endif /* CONFIG_CAPSENSE_FLIP_CAL */

/* --- Register/unregister --- */
static void sx937x_unregister_buttons(psx937x_t pDevice)
{
	struct _buttonInfo *button;
	int i;

	if (!pDevice || !pDevice->pbuttonInformation)
		return;

	for (i = 0; i < pDevice->pbuttonInformation->buttonSize; i++) {
		button = &pDevice->pbuttonInformation->buttons[i];
		if (button->sensors_registered) {
			sensors_classdev_unregister(&button->sensors_capsensor_cdev);
			button->sensors_registered = false;
		}
		if (button->input_dev) {
			input_unregister_device(button->input_dev);
			button->input_dev = NULL;
		}
		button->enabled = false;
		button->used = false;
	}
}

static void sx937x_unregister_notifiers(psx937x_platform_data_t pdata)
{
	if (!pdata)
		return;

#ifdef CONFIG_CAPSENSE_USB_CAL
	if (pdata->ps_notif_registered) {
		power_supply_unreg_notifier(&pdata->ps_notif);
		pdata->ps_notif_registered = false;
	}
	if (pdata->usb_psy) {
		power_supply_put(pdata->usb_psy);
		pdata->usb_psy = NULL;
	}
#endif
#ifdef CONFIG_CAPSENSE_FLIP_CAL
	if (pdata->flip_notif_registered) {
		extcon_unregister_notifier(pdata->ext_flip_det,
					   EXTCON_MECHANICAL,
					   &pdata->flip_notif);
		pdata->flip_notif_registered = false;
	}
	pdata->ext_flip_det = NULL;
#endif
#ifdef SX937X_HAS_CAL_WORK
	cancel_work_sync(&pdata->cal_work);
#endif
}

static int sx937x_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct i2c_adapter *adapter = to_i2c_adapter(client->dev.parent);
	psx93XX_t this;
	psx937x_t pDevice;
	psx937x_platform_data_t pdata;
	struct totalButtonInformation *btn_info;
	struct _buttonInfo *button;
#ifdef CONFIG_CAPSENSE_USB_CAL
	struct power_supply *psy;
#endif
	int i;
	int err;
	bool irq_requested = false;

	LOG_INFO("probe");

	if (!i2c_check_functionality(adapter, I2C_FUNC_I2C)) {
		LOG_ERR("I2C functionality check failed");
		return -EIO;
	}

	this = devm_kzalloc(&client->dev, sizeof(*this), GFP_KERNEL);
	if (!this)
		return -ENOMEM;
	mutex_init(&this->i2c_lock);
	mutex_init(&this->state_lock);

	this->bus = client;
	i2c_set_clientdata(client, this);
	this->pdev = &client->dev;

	btn_info = devm_kzalloc(&client->dev, sizeof(*btn_info), GFP_KERNEL);
	if (!btn_info)
		return -ENOMEM;
	btn_info->buttons = psmtcButtons;
	btn_info->buttonSize = ARRAY_SIZE(psmtcButtons);

	pdata = devm_kzalloc(&client->dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;
	pdata->get_is_nirq_low = sx937x_get_nirq_state;
	pdata->pbuttonInformation = btn_info;
	pdata->init_platform_hw = sx937x_init_platform_hw;
	pdata->exit_platform_hw = sx937x_exit_platform_hw;
	client->dev.platform_data = pdata;

	pDevice = devm_kzalloc(&client->dev, sizeof(*pDevice), GFP_KERNEL);
	if (!pDevice)
		return -ENOMEM;
	this->pDevice = pDevice;
	pDevice->hw = pdata;
	pDevice->pbuttonInformation = btn_info;

	err = sx937x_parse_dt(pdata, &client->dev);
	if (err) {
		LOG_ERR("DT parsing failed (%d)", err);
		goto out;
	}

	err = sx937x_power_on(pdata, &client->dev);
	if (err)
		goto out;

	/* Request the IRQ GPIO before the hardware check so the NIRQ-stuck
	 * test is actually exercised at probe time.
	 */
	err = pdata->init_platform_hw(client);
	if (err)
		goto err_power;

	this->init = initialize;
	this->refreshStatus = read_regStat;
	this->get_nirq_low = pdata->get_is_nirq_low;
	this->useIrqTimer = 0;

	this->statusFunc[0] = NULL;		/* TXEN_STAT */
	this->statusFunc[1] = NULL;		/* unused */
	this->statusFunc[2] = touchProcess;	/* body/prox */
	this->statusFunc[3] = read_rawData;	/* CONV_STAT */
	this->statusFunc[4] = touchProcess;	/* COMP_STAT */
	this->statusFunc[5] = touchProcess;	/* RELEASE_STAT */
	this->statusFunc[6] = touchProcess;	/* TOUCH_STAT */
	this->statusFunc[7] = NULL;		/* RESET_STAT */

	err = sx937x_hardware_check(this);
	if (err) {
		LOG_ERR("hardware check failed (%d)", err);
		if (err > 0)	/* failStatusCode is positive; probe needs -errno */
			err = -ENODEV;
		goto err_hw;
	}

	/* Sysfs handlers use this pointer; publish it before the class (and
	 * therefore its attributes) become visible.
	 */
	global_sx937x = this;

	for (i = 0; i < btn_info->buttonSize; i++) {
		if (!(pdata->button_used_flag & (1U << i)))
			continue;

		button = &btn_info->buttons[i];
		button->used = true;
		button->state = SX937X_BUTTON_IDLE;
		button->input_dev = input_allocate_device();
		if (!button->input_dev) {
			err = -ENOMEM;
			goto err_inputs;
		}
		button->input_dev->name = button->name;
		__set_bit(EV_ABS, button->input_dev->evbit);
		input_set_abs_params(button->input_dev, ABS_DISTANCE,
				     -1, 100, 0, 0);

		err = input_register_device(button->input_dev);
		if (err) {
			input_free_device(button->input_dev);
			button->input_dev = NULL;
			button->used = false;
			goto err_inputs;
		}
		/* Report an unused value; the first real value comes after
		 * the sensor is enabled through the sensors framework.
		 */
		input_report_abs(button->input_dev, ABS_DISTANCE, -1);
		input_sync(button->input_dev);

		button->sensors_capsensor_cdev.sensors_enable = capsensor_set_enable;
		button->sensors_capsensor_cdev.sensors_poll_delay = NULL;
		button->sensors_capsensor_cdev.name = button->name;
		button->sensors_capsensor_cdev.vendor = "semtech";
		button->sensors_capsensor_cdev.version = 1;
		button->sensors_capsensor_cdev.type = SENSOR_TYPE_MOTO_CAPSENSE;
		button->sensors_capsensor_cdev.max_range = "5";
		button->sensors_capsensor_cdev.resolution = "5.0";
		button->sensors_capsensor_cdev.sensor_power = "3";
		button->sensors_capsensor_cdev.min_delay = 0;
		button->sensors_capsensor_cdev.fifo_reserved_event_count = 0;
		button->sensors_capsensor_cdev.fifo_max_event_count = 0;
		button->sensors_capsensor_cdev.delay_msec = 100;
		button->sensors_capsensor_cdev.enabled = 0;
		button->enabled = false;

		err = sensors_classdev_register(&button->input_dev->dev,
						&button->sensors_capsensor_cdev);
		if (err)
			LOG_ERR("failed to register sensor %d (%d)", i, err);
		else
			button->sensors_registered = true;
	}

	err = class_register(&capsense_class);
	if (err) {
		LOG_ERR("class_register failed (%d)", err);
		goto err_inputs;
	}
	this->class_registered = true;
	kobject_uevent(&capsense_class.p->subsys.kobj, KOBJ_CHANGE);

#ifdef CONFIG_CAPSENSE_USB_CAL
#ifdef SX937X_HAS_CAL_WORK
	INIT_WORK(&pdata->cal_work, sx937x_calibration_work);
#endif
	pdata->ps_notif.notifier_call = ps_notify_callback;
	err = power_supply_reg_notifier(&pdata->ps_notif);
	if (err)
		LOG_ERR("power_supply_reg_notifier failed (%d)", err);
	else
		pdata->ps_notif_registered = true;

	psy = power_supply_get_by_name("usb");
	if (psy) {
		pdata->usb_psy = psy;
		err = ps_get_state(psy, &pdata->ps_is_present);
		if (err)
			LOG_ERR("ps_get_state failed (%d)", err);
	}
#endif
#ifdef CONFIG_CAPSENSE_FLIP_CAL
#ifndef CONFIG_CAPSENSE_USB_CAL
	INIT_WORK(&pdata->cal_work, sx937x_calibration_work);
#endif
	if (of_property_read_bool(client->dev.of_node, "extcon")) {
		pdata->flip_notif.notifier_call = flip_notify_callback;
		pdata->ext_flip_det = extcon_get_edev_by_phandle(&client->dev, 0);
		if (IS_ERR(pdata->ext_flip_det)) {
			pdata->ext_flip_det = NULL;
			LOG_ERR("failed to get extcon flip device");
		} else if (extcon_register_notifier(pdata->ext_flip_det,
					EXTCON_MECHANICAL,
					&pdata->flip_notif)) {
			LOG_ERR("failed to register extcon notifier");
		} else {
			pdata->flip_notif_registered = true;
			pdata->phone_flip_state =
				extcon_get_state(pdata->ext_flip_det,
						 EXTCON_MECHANICAL);
			sx937x_update_flip_regs(pdata, pdata->phone_flip_state);
		}
	} else {
		LOG_ERR("extcon property missing from DT");
	}
#endif

	err = sx93XX_IRQ_init(this);
	if (err)
		goto err_notifiers;
	irq_requested = true;

	err = this->init(this);
	if (err)
		goto err_irq;

	if (pdata->reinit_on_i2c_failure) {
		INIT_DELAYED_WORK(&this->i2c_watchdog_work,
				  sx937x_i2c_watchdog_work);
		schedule_delayed_work(&this->i2c_watchdog_work,
			msecs_to_jiffies(SX937X_I2C_WATCHDOG_TIME));
	}

	LOG_INFO("probe done");
	return 0;

err_irq:
	if (irq_requested)
		free_irq(this->irq, this);
err_notifiers:
	sx937x_unregister_notifiers(pdata);
	if (this->class_registered)
		class_unregister(&capsense_class);
err_inputs:
	sx937x_unregister_buttons(pDevice);
	global_sx937x = NULL;
err_hw:
	if (pdata->exit_platform_hw)
		pdata->exit_platform_hw(client);
err_power:
	sx937x_power_off(pdata);
out:
	return err;
}

static int sx937x_remove(struct i2c_client *client)
{
	psx93XX_t this = i2c_get_clientdata(client);
	psx937x_t pDevice;
	psx937x_platform_data_t pdata;

	if (!this)
		return 0;

	pDevice = this->pDevice;
	pdata = sx937x_get_pdata(this);

	/* Free the IRQ first: the handler is what schedules dworker, so
	 * cancelling before free_irq leaves a window for a new interrupt to
	 * re-arm the work item after the cancel.
	 */
	free_irq(this->irq, this);
	cancel_delayed_work_sync(&this->dworker);
	if (pdata && pdata->reinit_on_i2c_failure)
		cancel_delayed_work_sync(&this->i2c_watchdog_work);

	if (this->class_registered)
		class_unregister(&capsense_class);

	sx937x_unregister_notifiers(pdata);
	if (pdata && pdata->exit_platform_hw)
		pdata->exit_platform_hw(client);
	if (pdata)
		sx937x_power_off(pdata);

	sx937x_unregister_buttons(pDevice);
	global_sx937x = NULL;
	return 0;
}

/* --- Power management --- */
#ifdef CONFIG_PM
static int sx937x_suspend(struct device *dev)
{
	psx93XX_t this = dev_get_drvdata(dev);
	psx937x_platform_data_t pdata;

	if (!this)
		return 0;

	/* Set the flag before cancelling: a work item that is already running
	 * then sees suspended and will not reschedule itself.
	 */
	this->suspended = 1;
	pdata = sx937x_get_pdata(this);
	if (pdata && pdata->reinit_on_i2c_failure)
		cancel_delayed_work_sync(&this->i2c_watchdog_work);

	sx937x_write_reg(this, SX937X_COMMAND, SX937X_ENTER_CONTROL);
	disable_irq(this->irq);
	return 0;
}

static int sx937x_resume(struct device *dev)
{
	psx93XX_t this = dev_get_drvdata(dev);
	psx937x_platform_data_t pdata;

	if (!this)
		return 0;

	sx937x_write_reg(this, SX937X_COMMAND, SX937X_EXIT_CONTROL);
	enable_irq(this->irq);
	sx93XX_schedule_work(this, 0);
	this->suspended = 0;

	pdata = sx937x_get_pdata(this);
	if (pdata && pdata->reinit_on_i2c_failure)
		schedule_delayed_work(&this->i2c_watchdog_work,
			msecs_to_jiffies(SX937X_I2C_WATCHDOG_TIME_ERR));
	return 0;
}
#else
#define sx937x_suspend	NULL
#define sx937x_resume	NULL
#endif /* CONFIG_PM */

static struct i2c_device_id sx937x_idtable[] = {
	{ DRIVER_NAME, 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, sx937x_idtable);

#ifdef CONFIG_OF
static struct of_device_id sx937x_match_table[] = {
	{ .compatible = "Semtech,sx937x", },
	{ },
};
#else
#define sx937x_match_table NULL
#endif

static const struct dev_pm_ops sx937x_pm_ops = {
	.suspend = sx937x_suspend,
	.resume = sx937x_resume,
};

static struct i2c_driver sx937x_driver = {
	.driver = {
		.owner		= THIS_MODULE,
		.name		= DRIVER_NAME,
		.of_match_table	= sx937x_match_table,
		.pm		= &sx937x_pm_ops,
	},
	.id_table	= sx937x_idtable,
	.probe		= sx937x_probe,
	.remove		= sx937x_remove,
};

static int __init sx937x_I2C_init(void)
{
	return i2c_add_driver(&sx937x_driver);
}

static void __exit sx937x_I2C_exit(void)
{
	i2c_del_driver(&sx937x_driver);
}

module_init(sx937x_I2C_init);
module_exit(sx937x_I2C_exit);

MODULE_AUTHOR("Semtech Corp. (http://www.semtech.com/)");
MODULE_DESCRIPTION("SX937x Capacitive Proximity Controller Driver");
MODULE_LICENSE("GPL");
MODULE_VERSION("2");

/* --- Interrupt / work / watchdog --- */
static void sx93XX_schedule_work(psx93XX_t this, unsigned long delay)
{
	unsigned long flags;

	if (!this) {
		LOG_ERR("schedule_work with NULL device");
		return;
	}

	LOG_DBG("schedule work");
	spin_lock_irqsave(&this->lock, flags);
	cancel_delayed_work(&this->dworker);
	schedule_delayed_work(&this->dworker, delay);
	spin_unlock_irqrestore(&this->lock, flags);
}

static irqreturn_t sx93XX_irq(int irq, void *pvoid)
{
	psx93XX_t this = pvoid;

	if (!this)
		return IRQ_NONE;
	if (!this->get_nirq_low || this->get_nirq_low()) {
		sx93XX_schedule_work(this, 0);
	} else {
		LOG_DBG("NIRQ high, ignoring");
	}
	return IRQ_HANDLED;
}

static void sx93XX_worker_func(struct work_struct *work)
{
	psx93XX_t this = container_of(work, sx93XX_t, dworker.work);
	bool nirq_low = false;
	int status;
	int bit;

	if (!this) {
		LOG_ERR("worker with NULL device");
		return;
	}

	if (unlikely(this->useIrqTimer) &&
	    (!this->get_nirq_low || this->get_nirq_low()))
		nirq_low = true;

	status = this->refreshStatus(this);
	LOG_DBG("status=%d useIrqTimer=%d", status, this->useIrqTimer);

	for (bit = 0; bit < MAX_NUM_STATUS_BITS; bit++) {
		if ((status & BIT(bit)) && this->statusFunc[bit])
			this->statusFunc[bit](this);
	}

	if (unlikely(this->useIrqTimer && nirq_low))
		sx93XX_schedule_work(this,
			msecs_to_jiffies(this->irqTimeout));
}

int sx93XX_IRQ_init(psx93XX_t this)
{
	int err;

	if (!this || !this->pDevice || !this->pdev)
		return -EINVAL;

	spin_lock_init(&this->lock);
	INIT_DELAYED_WORK(&this->dworker, sx93XX_worker_func);

	err = request_irq(this->irq, sx93XX_irq, IRQF_TRIGGER_FALLING,
			  this->pdev->driver->name, this);
	if (err) {
		LOG_ERR("request_irq(%d) failed (%d)", this->irq, err);
		return err;
	}

	LOG_INFO("registered irq %d", this->irq);
	return 0;
}

/* Read the device every 10 seconds; on repeated errors reset the chip. */
static void sx937x_i2c_watchdog_work(struct work_struct *work)
{
	psx93XX_t this = container_of(work, sx93XX_t, i2c_watchdog_work.work);
	u32 temp;
	int delay = SX937X_I2C_WATCHDOG_TIME;

	if (!this)
		return;

	if (!this->suspended) {
		if (sx937x_read_reg(this, SX937X_DEVICE_INFO, &temp)) {
			this->i2c_err_cnt++;
			LOG_ERR("watchdog error %d", this->i2c_err_cnt);
			delay = SX937X_I2C_WATCHDOG_TIME_ERR;
		} else {
			this->i2c_err_cnt = 0;
		}

		if (this->i2c_err_cnt >= 3) {
			this->i2c_err_cnt = 0;
			sx937x_reinitialize(this);
			delay = SX937X_I2C_WATCHDOG_TIME;
		}
	} else {
		LOG_DBG("watchdog deferred while suspended");
		return; /* resume restarts the watchdog */
	}

	schedule_delayed_work(&this->i2c_watchdog_work,
			      msecs_to_jiffies(delay));
}

static void sx937x_reinitialize(psx93XX_t this)
{
	psx937x_platform_data_t pdata;
	bool any_enabled = false;
	int i;

	if (!(pdata = sx937x_get_pdata(this)))
		return;
	if (!pdata->reinit_on_i2c_failure)
		return;
	if (!atomic_add_unless(&this->init_busy, 1, 1))
		return;

	disable_irq(this->irq);
	sx937x_reset_and_init(this);
#ifdef CONFIG_CAPSENSE_FLIP_CAL
	sx937x_update_flip_regs(pdata, pdata->phone_flip_state);
#endif
	enable_irq(this->irq);
	read_regStat(this);

	/* Restore phase enable if at least one channel is still on.  Take the
	 * lock only for the flag scan; the I2C write happens after unlocking.
	 */
	mutex_lock(&this->state_lock);
	for (i = 0; i < ARRAY_SIZE(psmtcButtons); i++) {
		if (psmtcButtons[i].enabled) {
			any_enabled = true;
			break;
		}
	}
	mutex_unlock(&this->state_lock);

	if (any_enabled)
		sx937x_set_phase_enable(this, true);

	manual_offset_calibration(this);
	atomic_set(&this->init_busy, 0);
	LOG_ERR("reinitialised, count %d", this->reset_count++);
}
