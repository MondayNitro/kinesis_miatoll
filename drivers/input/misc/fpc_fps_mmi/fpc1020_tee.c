/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * FPC1020 Fingerprint sensor driver.
 *
 * Copyright (c) 2015 Fingerprint Cards AB <tech@fingerprints.com>
 */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#ifdef SUPPORT_PIN_CTRL
#include <linux/pinctrl/consumer.h>
#endif
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/notifier.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

#define RESET_LOW_SLEEP_MIN_US		5000
#define RESET_LOW_SLEEP_MAX_US		(RESET_LOW_SLEEP_MIN_US + 100)
#define RESET_HIGH_SLEEP1_MIN_US	100
#define RESET_HIGH_SLEEP1_MAX_US	(RESET_HIGH_SLEEP1_MIN_US + 100)
#define RESET_HIGH_SLEEP2_MIN_US	5000
#define RESET_HIGH_SLEEP2_MAX_US	(RESET_HIGH_SLEEP2_MIN_US + 100)

#define POWER_ON_DELAY_MIN_US		11000
#define POWER_ON_DELAY_MAX_US		12000

#define MAX_UP_TIME			(1 * MSEC_PER_SEC)

#define FPS_STYPE			0xbeef

/* --- Global FPS notifier --- */
struct FPS_data {
	unsigned int enabled;		/* stype of active client, 0 = none */
	unsigned int state;
	atomic_t clients;
	struct mutex lock;
	struct blocking_notifier_head nhead;
};

/* Static storage: the exported FPS_* API has no device context, so a
 * devm-allocated object would leave callers holding a dangling pointer when
 * the device is removed.  The memory stays valid; FPS_init() publishes
 * fpsData on success and cleanup clears it, so calls outside that window
 * fail cleanly with -ENODEV.
 */
static struct FPS_data fps_data;
static struct FPS_data *fpsData;

static void FPS_init(struct device *dev)
{
	struct FPS_data *mdata = &fps_data;

	if (!dev)
		return;

	mutex_init(&mdata->lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&mdata->nhead);
	atomic_set(&mdata->clients, 0);
	mdata->enabled = 0;
	mdata->state = 0;

	fpsData = mdata;
	dev_dbg(dev, "FPS notifier data initialised\n");
}

int FPS_register_notifier(struct notifier_block *nb,
			  unsigned long stype, bool report)
{
	struct FPS_data *mdata = fpsData;
	int state;
	int error;

	if (!mdata || !nb)
		return -ENODEV;

	mutex_lock(&mdata->lock);
	error = blocking_notifier_chain_register(&mdata->nhead, nb);
	if (!error) {
		atomic_inc(&mdata->clients);
		mdata->enabled = (unsigned int)stype;
	}
	state = (int)mdata->state;
	mutex_unlock(&mdata->lock);

	if (error)
		return error;

	pr_info("FPS sensor %lu notifier enabled (%d clients)\n",
		stype, atomic_read(&mdata->clients));

	/* Send the current state on registration, outside the lock so a
	 * notifier callback may safely call back into the FPS API.
	 */
	if (report) {
		blocking_notifier_call_chain(&mdata->nhead, stype, &state);
		pr_debug("FPS reported state %d\n", state);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(FPS_register_notifier);

int FPS_unregister_notifier(struct notifier_block *nb, unsigned long stype)
{
	struct FPS_data *mdata = fpsData;
	int error;

	if (!mdata || !nb)
		return -ENODEV;

	mutex_lock(&mdata->lock);
	error = blocking_notifier_chain_unregister(&mdata->nhead, nb);
	if (!error && atomic_dec_and_test(&mdata->clients)) {
		mdata->enabled = 0;
		pr_info("FPS sensor %lu has no clients\n", stype);
	}
	mutex_unlock(&mdata->lock);

	pr_debug("FPS sensor %lu notifier unregistered\n", stype);
	return error;
}
EXPORT_SYMBOL_GPL(FPS_unregister_notifier);

void FPS_notify(unsigned long stype, int state)
{
	struct FPS_data *mdata = fpsData;
	int current_state = state;
	bool send = false;

	if (!mdata) {
		pr_err("FPS notifier not initialised yet\n");
		return;
	}

	mutex_lock(&mdata->lock);
	if (!mdata->enabled) {
		mutex_unlock(&mdata->lock);
		pr_debug("FPS notifier disabled\n");
		return;
	}

	if (mdata->state != (unsigned int)state) {
		mdata->state = (unsigned int)state;
		current_state = state;
		send = true;
	}
	mutex_unlock(&mdata->lock);

	if (send) {
		blocking_notifier_call_chain(&mdata->nhead, stype,
					     &current_state);
		pr_debug("FPS notification sent: %d\n", current_state);
	} else {
		pr_debug("FPS state unchanged (%d)\n", state);
	}
}
EXPORT_SYMBOL_GPL(FPS_notify);

/* --- Device data --- */
struct fpc1020_data {
	struct device *dev;
	bool sysfs_created;
	bool irq_requested;
#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
	struct device *class_dev;
	bool class_dev_created;
#endif
	int irq_gpio;
	int irq_num;
	unsigned int irq_cnt;
	int rst_gpio;
	int pwr_gpio;
	int power_enabled;

	unsigned int rgltr_ctrl_support;
	struct regulator *pwr_supply;
	int pwr_voltage_range[2];

	bool irq_wake_enabled;
#ifdef SUPPORT_PIN_CTRL
	struct pinctrl *pctrl;
	struct pinctrl_state *pctrl_irq_en;
	struct pinctrl_state *pctrl_vdd_on;
	struct pinctrl_state *pctrl_rst_hi;
	struct pinctrl_state *pctrl_rst_lo;
#endif
};

/* --- Power --- */
static bool fpc1020_delay_ctrl_disabled(struct fpc1020_data *fpc1020)
{
	return fpc1020->dev->of_node &&
	       of_property_read_bool(fpc1020->dev->of_node,
				     "delay-ctrl-support");
}

static int fpc1020_power_on(struct fpc1020_data *fpc1020)
{
	int rc = 0;

	if (!fpc1020)
		return -EINVAL;
	if (fpc1020->power_enabled)
		return 0;

	if (fpc1020->rgltr_ctrl_support &&
	    !IS_ERR_OR_NULL(fpc1020->pwr_supply)) {
		rc = regulator_enable(fpc1020->pwr_supply);
		if (rc) {
			dev_err(fpc1020->dev, "regulator_enable failed (%d)\n",
				rc);
			return rc;
		}
	}

	if (gpio_is_valid(fpc1020->pwr_gpio)) {
		rc = gpio_direction_output(fpc1020->pwr_gpio, 1);
		if (rc) {
			dev_err(fpc1020->dev, "pwr gpio enable failed (%d)\n",
				rc);
			if (fpc1020->rgltr_ctrl_support &&
			    !IS_ERR_OR_NULL(fpc1020->pwr_supply))
				regulator_disable(fpc1020->pwr_supply);
			return rc;
		}
	}

	fpc1020->power_enabled = 1;
	if ((fpc1020->rgltr_ctrl_support ||
	     gpio_is_valid(fpc1020->pwr_gpio)) &&
	    !fpc1020_delay_ctrl_disabled(fpc1020))
		usleep_range(POWER_ON_DELAY_MIN_US, POWER_ON_DELAY_MAX_US);

	return 0;
}

int fpc1020_power_off(struct fpc1020_data *fpc1020)
{
	int rc = 0;

	if (!fpc1020 || !fpc1020->power_enabled)
		return 0;

	/* Preserve the original order: disable the regulator before driving
	 * the GPIO low.
	 */
	if (fpc1020->rgltr_ctrl_support &&
	    !IS_ERR_OR_NULL(fpc1020->pwr_supply)) {
		rc = regulator_disable(fpc1020->pwr_supply);
		if (rc)
			dev_err(fpc1020->dev, "regulator_disable failed (%d)\n",
				rc);
	}

	if (gpio_is_valid(fpc1020->pwr_gpio)) {
		int gpio_rc = gpio_direction_output(fpc1020->pwr_gpio, 0);

		if (gpio_rc) {
			dev_err(fpc1020->dev, "pwr gpio disable failed (%d)\n",
				gpio_rc);
			if (!rc)
				rc = gpio_rc;
		}
	}

	fpc1020->power_enabled = 0;
	return rc;
}

static int fpc1020_init_power(struct fpc1020_data *fpc1020,
			      struct device_node *np)
{
	struct device *dev = fpc1020->dev;
	int rc;

	fpc1020->pwr_gpio = of_get_named_gpio(np, "fp-gpio-ven", 0);
	if (!gpio_is_valid(fpc1020->pwr_gpio)) {
		dev_warn(dev, "pwr gpio not specified; using regulator only\n");
		fpc1020->pwr_gpio = -1;
	} else {
		rc = devm_gpio_request(dev, fpc1020->pwr_gpio, "fpc_pwr");
		if (rc) {
			dev_err(dev, "failed to request pwr gpio (%d)\n", rc);
			return rc;
		}
		rc = gpio_direction_output(fpc1020->pwr_gpio, 1);
		if (rc) {
			dev_err(dev, "failed to set pwr gpio direction (%d)\n",
				rc);
			return rc;
		}
	}

	fpc1020->rgltr_ctrl_support =
		of_property_read_bool(np, "rgltr-ctrl-support") ? 1 : 0;
	if (!fpc1020->rgltr_ctrl_support) {
		dev_info(dev, "no regulator control in DT\n");
		return 0;
	}

	fpc1020->pwr_supply = regulator_get(dev, "fp,vdd");
	if (IS_ERR_OR_NULL(fpc1020->pwr_supply)) {
		dev_warn(dev, "unable to get fp,vdd regulator\n");
		fpc1020->pwr_supply = NULL;
		fpc1020->rgltr_ctrl_support = 0;
		return 0;
	}

	rc = of_property_read_u32_array(np, "fp,voltage-range",
					fpc1020->pwr_voltage_range, 2);
	if (rc) {
		fpc1020->pwr_voltage_range[0] = -1;
		fpc1020->pwr_voltage_range[1] = -1;
	}

	if (regulator_count_voltages(fpc1020->pwr_supply) > 0 &&
	    fpc1020->pwr_voltage_range[0] > 0 &&
	    fpc1020->pwr_voltage_range[1] > 0) {
		rc = regulator_set_voltage(fpc1020->pwr_supply,
					   fpc1020->pwr_voltage_range[0],
					   fpc1020->pwr_voltage_range[1]);
		if (rc)
			dev_warn(dev, "set regulator voltage failed (%d)\n",
				 rc);
	}
	return 0;
}

static void fpc1020_release_power(struct fpc1020_data *fpc1020)
{
	fpc1020_power_off(fpc1020);

	if (fpc1020->rgltr_ctrl_support &&
	    !IS_ERR_OR_NULL(fpc1020->pwr_supply)) {
		regulator_put(fpc1020->pwr_supply);
		fpc1020->pwr_supply = NULL;
		fpc1020->rgltr_ctrl_support = 0;
	}
	/* The pwr GPIO is devm-managed; no explicit free needed. */
	fpc1020->pwr_gpio = -1;
}

/* --- Reset and pinctrl --- */
static int hw_reset(struct fpc1020_data *fpc1020)
{
	struct device *dev;
	int rc;

	if (!fpc1020)
		return -EINVAL;
	dev = fpc1020->dev;

	if (!gpio_is_valid(fpc1020->rst_gpio)) {
		dev_warn(dev, "reset pin is invalid\n");
		return 0;
	}

	rc = gpio_direction_output(fpc1020->rst_gpio, 1);
	if (rc)
		goto out;
	usleep_range(RESET_HIGH_SLEEP1_MIN_US, RESET_HIGH_SLEEP1_MAX_US);

	rc = gpio_direction_output(fpc1020->rst_gpio, 0);
	if (rc)
		goto out;
	usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);

	rc = gpio_direction_output(fpc1020->rst_gpio, 1);
	if (rc)
		goto out;
	usleep_range(RESET_HIGH_SLEEP2_MIN_US, RESET_HIGH_SLEEP2_MAX_US);

	if (gpio_is_valid(fpc1020->irq_gpio))
		dev_info(dev, "IRQ after reset %d\n",
			 gpio_get_value(fpc1020->irq_gpio));
out:
	if (rc)
		dev_err(dev, "hw_reset failed (%d)\n", rc);
	return rc;
}

#ifdef SUPPORT_PIN_CTRL
static int fpc1020_pinctrl_init(struct fpc1020_data *fpc1020)
{
	struct device *dev = fpc1020->dev;

	fpc1020->pctrl = devm_pinctrl_get(dev);
	if (IS_ERR_OR_NULL(fpc1020->pctrl)) {
		dev_err(dev, "failed to get pinctrl (%ld)\n",
			IS_ERR(fpc1020->pctrl) ? PTR_ERR(fpc1020->pctrl) : -ENODEV);
		fpc1020->pctrl = NULL;
		return -EINVAL;
	}

	fpc1020->pctrl_irq_en = pinctrl_lookup_state(fpc1020->pctrl,
						     "fpc_irq_en");
	fpc1020->pctrl_vdd_on = pinctrl_lookup_state(fpc1020->pctrl,
						     "fpc_vdd_on");
	fpc1020->pctrl_rst_hi = pinctrl_lookup_state(fpc1020->pctrl,
						     "fpc_rst_hi");
	fpc1020->pctrl_rst_lo = pinctrl_lookup_state(fpc1020->pctrl,
						     "fpc_rst_lo");
	if (IS_ERR_OR_NULL(fpc1020->pctrl_irq_en) ||
	    IS_ERR_OR_NULL(fpc1020->pctrl_vdd_on) ||
	    IS_ERR_OR_NULL(fpc1020->pctrl_rst_hi) ||
	    IS_ERR_OR_NULL(fpc1020->pctrl_rst_lo)) {
		dev_err(dev, "missing pinctrl state\n");
		return -EINVAL;
	}
	return 0;
}

static int fpc1020_pinctrl_on(struct fpc1020_data *fpc1020)
{
	struct device *dev = fpc1020->dev;
	int rc;

	if (!fpc1020->pctrl) {
		rc = fpc1020_pinctrl_init(fpc1020);
		if (rc)
			return rc;
	}

	rc = pinctrl_select_state(fpc1020->pctrl, fpc1020->pctrl_irq_en);
	if (rc)
		goto out;
	rc = pinctrl_select_state(fpc1020->pctrl, fpc1020->pctrl_vdd_on);
	if (rc)
		goto out;

	rc = pinctrl_select_state(fpc1020->pctrl, fpc1020->pctrl_rst_hi);
	if (rc)
		goto out;
	msleep(10);

	rc = pinctrl_select_state(fpc1020->pctrl, fpc1020->pctrl_rst_lo);
	if (rc)
		goto out;
	msleep(5);

	rc = pinctrl_select_state(fpc1020->pctrl, fpc1020->pctrl_rst_hi);
	if (rc)
		goto out;
	msleep(3);
out:
	if (rc)
		dev_err(dev, "pinctrl_select_state failed (%d)\n", rc);
	else if (gpio_is_valid(fpc1020->irq_gpio))
		dev_info(dev, "IRQ after pinctrl reset %d\n",
			 gpio_get_value(fpc1020->irq_gpio));
	return rc;
}
#endif /* SUPPORT_PIN_CTRL */

/* --- Sysfs --- */
static ssize_t hw_reset_set(struct device *dev,
			    struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc = 0;

	if (!fpc1020)
		return -ENODEV;

	if (sysfs_streq(buf, "reset")) {
		rc = hw_reset(fpc1020);
	} else if (sysfs_streq(buf, "poweroff")) {
		rc = fpc1020_power_off(fpc1020);
	} else if (sysfs_streq(buf, "poweron")) {
		rc = fpc1020_power_on(fpc1020);
	} else if (sysfs_streq(buf, "pinctrl")) {
#ifdef SUPPORT_PIN_CTRL
		rc = fpc1020_pinctrl_on(fpc1020);
#else
		return -EINVAL;
#endif
	} else {
		return -EINVAL;
	}

	dev_dbg(dev, "hw_reset_set '%s' -> %d\n", buf, rc);
	return rc ? rc : count;
}
static DEVICE_ATTR(hw_reset, S_IWUSR, NULL, hw_reset_set);

static ssize_t dev_enable_set(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int state;

	if (!fpc1020)
		return -ENODEV;
	if (!count)
		return -EINVAL;
	state = (*buf == '1') ? 1 : 0;

	FPS_notify(FPS_STYPE, state);
	dev_dbg(fpc1020->dev, "%s state = %d\n", __func__, state);
	return count;
}
static DEVICE_ATTR(dev_enable, S_IWUSR | S_IWGRP, NULL, dev_enable_set);

static ssize_t irq_get(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	if (!fpc1020 || !gpio_is_valid(fpc1020->irq_gpio))
		return scnprintf(buf, PAGE_SIZE, "-1\n");
	return scnprintf(buf, PAGE_SIZE, "%i\n",
			 gpio_get_value(fpc1020->irq_gpio));
}
static DEVICE_ATTR(irq, S_IRUSR | S_IRGRP, irq_get, NULL);

static ssize_t irq_cnt_get(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);

	if (!fpc1020)
		return 0;
	return scnprintf(buf, PAGE_SIZE, "%u\n", fpc1020->irq_cnt);
}
static DEVICE_ATTR(irq_cnt, S_IRUSR, irq_cnt_get, NULL);

#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
static ssize_t vendor_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "fpc");
}
static DEVICE_ATTR_RO(vendor);

static ssize_t modalias_show(struct device *dev, struct device_attribute *a,
			     char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "fpc1020\n");
}
static DEVICE_ATTR_RO(modalias);
#endif

static struct attribute *attributes[] = {
	&dev_attr_dev_enable.attr,
	&dev_attr_irq.attr,
	&dev_attr_irq_cnt.attr,
	&dev_attr_hw_reset.attr,
#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
	&dev_attr_vendor.attr,
	&dev_attr_modalias.attr,
#endif
	NULL,
};

static const struct attribute_group attribute_group = {
	.attrs = attributes,
};

#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
static const struct attribute_group *attribute_groups[] = {
	&attribute_group,
	NULL,
};

static int fpc1020_create_sysfs(struct fpc1020_data *fpc1020, bool create)
{
	static struct class *fingerprint_class;
	int rc = 0;

	if (create) {
		if (!fingerprint_class) {
			fingerprint_class = class_create(THIS_MODULE,
							 "fingerprint");
			if (IS_ERR(fingerprint_class)) {
				rc = PTR_ERR(fingerprint_class);
				dev_err(fpc1020->dev,
					"class_create failed (%d)\n", rc);
				fingerprint_class = NULL;
				return rc;
			}
		}

		fpc1020->class_dev =
			device_create_with_groups(fingerprint_class,
					NULL, 0, fpc1020,
					attribute_groups, "fpc1020");
		if (IS_ERR(fpc1020->class_dev)) {
			rc = PTR_ERR(fpc1020->class_dev);
			dev_err(fpc1020->dev,
				"device_create_with_groups failed (%d)\n", rc);
			fpc1020->class_dev = NULL;
			class_destroy(fingerprint_class);
			fingerprint_class = NULL;
			return rc;
		}
		fpc1020->class_dev_created = true;
		return 0;
	}

	if (!fingerprint_class)
		return 0;
	if (fpc1020->class_dev_created) {
		device_destroy(fingerprint_class, 0);
		fpc1020->class_dev = NULL;
		fpc1020->class_dev_created = false;
	}
	class_destroy(fingerprint_class);
	fingerprint_class = NULL;
	return 0;
}
#endif /* CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE */

/* --- Interrupt --- */
static irqreturn_t fpc1020_irq_handler(int irq, void *handle)
{
	struct fpc1020_data *fpc1020 = handle;
	struct device *dev;

	if (!fpc1020)
		return IRQ_NONE;
	dev = fpc1020->dev;

	pm_wakeup_event(dev, MAX_UP_TIME);
	dev_dbg(dev, "IRQ %d\n", irq);
	fpc1020->irq_cnt++;

#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
	if (fpc1020->class_dev)
		sysfs_notify(&fpc1020->class_dev->kobj, NULL,
			     dev_attr_irq.attr.name);
#else
	sysfs_notify(&dev->kobj, NULL, dev_attr_irq.attr.name);
#endif
	return IRQ_HANDLED;
}

static int fpc1020_request_named_gpio(struct fpc1020_data *fpc1020,
				      const char *label, int *gpio)
{
	struct device *dev = fpc1020->dev;
	int rc;

	*gpio = of_get_named_gpio(dev->of_node, label, 0);
	if (!gpio_is_valid(*gpio)) {
		dev_err(dev, "gpio %s is invalid (%d)\n", label, *gpio);
		return -EINVAL;
	}
	rc = devm_gpio_request(dev, *gpio, label);
	if (rc) {
		dev_err(dev, "failed to request gpio %s (%d)\n", label, rc);
		return rc;
	}
	dev_dbg(dev, "%s = %d\n", label, *gpio);
	return 0;
}

/* --- Probe / remove --- */
static void fpc1020_remove_sysfs(struct fpc1020_data *fpc1020)
{
	if (!fpc1020->sysfs_created)
		return;
#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
	fpc1020_create_sysfs(fpc1020, false);
#else
	sysfs_remove_group(&fpc1020->dev->kobj, &attribute_group);
#endif
	fpc1020->sysfs_created = false;
}

static void fpc1020_cleanup(struct fpc1020_data *fpc1020)
{
	if (!fpc1020)
		return;

	fpc1020_remove_sysfs(fpc1020);

	if (fpc1020->irq_wake_enabled && fpc1020->irq_num >= 0) {
		int rc = disable_irq_wake(fpc1020->irq_num);

		if (rc)
			dev_warn(fpc1020->dev,
				 "disable_irq_wake failed (%d)\n", rc);
		else
			fpc1020->irq_wake_enabled = false;
	}
	if (fpc1020->irq_num >= 0 && fpc1020->irq_requested) {
		devm_free_irq(fpc1020->dev, fpc1020->irq_num, fpc1020);
		fpc1020->irq_requested = false;
	}
	fpc1020->irq_num = -1;
	if (fpc1020->dev)
		device_init_wakeup(fpc1020->dev, false);

	fpc1020_release_power(fpc1020);

	/* irq/rst GPIOs are devm-managed; just invalidate the cached numbers. */
	fpc1020->irq_gpio = -1;
	fpc1020->rst_gpio = -1;

	if (fpsData) {
		fpsData = NULL;
		pr_debug("FPS notifier data cleared\n");
	}
}

static int fpc1020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct fpc1020_data *fpc1020;
	int rc;

	fpc1020 = devm_kzalloc(dev, sizeof(*fpc1020), GFP_KERNEL);
	if (!fpc1020)
		return -ENOMEM;

	fpc1020->dev = dev;
	fpc1020->irq_gpio = -1;
	fpc1020->irq_num = -1;
	fpc1020->rst_gpio = -1;
	fpc1020->pwr_gpio = -1;
	dev_set_drvdata(dev, fpc1020);

	if (!np) {
		dev_err(dev, "no DT node\n");
		return -EINVAL;
	}

	FPS_init(dev);

	rc = fpc1020_init_power(fpc1020, np);
	if (rc)
		goto err;

	rc = fpc1020_power_on(fpc1020);
	if (rc)
		goto err;

	rc = fpc1020_request_named_gpio(fpc1020, "irq", &fpc1020->irq_gpio);
	if (rc)
		goto err;
	rc = gpio_direction_input(fpc1020->irq_gpio);
	if (rc) {
		dev_err(dev, "failed to set irq gpio direction (%d)\n", rc);
		goto err;
	}

	fpc1020->irq_num = gpio_to_irq(fpc1020->irq_gpio);
	if (fpc1020->irq_num < 0) {
		dev_err(dev, "gpio_to_irq failed (%d)\n", fpc1020->irq_num);
		goto err;
	}

	rc = fpc1020_request_named_gpio(fpc1020, "rst", &fpc1020->rst_gpio);
	if (rc) {
		/* Reset pin is optional. */
		dev_warn(dev, "no reset gpio; continuing\n");
		fpc1020->rst_gpio = -1;
	} else if (!fpc1020_delay_ctrl_disabled(fpc1020)) {
		usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);
	}

	if (gpio_is_valid(fpc1020->rst_gpio)) {
		rc = gpio_direction_output(fpc1020->rst_gpio, 1);
		if (rc) {
			dev_err(dev, "cannot set reset pin direction (%d)\n",
				rc);
			goto err;
		}
	}

	rc = device_init_wakeup(dev, true);
	if (rc)
		goto err;

#ifdef CONFIG_INPUT_MISC_FPC1020_SAVE_TO_CLASS_DEVICE
	rc = fpc1020_create_sysfs(fpc1020, true);
#else
	rc = sysfs_create_group(&dev->kobj, &attribute_group);
#endif
	if (rc) {
		dev_err(dev, "could not create sysfs (%d)\n", rc);
		goto err;
	}
	fpc1020->sysfs_created = true;

	fpc1020->irq_cnt = 0;
	rc = devm_request_threaded_irq(dev, fpc1020->irq_num, NULL,
				       fpc1020_irq_handler,
				       IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				       dev_name(dev), fpc1020);
	if (rc) {
		dev_err(dev, "could not request irq %d (%d)\n",
			fpc1020->irq_num, rc);
		goto err;
	}
	fpc1020->irq_requested = true;

	rc = enable_irq_wake(fpc1020->irq_num);
	if (rc) {
		dev_warn(dev, "enable_irq_wake failed (%d)\n", rc);
	} else {
		fpc1020->irq_wake_enabled = true;
	}

	dev_info(dev, "probe ok (irq %d)\n", fpc1020->irq_num);
	return 0;

err:
	fpc1020_cleanup(fpc1020);
	return rc;
}

static int fpc1020_remove(struct platform_device *pdev)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(&pdev->dev);

	dev_info(&pdev->dev, "%s\n", __func__);
	if (fpc1020)
		fpc1020_cleanup(fpc1020);
	return 0;
}

/* --- Driver registration --- */
static const struct of_device_id fpc1020_of_match[] = {
	{ .compatible = "fpc,fpc1020", },
	{ },
};
MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static struct platform_driver fpc1020_driver = {
	.driver = {
		.name		= "fpc1020",
		.owner		= THIS_MODULE,
		.of_match_table	= fpc1020_of_match,
	},
	.probe	= fpc1020_probe,
	.remove	= fpc1020_remove,
};

static int __init fpc1020_init(void)
{
	int rc = platform_driver_register(&fpc1020_driver);

	if (rc)
		pr_err("fpc1020 driver register failed (%d)\n", rc);
	else
		pr_debug("fpc1020 driver registered\n");
	return rc;
}

static void __exit fpc1020_exit(void)
{
	platform_driver_unregister(&fpc1020_driver);
}

module_init(fpc1020_init);
module_exit(fpc1020_exit);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Aleksej Makarov, Henrik Tillman <henrik.tillman@fingerprints.com>");
MODULE_DESCRIPTION("FPC1020 Fingerprint sensor driver");
