#define LOG_TAG         "Charger"

#include "cts_config.h"
#include "cts_platform.h"
#include "cts_core.h"
#include "cts_sysfs.h"
#include "cts_charger_detect.h"

#ifdef CONFIG_CTS_CHARGER_DETECT

#include <linux/power_supply.h>
#include <linux/notifier.h>

enum cts_charger_detect_type {
    CTS_CHGR_DET_TYPE_NONE = 0,
    CTS_CHGR_DET_TYPE_PSY_NOTIFY,
    CTS_CHGR_DET_TYPE_POLL_PSP,
    CTS_CHGR_DET_TYPE_MAX
};

/* Over-written setting for DTS */
/* #define CFG_CTS_DEF_CHGR_DET_ENABLE */

/* Default settings */
#define CFG_CTS_DEF_CHGR_DET_TYPE               CTS_CHGR_DET_TYPE_PSY_NOTIFY
#define CFG_CTS_DEF_CHGR_DET_PSY_NAME           "usb"
#define CFG_CTS_DEF_CHGR_DET_PSY_PROP           POWER_SUPPLY_PROP_PRESENT
#define CFG_CTS_DEF_CHGR_DET_PSP_POLL_INTERVAL  2000u

struct cts_charger_detect_data {
    bool enable;
    bool running;
    bool state;

    /* Parameter */
    enum cts_charger_detect_type type;
    const char *psy_name;
    enum power_supply_property psp;
    u32 psp_poll_interval;    /* Unit is ms */

    /* Power supply notify */
    bool notifier_registered;
    struct notifier_block psy_notifier;

    /* Polling power supply property */
    struct delayed_work psp_poll_work;

    struct work_struct set_charger_state_work;

    /* Sysfs */
#ifdef CONFIG_CTS_SYSFS
    bool sysfs_created;
#endif

    struct chipone_ts_data *cts_data;
};

#define POWER_SUPPLY_PROP_PREFIX        "POWER_SUPPLY_PROP_"
#define POWER_SUPPLY_PROP_TOKEN(property)   \
    {.prop = POWER_SUPPLY_PROP_ ##property, \
    .name = POWER_SUPPLY_PROP_PREFIX #property}

static const struct {
    enum power_supply_property prop;
    const char *name;
} power_supply_prop_token[] = {
    POWER_SUPPLY_PROP_TOKEN(STATUS),
    POWER_SUPPLY_PROP_TOKEN(PRESENT),
    POWER_SUPPLY_PROP_TOKEN(ONLINE),
};

static const char *power_supply_prop_str(enum power_supply_property prop)
{
    size_t i;

    for (i = 0; i < ARRAY_SIZE(power_supply_prop_token); i++) {
        if (prop == power_supply_prop_token[i].prop)
            return power_supply_prop_token[i].name;
    }

    return "Unknown";
}

/* Returns the property or -ENOENT, so it can NOT be an enum (unsigned) */
static int power_supply_prop_from_name(const char *name)
{
    size_t offset = strlen(POWER_SUPPLY_PROP_PREFIX);
    size_t i;

    for (i = 0; i < ARRAY_SIZE(power_supply_prop_token); i++) {
        if (strcasecmp(power_supply_prop_token[i].name + offset, name) == 0
        || strcasecmp(power_supply_prop_token[i].name, name) == 0) {
            return power_supply_prop_token[i].prop;
        }
    }

    return -ENOENT;
}

static bool power_supply_exists(const char *name)
{
    struct power_supply *psy = power_supply_get_by_name(name);

    if (psy == NULL)
        return false;

    /* power_supply_get_by_name() took a reference */
    power_supply_put(psy);

    return true;
}

static const char * const charger_detect_type_text[] = {
    "none", "notify", "poll",
};

static const char *charger_detect_type_str(enum cts_charger_detect_type type)
{
    return type < ARRAY_SIZE(charger_detect_type_text) ?
        charger_detect_type_text[type] : "Unknown";
}

static int parse_charger_detect_dt(struct cts_charger_detect_data *cd_data,
                struct device_node *np)
{
    const char *psy_name;
    const char *type_str;
    const char *psp_str;
    int ret;

    cts_info("Parse dt");

#ifdef CFG_CTS_DEF_CHGR_DET_ENABLE
    cd_data->enable = true;
#else /* CFG_CTS_DEF_CHGR_DET_ENABLE */
    cd_data->enable =
        of_property_read_bool(np, "chipone,touch-charger-detect-enable");
#endif /* CFG_CTS_DEF_CHGR_DET_ENABLE */

    cd_data->type = CFG_CTS_DEF_CHGR_DET_TYPE;
    ret = of_property_read_string(np,
            "chipone,touch-charger-detect-type", &type_str);
    if (ret) {
        cts_warn("Parse detect type failed %d", ret);
    } else {
        int type = match_string(charger_detect_type_text,
                ARRAY_SIZE(charger_detect_type_text),
                type_str);
        if (type < 0)
            cts_err("Parse detect type '%s' invalid", type_str);
        else
            cd_data->type = type;
    }

    ret = of_property_read_string(np, "chipone,touch-charger-detect-psy-name",
            &psy_name);
    if (ret) {
        cts_warn("Parse detect psy name failed %d", ret);
        psy_name = CFG_CTS_DEF_CHGR_DET_PSY_NAME;
    } else if (!power_supply_exists(psy_name)) {
        cts_warn("Power supply '%s' not found", psy_name);
        psy_name = CFG_CTS_DEF_CHGR_DET_PSY_NAME;
    }
    cd_data->psy_name = kstrdup(psy_name, GFP_KERNEL);
    if (cd_data->psy_name == NULL) {
        cts_err("Alloc mem for psy name failed");
        return -ENOMEM;
    }

    cd_data->psp = CFG_CTS_DEF_CHGR_DET_PSY_PROP;
    ret = of_property_read_string(np, "chipone,touch-charger-detect-psp",
            &psp_str);
    if (ret) {
        cts_warn("Parse detect psp failed %d", ret);
    } else {
        int psp = power_supply_prop_from_name(psp_str);

        if (psp < 0) {
            cts_warn("Parse detect psp: '%s' invalid", psp_str);
        } else {
            struct power_supply *psy =
                power_supply_get_by_name(cd_data->psy_name);
            union power_supply_propval val;

            if (psy == NULL ||
                power_supply_get_property(psy, psp, &val) < 0) {
                cts_warn("Parse detect psp: '%s' invalid", psp_str);
            } else {
                cd_data->psp = psp;
            }

            if (psy != NULL)
                power_supply_put(psy);
        }
    }

    cd_data->psp_poll_interval = CFG_CTS_DEF_CHGR_DET_PSP_POLL_INTERVAL;
    ret = of_property_read_u32(np,
            "chipone,touch-charger-detect-psp-poll-interval",
            &cd_data->psp_poll_interval);
    if (ret)
        cts_warn("Parse detect psp poll interval failed %d", ret);

    return 0;
}

static int start_charger_detect(struct cts_charger_detect_data *cd_data)
{
    int ret;

    if (!cd_data->enable) {
        cts_dbg("Start detect while NOT enabled");
        return -EINVAL;
    }

    if (cd_data->running) {
        cts_dbg("Start detect while already RUNNING");
        return 0;
    }

    cts_info("Start detect type: %d(%s)",
        cd_data->type, charger_detect_type_str(cd_data->type));

    switch (cd_data->type) {
    case CTS_CHGR_DET_TYPE_PSY_NOTIFY:
        ret = power_supply_reg_notifier(&cd_data->psy_notifier);
        if (ret) {
            cts_err("Register notifier failed: %d", ret);
            return ret;
        }
        cd_data->notifier_registered = true;
        break;
    case CTS_CHGR_DET_TYPE_POLL_PSP:
        if (!queue_delayed_work(cd_data->cts_data->workqueue,
                &cd_data->psp_poll_work,
                msecs_to_jiffies(cd_data->psp_poll_interval)))
            cts_dbg("Queue detect work while already on the queue");
        break;
    default:
        return -ENOTSUPP;
    }

    cd_data->running = true;

    return 0;
}

static int stop_charger_detect(struct cts_charger_detect_data *cd_data)
{
    if (!cd_data->running) {
        cts_dbg("Stop detect while NOT running");
        return 0;
    }

    cts_info("Stop detect type: %d(%s)", cd_data->type,
            charger_detect_type_str(cd_data->type));

    switch (cd_data->type) {
    case CTS_CHGR_DET_TYPE_PSY_NOTIFY:
        if (cd_data->notifier_registered) {
            power_supply_unreg_notifier(&cd_data->psy_notifier);
            cd_data->notifier_registered = false;
        }
        cd_data->running = false;
        break;
    case CTS_CHGR_DET_TYPE_POLL_PSP:
        if (!cancel_delayed_work_sync(&cd_data->psp_poll_work))
            cts_warn("Cancel poll psp work while NOT pending");
        cd_data->running = false;
        break;
    default:
        break;
    }

    return 0;
}

static int get_charger_state(struct cts_charger_detect_data *cd_data)
{
    struct power_supply *psy;
    union power_supply_propval propval;
    int ret;

    cts_dbg("Get state from psy: '%s' prop: %d(%s)",
        cd_data->psy_name, cd_data->psp,
        power_supply_prop_str(cd_data->psp));

    psy = cd_data->psy_name ?
        power_supply_get_by_name(cd_data->psy_name) : NULL;
    if (psy == NULL) {
        cts_err("Get state from psy: '%s' not found", cd_data->psy_name);
        return -EINVAL;
    }

    ret = power_supply_get_property(psy, cd_data->psp, &propval);
    /* power_supply_get_by_name() took a reference */
    power_supply_put(psy);
    if (ret < 0) {
        cts_err("Get state from psy: '%s' prop: %d(%s) failed",
            cd_data->psy_name, cd_data->psp,
            power_supply_prop_str(cd_data->psp));
        return -EINVAL;
    }

    /* ONLY for bool type */
    cd_data->state = !!propval.intval;

    cts_dbg("State: %s", cd_data->state ? "ATTACHED" : "DETACHED");

    return 0;
}

static void set_dev_charger_state_work(struct work_struct *work)
{
    struct cts_charger_detect_data *cd_data;
    int ret;

    cd_data = container_of(work, struct cts_charger_detect_data,
            set_charger_state_work);

    cts_lock_device(&cd_data->cts_data->cts_dev);
    ret = cts_set_dev_charger_attached(&cd_data->cts_data->cts_dev,
            cd_data->state);
    cts_unlock_device(&cd_data->cts_data->cts_dev);
    if (ret) {
        cts_err("Set dev charger attached to %s failed %d",
            cd_data->state ? "ATTACHED" : "DETACHED", ret);
        /* Set to previous state, try set again in next loop */
        cd_data->state = !cd_data->state;
    }
}

static int psy_notify_callback(struct notifier_block *nb,
        unsigned long action, void *data)
{
    struct cts_charger_detect_data *cd_data;
    struct power_supply *psy;
    bool prev_state;
    int ret;

    if (nb == NULL || data == NULL) {
        cts_err("PSY notify callback with notifier %p or data %p = NULL",
            nb, data);
        return NOTIFY_DONE;
    }

    if (action != PSY_EVENT_PROP_CHANGED) {
        cts_dbg("Notify event %ld not care", action);
        return NOTIFY_DONE;
    }

    cd_data = container_of(nb, struct cts_charger_detect_data, psy_notifier);

    psy = (struct power_supply *)data;
    if (strcmp(psy->desc->name, cd_data->psy_name) != 0) {
        cts_dbg("Notify from power supply '%s' not care", psy->desc->name);
        return NOTIFY_DONE;
    }

    prev_state = cd_data->state;

    ret = get_charger_state(cd_data);
    if (ret < 0) {
        cts_err("Get state failed %d", ret);
        return NOTIFY_DONE;
    }

    cts_info("State changed: %s -> %s", prev_state ? "ATTACHED" : "DETACHED",
            cd_data->state ? "ATTACHED" : "DETACHED");

    if (!queue_work(cd_data->cts_data->workqueue,
            &cd_data->set_charger_state_work))
        cts_dbg("Set device charger state work is PENDING");

    return NOTIFY_OK;
}

static void poll_psp_work(struct work_struct *work)
{
    struct cts_charger_detect_data *cd_data;
    bool prev_state;
    int ret;

    cts_dbg("Poll psp work");

    cd_data = container_of(to_delayed_work(work),
        struct cts_charger_detect_data, psp_poll_work);

    prev_state = cd_data->state;

    ret = get_charger_state(cd_data);
    if (ret < 0) {
        cts_dbg("Get state failed %d, back off polling", ret);
        queue_delayed_work(cd_data->cts_data->workqueue,
            &cd_data->psp_poll_work,
            msecs_to_jiffies(cd_data->psp_poll_interval * 5));
        return;
    }
    if (cd_data->state != prev_state) {
        cts_info("State changed: %s -> %s",
            prev_state ? "ATTACHED" : "DETACHED",
            cd_data->state ? "ATTACHED" : "DETACHED");

        if (!queue_work(cd_data->cts_data->workqueue,
                &cd_data->set_charger_state_work))
            cts_dbg("Set device charger state work is PENDING");
    }

    if (!queue_delayed_work(cd_data->cts_data->workqueue,
            &cd_data->psp_poll_work,
            msecs_to_jiffies(cd_data->psp_poll_interval)))
        cts_dbg("Queue detect work while already on the queue");
}

static void init_charger_detect(struct cts_charger_detect_data *cd_data)
{
    int ret;

    cd_data->psy_notifier.notifier_call = psy_notify_callback;

    INIT_DELAYED_WORK(&cd_data->psp_poll_work, poll_psp_work);
    INIT_WORK(&cd_data->set_charger_state_work, set_dev_charger_state_work);

    if (cd_data->enable) {
        ret = get_charger_state(cd_data);
        if (ret)
            cts_err("Get state failed %d", ret);
    }
}

/* Sysfs */
#ifdef CONFIG_CTS_SYSFS
extern int argc;
extern char *argv[];
extern int parse_arg(const char *buf, size_t count);

#define CHARGER_DET_SYSFS_GROUP_NAME "charger-det"

static void enable_charger_detect(struct cts_charger_detect_data *cd_data)
{
    cts_info("Enable detect type: %d(%s)", cd_data->type,
            charger_detect_type_str(cd_data->type));

    cd_data->enable = true;
}

static void disable_charger_detect(struct cts_charger_detect_data *cd_data)
{
    int ret;

    cts_info("Disable detect type: %d(%s)", cd_data->type,
            charger_detect_type_str(cd_data->type));

    ret = stop_charger_detect(cd_data);
    if (ret)
        cts_err("Disable detect failed %d", ret);

    cd_data->enable = false;
}

static int switch_charger_detect_type(struct cts_charger_detect_data *cd_data,
        enum cts_charger_detect_type type)
{
    bool running;
    int ret;

    cts_info("Switch detect type to %d(%s)",
        type, charger_detect_type_str(type));

    if (type >= CTS_CHGR_DET_TYPE_MAX) {
        cts_err("Switch detect type %d invalid", type);
        return -EINVAL;
    }

    if (cd_data->type == type) {
        cts_warn("Switch detect type equal");
        return 0;
    }

    running = cd_data->running;

    if (running) {
        ret = stop_charger_detect(cd_data);
        if (ret) {
            cts_err("Stop detect failed %d", ret);
            return ret;
        }
    }

    cd_data->type = type;

    if (running) {
        ret = start_charger_detect(cd_data);
        if (ret) {
            cts_err("Start detect failed %d", ret);
            cd_data->type = CTS_CHGR_DET_TYPE_NONE;
            return ret;
        }
    }

    return 0;
}

/* Parse a single boolean argument: 0/n/N/of/Of/OF/1/y/Y/on/On/ON */
static int parse_bool_arg(const char *buf, size_t count, const char *name,
        bool *val)
{
    int ret;

    parse_arg(buf, count);

    if (argc != 1) {
        cts_info("Invalid num of args");
        return -EINVAL;
    }

    ret = kstrtobool(argv[0], val);
    if (ret)
        cts_info("Invalid param of %s", name);

    return ret;
}

static ssize_t charger_detect_enable_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;

    cts_info("Read sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s'",
        attr->attr.name);

    return scnprintf(buf, PAGE_SIZE, "Charger detect: %s\n",
            cd_data->enable ? "ENABLED" : "DISABLED");
}

/* Echo 0/n/N/of/Of/OF/1/y/Y/on/On/ON > enable */
static ssize_t charger_detect_enable_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;
    bool enable;
    int ret;

    cts_info("Write sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s' size %zu",
        attr->attr.name, count);

    ret = parse_bool_arg(buf, count, "enable", &enable);
    if (ret)
        return ret;

    if (enable)
        enable_charger_detect(cd_data);
    else
        disable_charger_detect(cd_data);

    return count;
}

static DEVICE_ATTR(enable, S_IWUSR | S_IRUGO,
        charger_detect_enable_show, charger_detect_enable_store);

static ssize_t charger_detect_running_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;

    cts_info("Read sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s'",
            attr->attr.name);

    return scnprintf(buf, PAGE_SIZE, "Charger detect: %sRunning\n",
            cd_data->running ? "" : "Not-");
}

/* Echo 0/n/N/of/Of/OF/1/y/Y/on/On/ON > running */
static ssize_t charger_detect_running_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;
    bool running;
    int ret;

    cts_info("Write sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s' size %zu",
            attr->attr.name, count);

    ret = parse_bool_arg(buf, count, "running", &running);
    if (ret)
        return ret;

    if (running)
        ret = cts_start_charger_detect(cd_data->cts_data);
    else
        ret = cts_stop_charger_detect(cd_data->cts_data);

    if (ret) {
        cts_err("%s charger detect failed %d", running ? "Start" : "Stop", ret);
        return ret;
    }

    return count;
}

static DEVICE_ATTR(running, S_IWUSR | S_IRUGO,
        charger_detect_running_show, charger_detect_running_store);

static ssize_t charger_detect_type_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;

    cts_info("Read sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s'",
            attr->attr.name);

    return scnprintf(buf, PAGE_SIZE, "Charger detect type: %d(%s)\n",
            cd_data->type, charger_detect_type_str(cd_data->type));
}

/* echo charger_detect_type > type */
static ssize_t charger_detect_type_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;
    int type, ret;

    cts_info("Write sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s' size %zu",
            attr->attr.name, count);

    parse_arg(buf, count);

    if (argc != 1) {
        cts_info("Invalid num of args");
        return -EINVAL;
    }

    type = match_string(charger_detect_type_text,
            ARRAY_SIZE(charger_detect_type_text), argv[0]);
    if (type < 0) {
        cts_err("Invalid charger detect type: '%s'", argv[0]);
        return -EINVAL;
    }

    ret = switch_charger_detect_type(cd_data, type);
    if (ret) {
        cts_err("Switch charger detect type failed %d", ret);
        return ret;
    }

    return count;
}

static DEVICE_ATTR(type, S_IWUSR | S_IRUGO,
        charger_detect_type_show, charger_detect_type_store);

static ssize_t charger_state_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;
    int ret;

    cts_info("Read sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s'",
            attr->attr.name);

    ret = get_charger_state(cd_data);
    if (ret)
        return scnprintf(buf, PAGE_SIZE, "Get charge state failed %d\n", ret);

    return scnprintf(buf, PAGE_SIZE, "Charger state: %s\n",
            cd_data->state ? "ATTACHED" : "DETACHED");
}

static DEVICE_ATTR(state, S_IRUGO, charger_state_show, NULL);

static ssize_t charger_detect_param_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;

    cts_info("Read sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s'",
            attr->attr.name);

    return scnprintf(buf, PAGE_SIZE,
            "Power supply name: %s(%sExist)\n"
            "Power supply prop: %d(%s)\n"
            "Poll interval    : %ums\n",
            cd_data->psy_name,
            power_supply_exists(cd_data->psy_name) ? "" : "Non-",
            cd_data->psp, power_supply_prop_str(cd_data->psp),
            cd_data->psp_poll_interval);
}

/* echo psy_name psy_property [interval] > param */
static ssize_t charger_detect_param_store(struct device *dev,
        struct device_attribute *attr,
        const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_charger_detect_data *cd_data = cts_data->charger_detect_data;
    struct power_supply *psy;
    union power_supply_propval propval;
    const char *psy_name;
    u32 interval;
    int psp, ret;

    cts_info("Write sysfs '" CHARGER_DET_SYSFS_GROUP_NAME "/%s' size %zu",
            attr->attr.name, count);

    parse_arg(buf, count);

    if (argc < 2 || argc > 3) {
        cts_info("Invalid num of args");
        return -EINVAL;
    }

    psy = power_supply_get_by_name(argv[0]);
    if (psy == NULL) {
        cts_err("Power supply '%s' not found", argv[0]);
        return -EINVAL;
    }

    psp = power_supply_prop_from_name(argv[1]);
    if (psp < 0 || power_supply_get_property(psy, psp, &propval) < 0) {
        cts_err("Power supply '%s' property '%s' not valid",
            argv[0], argv[1]);
        power_supply_put(psy);
        return -EINVAL;
    }
    power_supply_put(psy);

    interval = cd_data->psp_poll_interval;
    if (argc > 2) {
        ret = kstrtou32(argv[2], 0, &interval);
        if (ret) {
            cts_err("Arg interval is invalid");
            return -EINVAL;
        }
    }

    /* Allocate the new name before releasing the old one */
    psy_name = kstrdup(argv[0], GFP_KERNEL);
    if (psy_name == NULL) {
        cts_err("Dup power supply name failed");
        return -ENOMEM;
    }
    kfree(cd_data->psy_name);
    cd_data->psy_name = psy_name;

    cd_data->psp = psp;
    cd_data->psp_poll_interval = interval;

    return count;
}

static DEVICE_ATTR(param, S_IWUSR | S_IRUGO,
        charger_detect_param_show, charger_detect_param_store);

static struct attribute *charger_detect_attrs[] = {
    &dev_attr_enable.attr,
    &dev_attr_running.attr,
    &dev_attr_type.attr,
    &dev_attr_state.attr,
    &dev_attr_param.attr,
    NULL
};

static const struct attribute_group charger_detect_attr_group = {
    .name = CHARGER_DET_SYSFS_GROUP_NAME,
    .attrs = charger_detect_attrs,
};
#endif /* CONFIG_CTS_SYSFS */

/* Get the detect data of @cts_data, @op is only used in the error messages */
static struct cts_charger_detect_data *get_charger_detect_data(
        struct chipone_ts_data *cts_data, const char *op)
{
    if (cts_data == NULL) {
        cts_err("%s with cts_data = NULL", op);
        return ERR_PTR(-EFAULT);
    }

    if (cts_data->charger_detect_data == NULL) {
        cts_err("%s with charger_detect_data = NULL", op);
        return ERR_PTR(-ENODEV);
    }

    return cts_data->charger_detect_data;
}

int cts_charger_detect_init(struct chipone_ts_data *cts_data)
{
    struct cts_charger_detect_data *cd_data;
    int ret = 0;

    cts_info("Init detect");

    if (cts_data == NULL) {
        cts_err("Init detect while cts_data = NULL");
        return -EFAULT;
    }

    cd_data = kzalloc(sizeof(*cd_data), GFP_KERNEL);
    if (cd_data == NULL) {
        cts_err("Alloc charger detect data failed");
        return -ENOMEM;
    }

#ifdef CONFIG_CTS_OF
    ret = parse_charger_detect_dt(cd_data, cts_data->device->of_node);
#else /* CONFIG_CTS_OF */
#ifdef CFG_CTS_DEF_CHGR_DET_ENABLE
    cd_data->enable = true;
#else /* CFG_CTS_DEF_CHGR_DET_ENABLE */
    cd_data->enable = false;
#endif /* CFG_CTS_DEF_CHGR_DET_ENABLE */

    cd_data->type = CFG_CTS_DEF_CHGR_DET_TYPE;
    cd_data->psp = CFG_CTS_DEF_CHGR_DET_PSY_PROP;
    cd_data->psp_poll_interval = CFG_CTS_DEF_CHGR_DET_PSP_POLL_INTERVAL;
    cd_data->psy_name = kstrdup(CFG_CTS_DEF_CHGR_DET_PSY_NAME, GFP_KERNEL);
    if (cd_data->psy_name == NULL) {
        cts_err("Dup power supply name failed");
        ret = -ENOMEM;
    }
#endif /* CONFIG_CTS_OF */
    if (ret) {
        cts_err("Get detect param failed %d", ret);
        kfree(cd_data);
        return ret;
    }

    cts_info("Detect: %sABLED", cd_data->enable ? "EN" : "DIS");
    cts_info("  Type    : %s", charger_detect_type_str(cd_data->type));
    cts_info("  PSY Name: %s, prop: %d(%s)", cd_data->psy_name,
        cd_data->psp, power_supply_prop_str(cd_data->psp));
    cts_info("  Poll Int: %ums", cd_data->psp_poll_interval);

    init_charger_detect(cd_data);

    /* Link both ways before the sysfs files can be accessed */
    cts_data->charger_detect_data = cd_data;
    cd_data->cts_data = cts_data;

#ifdef CONFIG_CTS_SYSFS
    cts_info("Create sysfs group '%s'", CHARGER_DET_SYSFS_GROUP_NAME);
    ret = sysfs_create_group(&cts_data->device->kobj,
            &charger_detect_attr_group);
    if (ret)
        cts_warn("Create sysfs group failed %d", ret);
    else
        cd_data->sysfs_created = true;
#endif /* CONFIG_CTS_SYSFS */

    return 0;
}

int cts_charger_detect_deinit(struct chipone_ts_data *cts_data)
{
    struct cts_charger_detect_data *cd_data;
    int ret;

    cts_info("Deinit detect");

    if (cts_data == NULL) {
        cts_err("Deinit detect with cts_data = NULL");
        return -EFAULT;
    }

    cd_data = cts_data->charger_detect_data;
    if (cd_data == NULL) {
        cts_warn("Deinit detect with charger_detect_data = NULL");
        return 0;
    }

    if (cd_data->running) {
        ret = stop_charger_detect(cd_data);
        if (ret)
            cts_err("Stop detect failed %d", ret);
    }

#ifdef CONFIG_CTS_SYSFS
    if (cd_data->sysfs_created) {
        cts_info("Remove sysfs group '%s'", CHARGER_DET_SYSFS_GROUP_NAME);
        sysfs_remove_group(&cts_data->device->kobj,
                &charger_detect_attr_group);
        cd_data->sysfs_created = false;
    }
#endif /* CONFIG_CTS_SYSFS */

    if (cd_data->psy_name) {
        cts_info("Kfree power supply name");
        kfree(cd_data->psy_name);
        cd_data->psy_name = NULL;
    }

    kfree(cd_data);
    cts_data->charger_detect_data = NULL;

    return 0;
}

int cts_is_charger_attached(struct chipone_ts_data *cts_data, bool *attached)
{
    struct cts_charger_detect_data *cd_data;
    int ret;

    cd_data = get_charger_detect_data(cts_data, "Get state");
    if (IS_ERR(cd_data))
        return PTR_ERR(cd_data);

    cts_info("Get state using type %d(%s) param",
        cd_data->type, charger_detect_type_str(cd_data->type));

    ret = get_charger_state(cd_data);
    if (ret) {
        cts_err("Get state failed %d", ret);
        return ret;
    }

    *attached = cd_data->state;

    return 0;
}

int cts_start_charger_detect(struct chipone_ts_data *cts_data)
{
    struct cts_charger_detect_data *cd_data;

    cd_data = get_charger_detect_data(cts_data, "Start detect");
    if (IS_ERR(cd_data))
        return PTR_ERR(cd_data);
    if (!cd_data->enable)
        return 0;

    return start_charger_detect(cd_data);
}

int cts_stop_charger_detect(struct chipone_ts_data *cts_data)
{
    struct cts_charger_detect_data *cd_data;

    cd_data = get_charger_detect_data(cts_data, "Stop detect");
    if (IS_ERR(cd_data))
        return PTR_ERR(cd_data);
    if (!cd_data->enable)
        return 0;

    return stop_charger_detect(cd_data);
}
#endif /* CONFIG_CTS_CHARGER_DETECT */
