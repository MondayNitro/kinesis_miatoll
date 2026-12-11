#define LOG_TAG         "Sysfs"

#include "cts_config.h"
#include "cts_platform.h"
#include "cts_core.h"
#include "cts_tcs.h"
#include "cts_sfctrl.h"
#include "cts_spi_flash.h"
#include "cts_firmware.h"

#ifdef CONFIG_CTS_SYSFS

#define MAX_ARG_NUM                 (100)
#define MAX_ARG_LENGTH              (1024)

static char cmdline_param[MAX_ARG_LENGTH + 1];
int argc;
char *argv[MAX_ARG_NUM];

int parse_arg(const char *buf, size_t count)
{
    size_t len = min((size_t)MAX_ARG_LENGTH, count);
    char *p;

    memcpy(cmdline_param, buf, len);
    cmdline_param[len] = '\0';

    argc = 0;
    p = strim(cmdline_param);
    if (p == NULL || p[0] == '\0')
        return 0;

    while (p && p[0] != '\0' && argc < MAX_ARG_NUM)
        argv[argc++] = strsep(&p, " ,");

    return argc;
}

/* '1', 'y' and 'Y' enable, anything else disables */
static bool sysfs_buf_is_true(const char *buf)
{
    return buf[0] == 'Y' || buf[0] == 'y' || buf[0] == '1';
}

/* Strict variant for attributes that must reject unrecognized input */
static bool sysfs_buf_parse_bool(const char *buf, bool *val)
{
    if (buf[0] == 'Y' || buf[0] == 'y' || buf[0] == '1') {
        *val = true;
        return true;
    }
    if (buf[0] == 'N' || buf[0] == 'n' || buf[0] == '0') {
        *val = false;
        return true;
    }
    return false;
}

/* Firmware information and status */
static ssize_t curr_firmware_version_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Current firmware version: %04x\n",
        cts_data->cts_dev.fwdata.version);
}

static DEVICE_ATTR(curr_version, S_IRUGO, curr_firmware_version_show, NULL);

static ssize_t curr_ddi_version_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Current ddi version: %02x\n",
            cts_data->cts_dev.fwdata.ddi_version);
}

static DEVICE_ATTR(curr_ddi_version, S_IRUGO, curr_ddi_version_show, NULL);

static ssize_t rows_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Num rows: %u\n",
            cts_data->cts_dev.fwdata.rows);
}

static DEVICE_ATTR(rows, S_IRUGO, rows_show, NULL);

static ssize_t cols_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Num cols: %u\n",
            cts_data->cts_dev.fwdata.cols);
}

static DEVICE_ATTR(cols, S_IRUGO, cols_show, NULL);

static ssize_t res_x_show(struct device *dev,
    struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "X Resolution: %u\n",
            cts_data->cts_dev.fwdata.res_x);
}

static DEVICE_ATTR(res_x, S_IRUGO, res_x_show, NULL);

static ssize_t res_y_show(struct device *dev,
    struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Y Resolution: %u\n",
            cts_data->cts_dev.fwdata.res_y);
}

static DEVICE_ATTR(res_y, S_IRUGO, res_y_show, NULL);

#ifdef CONFIG_CTS_ESD_PROTECTION
static ssize_t esd_protection_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    int ret;
    u8 esd_protection;

    cts_lock_device(cts_dev);
    ret = cts_tcs_get_esd_protection(cts_dev, &esd_protection);
    cts_unlock_device(cts_dev);
    if (ret)
        return scnprintf(buf, PAGE_SIZE,
                "Read firmware ESD protection register failed %d\n", ret);

    return scnprintf(buf, PAGE_SIZE, "ESD protection: %u\n", esd_protection);
}

static DEVICE_ATTR(esd_protection, S_IRUGO, esd_protection_show, NULL);
#endif /* CONFIG_CTS_ESD_PROTECTION */

static ssize_t auto_compensate_show(struct device *dev,
    struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    int ret;
    u8 value;

    cts_lock_device(cts_dev);
    ret = cts_tcs_is_cneg_enabled(cts_dev, &value);
    cts_unlock_device(cts_dev);
    if (ret)
        return scnprintf(buf, PAGE_SIZE,
            "Read auto compensate enable register failed %d\n", ret);

    return scnprintf(buf, PAGE_SIZE, "Auto compensate: %s\n",
            value ? "Enable" : "Disable");
}

static DEVICE_ATTR(auto_compensate, S_IRUGO, auto_compensate_show, NULL);

static ssize_t updating_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "Updating: %s\n",
            cts_data->cts_dev.rtdata.updating ? "Y" : "N");
}

static DEVICE_ATTR(updating, S_IRUGO, updating_show, NULL);

static struct attribute *cts_dev_firmware_atts[] = {
    &dev_attr_curr_version.attr,
    &dev_attr_curr_ddi_version.attr,
    &dev_attr_rows.attr,
    &dev_attr_cols.attr,
    &dev_attr_res_x.attr,
    &dev_attr_res_y.attr,
#ifdef CONFIG_CTS_ESD_PROTECTION
    &dev_attr_esd_protection.attr,
#endif
    &dev_attr_auto_compensate.attr,
    &dev_attr_updating.attr,
    NULL
};

static const struct attribute_group cts_dev_firmware_attr_group = {
    .name = "cts_firmware",
    .attrs = cts_dev_firmware_atts,
};

/* Flash identification (read only) */
static ssize_t flash_info_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    const struct cts_flash *flash = cts_data->cts_dev.flash;

    /* Never probe here: that would enter program mode on a simple read */
    if (flash == NULL)
        return scnprintf(buf, PAGE_SIZE, "Flash not found\n");

    return scnprintf(buf, PAGE_SIZE,
            "%s:\n"
            "  JEDEC ID   : %06X\n"
            "  Page size  : 0x%zx\n"
            "  Sector size: 0x%zx\n"
            "  Block size : 0x%zx\n"
            "  Total size : 0x%zx\n",
            flash->name, flash->jedec_id, flash->page_size,
            flash->sector_size, flash->block_size,
            flash->total_size);
}

static DEVICE_ATTR(info, S_IRUGO, flash_info_show, NULL);

static struct attribute *cts_dev_flash_attrs[] = {
    &dev_attr_info.attr,
    NULL
};

static const struct attribute_group cts_dev_flash_attr_group = {
    .name = "flash",
    .attrs = cts_dev_flash_attrs,
};

/* Basic device information */
static ssize_t ic_type_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "IC Type : %s\n",
            cts_data->cts_dev.hwdata->name);
}

static DEVICE_ATTR(ic_type, S_IRUGO, ic_type_show, NULL);

static ssize_t irq_pin_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    cts_info("Read IRQ-PIN");

    return scnprintf(buf, PAGE_SIZE,
            "IRQ pin: %d, status: %d\n",
            cts_data->pdata->int_gpio,
            gpio_get_value(cts_data->pdata->int_gpio));
}

static DEVICE_ATTR(irq_pin, S_IRUGO, irq_pin_show, NULL);

static ssize_t irq_info_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    unsigned int trigger = irq_get_trigger_type(cts_data->pdata->irq);

    return scnprintf(buf, PAGE_SIZE, "IRQ num: %d, trigger flags: 0x%x\n",
            cts_data->pdata->irq, trigger);
}

static DEVICE_ATTR(irq_info, S_IRUGO, irq_info_show, NULL);

/* Feature toggles */
#ifdef CFG_CTS_GESTURE
static ssize_t gesture_en_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;

    return scnprintf(buf, PAGE_SIZE, "Gesture wakeup is %s\n",
            cts_is_gesture_wakeup_enabled(cts_dev) ? "enable" : "disable");
}

static ssize_t gesture_en_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    bool enable = sysfs_buf_is_true(buf);

    if (enable)
        cts_enable_gesture_wakeup(cts_dev);
    else
        cts_disable_gesture_wakeup(cts_dev);

    return count;
}

static DEVICE_ATTR(gesture_en, S_IRUSR | S_IWUSR,
        gesture_en_show, gesture_en_store);
#endif /* CFG_CTS_GESTURE */

static ssize_t cts_edge_restain_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    u8 direction;
    int ret;

    cts_info("Read sysfs '/%s'", attr->attr.name);

    cts_lock_device(cts_dev);
    ret = cts_tcs_get_panel_direction(cts_dev, &direction);
    cts_unlock_device(cts_dev);
    if (ret) {
        cts_err("get panel direction failed!");
        return scnprintf(buf, PAGE_SIZE, "Read error\n");
    }

    return scnprintf(buf, PAGE_SIZE, "direction: 0x%02x\n", direction);
}

static ssize_t cts_edge_restain_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    u8 direction;
    int ret;

    cts_info("Write sysfs '/%s' size %zu", attr->attr.name, count);

    switch (buf[0]) {
        case '0': direction = 0; break; /* normal */
        case '1': direction = 1; break; /* notch left */
        case '2': direction = 2; break; /* notch right */
        default:
            cts_info("Invalid arg for mode");
            return -EINVAL;
    }
    cts_info("direction = %d", direction);

    cts_lock_device(cts_dev);
    ret = cts_tcs_set_panel_direction(cts_dev, direction);
    cts_unlock_device(cts_dev);

    if (ret) {
        cts_err("Set edge restain failed");
        return -EIO;
    }

    return count;
}

static DEVICE_ATTR(edge_restain, S_IWUSR | S_IRUGO,
        cts_edge_restain_show, cts_edge_restain_store);

static ssize_t cts_game_mode_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    u8 enabled;
    int ret;

    cts_info("Read sysfs '/%s'", attr->attr.name);

    cts_lock_device(cts_dev);
    ret = cts_tcs_get_game_mode(cts_dev, &enabled);
    cts_unlock_device(cts_dev);
    if (ret) {
        cts_err("get game mode failed!");
        return scnprintf(buf, PAGE_SIZE, "Read error\n");
    }

    return scnprintf(buf, PAGE_SIZE, "game mode: 0x%02x\n", enabled);
}

static ssize_t cts_game_mode_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    bool enable;
    int ret;

    cts_info("Write sysfs '/%s' size %zu", attr->attr.name, count);

    if (!sysfs_buf_parse_bool(buf, &enable)) {
        cts_info("Invalid arg for game mode enable");
        return -EINVAL;
    }

    cts_lock_device(cts_dev);
    ret = cts_tcs_set_game_mode(cts_dev, enable);
    cts_unlock_device(cts_dev);
    if (ret) {
        cts_err("Set game mode failed");
        return -EIO;
    }

    return count;
}
static DEVICE_ATTR(game_mode,  S_IWUSR | S_IRUGO,
            cts_game_mode_show, cts_game_mode_store);

#ifdef CONFIG_CTS_TP_PROXIMITY
static ssize_t cts_proximity_mode_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    struct cts_firmware_status *status = (struct cts_firmware_status *)
            &cts_dev->rtdata.firmware_status;

    cts_info("Read sysfs '/%s'", attr->attr.name);

    return scnprintf(buf, PAGE_SIZE, "proximity mode: %d\n",
            status->proximity);
}

static ssize_t cts_proximity_mode_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    struct cts_device *cts_dev = &cts_data->cts_dev;
    bool enable;
    int ret;

    cts_info("Write sysfs '/%s' size %zu", attr->attr.name, count);

    if (!sysfs_buf_parse_bool(buf, &enable)) {
        cts_info("Invalid arg for proximity mode enable");
        return -EINVAL;
    }

    cts_lock_device(cts_dev);
    ret = cts_tcs_set_proximity_mode(cts_dev, enable);
    cts_unlock_device(cts_dev);
    if (ret) {
        cts_err("Set proximity mode failed");
        return -EIO;
    }

    return count;
}
static DEVICE_ATTR(proximity_mode,  S_IWUSR | S_IRUGO,
            cts_proximity_mode_show, cts_proximity_mode_store);
#endif /* CONFIG_CTS_TP_PROXIMITY */

static struct attribute *cts_dev_misc_atts[] = {
    &dev_attr_ic_type.attr,
    &dev_attr_irq_pin.attr,
    &dev_attr_irq_info.attr,
#ifdef CFG_CTS_GESTURE
    &dev_attr_gesture_en.attr,
#endif /* CFG_CTS_GESTURE */
    &dev_attr_edge_restain.attr,
    &dev_attr_game_mode.attr,
#ifdef CONFIG_CTS_TP_PROXIMITY
    &dev_attr_proximity_mode.attr,
#endif
    NULL
};

static const struct attribute_group cts_dev_misc_attr_group = {
    .name = "misc",
    .attrs = cts_dev_misc_atts,
};

static const struct attribute_group *cts_dev_attr_groups[] = {
    &cts_dev_firmware_attr_group,
    &cts_dev_flash_attr_group,
    &cts_dev_misc_attr_group,
    NULL
};

#ifdef CONFIG_BOARD_USES_DOUBLE_TAP_CTRL
static struct class *touchscreen_class;
static struct device *ts_class_dev;

static ssize_t gesture_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    return scnprintf(buf, PAGE_SIZE, "%u\n", cts_data->d_tap_flag);
}

static ssize_t gesture_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    unsigned int enable;

    if (kstrtouint(buf, 0, &enable))
        return -EINVAL;

    cts_lock_device(&cts_data->cts_dev);
    cts_data->s_tap_flag = 0;
    cts_data->d_tap_flag = (enable == 1);
    cts_unlock_device(&cts_data->cts_dev);

    return count;
}
static DEVICE_ATTR(gesture, S_IWUSR | S_IRUGO, gesture_show, gesture_store);

#ifdef CTS_STOWED_MODE_EN
static ssize_t stowed_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    cts_info("Stowed state = %d", cts_data->pdata->stowed_set);
    return scnprintf(buf, PAGE_SIZE, "0x%d\n", cts_data->pdata->stowed_set);
}

static ssize_t stowed_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t size)
{
    unsigned long mode = 0;
    int ret;
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);

    ret = kstrtoul(buf, 0, &mode);
    if (ret < 0) {
        cts_err("Failed to convert value");
        return -EINVAL;
    }

    cts_lock_device(&cts_data->cts_dev);
    cts_data->pdata->stowed_get = mode;
    if (cts_data->pdata->stowed_set == mode) {
        cts_dbg("Mode %lu already set", mode);
        ret = size;
        goto exit;
    }

    if (atomic_read(&cts_data->post_suspended) != 1 ||
        !cts_data->cts_dev.rtdata.gesture_wakeup_enabled) {
        cts_info("Skip stowed mode, post_suspended:%d",
            atomic_read(&cts_data->post_suspended));
        ret = size;
        goto exit;
    }

    switch (mode) {
    case 1:
        ret = enter_gesture_pocket_mode(&cts_data->cts_dev);
        if (ret) {
            cts_info("Enter stowed mode failed");
            goto exit;
        }
        break;
    case 0:
        ret = exit_gesture_pocket_mode(&cts_data->cts_dev);
        if (ret) {
            cts_info("Exit stowed mode failed");
            goto exit;
        }
        break;
    default:
        cts_info("Unsupported stowed mode %lu", mode);
    }
    cts_data->pdata->stowed_set = mode;
    cts_info("Set stowed mode %lu", mode);
    ret = size;
exit:
    cts_unlock_device(&cts_data->cts_dev);
    return ret;
}
static DEVICE_ATTR(stowed, S_IWUSR | S_IRUGO, stowed_show, stowed_store);
#endif /* CTS_STOWED_MODE_EN */

#ifdef CONFIG_GTP_LAST_TIME
static ssize_t timestamp_show(struct device *dev,
        struct device_attribute *attr, char *buf)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    ktime_t last_ktime;
    struct timespec64 last_ts;

    cts_lock_device(&cts_data->cts_dev);
    last_ktime = cts_data->last_event_time;
    cts_data->last_event_time = 0;
    cts_unlock_device(&cts_data->cts_dev);

    last_ts = ktime_to_timespec64(last_ktime);
    return scnprintf(buf, PAGE_SIZE, "%lld.%ld\n", last_ts.tv_sec,
            last_ts.tv_nsec);
}
static DEVICE_ATTR(timestamp, S_IRUGO, timestamp_show, NULL);
#endif /* CONFIG_GTP_LAST_TIME */

static int cts_dt2w_init(struct device *dev)
{
    struct chipone_ts_data *cts_data = dev_get_drvdata(dev);
    int ret;

    touchscreen_class = class_create(THIS_MODULE, "touchscreen");
    if (IS_ERR(touchscreen_class)) {
        ret = PTR_ERR(touchscreen_class);
        touchscreen_class = NULL;
        return ret;
    }

    ts_class_dev = device_create(touchscreen_class, NULL, 0, cts_data, "%s",
            cts_data->cts_dev.hwdata->name);
    if (IS_ERR(ts_class_dev)) {
        ret = PTR_ERR(ts_class_dev);
        ts_class_dev = NULL;
        class_unregister(touchscreen_class);
        touchscreen_class = NULL;
        return ret;
    }

    ret = device_create_file(ts_class_dev, &dev_attr_gesture);
    if (ret)
        goto err_unregister_class;

#ifdef CONFIG_GTP_LAST_TIME
    if (device_create_file(ts_class_dev, &dev_attr_timestamp))
        cts_warn("Create timestamp sysfs node failed");
#endif

#ifdef CTS_STOWED_MODE_EN
    ret = device_create_file(ts_class_dev, &dev_attr_stowed);
    if (ret)
        goto err_remove_gesture;
#endif

    return 0;

#ifdef CTS_STOWED_MODE_EN
err_remove_gesture:
    device_remove_file(ts_class_dev, &dev_attr_gesture);
#endif
err_unregister_class:
    device_unregister(ts_class_dev);
    ts_class_dev = NULL;
    class_unregister(touchscreen_class);
    touchscreen_class = NULL;
    return ret;
}

static void cts_dt2w_exit(void)
{
    if (!ts_class_dev)
        return;

#ifdef CONFIG_GTP_LAST_TIME
    device_remove_file(ts_class_dev, &dev_attr_timestamp);
#endif
#ifdef CTS_STOWED_MODE_EN
    device_remove_file(ts_class_dev, &dev_attr_stowed);
#endif
    device_remove_file(ts_class_dev, &dev_attr_gesture);
    device_unregister(ts_class_dev);
    ts_class_dev = NULL;
    class_unregister(touchscreen_class);
    touchscreen_class = NULL;
}
#endif /* CONFIG_BOARD_USES_DOUBLE_TAP_CTRL */

int cts_sysfs_add_device(struct device *dev)
{
    int ret = 0, i;

    cts_info("Add device attr groups");

    for (i = 0; cts_dev_attr_groups[i]; i++) {
        ret = sysfs_create_group(&dev->kobj, cts_dev_attr_groups[i]);
        if (ret) {
            while (--i >= 0)
                sysfs_remove_group(&dev->kobj, cts_dev_attr_groups[i]);
            break;
        }
    }

    if (ret) {
        cts_err("Add device attr failed %d", ret);
        return ret;
    }

    ret = sysfs_create_link(NULL, &dev->kobj, CFG_CTS_DEVICE_NAME);
    if (ret)
        cts_warn("Create sysfs link '%s' failed %d", CFG_CTS_DEVICE_NAME, ret);

#ifdef CONFIG_BOARD_USES_DOUBLE_TAP_CTRL
    ret = cts_dt2w_init(dev);
    if (ret)
        cts_err("Create touchscreen class failed %d", ret);
#endif

    return ret;
}

void cts_sysfs_remove_device(struct device *dev)
{
    int i;

    cts_info("Remove device attr groups");

    sysfs_remove_link(NULL, CFG_CTS_DEVICE_NAME);

#ifdef CONFIG_BOARD_USES_DOUBLE_TAP_CTRL
    cts_dt2w_exit();
#endif

    for (i = 0; cts_dev_attr_groups[i]; i++)
        sysfs_remove_group(&dev->kobj, cts_dev_attr_groups[i]);
}

#endif /* CONFIG_CTS_SYSFS */
