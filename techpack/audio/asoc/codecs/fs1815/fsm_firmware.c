/**
 * Copyright (C) Fourier Semiconductor Inc. 2016-2020. All rights reserved.
 * 2019-02-22 File created.
 */

#if defined(CONFIG_FSM_FIRMWARE)
#include "fsm_public.h"
#include <linux/firmware.h>
#include <linux/slab.h>

int fsm_firmware_init_sync(char *fw_name)
{
	fsm_config_t *cfg = fsm_get_config();
	const struct firmware *fw_cont;
	struct device *dev;
	int ret;

	if (fw_name == NULL) {
		pr_err("invalid firmware name");
		return -EINVAL;
	}
	if (cfg->force_fw) {
		pr_debug("force loading");
		cfg->force_fw = false;
		fsm_set_presets(NULL, 0);
	}
	if (fsm_get_presets()) {
		return MODULE_INITED;
	}
	dev = fsm_get_pdev();
	if (dev == NULL) {
		pr_err("invalid device");
		return -EINVAL;
	}

	pr_debug("loading %s in sync mode", fw_name);
	ret = request_firmware(&fw_cont, fw_name, dev);
	if (ret) {
		pr_err("request %s failed: %d", fw_name, ret);
		return ret;
	}
	ret = fsm_parse_preset(fw_cont->data, (uint32_t)fw_cont->size);
	release_firmware(fw_cont);
	if (ret) {
		pr_err("parse firmware fail: %d", ret);
		return ret;
	}

	return ret;
}

void fsm_firmware_deinit(void)
{
	fsm_set_presets(NULL, 0);
}
#endif
