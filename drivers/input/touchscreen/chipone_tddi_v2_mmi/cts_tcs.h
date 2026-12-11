#ifndef _CTS_TCS_H_
#define _CTS_TCS_H_

int cts_tcs_get_fw_ver(const struct cts_device *cts_dev, u16 *fwver);
int cts_tcs_get_lib_ver(const struct cts_device *cts_dev, u16 *libver);
int cts_tcs_get_ddi_ver(const struct cts_device *cts_dev, u8 *ddiver);
int cts_tcs_get_res_x(const struct cts_device *cts_dev, u16 *res_x);
int cts_tcs_get_res_y(const struct cts_device *cts_dev, u16 *res_y);
int cts_tcs_get_rows(const struct cts_device *cts_dev, u8 *rows);
int cts_tcs_get_cols(const struct cts_device *cts_dev, u8 *cols);
int cts_tcs_get_flip_x(const struct cts_device *cts_dev, bool *flip_x);
int cts_tcs_get_flip_y(const struct cts_device *cts_dev, bool *flip_y);
int cts_tcs_get_swap_axes(const struct cts_device *cts_dev, bool *swap_axes);
int cts_tcs_clr_gstr_ready_flag(const struct cts_device *cts_dev);

int cts_tcs_get_int_mode(const struct cts_device *cts_dev, u8 *int_mode);
int cts_tcs_get_int_keep_time(const struct cts_device *cts_dev,
        u16 *int_keep_time);
int cts_tcs_get_rawdata_target(const struct cts_device *cts_dev,
        u16 *rawdata_target);
int cts_tcs_get_esd_method(const struct cts_device *cts_dev, u8 *esd_method);

int cts_tcs_get_touchinfo(struct cts_device *cts_dev,
        struct cts_device_touch_info *touch_info);
int cts_tcs_get_touch_status(struct cts_device *cts_dev);
int cts_tcs_get_esd_protection(const struct cts_device *cts_dev,
        u8 *esd_protection);

int cts_tcs_read_hw_reg(const struct cts_device *cts_dev, u32 addr,
        u8 *buf, size_t size);

int cts_tcs_get_fw_id(const struct cts_device *cts_dev, u16 *fwid);

int cts_tcs_is_cneg_enabled(const struct cts_device *cts_dev, u8 *enabled);
int cts_tcs_set_pwr_mode(const struct cts_device *cts_dev, u8 pwr_mode);
int cts_tcs_get_has_int_data(const struct cts_device *cts_dev, bool *has);
int cts_tcs_get_int_data_types(const struct cts_device *cts_dev, u16 *type);
int cts_tcs_get_int_data_method(const struct cts_device *cts_dev, u8 *method);
int cts_tcs_calc_int_data_size(struct cts_device *cts_dev);

int cts_tcs_reset_device(const struct cts_device *cts_dev);

int cts_tcs_set_charger_plug(struct cts_device *cts_dev, u8 set);
int cts_tcs_set_earjack_plug(struct cts_device *cts_dev, u8 set);
int cts_tcs_set_panel_direction(const struct cts_device *cts_dev, u8 direction);
int cts_tcs_get_panel_direction(const struct cts_device *cts_dev, u8 *direction);
int cts_tcs_set_game_mode(struct cts_device *cts_dev, u8 enable);
int cts_tcs_get_game_mode(const struct cts_device *cts_dev, u8 *enabled);
int cts_tcs_set_proximity_mode(struct cts_device *cts_dev, u8 enable);
int cts_tcs_set_glove_mode(struct cts_device *cts_dev, u8 enable);
void cts_tcs_reinit_fw_status(struct cts_device *cts_dev);

#ifdef CONFIG_BOARD_USES_DOUBLE_TAP_CTRL
int cts_tcs_set_gesture_en_mask(const struct cts_device *cts_dev,
        bool d_tap, bool s_tap);
#endif

#endif /* _CTS_TCS_H_ */
