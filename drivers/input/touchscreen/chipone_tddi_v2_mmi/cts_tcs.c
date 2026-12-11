#include <linux/kernel.h>

#define LOG_TAG                    "TCS"

#include "cts_config.h"
#include "cts_firmware.h"
#include "cts_platform.h"
#include "cts_tcs.h"

#define TCS_WR_ADDR                         (0xF0)
#define TCS_RD_ADDR                         (0xF1)

#define TCS_READ_BIT                        (14)
#define TCS_WRITE_BIT                       (13)
/* raw touch info without data */
#define TOUCH_INFO_SIZ                      sizeof(struct cts_device_touch_info)
#define TCS_REPLY_TAIL_SIZ                  sizeof(tcs_rx_tail)
#define INT_DATA_INFO_SIZ                   (64)
#define INT_DATA_TYPE_LEN_SIZ               (4)
#define INT_DATA_VALID_INDEX                (TOUCH_INFO_SIZ + 62)
/* Largest reply read by the single field getters below (the XY info) */
#define TCS_FIELD_BUF_SIZ                   (10)

#pragma pack(1)
#ifdef CONFIG_CTS_I2C_HOST
typedef struct {
    u16 cmd;
    u16 datlen;
    u8 check_l;
    u8 check_h;
} tcs_tx_head;

typedef struct {
    u8 ecode;
    u16 cmd;
    u8 check_l;
    u8 check_h;
} tcs_rx_tail;
#else /* CONFIG_CTS_I2C_HOST */
typedef struct {
    u8 addr;
    u16 cmd;
    u16 datlen;
    u16 crc16;
} tcs_tx_head;
typedef struct {
    u8 ecode;
    u16 cmd;
    u16 crc16;
} tcs_rx_tail;
#endif /* CONFIG_CTS_I2C_HOST */
#pragma pack()

#define CMD_INFO_CHIP_FW_ID_RO                     (0x4003)
#define CMD_INFO_FW_VER_RO                         (0x4005)
#define CMD_INFO_TOUCH_XY_INFO_RO                  (0x4007)
#define CMD_INFO_MODULE_ID_RO                      (0x4011)
#define CMD_TP_DATA_OFFSET_AND_TYPE_CFG_RW         (0x6101)
#define CMD_TP_DATA_READ_START_RO                  (0x4102)
#define CMD_TP_DATA_COORDINATES_RO                 (0x4103)
#define CMD_TP_DATA_RAW_RO                         (0x4104)
#define CMD_TP_DATA_DIFF_RO                        (0x4105)
#define CMD_TP_DATA_BASE_RO                        (0x4106)
#define CMD_TP_DATA_CNEG_RO                        (0x410a)
#define CMD_TP_DATA_WR_REG_RAM_SEQUENCE_WO         (0x2114)
#define CMD_TP_DATA_WR_REG_RAM_BATCH_WO            (0x2115)
#define CMD_TP_DATA_WR_DDI_REG_SEQUENCE_WO         (0x2116)
#define CMD_GET_DATA_BY_POLLING_RO                 (0x4123)
#define CMD_TP_DATA_STATUS_RO                      (0x4125)
#define CMD_SYS_STS_READ_RO                        (0x4200)
#define CMD_SYS_STS_WORK_MODE_RW                   (0x6201)
#define CMD_SYS_STS_DAT_RDY_FLAG_RW                (0x6203)
#define CMD_SYS_STS_PWR_STATE_RW                   (0x6204)
#define CMD_SYS_STS_CHARGER_PLUGIN_RW              (0x6205)
#define CMD_SYS_STS_DDI_CODE_VER_RO                (0x4206)
#define CMD_SYS_STS_DAT_TRANS_IN_NORMAL_RW         (0x6207)
#define CMD_SYS_STS_VSTIM_LVL_RW                   (0x6208)
#define CMD_SYS_STS_CNEG_RDY_FLAG_RW               (0x6211)
#define CMD_SYS_STS_EP_PLUGIN_RW                   (0x6213)
#define CMD_SYS_STS_RESET_WO                       (0x2216)
#define CMD_SYS_STS_INT_TEST_EN_RW                 (0x6217)
#define CMD_SYS_STS_SET_INT_PIN_RW                 (0x6218)
#define CMD_SYS_STS_CNEG_RD_EN_RW                  (0x6219)
#define CMD_SYS_STS_HI_SENSE_EN_RW                 (0x621a)
#define CMD_SYS_STS_INT_MODE_RW                    (0x6223)
#define CMD_SYS_STS_INT_KEEP_TIME_RW               (0x6224)
#define CMD_SYS_STS_CURRENT_WORKMODE_RO            (0x4233)
#define CMD_SYS_STS_DATA_CAPTURE_SUPPORT_RO        (0x423f)
#define CMD_SYS_STS_DATA_CAPTURE_EN_RW             (0x6240)
#define CMD_SYS_STS_DATA_CAPTURE_FUNC_MAP_RW       (0x6241)
#define CMD_SYS_STS_PANEL_DIRECTION_RW             (0x6242)
#define CMD_SYS_STS_GAME_MODE_RW                   (0x624e)
#define CMD_SYS_STS_POCKET_MODE_EN_RW              (0x6250)
#define CMD_SYS_STS_PRODUCTION_TEST_EN_RW          (0x6252)
#define CMD_GSTR_WAKEUP_EN_RW                      (0x6301)
#define CMD_GSTR_DAT_RDY_FLAG_GSTR_RW              (0x631e)
#define CMD_GSTR_ENTER_MAP_RW                      (0x6328)
#define CMD_MNT_EN_RW                              (0x6401)
#define CMD_MNT_FORCE_EXIT_MNT_WO                  (0x2403)
#define CMD_DDI_ESD_EN_RW                          (0x6501)
#define CMD_DDI_ESD_OPTIONS_RW                     (0x6502)
#define CMD_CNEG_EN_RW                             (0x6601)
#define CMD_CNEG_OPTIONS_RW                        (0x6602)
#define CMD_COORD_FLIP_X_EN_RW                     (0x6702)
#define CMD_COORD_FLIP_Y_EN_RW                     (0x6703)
#define CMD_COORD_SWAP_AXES_EN_RW                  (0x6704)
#define CMD_PARA_PROXI_EN_RW                       (0x692a)
#define CMD_PARA_KUNCKLE_RW                        (0x694b)
#define CMD_OPENSHORT_EN_RW                        (0x6b01)
#define CMD_OPENSHORT_MODE_SEL_RW                  (0x6b02)
#define CMD_OPENSHORT_SHORT_SEL_RW                 (0x6b03)
#define CMD_OPENSHORT_SHORT_DISP_ON_EN_RW          (0x6b04)


#ifdef CONFIG_CTS_I2C_HOST
static void cts_tcs_i2c_fill_head(tcs_tx_head *txhdr, u16 cmd, u16 datlen)
{
    txhdr->cmd = cmd;
    txhdr->datlen = datlen;
    txhdr->check_l = ~((cmd & 0xff) + ((cmd >> 8) & 0xff)
            + (datlen & 0xff) + ((datlen >> 8) & 0xff));
    txhdr->check_h = 1;
}

static int cts_tcs_i2c_read_pack(u8 *tx, u16 cmd, u16 rdatalen)
{
    if (!(cmd & BIT(TCS_READ_BIT)))
        return 0;

    cts_tcs_i2c_fill_head((tcs_tx_head *) tx,
            (u16)(cmd & ~BIT(TCS_WRITE_BIT)), rdatalen);

    return sizeof(tcs_tx_head);
}

static int cts_tcs_i2c_write_pack(u8 *tx, u16 cmd, u8 *wdata, u16 wlen)
{
    int packlen;
    u8 check_l = 0;
    int i;

    if (!(cmd & BIT(TCS_WRITE_BIT)))
        return 0;

    cts_tcs_i2c_fill_head((tcs_tx_head *) tx,
            (u16)(cmd & ~BIT(TCS_READ_BIT)), wlen);
    packlen = sizeof(tcs_tx_head);

    if (wlen > 0) {
        memcpy(tx + sizeof(tcs_tx_head), wdata, wlen);
        for (i = 0; i < wlen; i++)
            check_l += wdata[i];
        tx[sizeof(tcs_tx_head) + wlen] = ~check_l;
        tx[sizeof(tcs_tx_head) + wlen + 1] = 1;
        packlen += wlen + 2;
    }

    return packlen;
}

static int cts_tcs_i2c_read(const struct cts_device *cts_dev, u16 cmd,
        u8 *buf, size_t len)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    int size = len + sizeof(tcs_rx_tail);
    u8 error_code;
    int txlen;
    int ret;

    txlen = cts_tcs_i2c_read_pack(pdata->i2c_fifo_buf, cmd, len);

    ret = cts_plat_i2c_read(pdata, CTS_DEV_NORMAL_MODE_I2CADDR,
        pdata->i2c_fifo_buf, txlen, pdata->i2c_rbuf, size, 3, 10);
    if (ret)
        return ret;

    error_code = pdata->i2c_rbuf[size - 5];
    if (error_code != 0) {
        cts_err("error code:0x%02x, send %04x, %04x recv", error_code,
                get_unaligned_le16(pdata->i2c_fifo_buf),
                get_unaligned_le16(pdata->i2c_rbuf + size - 4));
        return -EIO;
    }
    memcpy(buf, pdata->i2c_rbuf, len);

    return 0;
}

static int cts_tcs_i2c_write(const struct cts_device *cts_dev,
        u16 cmd, u8 *wbuf, size_t wlen)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    int txlen;

    txlen = cts_tcs_i2c_write_pack(pdata->i2c_fifo_buf, cmd, wbuf, wlen);

    return cts_plat_i2c_write(pdata, CTS_DEV_NORMAL_MODE_I2CADDR,
        pdata->i2c_fifo_buf, txlen, 3, 10);
}

static int cts_tcs_i2c_read_touch(const struct cts_device *cts_dev,
        u16 cmd, u8 *buf, size_t len)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    u8 error_code;
    int txlen;
    int ret;

    txlen = cts_tcs_i2c_read_pack(pdata->i2c_fifo_buf,
            cmd, len - sizeof(tcs_rx_tail));
    ret = cts_plat_i2c_read(pdata, CTS_DEV_NORMAL_MODE_I2CADDR,
        pdata->i2c_fifo_buf, txlen, pdata->i2c_rbuf, len, 3, 10);
    if (ret)
        return ret;

    error_code = pdata->i2c_rbuf[len - 5];
    if (error_code != 0) {
        cts_err("error code:0x%02x", error_code);
        return -EIO;
    }
    memcpy(buf, pdata->i2c_rbuf, len - sizeof(tcs_rx_tail));

    return 0;
}
#else /* CONFIG_CTS_I2C_HOST */
/* One SPI transfer, the chip select is toggled by hand if the platform needs */
static int cts_tcs_spi_sync(const struct cts_device *cts_dev,
        u8 *tx, u8 *rx, size_t len)
{
    struct chipone_ts_data *cts_data = container_of(cts_dev,
        struct chipone_ts_data, cts_dev);
    struct spi_transfer xfer;
    struct spi_message msg;
    int ret;

    memset(&xfer, 0, sizeof(xfer));
    xfer.speed_hz = cts_dev->pdata->spi_speed * 1000u;
    xfer.tx_buf = tx;
    xfer.rx_buf = rx;
    xfer.len = len;

    spi_message_init(&msg);
    spi_message_add_tail(&xfer, &msg);
#ifdef CFG_CTS_MANUAL_CS
    cts_plat_set_cs(cts_dev->pdata, 0);
#endif
    ret = spi_sync(cts_data->spi_client, &msg);
#ifdef CFG_CTS_MANUAL_CS
    cts_plat_set_cs(cts_dev->pdata, 1);
#endif

    return ret;
}

/* Check the command echo (log only) and the crc16 of a received reply */
static int cts_tcs_spi_check_reply(const u8 *tx, const u8 *rx, size_t rxlen)
{
    u16 crc16_recv, crc16_calc;
    u16 cmd_recv, cmd_send;

    cmd_recv = get_unaligned_le16(rx + rxlen - 4);
    cmd_send = get_unaligned_le16(tx + 1);
    if (cmd_recv != cmd_send)
        cts_dbg("cmd check error, send %04x != %04x recv", cmd_send, cmd_recv);

    crc16_recv = get_unaligned_le16(rx + rxlen - 2);
    crc16_calc = cts_crc16(rx, rxlen - 2);
    if (crc16_recv != crc16_calc) {
        cts_err("crc error: recv %04x != %04x calc", crc16_recv, crc16_calc);
        return -EIO;
    }

    return 0;
}

/* Send @tx, then read the reply in a separate transfer */
static int cts_tcs_spi_xtrans(const struct cts_device *cts_dev, u8 *tx,
        size_t txlen, u8 *rx, size_t rxlen)
{
    int ret;

    ret = cts_tcs_spi_sync(cts_dev, tx, NULL, txlen);
    if (ret < 0) {
        cts_err("spi_sync xfer[0] failed: %d", ret);
        return ret;
    }
    udelay(100);

    ret = cts_tcs_spi_sync(cts_dev, NULL, rx, rxlen);
    if (ret < 0) {
        cts_err("spi_sync xfer[1] failed: %d", ret);
        return ret;
    }

    ret = cts_tcs_spi_check_reply(tx, rx, rxlen);
    if (ret)
        return ret;
    udelay(100);

    return 0;
}

/* Send @tx and read the reply in one transfer (one chip select) */
static int cts_tcs_spi_xtrans_1_cs(const struct cts_device *cts_dev, u8 *tx,
        size_t txlen, u8 *rx, size_t rxlen)
{
    int ret;

    ret = cts_tcs_spi_sync(cts_dev, tx, rx, txlen > rxlen ? txlen : rxlen);
    if (ret < 0) {
        cts_err("spi_sync xfer[0] failed: %d", ret);
        return ret;
    }

    return cts_tcs_spi_check_reply(tx, rx, rxlen);
}

static void cts_tcs_spi_fill_head(tcs_tx_head *txhdr, u8 addr, u16 cmd,
        u16 datlen)
{
    txhdr->addr = addr;
    txhdr->cmd = cmd;
    txhdr->datlen = datlen;
    txhdr->crc16 = cts_crc16((const u8 *)txhdr, offsetof(tcs_tx_head, crc16));
}

static int cts_tcs_spi_read_pack(u8 *tx, u16 cmd, u16 rdatalen)
{
    if (!(cmd & BIT(TCS_READ_BIT)))
        return 0;

    cts_tcs_spi_fill_head((tcs_tx_head *) tx, TCS_RD_ADDR,
            (u16)(cmd & ~BIT(TCS_WRITE_BIT)), rdatalen);

    return sizeof(tcs_tx_head);
}

static int cts_tcs_spi_write_pack(u8 *tx, u16 cmd, u8 *wdata, u16 wdatalen)
{
    int packlen;
    u16 crc16;

    if (!(cmd & BIT(TCS_WRITE_BIT)))
        return 0;

    cts_tcs_spi_fill_head((tcs_tx_head *) tx, TCS_WR_ADDR,
            (u16)(cmd & ~BIT(TCS_READ_BIT)), wdatalen);
    packlen = sizeof(tcs_tx_head);

    if (wdatalen > 0) {
        memcpy(tx + sizeof(tcs_tx_head), wdata, wdatalen);
        crc16 = cts_crc16(wdata, wdatalen);
        tx[sizeof(tcs_tx_head) + wdatalen] = (crc16 >> 0) & 0xFF;
        tx[sizeof(tcs_tx_head) + wdatalen + 1] = (crc16 >> 8) & 0xFF;
        packlen += wdatalen + sizeof(crc16);
    }

    return packlen;
}

static int cts_tcs_spi_read(const struct cts_device *cts_dev,
        u16 cmd, u8 *rdata, size_t rdatalen)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    int txlen;
    int ret;

    txlen = cts_tcs_spi_read_pack(pdata->spi_tx_buf, cmd, rdatalen);
    if (txlen == 0) {
        cts_err("spi read pack len: %d", txlen);
        return -EINVAL;
    }

    ret = cts_tcs_spi_xtrans(cts_dev, pdata->spi_tx_buf, txlen,
            pdata->spi_rx_buf, rdatalen + sizeof(tcs_rx_tail));
    if (ret)
        return ret;

    memcpy(rdata, pdata->spi_rx_buf, rdatalen);

    return 0;
}

static int cts_tcs_spi_read_1_cs(const struct cts_device *cts_dev,
        u16 cmd, u8 *rdata, size_t rdatalen)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    int txlen;
    int ret;

    txlen = cts_tcs_spi_read_pack(pdata->spi_tx_buf, cmd, rdatalen);
    if (txlen == 0) {
        cts_err("spi read pack len: %d", txlen);
        return -EINVAL;
    }

    ret = cts_tcs_spi_xtrans_1_cs(cts_dev, pdata->spi_tx_buf, txlen,
            pdata->spi_rx_buf, rdatalen);
    if (ret)
        return ret;

    memcpy(rdata, pdata->spi_rx_buf, rdatalen);

    return 0;
}

static int cts_tcs_spi_write(const struct cts_device *cts_dev,
        u16 cmd, u8 *data, size_t wlen)
{
    struct cts_platform_data *pdata = cts_dev->pdata;
    int txlen;

    txlen = cts_tcs_spi_write_pack(pdata->spi_tx_buf, cmd, data, wlen);
    if (txlen == 0) {
        cts_err("spi write pack len: %d", txlen);
        return -EINVAL;
    }

    return cts_tcs_spi_xtrans(cts_dev, pdata->spi_tx_buf, txlen,
            pdata->spi_rx_buf, sizeof(tcs_rx_tail));
}
#endif /* CONFIG_CTS_I2C_HOST */

static int cts_tcs_read(const struct cts_device *cts_dev,
        u16 cmd, u8 *buf, size_t len)
{
#ifdef CONFIG_CTS_I2C_HOST
    return cts_tcs_i2c_read(cts_dev, cmd, buf, len);
#else
    return cts_tcs_spi_read(cts_dev, cmd, buf, len);
#endif
}

static int cts_tcs_write(const struct cts_device *cts_dev,
        u16 cmd, u8 *buf, size_t len)
{
#ifdef CONFIG_CTS_I2C_HOST
    return cts_tcs_i2c_write(cts_dev, cmd, buf, len);
#else
    return cts_tcs_spi_write(cts_dev, cmd, buf, len);
#endif
}

/* Read @len bytes of @cmd (including the reply tail) into cts_dev->int_data */
static int cts_tcs_read_int_data(struct cts_device *cts_dev, u16 cmd,
        size_t len)
{
#ifdef CONFIG_CTS_I2C_HOST
    return cts_tcs_i2c_read_touch(cts_dev, cmd, cts_dev->int_data, len);
#else
    return cts_tcs_spi_read_1_cs(cts_dev, cmd, cts_dev->int_data, len);
#endif
}

/*
 * Single field helpers: read @len bytes of @cmd and return the field found at
 * @offset. Only successful reads touch the output. @len <= TCS_FIELD_BUF_SIZ.
 */
static int cts_tcs_get_u8_at(const struct cts_device *cts_dev, u16 cmd,
        size_t len, size_t offset, u8 *val)
{
    u8 buf[TCS_FIELD_BUF_SIZ] = { 0 };
    int ret;

    ret = cts_tcs_read(cts_dev, cmd, buf, len);
    if (ret == 0)
        *val = buf[offset];

    return ret;
}

/* Little endian */
static int cts_tcs_get_u16_at(const struct cts_device *cts_dev, u16 cmd,
        size_t len, size_t offset, u16 *val)
{
    u8 buf[TCS_FIELD_BUF_SIZ] = { 0 };
    int ret;

    ret = cts_tcs_read(cts_dev, cmd, buf, len);
    if (ret == 0)
        *val = buf[offset] | (buf[offset + 1] << 8);

    return ret;
}

static int cts_tcs_get_u8(const struct cts_device *cts_dev, u16 cmd, u8 *val)
{
    return cts_tcs_get_u8_at(cts_dev, cmd, 1, 0, val);
}

static int cts_tcs_get_bool(const struct cts_device *cts_dev, u16 cmd,
        bool *val)
{
    u8 buf = 0;
    int ret;

    ret = cts_tcs_read(cts_dev, cmd, &buf, sizeof(buf));
    if (ret == 0)
        *val = !!buf;

    return ret;
}

static int cts_tcs_set_u8(const struct cts_device *cts_dev, u16 cmd, u8 val)
{
    return cts_tcs_write(cts_dev, cmd, &val, sizeof(val));
}

int cts_tcs_get_fw_ver(const struct cts_device *cts_dev, u16 *fwver)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_INFO_FW_VER_RO, 4, 0, fwver);
}

int cts_tcs_get_lib_ver(const struct cts_device *cts_dev, u16 *libver)
{
    /* Same reply as the firmware version, the library version follows it */
    return cts_tcs_get_u16_at(cts_dev, CMD_INFO_FW_VER_RO, 4, 2, libver);
}

int cts_tcs_get_fw_id(const struct cts_device *cts_dev, u16 *fwid)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_INFO_CHIP_FW_ID_RO, 4, 0, fwid);
}

int cts_tcs_get_ddi_ver(const struct cts_device *cts_dev, u8 *ddiver)
{
    return cts_tcs_get_u8(cts_dev, CMD_SYS_STS_DDI_CODE_VER_RO, ddiver);
}

int cts_tcs_get_res_x(const struct cts_device *cts_dev, u16 *res_x)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_INFO_TOUCH_XY_INFO_RO, 10, 0, res_x);
}

int cts_tcs_get_res_y(const struct cts_device *cts_dev, u16 *res_y)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_INFO_TOUCH_XY_INFO_RO, 10, 2, res_y);
}

int cts_tcs_get_rows(const struct cts_device *cts_dev, u8 *rows)
{
    return cts_tcs_get_u8_at(cts_dev, CMD_INFO_TOUCH_XY_INFO_RO, 10, 5, rows);
}

int cts_tcs_get_cols(const struct cts_device *cts_dev, u8 *cols)
{
    return cts_tcs_get_u8_at(cts_dev, CMD_INFO_TOUCH_XY_INFO_RO, 10, 4, cols);
}

int cts_tcs_get_flip_x(const struct cts_device *cts_dev, bool *flip_x)
{
    return cts_tcs_get_bool(cts_dev, CMD_COORD_FLIP_X_EN_RW, flip_x);
}

int cts_tcs_get_flip_y(const struct cts_device *cts_dev, bool *flip_y)
{
    return cts_tcs_get_bool(cts_dev, CMD_COORD_FLIP_Y_EN_RW, flip_y);
}

int cts_tcs_get_swap_axes(const struct cts_device *cts_dev, bool *swap_axes)
{
    return cts_tcs_get_bool(cts_dev, CMD_COORD_SWAP_AXES_EN_RW, swap_axes);
}

int cts_tcs_get_int_mode(const struct cts_device *cts_dev, u8 *int_mode)
{
    return cts_tcs_get_u8(cts_dev, CMD_SYS_STS_INT_MODE_RW, int_mode);
}

int cts_tcs_get_int_keep_time(const struct cts_device *cts_dev,
        u16 *int_keep_time)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_SYS_STS_INT_KEEP_TIME_RW, 2, 0,
            int_keep_time);
}

int cts_tcs_get_rawdata_target(const struct cts_device *cts_dev,
        u16 *rawdata_target)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_CNEG_OPTIONS_RW, 2, 0,
            rawdata_target);
}

int cts_tcs_get_esd_method(const struct cts_device *cts_dev, u8 *esd_method)
{
    return cts_tcs_get_u8(cts_dev, CMD_DDI_ESD_OPTIONS_RW, esd_method);
}

int cts_tcs_get_esd_protection(const struct cts_device *cts_dev,
        u8 *esd_protection)
{
    u8 buf[4] = { 0x01, 0x56, 0x81, 0x00 };
    int ret;

    ret = cts_tcs_write(cts_dev, CMD_TP_DATA_OFFSET_AND_TYPE_CFG_RW,
            buf, sizeof(buf));
    if (ret != 0)
        return ret;

    return cts_tcs_read(cts_dev, CMD_TP_DATA_OFFSET_AND_TYPE_CFG_RW,
            esd_protection, sizeof(u8));
}

int cts_tcs_clr_gstr_ready_flag(const struct cts_device *cts_dev)
{
    return cts_tcs_set_u8(cts_dev, CMD_GSTR_DAT_RDY_FLAG_GSTR_RW, 0);
}

int cts_tcs_read_hw_reg(const struct cts_device *cts_dev, u32 addr,
        u8 *regbuf, size_t size)
{
    u8 buf[4] = { 0 };
    int ret;

    buf[0] = 1;
    buf[1] = ((addr >> 0) & 0xFF);
    buf[2] = ((addr >> 8) & 0xFF);
    buf[3] = ((addr >> 16) & 0xFF);

    ret = cts_tcs_write(cts_dev, CMD_TP_DATA_OFFSET_AND_TYPE_CFG_RW,
            buf, sizeof(buf));
    if (ret != 0)
        return ret;

    return cts_tcs_read(cts_dev, CMD_TP_DATA_READ_START_RO, regbuf, size);
}

int cts_tcs_calc_int_data_size(struct cts_device *cts_dev)
{
    int data_size = TOUCH_INFO_SIZ + TCS_REPLY_TAIL_SIZ;
    u16 data_types = cts_dev->fwdata.int_data_types;
    u8 data_method = cts_dev->fwdata.int_data_method;
    size_t u8_siz, u16_siz;

    if (data_method == INT_DATA_METHOD_NONE) {
        cts_dev->fwdata.int_data_size = data_size;
        return 0;
    }

    /* Size of one type of data of the whole panel */
    u8_siz = cts_dev->hwdata->num_row * cts_dev->hwdata->num_col * sizeof(u8);
    u16_siz = cts_dev->hwdata->num_row * cts_dev->hwdata->num_col * sizeof(u16);

    if (data_method == INT_DATA_METHOD_DEBUG) {
        data_size += INT_DATA_INFO_SIZ;
        data_size += (INT_DATA_TYPE_LEN_SIZ + u16_siz);
        cts_dev->fwdata.int_data_size = data_size;
        return 0;
    }

    cts_info("data_method:%d, data_type:%d", data_method, data_types);
    if (data_types != INT_DATA_TYPE_NONE) {
        const u16 u16_types = INT_DATA_TYPE_RAWDATA |
            INT_DATA_TYPE_MANUAL_DIFF | INT_DATA_TYPE_REAL_DIFF |
            INT_DATA_TYPE_NOISE_DIFF | INT_DATA_TYPE_BASEDATA;

        data_size += INT_DATA_INFO_SIZ;
        data_size += hweight16(data_types & u16_types) *
            (INT_DATA_TYPE_LEN_SIZ + u16_siz);
        if (data_types & INT_DATA_TYPE_CNEGDATA)
            data_size += (INT_DATA_TYPE_LEN_SIZ + u8_siz);
    }

    cts_info("data_size: %d", data_size);
    cts_dev->fwdata.int_data_size = data_size;

    return 0;
}

int cts_tcs_reset_device(const struct cts_device *cts_dev)
{
    return cts_plat_reset_device(cts_dev->pdata);
}

int cts_tcs_get_touchinfo(struct cts_device *cts_dev,
        struct cts_device_touch_info *touch_info)
{
    size_t size = cts_dev->fwdata.int_data_size;
    int ret;

    if (!size)
        size = TOUCH_INFO_SIZ + TCS_REPLY_TAIL_SIZ;

    memset(touch_info, 0, sizeof(*touch_info));

    ret = cts_tcs_read_int_data(cts_dev, CMD_TP_DATA_COORDINATES_RO, size);
    if (unlikely(ret != 0)) {
        cts_err("Read touch info failed %d", ret);
        return ret;
    }
    memcpy(touch_info, cts_dev->int_data, sizeof(*touch_info));

#ifdef CFG_CTS_HEARTBEAT_MECHANISM
    if (unlikely((touch_info->debug_msg.reset_flag & 0xFFFFFF) != 0xFFFFFF
    && (touch_info->debug_msg.reset_flag & 0xFFFF) != 0xFFFF)) {
        cts_err("reset flag:0x%08x error", touch_info->debug_msg.reset_flag);
        cts_show_touch_debug_msg(&touch_info->debug_msg);
    }
#endif

    return ret;
}

int cts_tcs_get_touch_status(struct cts_device *cts_dev)
{
    return cts_tcs_read(cts_dev, CMD_TP_DATA_STATUS_RO,
            cts_dev->int_data, TOUCH_INFO_SIZ);
}

int cts_tcs_is_cneg_enabled(const struct cts_device *cts_dev, u8 *enabled)
{
    return cts_tcs_get_u8(cts_dev, CMD_CNEG_EN_RW, enabled);
}

int cts_tcs_set_pwr_mode(const struct cts_device *cts_dev, u8 pwr_mode)
{
    return cts_tcs_set_u8(cts_dev, CMD_SYS_STS_PWR_STATE_RW, pwr_mode);
}

static struct cts_firmware_status *cts_tcs_fw_status(struct cts_device *cts_dev)
{
    return (struct cts_firmware_status *)&cts_dev->rtdata.firmware_status;
}

/* Write a feature switch of the firmware, @name is only used by the logs */
static int cts_tcs_set_fw_flag(struct cts_device *cts_dev, u16 cmd,
        const char *name, u8 val)
{
    int ret;

    cts_info("Set %s enable:%d", name, val);

    ret = cts_tcs_set_u8(cts_dev, cmd, val);
    if (ret)
        cts_err("Set %s failed!", name);

    return ret;
}

int cts_tcs_set_charger_plug(struct cts_device *cts_dev, u8 set)
{
    cts_tcs_fw_status(cts_dev)->charger = set;

    return cts_tcs_set_fw_flag(cts_dev, CMD_SYS_STS_CHARGER_PLUGIN_RW,
            "charger", set);
}

int cts_tcs_set_earjack_plug(struct cts_device *cts_dev, u8 set)
{
    cts_tcs_fw_status(cts_dev)->earjack = set;

    return cts_tcs_set_fw_flag(cts_dev, CMD_SYS_STS_EP_PLUGIN_RW,
            "earjack", set);
}

int cts_tcs_set_panel_direction(const struct cts_device *cts_dev, u8 direction)
{
    return cts_tcs_set_u8(cts_dev, CMD_SYS_STS_PANEL_DIRECTION_RW, direction);
}

int cts_tcs_get_panel_direction(const struct cts_device *cts_dev, u8 *direction)
{
    return cts_tcs_get_u8(cts_dev, CMD_SYS_STS_PANEL_DIRECTION_RW, direction);
}

int cts_tcs_set_game_mode(struct cts_device *cts_dev, u8 enable)
{
    cts_tcs_fw_status(cts_dev)->game = enable;

    return cts_tcs_set_fw_flag(cts_dev, CMD_SYS_STS_GAME_MODE_RW,
            "game", enable);
}

int cts_tcs_get_game_mode(const struct cts_device *cts_dev, u8 *enabled)
{
    return cts_tcs_get_u8(cts_dev, CMD_SYS_STS_GAME_MODE_RW, enabled);
}

int cts_tcs_get_has_int_data(const struct cts_device *cts_dev, bool *has)
{
    return cts_tcs_get_bool(cts_dev, CMD_SYS_STS_DATA_CAPTURE_SUPPORT_RO, has);
}

int cts_tcs_get_int_data_types(const struct cts_device *cts_dev, u16 *type)
{
    return cts_tcs_get_u16_at(cts_dev, CMD_SYS_STS_DATA_CAPTURE_FUNC_MAP_RW,
            2, 0, type);
}

int cts_tcs_get_int_data_method(const struct cts_device *cts_dev, u8 *method)
{
    return cts_tcs_get_u8(cts_dev, CMD_SYS_STS_DATA_CAPTURE_EN_RW, method);
}

int cts_tcs_set_proximity_mode(struct cts_device *cts_dev, u8 enable)
{
    cts_tcs_fw_status(cts_dev)->proximity = enable;

    return cts_tcs_set_fw_flag(cts_dev, CMD_PARA_PROXI_EN_RW,
            "proximity", enable);
}

static int cts_tcs_set_knuckle_mode(struct cts_device *cts_dev, u8 enable)
{
    cts_tcs_fw_status(cts_dev)->knuckle = enable;

    return cts_tcs_set_fw_flag(cts_dev, CMD_PARA_KUNCKLE_RW,
            "knuckle", enable);
}

int cts_tcs_set_glove_mode(struct cts_device *cts_dev, u8 enable)
{
    cts_tcs_fw_status(cts_dev)->glove = enable;

    return cts_tcs_set_fw_flag(cts_dev, CMD_SYS_STS_HI_SENSE_EN_RW,
            "glove", enable);
}

static int cts_tcs_set_pocket_enable(struct cts_device *cts_dev, u8 enable)
{
    cts_tcs_fw_status(cts_dev)->pocket = enable;

    return cts_tcs_set_fw_flag(cts_dev, CMD_SYS_STS_POCKET_MODE_EN_RW,
            "pocket", enable);
}

#ifdef CONFIG_BOARD_USES_DOUBLE_TAP_CTRL
int cts_tcs_set_gesture_en_mask(const struct cts_device *cts_dev,
        bool d_tap, bool s_tap)
{
    u8 buf[4] = { 0 };

    buf[0] = d_tap ? 1 : 0;
    buf[2] = s_tap ? 0x80 : 0;

    cts_info("set gesture bit:0x%02x%02x%02x", buf[2], buf[1], buf[0]);

    return cts_tcs_write(cts_dev, CMD_GSTR_ENTER_MAP_RW, buf, sizeof(buf));
}
#endif

void cts_tcs_reinit_fw_status(struct cts_device *cts_dev)
{
    struct cts_firmware_status *status = cts_tcs_fw_status(cts_dev);

    cts_tcs_set_charger_plug(cts_dev, status->charger);
    cts_tcs_set_proximity_mode(cts_dev, status->proximity);
    cts_tcs_set_earjack_plug(cts_dev, status->earjack);
    cts_tcs_set_knuckle_mode(cts_dev, status->knuckle);
    cts_tcs_set_glove_mode(cts_dev, status->glove);
    cts_tcs_set_pocket_enable(cts_dev, status->pocket);
    cts_tcs_set_game_mode(cts_dev, status->game);
}
