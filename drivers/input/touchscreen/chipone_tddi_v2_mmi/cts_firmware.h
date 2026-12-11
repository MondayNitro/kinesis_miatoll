#ifndef CTS_FIRMWARE_H
#define CTS_FIRMWARE_H

#include "cts_config.h"
#include <linux/firmware.h>
#include <linux/vmalloc.h>

struct cts_firmware {
    const char *name;    /* non-NULL for builtin firmware */
    u32 hwid;
    u16 fwid;

    u8 *data;
    size_t size;
    const struct firmware *fw;
};

#define FIRMWARE_VERSION_OFFSET     0x100
#define FIRMWARE_VERSION(firmware)  \
    get_unaligned_le16((firmware)->data + FIRMWARE_VERSION_OFFSET)

struct cts_device;

extern const struct cts_firmware *cts_request_firmware(
    const struct cts_device *cts_dev);
extern void cts_release_firmware(const struct cts_firmware *firmware);

extern bool cts_is_firmware_updating(const struct cts_device *cts_dev);

extern int cts_update_firmware(struct cts_device *cts_dev,
    const struct cts_firmware *firmware, bool to_flash);

extern u16 cts_crc16(const u8 *data, size_t len);
extern u32 cts_crc32(const u8 *data, size_t len);

#endif /* CTS_FIRMWARE_H */
