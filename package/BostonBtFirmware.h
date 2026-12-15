/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonBtFirmware.h - the firmware files of boston's Bluetooth controller (Qualcomm WCN399x family: "Apache" = WCN3988-class,
 * "Cherokee" = WCN3990/3991-class): which rampatch + NVM pair a controller takes, the rampatch's TLV header, the NVM tag edits and
 * which download segments the controller acknowledges. Pure functions over byte buffers (no kernel calls, no allocation), so this
 * file is also built on the host and tested against the device's own files.
 *
 * Facts used (no code copied):
 * - The pair table is the stock Android HAL's (vendor/lib64/hw/android.hardware.bluetooth@1.0-impl-qti.so,
 *   PatchDLManager::LoadPatchMaptable; its key is soc id << 32 | product id << 16 | ROM version, as the EDL version reply gives
 *   them). boston's controller answers soc 0x40020150, product 0x000a, ROM 0x0201 = "APACHE_VER_1_2_1" -> apbtfw11.tlv +
 *   apnv11.bin. The family fallback follows Linux btqca.c's naming rule (Apache: ROM nibbles >> 5, Cherokee: >> 4).
 * - TLV layouts (type/length word, the rampatch header with its download mode at byte 14, NVM tag sets of 12-byte tag headers,
 *   a type-4 wrapper around several sets), the 243-byte segments and the acknowledgement rule per download mode, as the same HAL
 *   (PatchDLManager::ReadTlvInfo, TlvDnldReq, TlvDnldSegment) and Linux btqca.c use them.
 * - The NVM edits of the HAL's in-band-sleep-disabled path (ReadTlvInfo, legacy NVM format): tag 17 (HCI transport) byte 0
 *   bit 7 = software in-band sleep (cleared), tag 17 byte <baud index> = the UART baud code; tag 27 (deep sleep) byte 0 bit 0
 *   (cleared). Only tags of type-2 sets are edited.
 */
#ifndef BOSTON_BT_FIRMWARE_H
#define BOSTON_BT_FIRMWARE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define BOSTON_BT_FW_SEGMENT    243u                    /* rampatch/NVM bytes per EDL_PATCH_TLV_REQ (0xfc00 [0x1e, n, ...]) */
#define BOSTON_BT_FW_MAX_FILE   (1024u * 1024u)         /* the largest file this port reads (apbtfw11.tlv is 227732) */

enum {
	BOSTON_BT_TLV_PATCH = 1,
	BOSTON_BT_TLV_NVM = 2,
	BOSTON_BT_TLV_NVM_SETS = 4,     /* a wrapper around several tag sets (type 2 = the NVM tags, type 3 = another set) */
};

/* QCA UART baud codes: NVM tag 17's baud byte and the parameter of vendor command 0xfc48. */
enum {
	BOSTON_BT_BAUD_115200 = 0x00,
	BOSTON_BT_BAUD_3000000 = 0x0e,
	BOSTON_BT_BAUD_3200000 = 0x11,
	BOSTON_BT_BAUD_MAX_CODE = 0x12, /* 3500000: the highest code there is */
};

enum {
	BOSTON_BT_FAMILY_CHEROKEE = 1,
	BOSTON_BT_FAMILY_APACHE = 2,
};

/* Negative results of the functions below. */
enum {
	BOSTON_BT_FW_OK = 0,
	BOSTON_BT_FW_SHORT = -1,        /* shorter than its header */
	BOSTON_BT_FW_TYPE = -2,         /* not the TLV type expected */
	BOSTON_BT_FW_LENGTH = -3,       /* a length field points past the file or its set */
	BOSTON_BT_FW_NO_TAG17 = -4,     /* no HCI transport tag (17) in any type-2 set */
	BOSTON_BT_FW_BAUD = -5,         /* tag 17 is too short for the baud byte, or that byte is not a baud code (wrong layout) */
	BOSTON_BT_FW_REPORT = -6,       /* more changes than the report holds */
	BOSTON_BT_FW_UNKNOWN = -7,      /* no rule for this controller / a download mode this file does not know */
	BOSTON_BT_FW_NO_TAG2 = -8,      /* no 6-byte BD address tag (2) in any type-2 set */
};

struct boston_bt_fw_choice {
	const char *name;               /* the stock HAL's name ("APACHE_VER_1_2_1"), or "family rule" */
	char patch[24], nvm[24];        /* file names in /image of the bluetooth partition */
	uint8_t baud_index;             /* the byte of NVM tag 17's data that holds the baud code */
	uint8_t exact;                  /* 1: (soc, product, rom) is in the stock table; 0: named by the family rule */
	uint8_t family;                 /* BOSTON_BT_FAMILY_* */
};
/* The pair for a controller's EDL version reply: 0, or BOSTON_BT_FW_UNKNOWN when the soc id is in no family known here. */
int boston_bt_fw_select(uint32_t soc, uint16_t product, uint16_t rom, struct boston_bt_fw_choice *choice);

struct boston_bt_patch_info {
	uint32_t tlv_length;            /* bytes after the 4-byte type/length word */
	uint32_t total_size, data_length, entry;
	uint8_t format, signature, download_mode;
	uint16_t product, rom, patch_version;
};
/* The rampatch's header (type 1 TLV): 0, or BOSTON_BT_FW_SHORT / _TYPE / _LENGTH. */
int boston_bt_fw_patch_info(const uint8_t *file, size_t size, struct boston_bt_patch_info *info);

/* What the controller sends back for one segment of a download. */
enum boston_bt_fw_ack {
	BOSTON_BT_FW_ACK_NONE = 0,      /* nothing */
	BOSTON_BT_FW_ACK_EVENT = 1,     /* one acknowledgement: the vendor event (VSE style) or the command complete (CC style) */
	BOSTON_BT_FW_ACK_EVENT_CC = 2,  /* VSE style: the vendor event, then a command complete */
};
/* The whole file goes in segments of BOSTON_BT_FW_SEGMENT bytes (the last one shorter unless the size divides). */
unsigned boston_bt_fw_segments(size_t size);
/* patch != 0: the rampatch with its header's download mode (0 none skipped: every segment gets the event and a command complete;
 * 1 vendor events skipped / 3 both skipped: only the last segment is acknowledged, by the event; 2 command completes skipped: every
 * segment gets the event). patch == 0: the NVM, every segment gets the event and a command complete. Returns a
 * boston_bt_fw_ack, or BOSTON_BT_FW_UNKNOWN for a mode above 3. */
int boston_bt_fw_segment_ack(int patch, uint8_t mode, unsigned index, unsigned count);

struct boston_bt_nvm_change {
	uint32_t offset;                /* in the file */
	uint16_t tag;
	uint8_t index, before, after;   /* byte index in the tag's data */
};
struct boston_bt_nvm_report {
	unsigned sets, tags;            /* type-2 sets walked and the tags in them */
	int tag17_offset, tag27_offset; /* file offset of the first tag 17 / 27 data, -1 when absent */
	uint8_t tag17_len, tag17[12];   /* tag 17's length and its first bytes before the edit */
	uint8_t tag27_len, tag27[4];
	unsigned changes;               /* bytes that actually changed */
	struct boston_bt_nvm_change change[8];
};
/* Edits the NVM file in place for a controller without in-band sleep: in every type-2 set (bare, or in a type-4 wrapper) tag 17
 * byte 0 &= 0x7f (software in-band sleep off), tag 17 byte baud_index = baud_code, tag 27 byte 0 &= 0xfe (deep sleep off). The
 * whole file is checked first; on an error nothing is changed. 0, or a negative BOSTON_BT_FW_* code. */
int boston_bt_fw_nvm_edit(uint8_t *file, size_t size, unsigned baud_index, uint8_t baud_code, struct boston_bt_nvm_report *report);

/* Milestone 5: writes the controller's BD address into NVM tag 2 of every type-2 set (bare, or in a type-4 wrapper), as the stock
 * HAL does (ReadTlvInfo, TAG_NUM_2), so the address survives the HCI_Reset that iOS's bluetoothd sends. address is most
 * significant octet first (as displayed); the tag holds it least significant octet first, the HCI byte order (apnv11.bin's default
 * 39:80:12:74:08:00 is stored "00 08 74 12 80 39" at file offset 20; Linux btqca reads the tag into a bdaddr_t). The whole file is
 * checked first; on an error nothing changes. 0 and *offset = the file offset of the first tag 2's data (*written = tags set), or
 * BOSTON_BT_FW_NO_TAG2 / _SHORT / _TYPE / _LENGTH. */
int boston_bt_fw_nvm_set_bdaddr(uint8_t *file, size_t size, const uint8_t address[6], unsigned *written, int *offset);

const char *boston_bt_fw_error(int code);

#ifdef __cplusplus
}
#endif
#endif
