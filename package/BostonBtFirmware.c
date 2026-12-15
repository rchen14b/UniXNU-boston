/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BostonBtFirmware.c - see BostonBtFirmware.h. Written for boston from the facts listed there (the stock HAL's pair table and NVM
 * handling, the TLV layouts as btqca.c reads them); no code copied.
 */
#include "BostonBtFirmware.h"
#include <string.h>

static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* ---- which files ------------------------------------------------------------------------------------------------------------- */

struct rule {
	uint32_t soc;
	uint16_t product, rom;
	const char *name, *patch, *nvm;
	uint8_t baud_index, family;
};

/* The Cherokee and Apache rows of the stock HAL's map (chip version -> rampatch, NVM). Tag 17's baud byte: byte 2 in the legacy NVM
 * format (Apache, Cherokee 2.x: "82 01 11 08 ..." with 0x11 = 3.2 Mbaud), byte 1 in the Cherokee 3.x files ("15 11 22 00 ..."). */
static const struct rule rules[] = {
	{0x40010200u, 0x000a, 0x0200, "CHEROKEE_VER_2_0", "crbtfw20.tlv", "crnv20.bin", 2, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40010201u, 0x000a, 0x0200, "CHEROKEE_VER_2_0_1", "crbtfw20.tlv", "crnv20.bin", 2, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40010214u, 0x000a, 0x0201, "CHEROKEE_VER_2_1", "crbtfw21.tlv", "crnv21.bin", 2, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40010224u, 0x000a, 0x1001, "CHEROKEE_VER_2_1_1", "crbtfw21.tlv", "crnv21.bin", 2, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40010310u, 0x000a, 0x0300, "CHEROKEE_VER_3_1", "crbtfw30.tlv", "crnv30.bin", 1, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40010320u, 0x000a, 0x0302, "CHEROKEE_VER_3_2", "crbtfw32.tlv", "crnv32.bin", 1, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40014320u, 0x000a, 0x0302, "CHEROKEE_VER_3_2", "crbtfw32.tlv", "crnv32u.bin", 1, BOSTON_BT_FAMILY_CHEROKEE},
	{0x40020120u, 0x000a, 0x0200, "APACHE_VER_1_0_0", "apbtfw10.tlv", "apnv10.bin", 2, BOSTON_BT_FAMILY_APACHE},
	{0x40020130u, 0x000a, 0x0201, "APACHE_VER_1_1_0", "apbtfw11.tlv", "apnv11.bin", 2, BOSTON_BT_FAMILY_APACHE},
	{0x40020140u, 0x000a, 0x0201, "APACHE_VER_1_2_0", "apbtfw11.tlv", "apnv11.bin", 2, BOSTON_BT_FAMILY_APACHE},
	{0x40020150u, 0x000a, 0x0201, "APACHE_VER_1_2_1", "apbtfw11.tlv", "apnv11.bin", 2, BOSTON_BT_FAMILY_APACHE},
};

/* prefix + two lower-case hex digits + suffix into out[24] */
static void file_name(char out[24], const char *prefix, unsigned value, const char *suffix)
{
	static const char digits[] = "0123456789abcdef";
	size_t at = 0;
	for (; *prefix && at < 20; prefix++) out[at++] = *prefix;
	out[at++] = digits[(value >> 4) & 0xfu];
	out[at++] = digits[value & 0xfu];
	for (; *suffix && at < 23; suffix++) out[at++] = *suffix;
	out[at] = 0;
}

static void copy_name(char out[24], const char *in)
{
	size_t at = 0;
	for (; in[at] && at < 23; at++) out[at] = in[at];
	out[at] = 0;
}

int boston_bt_fw_select(uint32_t soc, uint16_t product, uint16_t rom, struct boston_bt_fw_choice *choice)
{
	memset(choice, 0, sizeof(*choice));
	for (size_t i = 0; i < sizeof(rules) / sizeof(rules[0]); i++) {
		const struct rule *r = &rules[i];
		if (r->soc != soc || r->product != product || r->rom != rom) continue;
		choice->name = r->name;
		copy_name(choice->patch, r->patch);
		copy_name(choice->nvm, r->nvm);
		choice->baud_index = r->baud_index;
		choice->family = r->family;
		choice->exact = 1;
		return BOSTON_BT_FW_OK;
	}
	/* Not in the table: btqca's naming by family. */
	choice->name = "family rule";
	if ((soc & 0xffff0000u) == 0x40020000u) {
		const unsigned v = ((rom & 0xf00u) >> 5) | (rom & 0xfu);
		file_name(choice->patch, "apbtfw", v, ".tlv");
		file_name(choice->nvm, "apnv", v, ".bin");
		choice->baud_index = 2;
		choice->family = BOSTON_BT_FAMILY_APACHE;
		return BOSTON_BT_FW_OK;
	}
	if ((soc & 0xffff0000u) == 0x40010000u) {
		const unsigned v = ((rom & 0xf00u) >> 4) | (rom & 0xfu);
		file_name(choice->patch, "crbtfw", v, ".tlv");
		file_name(choice->nvm, "crnv", v, soc == 0x40014320u ? "u.bin" : ".bin");
		choice->baud_index = rom >= 0x0300 ? 1 : 2;
		choice->family = BOSTON_BT_FAMILY_CHEROKEE;
		return BOSTON_BT_FW_OK;
	}
	choice->name = "none";
	return BOSTON_BT_FW_UNKNOWN;
}

/* ---- the rampatch ------------------------------------------------------------------------------------------------------------ */

int boston_bt_fw_patch_info(const uint8_t *file, size_t size, struct boston_bt_patch_info *info)
{
	memset(info, 0, sizeof(*info));
	if (!file || size < 4 + 24) return BOSTON_BT_FW_SHORT;
	const uint32_t type_len = le32(file);
	if ((type_len & 0xffu) != BOSTON_BT_TLV_PATCH) return BOSTON_BT_FW_TYPE;
	info->tlv_length = type_len >> 8;
	if (info->tlv_length < 24 || info->tlv_length > size - 4) return BOSTON_BT_FW_LENGTH;
	const uint8_t *h = file + 4;
	info->total_size = le32(h);
	info->data_length = le32(h + 4);
	info->format = h[8];
	info->signature = h[9];
	info->download_mode = h[10];
	info->product = le16(h + 12);
	info->rom = le16(h + 14);
	info->patch_version = le16(h + 16);
	info->entry = le32(h + 20);
	return BOSTON_BT_FW_OK;
}

/* ---- the download ------------------------------------------------------------------------------------------------------------ */

unsigned boston_bt_fw_segments(size_t size)
{
	return (unsigned)((size + BOSTON_BT_FW_SEGMENT - 1) / BOSTON_BT_FW_SEGMENT);
}

int boston_bt_fw_segment_ack(int patch, uint8_t mode, unsigned index, unsigned count)
{
	const int last = index + 1 >= count;
	if (!patch) return BOSTON_BT_FW_ACK_EVENT_CC;
	switch (mode) {
	case 0: return BOSTON_BT_FW_ACK_EVENT_CC;                       /* SKIP_EVT_NONE */
	case 1:                                                         /* SKIP_EVT_VSE */
	case 3: return last ? BOSTON_BT_FW_ACK_EVENT : BOSTON_BT_FW_ACK_NONE;   /* SKIP_EVT_VSE_CC: only the last, by its event */
	case 2: return BOSTON_BT_FW_ACK_EVENT;                          /* SKIP_EVT_CC */
	default: return BOSTON_BT_FW_UNKNOWN;
	}
}

/* ---- the NVM ----------------------------------------------------------------------------------------------------------------- */

static int note_change(struct boston_bt_nvm_report *r, uint32_t offset, uint16_t tag, uint8_t index, uint8_t before, uint8_t after)
{
	if (before == after) return BOSTON_BT_FW_OK;
	if (r->changes >= sizeof(r->change) / sizeof(r->change[0])) return BOSTON_BT_FW_REPORT;
	struct boston_bt_nvm_change *c = &r->change[r->changes++];
	c->offset = offset;
	c->tag = tag;
	c->index = index;
	c->before = before;
	c->after = after;
	return BOSTON_BT_FW_OK;
}

/* One type-2 set: tags at file[start, start + length). apply = 0 checks only. */
static int walk_set(uint8_t *file, size_t start, size_t length, unsigned baud_index, uint8_t baud_code, int apply,
    struct boston_bt_nvm_report *r)
{
	size_t at = 0;
	r->sets++;
	while (at + 12 <= length) {
		const uint8_t *h = file + start + at;
		const uint16_t tag = le16(h), tag_len = le16(h + 2);
		if (tag_len > length - at - 12) return BOSTON_BT_FW_LENGTH;
		uint8_t *data = file + start + at + 12;
		const uint32_t offset = (uint32_t)(start + at + 12);
		r->tags++;
		if (tag == 17) {
			if (!tag_len || baud_index >= tag_len || data[baud_index] > BOSTON_BT_BAUD_MAX_CODE) return BOSTON_BT_FW_BAUD;
			if (r->tag17_offset < 0) {
				r->tag17_offset = (int)offset;
				r->tag17_len = (uint8_t)(tag_len > 255 ? 255 : tag_len);
				memcpy(r->tag17, data, tag_len < sizeof(r->tag17) ? tag_len : sizeof(r->tag17));
			}
			if (apply) {
				int rc = note_change(r, offset, tag, 0, data[0], (uint8_t)(data[0] & 0x7fu));
				if (rc) return rc;
				data[0] &= 0x7fu;
				rc = note_change(r, offset + baud_index, tag, (uint8_t)baud_index, data[baud_index], baud_code);
				if (rc) return rc;
				data[baud_index] = baud_code;
			}
		} else if (tag == 27 && tag_len) {
			if (r->tag27_offset < 0) {
				r->tag27_offset = (int)offset;
				r->tag27_len = (uint8_t)(tag_len > 255 ? 255 : tag_len);
				memcpy(r->tag27, data, tag_len < sizeof(r->tag27) ? tag_len : sizeof(r->tag27));
			}
			if (apply) {
				const int rc = note_change(r, offset, tag, 0, data[0], (uint8_t)(data[0] & 0xfeu));
				if (rc) return rc;
				data[0] &= 0xfeu;
			}
		}
		at += 12u + tag_len;
	}
	return BOSTON_BT_FW_OK;
}

static int walk(uint8_t *file, size_t size, unsigned baud_index, uint8_t baud_code, int apply, struct boston_bt_nvm_report *r)
{
	memset(r, 0, sizeof(*r));
	r->tag17_offset = r->tag27_offset = -1;
	if (!file || size < 4) return BOSTON_BT_FW_SHORT;
	const uint32_t type_len = le32(file), type = type_len & 0xffu, length = type_len >> 8;
	if (length > size - 4) return BOSTON_BT_FW_LENGTH;
	int rc;
	if (type == BOSTON_BT_TLV_NVM) {
		rc = walk_set(file, 4, length, baud_index, baud_code, apply, r);
	} else if (type == BOSTON_BT_TLV_NVM_SETS) {
		size_t at = 4;
		const size_t end = 4u + length;
		rc = BOSTON_BT_FW_OK;
		while (!rc && at + 4 <= end) {
			const uint32_t inner = le32(file + at), inner_length = inner >> 8;
			if (inner_length > end - at - 4) return BOSTON_BT_FW_LENGTH;
			if ((inner & 0xffu) == BOSTON_BT_TLV_NVM) rc = walk_set(file, at + 4, inner_length, baud_index, baud_code, apply, r);
			at += 4u + inner_length;
		}
	} else {
		return BOSTON_BT_FW_TYPE;
	}
	if (rc) return rc;
	return r->tag17_offset < 0 ? BOSTON_BT_FW_NO_TAG17 : BOSTON_BT_FW_OK;
}

int boston_bt_fw_nvm_edit(uint8_t *file, size_t size, unsigned baud_index, uint8_t baud_code, struct boston_bt_nvm_report *report)
{
	if (baud_code > BOSTON_BT_BAUD_MAX_CODE) return BOSTON_BT_FW_BAUD;
	int rc = walk(file, size, baud_index, baud_code, 0, report);
	if (rc) return rc;
	return walk(file, size, baud_index, baud_code, 1, report);
}

/* Tag 2 in one type-2 set at file[start, start + length): with apply = 0 only counts, else writes the address (LSB first). */
static int bdaddr_set(uint8_t *file, size_t start, size_t length, const uint8_t address[6], int apply, unsigned *found, int *first)
{
	size_t at = 0;
	while (at + 12 <= length) {
		const uint8_t *h = file + start + at;
		const uint16_t tag = le16(h), tag_len = le16(h + 2);
		if (tag_len > length - at - 12) return BOSTON_BT_FW_LENGTH;
		if (tag == 2 && tag_len == 6) {
			uint8_t *data = file + start + at + 12;
			if (*first < 0) *first = (int)(start + at + 12);
			(*found)++;
			if (apply)
				for (unsigned i = 0; i < 6; i++) data[i] = address[5 - i];
		}
		at += 12u + tag_len;
	}
	return BOSTON_BT_FW_OK;
}

static int bdaddr_walk(uint8_t *file, size_t size, const uint8_t address[6], int apply, unsigned *found, int *first)
{
	*found = 0;
	*first = -1;
	if (!file || size < 4) return BOSTON_BT_FW_SHORT;
	const uint32_t type_len = le32(file), type = type_len & 0xffu, length = type_len >> 8;
	if (length > size - 4) return BOSTON_BT_FW_LENGTH;
	int rc = BOSTON_BT_FW_OK;
	if (type == BOSTON_BT_TLV_NVM) {
		rc = bdaddr_set(file, 4, length, address, apply, found, first);
	} else if (type == BOSTON_BT_TLV_NVM_SETS) {
		size_t at = 4;
		const size_t end = 4u + length;
		while (!rc && at + 4 <= end) {
			const uint32_t inner = le32(file + at), inner_length = inner >> 8;
			if (inner_length > end - at - 4) return BOSTON_BT_FW_LENGTH;
			if ((inner & 0xffu) == BOSTON_BT_TLV_NVM) rc = bdaddr_set(file, at + 4, inner_length, address, apply, found, first);
			at += 4u + inner_length;
		}
	} else {
		return BOSTON_BT_FW_TYPE;
	}
	if (rc) return rc;
	return *found ? BOSTON_BT_FW_OK : BOSTON_BT_FW_NO_TAG2;
}

int boston_bt_fw_nvm_set_bdaddr(uint8_t *file, size_t size, const uint8_t address[6], unsigned *written, int *offset)
{
	unsigned found = 0;
	int first = -1;
	if (written) *written = 0;
	if (offset) *offset = -1;
	if (!address) return BOSTON_BT_FW_SHORT;
	int rc = bdaddr_walk(file, size, address, 0, &found, &first);
	if (!rc) rc = bdaddr_walk(file, size, address, 1, &found, &first);
	if (!rc) {
		if (written) *written = found;
		if (offset) *offset = first;
	}
	return rc;
}

const char *boston_bt_fw_error(int code)
{
	switch (code) {
	case BOSTON_BT_FW_OK: return "ok";
	case BOSTON_BT_FW_SHORT: return "shorter than its header";
	case BOSTON_BT_FW_TYPE: return "not the TLV type expected";
	case BOSTON_BT_FW_LENGTH: return "a length points past the file";
	case BOSTON_BT_FW_NO_TAG17: return "no HCI transport tag (17)";
	case BOSTON_BT_FW_BAUD: return "tag 17 has no baud code where expected";
	case BOSTON_BT_FW_REPORT: return "too many changes";
	case BOSTON_BT_FW_UNKNOWN: return "unknown controller or download mode";
	case BOSTON_BT_FW_NO_TAG2: return "no 6-byte BD address tag (2)";
	default: return "?";
	}
}
