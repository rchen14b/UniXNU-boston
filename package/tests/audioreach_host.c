// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the graph manager commands (package/ShengAudioReach.c): packet sizes, parameter block layout and the fields the DSP
// reads, checked against the layout the DSP's reference client produces. From UniXNU-asteroids package/tests/audioreach_host.c
// (filipnavara/UniXNU-asteroids 1913e0d, BSD-2-Clause-Patent). boston: golden bytes for its speaker port (I2S on LPAIF_VA primary, SD0,
// 48 kHz 32-bit stereo) and its PRM packets (the speaker I2S bit clock 0x108 at 3.072 MHz from port 7, as boston's audio_prm driver
// sends it: 76 bytes; the LPASS core vote: 60 bytes), written out by hand from the AudioReach layout rather than taken from the code,
// and the test tone's level and limiter (package/BostonTone.h).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ShengAudioReach.h"
#include "../ShengGpr.h"
#include "../BostonTone.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)
static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static uint32_t le16(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8;}

/* Walks the parameter blocks of an APM command; returns the count and checks each is 8-byte sized and stays inside the payload. */
static unsigned blocks(const uint8_t *pkt, uint32_t n, uint32_t *iid, uint32_t *id, uint32_t *offset, unsigned max)
{
    GprPacket p;
    CHECK(gpr_decode(pkt, n, &p) == GprOk && p.size == n);
    CHECK(p.payload_bytes >= 16 && le32(p.payload + 12) == p.payload_bytes - 16);   /* in-band, size matches */
    unsigned count = 0;
    for (uint32_t at = 16; at < p.payload_bytes; ) {
        CHECK(at + 16 <= p.payload_bytes);
        const uint32_t size = le32(p.payload + at + 8);
        CHECK(size % 8 == 0 && at + 16 + size <= p.payload_bytes && le32(p.payload + at + 12) == 0);
        CHECK(count < max);
        iid[count] = le32(p.payload + at); id[count] = le32(p.payload + at + 4); offset[count] = 24 + at + 16;
        ++count; at += 16 + size;
    }
    return count;
}

int main(void)
{
    uint8_t b[GPR_MAX_PACKET];
    uint32_t iid[8], id[8], off[8];
    const ArFormat stereo = {48000, 16, 2}, mono = {48000, 16, 1};
    GprPacket p;

    /* Speaker device graph: subgraph, container, one I2S sink module, its ports, no connections. */
    uint32_t n = ar_open_speaker_device(b, sizeof b, 1, 7);
    CHECK(n && n <= GPR_MAX_PACKET);
    CHECK(gpr_decode(b, n, &p) == GprOk && p.opcode == AR_OP_GRAPH_OPEN && p.dst_port == AR_APM_IID && p.src_port == 1 && p.token == 7);
    CHECK(p.dst_domain == GPR_DOMAIN_ADSP && p.src_domain == GPR_DOMAIN_APPS);
    CHECK(blocks(b, n, iid, id, off, 8) == 5);
    CHECK(id[0] == 0x08001001 && id[1] == 0x08001000 && id[2] == 0x08001002 && id[3] == 0x08001003 && id[4] == 0x08001004);
    for (int i = 0; i < 5; ++i) CHECK(iid[i] == AR_APM_IID);
    /* subgraph: count, id, 3 properties: perf low latency, direction TX, scenario playback */
    CHECK(le32(b + off[0]) == 1 && le32(b + off[0] + 4) == AR_SG_SPEAKER && le32(b + off[0] + 8) == 3);
    CHECK(le32(b + off[0] + 12) == 0x0800100E && le32(b + off[0] + 20) == 2 && le32(b + off[0] + 32) == 1 && le32(b + off[0] + 44) == 1);
    CHECK(le32(b + off[0] - 8) == 48);                               /* 4 + 44, padded to 8 */
    /* container: GC type, stream position, 8 KiB stack, ADSP */
    CHECK(le32(b + off[1]) == 1 && le32(b + off[1] + 4) == AR_SG_SPEAKER && le32(b + off[1] + 8) == 4);
    CHECK(le32(b + off[1] + 12) == 0x08001011 && le32(b + off[1] + 16) == 8 && le32(b + off[1] + 20) == 1 && le32(b + off[1] + 24) == 0x0B001001);
    CHECK(le32(b + off[1] + 36) == 1 && le32(b + off[1] + 48) == 8192 && le32(b + off[1] + 60) == 2);
    /* module list and properties */
    CHECK(le32(b + off[2]) == 1 && le32(b + off[2] + 4) == AR_SG_SPEAKER && le32(b + off[2] + 12) == 1);
    CHECK(le32(b + off[2] + 16) == AR_MOD_I2S_SINK && le32(b + off[2] + 20) == AR_IID_SPEAKER_I2S);
    CHECK(le32(b + off[3]) == 1 && le32(b + off[3] + 4) == AR_IID_SPEAKER_I2S && le32(b + off[3] + 12) == 0x08001015);
    CHECK(le32(b + off[3] + 20) == 1 && le32(b + off[3] + 24) == 0);
    CHECK(le32(b + off[4]) == 0);

    /* Playback stream graph: three modules and the connection into the speaker device graph. */
    n = ar_open_playback_stream(b, sizeof b, 1, 8);
    CHECK(n && n <= GPR_MAX_PACKET && blocks(b, n, iid, id, off, 8) == 5);
    CHECK(le32(b + off[0] + 4) == AR_SG_PLAY && le32(b + off[0] + 32) == 2);     /* direction RX */
    CHECK(le32(b + off[2] + 12) == 3 && le32(b + off[2] + 16) == AR_MOD_WR_SHMEM && le32(b + off[2] + 32) == AR_MOD_PCM_CNV);
    CHECK(le32(b + off[3]) == 3 && le32(b + off[3] + 20) == 0 && le32(b + off[3] + 24) == 1);   /* shared memory: no input */
    CHECK(le32(b + off[4]) == 3);
    CHECK(le32(b + off[4] + 4 + 32) == AR_IID_PLAY_CNV && le32(b + off[4] + 4 + 36) == 1 && le32(b + off[4] + 4 + 40) == AR_IID_SPEAKER_I2S &&
          le32(b + off[4] + 4 + 44) == 2);

    /* I2S configuration: LPAIF secondary, SD1, internal word select, 48 kHz 16-bit stereo, frame size factor 1 (sheng's port). */
    const ArI2s sheng = {AR_I2S_SECONDARY, AR_I2S_SD1, AR_LPAIF};
    n = ar_config_speaker_device(b, sizeof b, 1, 9, &stereo, &sheng);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 3);
    CHECK(iid[0] == AR_IID_SPEAKER_I2S && id[0] == 0x08001019 && le32(b + off[0] - 8) == 16);
    CHECK(le32(b + off[0]) == 0 && le32(b + off[0] + 4) == 1 && le16(b + off[0] + 8) == 2 && le16(b + off[0] + 10) == 1);
    CHECK(id[1] == 0x08001017 && le32(b + off[1]) == 48000 && le16(b + off[1] + 4) == 16 && le16(b + off[1] + 6) == 2 && le32(b + off[1] + 8) == 1);
    CHECK(id[2] == 0x08001018 && le32(b + off[2]) == 1 && le32(b + off[2] - 8) == 8);

    /* Decoder and converter output formats. */
    n = ar_config_playback_stream(b, sizeof b, 1, 10, &stereo, &stereo);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 2);
    CHECK(iid[0] == AR_IID_PLAY_DEC && iid[1] == AR_IID_PLAY_CNV && id[0] == 0x08001008 && le32(b + off[0] - 8) == 32);
    CHECK(le32(b + off[0]) == 1 && le32(b + off[0] + 4) == 0x09001000 && le32(b + off[0] + 8) == 20);
    CHECK(le16(b + off[0] + 12) == 16 && le16(b + off[0] + 14) == 1 && le16(b + off[0] + 18) == 15 && le16(b + off[0] + 22) == 1);
    CHECK(le16(b + off[1] + 22) == 3 && le16(b + off[1] + 26) == 2 && b[off[1] + 28] == 1 && b[off[1] + 29] == 2);

    /* Shared memory endpoint media format goes to the endpoint's own port. */
    n = ar_config_playback_shmem(b, sizeof b, 1, 11, &stereo);
    CHECK(n && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_PLAY_SHMEM && blocks(b, n, iid, id, off, 8) == 1);
    CHECK(id[0] == 0x0800100C && le32(b + off[0] - 8) == 32 && le32(b + off[0] + 8) == 36 && le32(b + off[0] + 12) == 48000);
    CHECK(le16(b + off[0] + 26) == 2 && b[off[0] + 28] == 1 && b[off[0] + 29] == 2);

    /* Graph commands list one subgraph. */
    n = ar_graph_command(b, sizeof b, 1, 12, AR_OP_GRAPH_START, AR_SG_PLAY);
    CHECK(n == 24 + 16 + 24 && blocks(b, n, iid, id, off, 8) == 1 && id[0] == 0x08001005 && le32(b + off[0]) == 1 && le32(b + off[0] + 4) == AR_SG_PLAY);

    /* Memory map: region right after the GPR header; 4 KiB rounding. */
    n = ar_map(b, sizeof b, 1, 13, 0x8812345000ull, 5000);
    CHECK(n == 24 + 20 + 16 && gpr_decode(b, n, &p) == GprOk && p.opcode == AR_OP_MEM_MAP);
    CHECK(le16(b + 24) == 3 && le16(b + 26) == 1 && le32(b + 28) == 0 && le32(b + 32) == 0x12345000 && le32(b + 36) == 0x88 && le32(b + 40) == 8192);

    /* Write buffer. */
    n = ar_write(b, sizeof b, 1, 14, 0x9000ull, 0x55, 3840);
    CHECK(n == 24 + 44 && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_PLAY_SHMEM && le32(b + 24) == 0x9000 && le32(b + 32) == 0x55 &&
          le32(b + 36) == 3840);

    /* Capture side fits and connects from the codec DMA source. */
    n = ar_open_mic_device(b, sizeof b, 1, 15);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 5 && le32(b + off[2] + 16) == AR_MOD_CODEC_DMA_SOURCE && le32(b + off[3] + 24) == 1);
    n = ar_open_capture_stream(b, sizeof b, 1, 16);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 5 && le32(b + off[4] + 4) == AR_IID_MIC_DMA && le32(b + off[4] + 12) == AR_IID_CAP_CNV);
    n = ar_config_mic_device(b, sizeof b, 1, 17, &mono, 1);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 4 && id[2] == 0x08001063 && le32(b + off[2]) == 1 && le32(b + off[2] + 4) == 4 && le32(b + off[2] + 8) == 1);
    n = ar_config_capture_stream(b, sizeof b, 1, 18, &mono);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 2 && iid[1] == AR_IID_CAP_ENC);
    n = ar_read(b, sizeof b, 1, 19, 0xa000ull, 0x56, 1920);
    CHECK(n == 24 + 32 && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_CAP_SHMEM);

    /* Too small a buffer refuses. */
    CHECK(ar_open_playback_stream(b, 100, 1, 1) == 0);

    /* Answers. */
    GprPacket r = {.dst_domain = GPR_DOMAIN_APPS, .src_domain = GPR_DOMAIN_ADSP, .src_port = 1, .dst_port = 1, .token = 5, .opcode = GPR_OP_BASIC_RESULT};
    uint32_t words[10] = {AR_OP_GRAPH_OPEN, 0};
    ArAnswer a;
    n = gpr_encode(b, sizeof b, &r, words, 8);
    CHECK(ar_parse(b, n, &a) == ArBasicResult && a.result_opcode == AR_OP_GRAPH_OPEN && a.status == 0 && a.token == 5);
    r.opcode = AR_OP_MEM_MAP_DONE; words[0] = 0x1234;
    n = gpr_encode(b, sizeof b, &r, words, 4);
    CHECK(ar_parse(b, n, &a) == ArMapped && a.handle == 0x1234);
    r.opcode = AR_OP_WRITE_DONE; words[0] = 0x9000; words[1] = 0; words[2] = 0x55; words[3] = 0;
    n = gpr_encode(b, sizeof b, &r, words, 32);
    CHECK(ar_parse(b, n, &a) == ArWriteDone && a.address == 0x9000 && a.handle == 0x55);
    r.opcode = AR_OP_READ_DONE; words[0] = 0; words[1] = 0xa000; words[2] = 0; words[3] = 0x56; words[4] = 1920;
    n = gpr_encode(b, sizeof b, &r, words, 40);
    CHECK(ar_parse(b, n, &a) == ArReadDone && a.address == 0xa000 && a.data_bytes == 1920);
    CHECK(ar_parse(b, 10, &a) == ArBad);
    r.opcode = GPR_OP_APM_SPF_STATE; words[0] = 1;
    n = gpr_encode(b, sizeof b, &r, words, 4);
    CHECK(ar_parse(b, n, &a) == ArFrameworkState && a.status == 1);
    r.opcode = 0x12345678;
    n = gpr_encode(b, sizeof b, &r, words, 4);
    CHECK(ar_parse(b, n, &a) == ArUnknown && a.opcode == 0x12345678);

    /* PRM: a clock request (one clock: id, hz, attribute 1, root 0), its release (id only), a hardware vote. */
    n = ar_prm_clock(b, sizeof b, 2, 20, AR_CLK_TX_CORE_MCLK, 19200000);
    CHECK(n && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_PRM_IID && p.opcode == AR_OP_PRM_REQUEST);
    CHECK(le32(b + 24 + 12) == 36 && le32(b + 40) == AR_PRM_IID && le32(b + 44) == 0x0800102C && le32(b + 48) == 20);
    CHECK(le32(b + 56) == 1 && le32(b + 60) == 0x30c && le32(b + 64) == 19200000 && le32(b + 68) == 1 && le32(b + 72) == 0);
    n = ar_prm_clock(b, sizeof b, 2, 21, AR_CLK_TX_CORE_MCLK, 0);
    CHECK(n && gpr_decode(b, n, &p) == GprOk && p.opcode == AR_OP_PRM_RELEASE && le32(b + 48) == 8 && le32(b + 60) == 0x30c);
    n = ar_prm_vote(b, sizeof b, 2, 22, AR_HW_MACRO, 1);
    CHECK(n == 24 + 16 + 20 && le32(b + 44) == 0x08001032 && le32(b + 48) == 4 && le32(b + 56) == 1);
    r.opcode = AR_OP_PRM_REQUEST_DONE; words[0] = AR_OP_PRM_REQUEST; words[1] = 0;
    n = gpr_encode(b, sizeof b, &r, words, 8);
    CHECK(ar_parse(b, n, &a) == ArPrmDone && a.status == 0);

    /* asteroids: the 3a's port (primary MI2S, here SD0; the board's default is SD1) with 32-bit slots on the wire, and the converter
     * widening the 16-bit stream to it. */
    const ArFormat wide = {48000, 32, 2};
    const ArI2s primary = {AR_I2S_PRIMARY, AR_I2S_SD0, AR_LPAIF};
    n = ar_config_speaker_device(b, sizeof b, 1, 11, &wide, &primary);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 3);
    CHECK(id[0] == 0x08001019 && le32(b + off[0]) == 0 && le32(b + off[0] + 4) == 0 && le16(b + off[0] + 8) == 1 && le16(b + off[0] + 10) == 1);
    CHECK(id[1] == 0x08001017 && le32(b + off[1]) == 48000 && le16(b + off[1] + 4) == 32 && le16(b + off[1] + 6) == 2);
    n = ar_config_playback_stream(b, sizeof b, 1, 12, &stereo, &wide);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 2);
    CHECK(iid[0] == AR_IID_PLAY_DEC && le16(b + off[0] + 12) == 16 && le16(b + off[0] + 16) == 16 && le16(b + off[0] + 18) == 15);
    CHECK(iid[1] == AR_IID_PLAY_CNV && le16(b + off[1] + 12) == 32 && le16(b + off[1] + 16) == 32 && le16(b + off[1] + 18) == 31 &&
          le16(b + off[1] + 22) == 3 && le16(b + off[1] + 26) == 2);


    /* ---- boston ---- */
    {
        /* A packet compared word by word with the expected layout. */
#define GOLDEN(buf, n, words) do {CHECK((n) == sizeof(words)); for (unsigned w_ = 0; w_ < sizeof(words) / 4; ++w_) CHECK(le32((buf) + 4 * w_) == (words)[w_]);} while (0)
        /* The speaker port: SET_CFG to the APM from port 0x2001, token 0x11: I2S_INTF_CFG {LPAIF_VA 3, primary 0, SD0 mask 1, WS internal 1},
         * HW_EP_MEDIA_FORMAT {48000, 32 bits, 2 channels, fixed point 1}, FRAME_SIZE_FACTOR {1}; each block padded to 8 bytes. */
        static const uint32_t i2s[] = {
            0x00008060, 0x00000302, 0x00002001, 0x00000001, 0x00000011, 0x01001006,       /* GPR: v0, 6 words, 128 bytes; 3 -> 2 */
            0x00000000, 0x00000000, 0x00000000, 0x00000058,                               /* in band, 88 bytes */
            0x00006051, 0x08001019, 0x00000010, 0x00000000, 0x00000003, 0x00000000, 0x00010001, 0x00000000,
            0x00006051, 0x08001017, 0x00000010, 0x00000000, 0x0000bb80, 0x00020020, 0x00000001, 0x00000000,
            0x00006051, 0x08001018, 0x00000008, 0x00000000, 0x00000001, 0x00000000};
        const ArFormat wide = {48000, 32, 2};
        const ArI2s va = {AR_I2S_PRIMARY, AR_I2S_SD0, AR_LPAIF_VA};
        n = ar_config_speaker_device(b, sizeof b, 0x2001, 0x11, &wide, &va);
        GOLDEN(b, n, i2s);
        /* The bit clock: PRM request from port 7 to the PRM (port 2), token 0x22: HW clock {1 clock: 0x108, 3072000 Hz, couple-no 1,
         * root 0}, the block exactly 20 bytes (not padded): 76 bytes in all. */
        static const uint32_t clock_on[] = {
            0x00004c60, 0x00000302, 0x00000007, 0x00000002, 0x00000022, 0x0100100f,
            0x00000000, 0x00000000, 0x00000000, 0x00000024,
            0x00000002, 0x0800102c, 0x00000014, 0x00000000, 0x00000001, 0x00000108, 0x002ee000, 0x00000001, 0x00000000};
        n = ar_prm_clock_attr(b, sizeof b, 7, 0x22, AR_CLK_SPEAKER_I2S_IBIT, 48000u * 32u * 2u, AR_CLK_ATTR_COUPLE_NO);
        GOLDEN(b, n, clock_on);
        static const uint32_t clock_off[] = {
            0x00004060, 0x00000302, 0x00000007, 0x00000002, 0x00000023, 0x01001010,
            0x00000000, 0x00000000, 0x00000000, 0x00000018,
            0x00000002, 0x0800102c, 0x00000008, 0x00000000, 0x00000001, 0x00000108};
        n = ar_prm_clock_attr(b, sizeof b, 7, 0x23, AR_CLK_SPEAKER_I2S_IBIT, 0, AR_CLK_ATTR_COUPLE_NO);
        GOLDEN(b, n, clock_off);
        /* The LPASS core vote (hardware core block 1), request and release: 60 bytes. */
        static const uint32_t core_on[] = {
            0x00003c60, 0x00000302, 0x00000007, 0x00000002, 0x00000024, 0x0100100f,
            0x00000000, 0x00000000, 0x00000000, 0x00000014,
            0x00000002, 0x08001032, 0x00000004, 0x00000000, 0x00000001};
        n = ar_prm_vote(b, sizeof b, 7, 0x24, AR_HW_MACRO, 1);
        GOLDEN(b, n, core_on);
        static const uint32_t core_off[] = {
            0x00003c60, 0x00000302, 0x00000007, 0x00000002, 0x00000025, 0x01001010,
            0x00000000, 0x00000000, 0x00000000, 0x00000014,
            0x00000002, 0x08001032, 0x00000004, 0x00000000, 0x00000001};
        n = ar_prm_vote(b, sizeof b, 7, 0x25, AR_HW_MACRO, 0);
        GOLDEN(b, n, core_off);
        /* The map of boston's period buffer at 0x8bf00000 as the DSP takes it: the stream index of 0x1801 in the upper word. */
        n = ar_map(b, sizeof b, 0x2001, 0x26, 0x8bf00000ull | (uint64_t)(0x1801 & 0xf) << 32, 0x10000);
        CHECK(n == 60 && le32(b + 32) == 0x8bf00000u && le32(b + 36) == 1 && le32(b + 40) == 0x10000);
        /* a port that does not name its LPAIF block means LPAIF 0, as asteroids wrote it */
        const ArI2s old = {.intf = AR_I2S_PRIMARY, .lines = AR_I2S_SD1};
        CHECK(old.lpaif == AR_LPAIF);
#undef GOLDEN
    }

    /* ---- the test tone (BostonTone.h) ---- */
    {
        CHECK(boston_tone_amplitude(0) == 32767 && boston_tone_amplitude(6) == 16422 && boston_tone_amplitude(20) == 3276);
        CHECK(boston_tone_amplitude(30) == 1036 && boston_tone_amplitude(40) == 327 && boston_tone_amplitude(120) == 0);
        for (unsigned db = 1; db < 120; ++db) CHECK(boston_tone_amplitude(db) <= boston_tone_amplitude(db - 1));
        static int16_t pcm[480 * 2];
        const int32_t amplitude = boston_tone_amplitude(30), limit = boston_tone_amplitude(30);
        const uint64_t length = 150 * 480;   /* 1.5 s */
        int32_t peak = 0;
        uint32_t clamped = 0;
        for (uint64_t period = 0; period < 160; ++period) {
            clamped += boston_tone_fill(pcm, 480, period * 480, length, 960, amplitude, limit, &peak);
            for (unsigned i = 0; i < 480; ++i) {
                const uint64_t k = period * 480 + i;
                CHECK(pcm[2 * i] == pcm[2 * i + 1]);
                CHECK(pcm[2 * i] <= limit && pcm[2 * i] >= -limit);
                if (k >= length) CHECK(pcm[2 * i] == 0);                                 /* silence after the tone */
                if (k == 0 || k == length - 1) CHECK(pcm[2 * i] == 0);                   /* the fades start and end at zero */
                if (k < 960 && k > 0) CHECK(abs(pcm[2 * i]) <= (int)(limit * k / 960 + 1));
            }
        }
        CHECK(clamped == 0 && peak > 1000 && peak <= 1036);                               /* -30 dBFS: the limiter never acts */
        /* a level louder than the limiter: every sample still within it, and counted */
        peak = 0;
        clamped = boston_tone_fill(pcm, 480, 4800, length, 960, boston_tone_amplitude(6), limit, &peak);
        CHECK(clamped > 0 && peak == limit);
        for (unsigned i = 0; i < 960; ++i) CHECK(pcm[i] <= limit && pcm[i] >= -limit);
        /* one 750 Hz cycle is 64 samples: the waveform repeats */
        boston_tone_fill(pcm, 480, 9600, length, 0, amplitude, limit, NULL);
        for (unsigned i = 0; i + 64 < 480; ++i) CHECK(pcm[2 * i] == pcm[2 * (i + 64)]);
    }

    printf("PASS audioreach: %u checks\n", checks);
    return 0;
}
