/*
 * Canon M6 II 1.1.1 native CRX lossless decoder.
 * ROM StartDecodeForInner: 0xE06666BA (Thumb 0xE06666BB).
 * ROM original callers: 0xE0767776, 0xE0767BBC.
 * ROM completion callback: 0xE025460E.
 * VIDF -> CRX -> existing frameBufferAligned; no new playback mechanism.
 */
#include <module.h>
#include <dryos.h>
#include <mem.h>
#include <mem_defs.h>
#include <string.h>
#include "m6ii_crx_decode.h"

#define CRX_HEADER_LENGTH 0x70u
#define CMP1_LENGTH       0x34u
/* The M6 II encoder concatenates its main compression header
 * (52-byte CMP1 payload) before the CRX sample/ring fragments. */

typedef void (*crx_callback_fn)(void *, void *, uint32_t);
typedef uint32_t (*crx_start_inner_fn)(
    const void *source, uint32_t source_length,
    void *destination, uint32_t pitch_pixels,
    uint32_t crop_x, uint32_t crop_y,
    const void *cmp1_header, const void *secondary_input,
    crx_callback_fn callback, void *context,
    uint32_t option0, uint32_t option1);

#define ROM_START_INNER ((crx_start_inner_fn)0xE06666BBu)

/* ROM 0xE06661DC stores the 0x3E8-byte ALGSMGR instance at 0x5BBC.
 * ROM 0xE025373A initially copies engine config[0x200] into manager
 * offsets 0x4C, 0x54, 0x5C and 0x64.
 * ROM 0xE02AEF4A checks +0x5C before all other width profiles,
 * asserting at 0xE02AEF8A if none matches a new CRX crop width.
 * Override the cached *decoder* widths only while the async request
 * owns the hardware, restoring them when Canon calls us back. */
#define CRX_ALGSMGR_PTR 0x5BBCu
static volatile uint32_t *crx_decoder_manager(void)
{
    uint32_t addr = MEM(CRX_ALGSMGR_PTR);
    /* ALGSMGR is allocated by ROM 0xE057763C in ordinary DryOS
     * RAM (often a low cacheable 0x00xxxxxx pointer). Both low
     * cacheable and high uncached aliases are valid. */
    if (addr < 0x00010000u || addr > 0x7ffffc00u || (addr & 3u))
        return 0;
    return (volatile uint32_t *)addr;
}
struct crx_manager_widths
{
    volatile uint32_t *manager;
    uint32_t saved[4];
};
static int crx_set_decode_width(struct crx_manager_widths *state,
                                uint32_t width, uint32_t decoded_length)
{
    static const uint32_t offsets[4] = { 0x4Cu, 0x54u, 0x5Cu, 0x64u };
    uint32_t i;
    volatile uint32_t *mgr = crx_decoder_manager();
    if (!mgr || !mgr[0] || !mgr[0x5Cu / 4u])
        return -33;

    /* ROM 0xE02538BC caches a packed 14-bit engine buffer bound at
     * +0x3E4; reject an image that would exceed this engine bound. */
    if (mgr[0x3E4u / 4u] &&
        decoded_length > mgr[0x3E4u / 4u])
        return -34;

    state->manager = mgr;
    for (i = 0; i < 4; i++)
        state->saved[i] = mgr[offsets[i] / 4u];
    for (i = 0; i < 4; i++)
        mgr[offsets[i] / 4u] = width;
    return 0;
}
static void crx_restore_decode_width(const struct crx_manager_widths *state)
{
    static const uint32_t offsets[4] = { 0x4Cu, 0x54u, 0x5Cu, 0x64u };
    uint32_t i;
    if (!state->manager)
        return;
    for (i = 0; i < 4; i++)
        state->manager[offsets[i] / 4u] = state->saved[i];
}

struct crx_completion {
    struct semaphore *sem;
    volatile void *destination;
    volatile uint32_t length;
    volatile uint32_t called;
};
static struct semaphore *crx_sem;
/* Read by mlv_play's existing OSD task while decode waits. */
volatile uint32_t m6ii_crx_rom_stage;
volatile uint32_t m6ii_crx_rom_return;
volatile uint32_t m6ii_crx_rom_wait_seconds;
volatile uint32_t m6ii_crx_rom_option;

/* Matches the image-engine config used by the CRX recorder.
 * Canon's two StartDecodeForInner call sites provide config[0x370]
 * as argument 12; the initial experiment incorrectly passed 0. */
static uint32_t crx_dec_engine_option(void)
{
    uint32_t address = MEM(0xE750u);
    if (address < 0x40001000u || address > 0x7ffffc30u ||
        (address & 3u))
        return 0;
    return ((volatile uint32_t *)address)[0x370u / 4u];
}

static void crx_done(void *context, void *destination, uint32_t length)
{
    struct crx_completion *done = context;
    done->destination = destination;
    done->length = length;
    done->called = 1;
    m6ii_crx_rom_stage = 3;
    give_semaphore(done->sem);
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}
static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = v >> 24;
    p[1] = v >> 16;
    p[2] = v >> 8;
    p[3] = v;
}

/* FF01 tile, four FF02 planes, one FF03 subband per plane.
 * Ignore 4..515 padding bytes from recorder's shrink_slot() alignment.
 */
static int crx_v1_single_tile(const uint8_t *p, uint32_t n,
                              uint32_t *actual_length)
{
    uint32_t i, tile_size;
    /* Give each rejection a unique code so a real-camera sample
     * identifies the failed check without speculative ROM calls. */
    if (!p || n < 8u)
        return -10;
    if (p[0] != 0xff)
        return -11;
    if (p[1] == 0x11)
        return -15; /* CRX v2 requires a separate header parser. */
    if (p[1] != 1 || p[2] != 0 || p[3] != 8)
        return -12;
    if (n <= CRX_HEADER_LENGTH)
        return -13;
    tile_size = be32(p + 4);
    if (tile_size > n - CRX_HEADER_LENGTH)
        return -14;
    if (n - CRX_HEADER_LENGTH - tile_size > 515u)
        return -16;
    for (i = 0; i < 4; ++i)
    {
        uint32_t a = 12u + 24u * i, b = a + 12u;
        if (p[a] != 0xff || p[a+1] != 2 || p[a+2] != 0 || p[a+3] != 8)
            return -20 - (int)i;
        if (p[b] != 0xff || p[b+1] != 3 || p[b+2] != 0 || p[b+3] != 8)
            return -24 - (int)i;
    }
    *actual_length = CRX_HEADER_LENGTH + tile_size;
    return 0;
}

/*
 * Native DIGIC CRX decoder output is a *little-bit-endian* stream of
 * 14-bit Bayer samples. Magic Lantern's existing raw Bayer preview
 * expects each sample *MSB-first* across 16-bit little-endian words.
 *
 * CRXDEC.BIN from the M6 II proved the mismatch: native LSB extraction
 * gives stable 2060..4700-valued Bayer pixels (average 2-pixel delta
 * 45); the existing ML reader interpreted the same bytes as nearly
 * random 0..16383 values (average delta 6260).
 *
 * Repack exactly 8 pixels (112 bits / 14 bytes) in place. All 14 source
 * bytes are consumed before any output is written, preserving DMA
 * buffer ownership and avoiding a second frame-sized allocation.
 *
 * Expected width is a multiple of 8; each row is 14-byte aligned.
 * Does not change pixel values or CFA arrangement.
 */
static void crx_repack_14bit_for_mlv(void *dst, uint32_t bytes)
{
    uint8_t *out = (uint8_t *) UNCACHEABLE(dst);
    uint32_t off;
    for (off = 0; off < bytes; off += 14u)
    {
        uint8_t in[14];
        uint32_t v0, v1, v2, v3, v4, v5, v6, v7;
        uint16_t *w;

        memcpy(in, out + off, sizeof(in));

        v0 =  in[0] | ((uint32_t)(in[1] & 0x3fu) << 8);
        v1 = (in[1] >> 6) | ((uint32_t)in[2] << 2) |
             ((uint32_t)(in[3] & 0x0fu) << 10);
        v2 = (in[3] >> 4) | ((uint32_t)in[4] << 4) |
             ((uint32_t)(in[5] & 0x03u) << 12);
        v3 = (in[5] >> 2) | ((uint32_t)in[6] << 6);

        v4 =  in[7] | ((uint32_t)(in[8] & 0x3fu) << 8);
        v5 = (in[8] >> 6) | ((uint32_t)in[9] << 2) |
             ((uint32_t)(in[10] & 0x0fu) << 10);
        v6 = (in[10] >> 4) | ((uint32_t)in[11] << 4) |
             ((uint32_t)(in[12] & 0x03u) << 12);
        v7 = (in[12] >> 2) | ((uint32_t)in[13] << 6);

        /* The ML renderer's get_pixel() reads word 0 bits 15..2,
         * then word 0 bits 1..0 and word 1 bits 15..4, etc. */
        w = (uint16_t *)(out + off);
        w[0] = (uint16_t)((v0 << 2)  | (v1 >> 12));
        w[1] = (uint16_t)((v1 << 4)  | (v2 >> 10));
        w[2] = (uint16_t)((v2 << 6)  | (v3 >> 8));
        w[3] = (uint16_t)((v3 << 8)  | (v4 >> 6));
        w[4] = (uint16_t)((v4 << 10) | (v5 >> 4));
        w[5] = (uint16_t)((v5 << 12) | (v6 >> 2));
        w[6] = (uint16_t)((v6 << 14) | v7);
    }
}

/* CMP1 payload after the 8-byte box prefix (Canon CR3 layout).
 * ROM 0xE02AEEF2 reads width at +8, height at +12, bit depth at +24.
 */
static void crx_cmp1(uint8_t *p, uint32_t width, uint32_t height)
{
    uint32_t i;
    memset(p, 0, CMP1_LENGTH);
    p[0] = p[1] = 0xff;
    p[3] = 0x30;
    p[4] = 1;
    put_be32(p+8, width);
    put_be32(p+12, height);
    put_be32(p+16, width);
    put_be32(p+20, height);
    p[24] = 14;
    p[25] = 0x40; /* four Bayer planes, RGGB CFA layout */
    put_be32(p+28, CRX_HEADER_LENGTH);
    for (i = 0; i < 4; ++i)
        p[36 + i*4] = p[37 + i*4] = 1;
}

int m6ii_crx_decompress_raw(const void *compressed, uint32_t compressed_size,
                            void *dst, uint32_t dst_capacity,
                            uint32_t width, uint32_t height)
{
    uint32_t actual_length, decoded_length, status;
    uint32_t source_length, source_offset = 0;
    const uint8_t *source = (const uint8_t *) compressed;
    const uint8_t *cmp1_from_frame = 0;
    uint8_t *cmp1;
    struct crx_completion done;
    struct crx_manager_widths geometry = { 0 };
    int geo_result;

    if (!is_camera("M6II", "1.1.1") || !compressed || !dst ||
        !width || !height || width > 8192 || height > 8192 ||
        (width & 7u) || (height & 1u))
        return -1;

    decoded_length = width * height * 14u / 8u;
    if (decoded_length > dst_capacity)
        return -2; /* Destination genuinely too small. */

    /* The recorded VIDF starts with FF00 0030 0100... on M6 II.
     * This is the 0x34-byte Canon CMP1 image-header payload, not
     * the FF01 tile. Use it as-is; the encoder knows the plane
     * layout and tile geometry more accurately than a synthesized
     * replacement. Keep the old pure-FF01 input path for clips
     * that contain only the tile bitstream. */
    if (compressed_size >= CMP1_LENGTH + CRX_HEADER_LENGTH + 1u &&
        source[0] == 0xff && source[2] == 0 &&
        source[3] == 0x30 && source[4] == 1)
    {
        if (be32(source + 8) != width ||
            be32(source + 12) != height)
            return -31; /* Embedded CMP1 dimensions disagree with RAWI. */
        if (source[24] != 14u)
            return -32; /* Unsupported embedded CMP1 precision. */
        cmp1_from_frame = source;
        source_offset = CMP1_LENGTH;
    }

    source_length = compressed_size - source_offset;
    {
        int validation = crx_v1_single_tile(
            source + source_offset, source_length, &actual_length);
        if (validation)
            return source_offset ? (validation - 40) : validation;
    }

    if (!crx_sem)
        crx_sem = create_named_semaphore("crx_decode", SEM_CREATE_LOCKED);
    if (!crx_sem)
        return -3;
    cmp1 = fio_malloc(CMP1_LENGTH);
    if (!cmp1)
        return -4;
    if (cmp1_from_frame)
        memcpy(cmp1, cmp1_from_frame, CMP1_LENGTH);
    else
        crx_cmp1(cmp1, width, height);

    memset(&done, 0, sizeof(done));
    done.sem = crx_sem;
    m6ii_crx_rom_return = 0xffffffffu;
    m6ii_crx_rom_wait_seconds = 0;
    m6ii_crx_rom_option = crx_dec_engine_option();

    /* Apply geometry immediately before submitting the async job.
     * Do not restore before the callback: AlgsMgrDec processes the
     * width/profile comparison in a different task. */
    geo_result = crx_set_decode_width(&geometry, width, decoded_length);
    if (geo_result)
    {
        fio_free(cmp1);
        return geo_result;
    }
    m6ii_crx_rom_stage = 1;
    status = ROM_START_INNER(
        UNCACHEABLE(source + source_offset), actual_length,
        UNCACHEABLE(dst), width, 0, 0,
        /* ARG8 IS A POINTER, NOT A BYTE COUNT (ROM 0xE066671E).
         * Canon's callers supply a second compressed-data pointer
         * from the codec state. For the MLV contiguous sample, use the
         * validated tile stream at the end of the embedded CMP1 header.
         */
        UNCACHEABLE(cmp1), UNCACHEABLE(source + source_offset),
        crx_done, &done, 0, m6ii_crx_rom_option);
    m6ii_crx_rom_return = status;
    if (status & 1u)
    {
        m6ii_crx_rom_stage = 5;
        crx_restore_decode_width(&geometry);
        fio_free(cmp1);
        return -5;
    }

    /* The decoder still owns all buffers until its callback.
     * Poll the semaphore every second only to update visible diagnostics.
     * DO NOT return from a timeout: that would free DMA memory still in use.
     */
    if (!done.called)
        m6ii_crx_rom_stage = 2;
    while (take_semaphore(crx_sem, 1000) != 0)
    {
        m6ii_crx_rom_wait_seconds++;
        if (!done.called)
            m6ii_crx_rom_stage = 2;
    }
    m6ii_crx_rom_stage = 4;
    crx_restore_decode_width(&geometry);
    fio_free(cmp1);
    if (!done.called || done.length != decoded_length ||
        done.destination != UNCACHEABLE(dst))
        return -6;
    /* Canon's callback has finished the hardware write.  Convert
     * its 14-bit LSB-first Bayer layout to the existing ML packed RAW
     * layout before the buffer reaches mlv_play_render_frame(). */
    crx_repack_14bit_for_mlv(dst, decoded_length);
    return 0;
}
