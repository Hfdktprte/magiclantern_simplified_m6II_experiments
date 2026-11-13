/* Canon EOS M6 Mark II 1.1.1 CRX v1 hardware decoder. */
#include <module.h>
#include <dryos.h>
#include <mem.h>
#include <mem_defs.h>
#include <string.h>
#include "m6ii_crx_decode.h"
#include "../crx_format.h"

#define CRX_HEADER_LENGTH 0x70u
#define CMP1_LENGTH       0x34u

typedef void (*crx_callback_fn)(void *, void *, uint32_t);
typedef uint32_t (*crx_start_inner_fn)(
    const void *source, uint32_t source_length,
    void *destination, uint32_t pitch_pixels,
    uint32_t crop_x, uint32_t crop_y,
    const void *cmp1_header, uint32_t cmp1_length,
    crx_callback_fn callback, void *context,
    uint32_t option0, uint32_t option1);

#define ROM_START_INNER ((crx_start_inner_fn)0xE06666BBu)

#define ALGSMGR_MODE_COUNT 24u

/* ALGSMGR caches decoder width profiles independently of the input header. */
#define CRX_ALGSMGR_PTR 0x5BBCu
static volatile uint32_t *crx_decoder_manager(void)
{
    uint32_t addr = MEM(CRX_ALGSMGR_PTR);
    if (addr < 0x00010000u || addr > 0x7ffffc00u || (addr & 3u))
        return 0;
    return (volatile uint32_t *)addr;
}
struct crx_manager_widths
{
    volatile uint32_t *manager;
    uint32_t saved[4];
    int lossy;
};
static uint32_t lossy_width, lossy_height;
static uint32_t crx_mode_mask;
static uint32_t crx_decode_bits;
static int crx_set_decode_width(struct crx_manager_widths *state,
                                uint32_t width, uint32_t decoded_length, uint32_t height, int lossy)
{
    static const uint32_t offsets[4] = { 0x4Cu, 0x54u, 0x5Cu, 0x64u };
    uint32_t i;
    volatile uint32_t *mgr = crx_decoder_manager();
    if (!mgr || !mgr[0] || (!lossy && !mgr[0x5Cu / 4u]))
        return -33;

    /* Respect the decoder's allocated output limit. */
    if (!lossy && mgr[0x3E4u / 4u] &&
        decoded_length > mgr[0x3E4u / 4u])
        return -34;

    state->manager = mgr;
    state->lossy = lossy;
    if (lossy)
    {
        crx_mode_mask |= 1u<<7;
        state->saved[0] = mgr[0x68u/4u];
        mgr[0x68u/4u] = width; /* Canon reduced C-RAW decoder profile 7. */
        if (lossy_width != width || lossy_height != height)
        {
            mgr[0x138u/4u+7] = 0;
            lossy_width = width; lossy_height = height;
        }
        return 0;
    }
    for (i = 0; i < 4; i++)
        state->saved[i] = mgr[offsets[i] / 4u];
    for (i = 0; i < 4; i++)
        mgr[offsets[i] / 4u] = width;
    return 0;
}
static volatile uint32_t *crx_session_manager;
static uint32_t crx_mode_flags[ALGSMGR_MODE_COUNT];

void m6ii_crx_decoder_begin(void)
{
    uint32_t i;

    crx_session_manager = crx_decoder_manager();
    crx_mode_mask = 0;
    crx_decode_bits = 0;
    lossy_width = lossy_height = 0;
    if (!crx_session_manager)
        return;
    for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
        crx_mode_flags[i] = crx_session_manager[0x138u / 4u + i];
}

static void crx_decoder_capture_mode(void)
{
    uint32_t i;
    uint32_t mask = 0;

    if (!crx_session_manager)
        return;
    for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
        if (!crx_mode_flags[i] &&
            crx_session_manager[0x138u / 4u + i])
            mask |= 1u << i;
    if (mask && !(mask & (mask - 1u)))
        crx_mode_mask |= mask;
}
static void crx_restore_decode_width(const struct crx_manager_widths *state)
{
    static const uint32_t offsets[4] = { 0x4Cu, 0x54u, 0x5Cu, 0x64u };
    uint32_t i;
    if (!state->manager)
        return;
    if (state->lossy)
    {
        state->manager[0x68u/4u] = state->saved[0];
        return;
    }
    for (i = 0; i < 4; i++)
        state->manager[offsets[i] / 4u] = state->saved[i];
}

void m6ii_crx_decoder_end(void)
{
    uint32_t i;

    if (crx_session_manager && crx_mode_mask)
        for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
            if (crx_mode_mask & (1u << i))
                crx_session_manager[0x138u / 4u + i] = 0;
    crx_session_manager = 0;
    crx_mode_mask = 0;
}

struct crx_completion {
    struct semaphore *sem;
    volatile void *destination;
    volatile uint32_t length;
    volatile uint32_t called;
};
static struct semaphore *crx_sem;
/* Engine configuration field required by StartDecodeForInner. */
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

/* CRX v1 uses one FF01 tile with four FF02/FF03 plane records. */
static int crx_v1_single_tile(const uint8_t *p, uint32_t n,
                              uint32_t *actual_length)
{
    uint32_t i, tile_size;
    if (!p || n < 8u)
        return -10;
    if (p[0] != 0xff)
        return -11;
    if (p[1] == 0x11)
        return -15; /* CRX v2 is not supported. */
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

/* CMP1 contains frame dimensions and bit depth for the ROM decoder. */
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
    p[25] = 0x40; /* four Bayer planes */
    put_be32(p+28, CRX_HEADER_LENGTH);
    for (i = 0; i < 4; ++i)
        p[36 + i*4] = p[37 + i*4] = 1;
}

int m6ii_crx_decompress_raw(const void *compressed, uint32_t compressed_size,
                            void *dst, uint32_t dst_capacity,
                            uint32_t width, uint32_t height, uint32_t bits)
{
    uint32_t actual_length, decoded_length, status;
    uint32_t source_length, source_offset = 0, levels = 0, tiles = 1;
    struct crx_layout layout = { 0 };
    uint8_t *scratch = 0;
    const uint8_t *decode_source;
    const uint8_t *source = (const uint8_t *) compressed;
    const uint8_t *cmp1_from_frame = 0;
    uint8_t *cmp1;
    struct crx_completion done;
    struct crx_manager_widths geometry = { 0 };
    int geo_result;

    if (!is_camera("M6II", "1.1.1") || !compressed || !dst ||
        !width || !height || width > 8192 || height > 8192 ||
        (width & 7u) || (height & 1u) || (bits!=12 && bits!=14))
        return -1;

    decoded_length = width * height * bits / 8u;
    if (decoded_length > dst_capacity || compressed_size > decoded_length + 515u)
        return -2; /* Destination genuinely too small. */

    /* Prefer the recorded CMP1 header; accept tile-only CRX v1 too. */
    if (compressed_size >= CMP1_LENGTH + CRX_HEADER_LENGTH + 1u &&
        source[0] == 0xff && source[2] == 0 &&
        source[3] == 0x30 && source[4] == 1)
    {
        if (be32(source + 8) != width ||
            be32(source + 12) != height)
            return -31; /* CMP1/RAWI dimensions differ. */
        if (source[24] != bits)
            return -32; /* Unsupported precision. */
        /* Preserve native full C-RAW's encType=3, levels=3 (0x33). */
        if (source[26] != 0 && source[26] != 3 && source[26] != 0x33) return -35;
        levels = source[26]&15;
        tiles = crx_packet_tiles(source);
        if (!tiles) return -35;
        cmp1_from_frame = source;
        source_offset = CMP1_LENGTH;
    }

    if (bits==12 && (!cmp1_from_frame || levels)) return -32;
    source_length = compressed_size - source_offset;
    {
        int validation;
        if (levels || tiles>1)
        {
            if ((cmp1_from_frame[25] & 0xfcu) != 0x40) return -35;
            validation = crx_parse_tiles(source+source_offset, source_length, levels, tiles, &layout);
            if (validation || layout.header_size > source_length ||
                layout.data_size > source_length-layout.header_size ||
                source_length-layout.header_size-layout.data_size > 515u ||
                be32(cmp1_from_frame+28) != layout.header_size) return -36;
            actual_length = layout.header_size+layout.data_size;
        }
        else validation = crx_v1_single_tile(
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

    decode_source = source+source_offset;
    if (levels || tiles>1)
    {
        uint32_t capacity = actual_length + (CRX_MAX_SUBBANDS-1)*127u + 127u;
        scratch = fio_malloc(capacity);
        if (!scratch) { fio_free(cmp1); return -4; }
        uint8_t *aligned = (uint8_t *)(((uintptr_t)scratch+layout.header_size+127u)&~127u)-layout.header_size;
        uint32_t used;
        if (crx_align_sample(aligned, capacity-(aligned-scratch), decode_source,
                             actual_length, &layout, &used))
        { fio_free(scratch); fio_free(cmp1); return -37; }
        decode_source = aligned;
        actual_length = used;
    }

    memset(&done, 0, sizeof(done));
    done.sem = crx_sem;
    uint32_t engine_option = crx_dec_engine_option();

    /* Geometry must remain valid until asynchronous decoding completes. */
    geo_result = crx_set_decode_width(&geometry, width, decoded_length, height, levels != 0);
    if (geo_result)
    {
        if (scratch) fio_free(scratch);
        fio_free(cmp1);
        return geo_result;
    }
    if (bits==12 && crx_decode_bits!=bits && geometry.manager)
    {
        geometry.manager[0x138u/4u+4]=0; /* full RAW lossless decoder */
        crx_mode_mask|=1u<<4;
    }
    crx_decode_bits=bits;
    status = ROM_START_INNER(
        UNCACHEABLE(decode_source), actual_length,
        UNCACHEABLE(dst), width, 0, 0,
        UNCACHEABLE(cmp1), CMP1_LENGTH,
        crx_done, &done, 0, levels ? 0 : engine_option);
    if (status & 1u)
    {
        crx_restore_decode_width(&geometry);
        if (scratch) fio_free(scratch);
        fio_free(cmp1);
        return -5;
    }

    /* Keep DMA buffers alive until the completion callback. */
    while (take_semaphore(crx_sem, 1000) != 0) { }
    crx_restore_decode_width(&geometry);
    if (levels) crx_mode_mask |= 1u<<7;
    if (scratch) fio_free(scratch);
    fio_free(cmp1);
    if (!done.called || done.length != decoded_length ||
        done.destination != UNCACHEABLE(dst))
        return -6;
    crx_decoder_capture_mode();
    return 0;
}
