#include <module.h>
#include <dryos.h>
#include <mem_defs.h>
#include <mem.h>
#include <edmac-memcpy.h>

#include "crx_encoder.h"
#include "crx_sg.h"
static struct crx_sg crx_5k_dma;
#include "../crx_format.h"

struct crx_encode_descriptor
{
    uint32_t type;
    uint32_t width;
    uint32_t height;
    uint32_t offset_x;
    uint32_t offset_y;
    uint32_t bits_per_pixel;
    uint32_t source;
    uint32_t stride_pixels;
    uint32_t split_path;
    uint32_t unused[6];
};
SIZE_CHECK_STRUCT(crx_encode_descriptor, 0x3c);

extern uint32_t algsmgr_start_encode(
    struct crx_encode_descriptor *descriptors,
    uint32_t count,
    void (*completion)(void *context, void **handles, uint32_t count),
    void *context);
extern uint32_t algsmgr_get_ring_list(
    void *handle, uint32_t *count, void ***addresses, uint32_t **sizes);
extern uint32_t algsmgr_get_main_buffer(
    void *handle, void **address, uint32_t *size);
extern uint32_t algsmgr_free_enc_buffer(
    void *handle, uint32_t arg1, uint32_t arg2);
extern void edmac_memcpy_res_lock(void);
extern void edmac_memcpy_res_unlock(void);

#define ALGSMGR_POINTER 0x5BBCu
#define ALGSMGR_MODE_COUNT 24u

static volatile uint32_t *crx_manager;
static uint32_t crx_mode_flags[ALGSMGR_MODE_COUNT];
static uint32_t crx_mode_mask;

static struct semaphore *crx_sem;
static volatile void *crx_handle;
static volatile uint32_t crx_handle_count;

static int crx_lossy, crx_lossy_ready, crx_5k;
static uint32_t crx_bits=14;

void crx_encoder_begin(int lossy, int bits)
{
    uint32_t address = MEM(ALGSMGR_POINTER);
    uint32_t i;

    crx_bits = bits;
    crx_5k = 0;
    crx_lossy = lossy != 0;
    crx_lossy_ready = 0;
    crx_manager = 0;
    crx_mode_mask = 0;
    if (address < 0x00010000u || address > 0x7ffffc00u || (address & 3u))
        return;
    crx_manager = (volatile uint32_t *)address;
    for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
        crx_mode_flags[i] = crx_manager[0x138u / 4u + i];
    /* A prior 14-bit take must not leave a cached 14-bit encoder profile. */
    if (crx_bits==12) {crx_manager[0x138u/4u]=0;crx_mode_mask|=1u;}
}

static void crx_encoder_capture_mode(void)
{
    uint32_t i;
    uint32_t mask = 0;

    if (!crx_manager)
        return;
    for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
        if (!crx_mode_flags[i] && crx_manager[0x138u / 4u + i])
            mask |= 1u << i;
    if (mask && !(mask & (mask - 1u)))
        crx_mode_mask = mask;
}

static void crx_complete(void *context, void **handles, uint32_t count)
{
    (void) context;
    crx_handle_count = count;
    crx_handle = count ? handles[0] : 0;
    give_semaphore(crx_sem);
}

static int crx_buffer_valid(void *address, uint32_t size, uint32_t limit)
{
    uint32_t raw = (uint32_t) address;
    uint32_t base = (uint32_t) CACHEABLE(address);
    int conventional_ram =
        base >= 0x1000 && base < 0x40000000 &&
        size <= 0x40000000 - base;
    /* AlgsMgr allocates from the entire uncached second GB (review's
     * CRX plane buffers), including the 0x9... and 0xA... banks. */
    int crx_ram = raw >= 0x80000000u && raw < 0xC0000000u &&
                  size <= 0xC0000000u - raw;
    return address && size && size <= limit &&
           (conventional_ram || crx_ram);
}

static int crx_ranges_overlap(
    void *first, uint32_t first_size, void *second, uint32_t second_size)
{
    uint32_t first_base = (uint32_t) CACHEABLE(first);
    uint32_t second_base = (uint32_t) CACHEABLE(second);
    return first_base < second_base + second_size &&
           second_base < first_base + first_size;
}

static void crx_copy_burst(void *dst, const void *src, uint32_t n)
{
#if defined(__arm__)
    if (((uintptr_t) dst | (uintptr_t) src) & 3)
    {
        memcpy(dst, src, n);
        return;
    }
    uint32_t blocks = n / 32;
    uint32_t *d = dst;
    const uint32_t *s = src;
    if (blocks)
    {
        asm volatile (
            "1:\n"
            "ldmia %[s]!, {r3, r4, r5, r6, r7, r8, r9, r10}\n"
            "stmia %[d]!, {r3, r4, r5, r6, r7, r8, r9, r10}\n"
            "subs %[n], %[n], #1\n"
            "bne 1b\n"
            : [s] "+r" (s), [d] "+r" (d), [n] "+r" (blocks)
            :
            : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "memory", "cc");
    }
    memcpy(d, s, n % 32);
#else
    memcpy(dst,src,n);
#endif
}

static int crx_copy_fragment(
    void *destination, const void *source, uint32_t size)
{
    uint32_t raw = (uint32_t) source;

    if (raw < 0x80000000u)
    {
        memcpy(destination, source, size);
        return 1;
    }

    uint32_t offset = 0;
    uint32_t rows = size / 0xF000u;
    int attempt;

    if (rows)
    {
        for (attempt = 0; attempt < 2; attempt++)
        {
            if (edmac_copy_rectangle_cbr_start(
                    UNCACHEABLE(destination), (void *)source,
                    0xF000u, 0, 0, 0xF000u, 0, 0,
                    0xF000u, rows, 0, 0, 0))
                break;
            msleep(1);
        }
        if (attempt == 2) return 0;
        offset = rows * 0xF000u;
    }

    uint32_t amount = size - offset;
    if (!amount) return 1;
    for (attempt = 0; attempt < 2; attempt++)
    {
        if (edmac_copy_rectangle_cbr_start(
                UNCACHEABLE((uint8_t *)destination + offset),
                (uint8_t *)source + offset,
                amount, 0, 0, amount, 0, 0, amount, 1,
                0, 0, 0))
            return 1;
        msleep(1);
    }
    return 0;
}

enum
{
    CRX_COPY_OK,
    CRX_COPY_ACCESSOR_ERROR,
    CRX_COPY_METADATA_ERROR,
    CRX_COPY_FRAGMENT_ERROR,
    CRX_COPY_TOO_LARGE,
    CRX_COPY_OVERLAP
};

static int crx_copy_packet(void *main_address,uint32_t main_size,
    uint32_t ring_count,void **ring_addresses,uint32_t *ring_sizes,
    void *destination,uint32_t destination_size,uint32_t *total_size,int *copy_status)
{
    uint32_t capacity=0,offset,i;
    if (crx_5k) destination=UNCACHEABLE(destination);
    *copy_status=CRX_COPY_OK;
    if (!crx_buffer_valid(main_address, main_size, destination_size) ||
        (ring_count &&
         ((uint32_t) ring_sizes <= (uint32_t) ring_addresses ||
          (uint32_t) ring_sizes - (uint32_t) ring_addresses > 0x1000 ||
          ((uint32_t) ring_sizes - (uint32_t) ring_addresses) & 3)))
    {
        *copy_status = CRX_COPY_METADATA_ERROR;
        return 0;
    }

    if (ring_count)
    {
        capacity = ((uint32_t) ring_sizes -
                    (uint32_t) ring_addresses) / sizeof(void *);
        if (ring_count > capacity ||
            !crx_buffer_valid(
                ring_addresses, ring_count * sizeof(void *), 0x1000) ||
            !crx_buffer_valid(
                ring_sizes, ring_count * sizeof(uint32_t), 0x1000))
        {
            *copy_status = CRX_COPY_METADATA_ERROR;
            return 0;
        }
    }

    struct crx_layout layout = { 0 };
    if (crx_lossy || crx_5k)
    {
        const uint8_t *cmp1 = main_address;
        if (main_size != CRX_CMP1_SIZE || ring_count < 2 ||
            memcmp(cmp1, "\xff\x00\x00\x30", 4) || cmp1[24] != crx_bits ||
            (cmp1[25] & 0xfcu) != 0x40 || cmp1[26] != (crx_lossy ? (crx_5k ? 0x33 : 3) : 0) ||
            crx_packet_tiles(cmp1) != (crx_5k ? 2u : 1u) || !crx_buffer_valid(ring_addresses[0], ring_sizes[0], destination_size) ||
            crx_parse_tiles(ring_addresses[0], ring_sizes[0], crx_lossy ? 3 : 0, crx_5k ? 2 : 1, &layout))
        { *copy_status = CRX_COPY_METADATA_ERROR; return 0; }
        uint32_t data=0;
        for (i=1; i<ring_count; i++)
        {
            if (ring_sizes[i]>UINT32_MAX-data)
            { *copy_status=CRX_COPY_TOO_LARGE; return 0; }
            data+=ring_sizes[i];
        }
        if (data!=layout.data_size)
        { *copy_status=CRX_COPY_METADATA_ERROR; return 0; }
    }
    *total_size = main_size;
    for (i = 0; i < ring_count; i++)
    {
        void *address = ring_addresses[i];
        uint32_t size = ring_sizes[i];
        if (!size) continue;
        if (!crx_buffer_valid(address, size, destination_size))
        {
            *copy_status = CRX_COPY_FRAGMENT_ERROR;
            return 0;
        }
        uint32_t output_size = (crx_lossy || crx_5k) && i == 0 ? layout.header_size : size;
        if (output_size > destination_size || *total_size > destination_size - output_size)
        {
            *copy_status = CRX_COPY_TOO_LARGE;
            return 0;
        }
        *total_size += output_size;
    }

    if (crx_ranges_overlap(
            destination, *total_size, main_address, main_size))
    {
        *copy_status = CRX_COPY_OVERLAP;
        return 0;
    }
    for (i = 0; i < ring_count; i++)
    {
        void *address = ring_addresses[i];
        uint32_t size = ring_sizes[i];
        if (!size) continue;
        if (crx_ranges_overlap(destination, *total_size, address, size))
        {
            *copy_status = CRX_COPY_OVERLAP;
            return 0;
        }
    }

    memcpy(destination, main_address, main_size);
    offset = main_size;
    if (crx_lossy || crx_5k)
    {
        /* The on-disk header includes its alignment bytes. */
        crx_write32((uint8_t *)destination+28, layout.header_size);
        uint32_t n = MIN(ring_sizes[0], layout.header_size);
        memcpy((uint8_t *)destination+offset, ring_addresses[0], n);
        memset((uint8_t *)destination+offset+n, 0, layout.header_size-n);
        offset += layout.header_size;
    }
    if (ring_count) edmac_memcpy_res_lock();
    for (i = (crx_lossy || crx_5k) ? 1 : 0; i < ring_count;)
    {
        void *dst[8],*src[8]; uint32_t bytes[8]; int n=0;
        do
        {
            uint32_t size=ring_sizes[i]; void *address=ring_addresses[i++];
            if (!size) continue;
            dst[n]=(uint8_t *)destination+offset; src[n]=address; bytes[n++]=size;
            offset+=size;
        } while (crx_5k && n<8 && i<ring_count);
        if (!n) continue;
        int copied=0;
        if (crx_5k && n)
        {
            do { copied=crx_sg_transfer(&crx_5k_dma,dst,src,bytes,n); }
            while (copied==-1); /* Keep every owner pinned until completion. */
        }
        if (crx_5k)
        {
            /* Review checks the uncached CPU view too. Never accept a DMA
             * result that disagrees with its still-owned compressed source. */
            if (copied==1)
                for (int j=0;j<n;j++)
                {
                    uint32_t len=bytes[j],k=MIN(len,16u),mid=len/2;
                    if (memcmp(dst[j],src[j],k) ||
                        memcmp((uint8_t *)dst[j]+mid,(uint8_t *)src[j]+mid,MIN(k,len-mid)) ||
                        memcmp((uint8_t *)dst[j]+len-k,(uint8_t *)src[j]+len-k,k))
                    { copied=0;break; }
                }
            if (copied!=1)
            {
                /* A callback completed, or launch never happened: no DMA is
                 * left in flight. Review's CPU burst path needs no ESub channel. */
                for (int j=0;j<n;j++) crx_copy_burst(dst[j],src[j],bytes[j]);
            }
        }
        else if (!copied)
            for (int j=0;j<n;j++)
                if (!crx_copy_fragment(dst[j],src[j],bytes[j]))
                {
                    edmac_memcpy_res_unlock();
                    *copy_status=CRX_COPY_FRAGMENT_ERROR;return 0;
                }
    }
    if (ring_count) edmac_memcpy_res_unlock();
    return 1;
}

static int crx_copy_result(void *handle,void *destination,uint32_t destination_size,
                           uint32_t *total_size,int *copy_status)
{
    void *main_address=0,**ring_addresses=0;
    uint32_t main_size=0,ring_count=0,*ring_sizes=0;
    if (algsmgr_get_main_buffer(handle,&main_address,&main_size) ||
        algsmgr_get_ring_list(handle,&ring_count,&ring_addresses,&ring_sizes))
    { *copy_status=CRX_COPY_ACCESSOR_ERROR;return 0; }
    return crx_copy_packet(main_address,main_size,ring_count,ring_addresses,ring_sizes,
                           destination,destination_size,total_size,copy_status);
}

#define CRX_ENGINE_CONFIG_POINTER 0xE750u

struct crx_engine_geometry
{
    volatile uint32_t *config;
    uint32_t stride;
    uint32_t width;
    uint32_t height;
    uint32_t offset_x;
    uint32_t offset_y;
};

static int crx_set_engine_geometry(
    uint32_t width, uint32_t height,
    struct crx_engine_geometry *saved)
{
    uint32_t address = MEM(CRX_ENGINE_CONFIG_POINTER);

    if (address < 0x40001000u || address > 0x7ffffc30u || (address & 3u))
        return 0;

    volatile uint32_t *config = (volatile uint32_t *) address;
    saved->config = config;
    saved->stride = config[0x30 / 4];
    saved->width = config[0x200 / 4];
    saved->height = config[0x204 / 4];
    saved->offset_x = config[0x2c8 / 4];
    saved->offset_y = config[0x2cc / 4];
    config[0x30 / 4] = width;
    config[0x200 / 4] = width;
    config[0x204 / 4] = height;
    config[0x2c8 / 4] = 0;
    config[0x2cc / 4] = 0;
    return 1;
}

static void crx_restore_engine_geometry(
    const struct crx_engine_geometry *saved)
{
    volatile uint32_t *config = saved->config;

    if (!config) return;
    config[0x30 / 4] = saved->stride;
    config[0x200 / 4] = saved->width;
    config[0x204 / 4] = saved->height;
    config[0x2c8 / 4] = saved->offset_x;
    config[0x2cc / 4] = saved->offset_y;
}

void crx_encoder_end(void)
{
    uint32_t i;

    if (crx_manager && crx_mode_mask)
        for (i = 0; i < ALGSMGR_MODE_COUNT; i++)
            if (crx_mode_mask & (1u << i))
                crx_manager[0x138u / 4u + i] = 0;
    crx_manager = 0;
    crx_mode_mask = 0;
}

int crx_encode_frame(
    void *source, uint32_t source_width, uint32_t source_height,
    uint32_t source_pitch,
    uint32_t crop_x, uint32_t crop_y, uint32_t width, uint32_t height,
    void *destination, uint32_t destination_size,
    uint32_t *compressed_size)
{
    struct crx_encode_descriptor descriptor;
    struct crx_engine_geometry geometry = { 0 };
    uint32_t total_size = 0;
    uint32_t status;
    int copy_status;

    if (compressed_size) *compressed_size = 0;
    if (!source || !destination || !compressed_size ||
        !source_width || !source_height || !width || !height ||
        (source_width & 7u) || (width & 7u) || (crop_x & 7u) ||
        (crx_bits!=12 && crx_bits!=14) ||
        (crx_lossy && crx_bits!=14) ||
        (source_pitch * 8u) % crx_bits ||
        source_pitch < source_width * crx_bits / 8u ||
        crop_x + width > source_width || crop_y + height > source_height ||
        destination_size < 512u)
        return -1;

    if (!crx_sem)
        crx_sem = create_named_semaphore("crx_active", SEM_CREATE_LOCKED);
    if (!crx_sem) return -2;
    while (take_semaphore_now(crx_sem) == 0) {}

    memset(&descriptor, 0, sizeof(descriptor));
    descriptor.width = width;
    descriptor.height = height;
    descriptor.bits_per_pixel = crx_bits;
    descriptor.source = (uint32_t)source + crop_y * source_pitch +
                        crop_x * crx_bits / 8u;
    descriptor.stride_pixels = source_pitch * 8u / crx_bits;
    if (crx_lossy)
    {
        if (((uint32_t)source & 3u) || (source_pitch & 3u)) return -1;
        uint32_t aligned_x = crop_x & ~15u;
        descriptor.type = 3;
        descriptor.split_path = 1;
        descriptor.offset_x = crop_x - aligned_x;
        descriptor.source = (uint32_t)source + crop_y * source_pitch + aligned_x * crx_bits / 8u;
        if (!crx_manager) return -2;
        if (!crx_lossy_ready)
        {
            crx_manager[0x138u/4u+3] = 0;
            crx_mode_mask |= 1u<<3;
            crx_lossy_ready = 1;
        }
    }
    else
    {
        descriptor.unused[0] = 0x001d52c0u;
        descriptor.unused[1] = 0xe0109595u;
        descriptor.unused[3] = 0xe0964910u;
        descriptor.unused[4] = 0xe0964910u;
        descriptor.unused[5] = 0xffffffffu;
    }

    /*
     * Canon can retain the previous compression geometry across RAW mode
     * changes. Never write a frame whose CMP1 disagrees with the RAWI
     * dimensions requested here. Retry once after the first completed
     * encode so that a stale codec profile can settle.
     */
    for (int attempt = 0; attempt < 2; attempt++)
    {
        memset(&geometry, 0, sizeof(geometry));
        if (!crx_lossy && !crx_set_engine_geometry(width, height, &geometry)) return -20;

        crx_handle = 0;
        crx_handle_count = 0;
        status = algsmgr_start_encode(&descriptor, 1, crx_complete, 0);
        if (status & 1u)
        {
            crx_restore_engine_geometry(&geometry);
            return -3;
        }
        if (take_semaphore(crx_sem, 1000) != 0)
        {
            crx_restore_engine_geometry(&geometry);
            return -4;
        }
        crx_restore_engine_geometry(&geometry);
        if (crx_handle_count != 1 || !crx_handle) return -5;

        void *handle = (void *) crx_handle;
        if (!crx_copy_result(
                handle, destination, destination_size,
                &total_size, &copy_status))
        {
            algsmgr_free_enc_buffer(handle, 0, 0);
            return -6 - copy_status;
        }
        int dimensions_match = total_size >= 52u &&
            ((uint8_t *)destination)[24] == crx_bits &&
            ((uint8_t *)destination)[0] == 0xffu &&
            ((uint8_t *)destination)[2] == 0x00u &&
            ((uint8_t *)destination)[3] == 0x30u &&
            ((uint8_t *)destination)[4] == 1u &&
            (((uint32_t)((uint8_t *)destination)[8] << 24) |
             ((uint32_t)((uint8_t *)destination)[9] << 16) |
             ((uint32_t)((uint8_t *)destination)[10] << 8) |
             ((uint8_t *)destination)[11]) == width &&
            (((uint32_t)((uint8_t *)destination)[12] << 24) |
             ((uint32_t)((uint8_t *)destination)[13] << 16) |
             ((uint32_t)((uint8_t *)destination)[14] << 8) |
             ((uint8_t *)destination)[15]) == height;
        if (algsmgr_free_enc_buffer(handle, 0, 0) & 1u) return -16;

        if (dimensions_match)
        {
            crx_encoder_capture_mode();
            *compressed_size = total_size;
            return 0;
        }
    }

    return -21; /* Encoder returned the wrong dimensions twice. */

}

/* 5K only: one live source reader, eight owned results. Copy/free in submit
 * order; descriptor and native handle survive callbacks and slow copies. */
#define CRX_5K_RESULTS 8
static struct {
    struct crx_encode_descriptor job;
    struct semaphore *sem;
    void *handle;
    uint32_t count,parts,payload;
    uint64_t timestamp;
    uint8_t header[52+1088];
    void *addresses[200];
    uint32_t sizes[200];
    volatile int pending, rejected;
} crx_5k_results[CRX_5K_RESULTS];
static volatile int crx_5k_reader = -1;
static uint32_t crx_5k_head, crx_5k_tail;
static void (*crx_5k_ready_callback)(int);
int crx_5k_prepare(void (*ready)(int))
{
    crx_5k_ready_callback=ready;
    if (!crx_manager) return 0;
    for (int i=0;i<CRX_5K_RESULTS;i++)
    {
        if (crx_5k_results[i].pending) return 0;
        if (!crx_5k_results[i].sem)
            crx_5k_results[i].sem=create_named_semaphore("5k_result",0);
        if (!crx_5k_results[i].sem) return 0;
    }
    crx_5k_head=crx_5k_tail=0; crx_5k_reader=-1; crx_5k=1;
    uint32_t id=crx_lossy ? 0x12 : 0;
    crx_manager[0x138/4+id]=0; crx_mode_mask|=1u<<id;
    return 1;
}
static void crx_5k_complete(void *context, void **handles, uint32_t count)
{
    uint32_t i=(uintptr_t)context;
    crx_5k_results[i].handle=count==1 ? handles[0] : 0;
    crx_5k_results[i].count=count;
    if (count>1)
        for (uint32_t n=0;n<count;n++) if (handles[n]) algsmgr_free_enc_buffer(handles[n],0,0);
    /* The handle retains compressed parts, but Canon reuses the small
     * sample-header storage. Snapshot header AND part lists before the next job. */
    void *main=0,**parts=0;uint32_t main_size=0,n=0,*sizes=0,total=0;
    crx_5k_results[i].parts=crx_5k_results[i].payload=0;
    if (count==1 && handles[0] &&
        !algsmgr_get_main_buffer(handles[0],&main,&main_size) &&
        !algsmgr_get_ring_list(handles[0],&n,&parts,&sizes) &&
        main_size==52 && crx_buffer_valid(main,52,52) && n>=2 && n<=200 &&
        crx_buffer_valid(parts,n*4,800) && crx_buffer_valid(sizes,n*4,800) &&
        sizes[0]<=1088 && crx_buffer_valid(parts[0],sizes[0],1088))
    {
        memcpy(crx_5k_results[i].header,main,52);
        memcpy(crx_5k_results[i].header+52,parts[0],sizes[0]);
        for (uint32_t k=0;k<n;k++)
        {
            crx_5k_results[i].addresses[k]=k ? parts[k] : crx_5k_results[i].header+52;
            crx_5k_results[i].sizes[k]=sizes[k];
            if (sizes[k]>UINT32_MAX-total) {total=0;break;}
            total+=sizes[k];
        }
        /* Same 8-byte sample-header padding as the packet copier. */
        if (total && total<=UINT32_MAX-59)
        {
            crx_5k_results[i].parts=n;
            crx_5k_results[i].payload=52+total+((8-(sizes[0]&7))&7);
        }
    }
    crx_5k_reader=-1;
    give_semaphore(crx_5k_results[i].sem);
    if (crx_5k_ready_callback) crx_5k_ready_callback(i+1);
}
int crx_5k_submit(void *source,uint32_t pitch,uint32_t x,uint32_t y,
                  uint32_t w,uint32_t h,uint64_t timestamp)
{
    if (!crx_5k || !source || pitch!=5376*crx_bits/8 || (x&15) || (y&1) ||
        !w || !h || (w&7) || (h&7) || x+w>5376 || y+h>3560) return -1;
    if (crx_5k_reader>=0)
    {
        /* Another frame is arriving in the same Canon buffer. Never save a
         * potentially overwritten result or hide the missed deadline. */
        crx_5k_results[crx_5k_reader].rejected=1;
        return -22;
    }
    if (crx_5k_tail-crx_5k_head>=CRX_5K_RESULTS) return -25;
    uint32_t i=crx_5k_tail%CRX_5K_RESULTS;
    struct crx_encode_descriptor *j=&crx_5k_results[i].job;
    memset(j,0,sizeof(*j));
    j->type=crx_lossy ? 9 : 0; j->split_path=crx_lossy ? 0 : 1;
    j->width=w; j->height=h; j->bits_per_pixel=crx_bits;
    j->source=(uint32_t)source+y*pitch+x*crx_bits/8; j->stride_pixels=5376;
    crx_5k_results[i].handle=0; crx_5k_results[i].count=0;
    crx_5k_results[i].rejected=0;
    while (take_semaphore_now(crx_5k_results[i].sem)==0) {}
    crx_5k_results[i].timestamp=timestamp;
    crx_5k_results[i].pending=1; crx_5k_reader=i;
    crx_5k_tail++;
    if (algsmgr_start_encode(j,1,crx_5k_complete,(void *)(uintptr_t)i)&1)
    {
        crx_5k_tail--;
        crx_5k_results[i].pending=0;crx_5k_reader=-1;return -3;
    }
    return i+1;
}
int crx_5k_collect(int ticket,void *dst,uint32_t capacity,uint32_t *size)
{
    if (size) *size=0;
    if (!ticket || ticket>CRX_5K_RESULTS || !dst || !size ||
        (uint32_t)(ticket-1)!=crx_5k_head%CRX_5K_RESULTS) return -1;
    uint32_t i=ticket-1;
    if (!crx_5k_results[i].pending) return -1;
    /* Retain all owners if hardware is slow; the UI cannot free this source. */
    while (take_semaphore(crx_5k_results[i].sem,1000)) {}
    int error=0,status=0;
    void *handle=crx_5k_results[i].handle;
    if (crx_5k_results[i].rejected) error=-23;
    else if (crx_5k_results[i].count!=1 || !handle) error=-5;
    else if (!crx_5k_results[i].parts || !crx_copy_packet(
        crx_5k_results[i].header,52,crx_5k_results[i].parts,
        crx_5k_results[i].addresses,crx_5k_results[i].sizes,
        dst,capacity,size,&status)) error=-6-status;
    else if (crx_read32((uint8_t *)UNCACHEABLE(dst)+8)!=crx_5k_results[i].job.width ||
             crx_read32((uint8_t *)UNCACHEABLE(dst)+12)!=crx_5k_results[i].job.height) error=-21;
    if (handle) while (algsmgr_free_enc_buffer(handle,0,0)&1) msleep(10);
    crx_5k_results[i].pending=0; crx_5k_head++;
    if (error) *size=0;
    return error;
}
int crx_5k_pending(void) { return crx_5k_head!=crx_5k_tail; }

int crx_5k_check_deadline(void)
{
    int i=crx_5k_reader;
    if (i<0) return 1;
    crx_5k_results[i].rejected=1;
    return 0;
}

uint32_t crx_5k_payload(int ticket,uint64_t *timestamp)
{
    if (ticket<1 || ticket>CRX_5K_RESULTS || !crx_5k_results[ticket-1].pending) return 0;
    if (timestamp) *timestamp=crx_5k_results[ticket-1].timestamp;
    return crx_5k_results[ticket-1].payload;
}
void crx_5k_discard(int ticket)
{
    if (ticket<1 || ticket>CRX_5K_RESULTS || (uint32_t)(ticket-1)!=crx_5k_head%CRX_5K_RESULTS) return;
    uint32_t i=ticket-1;
    if (!crx_5k_results[i].pending) return;
    while (take_semaphore(crx_5k_results[i].sem,1000)) {}
    if (crx_5k_results[i].handle)
        while (algsmgr_free_enc_buffer(crx_5k_results[i].handle,0,0)&1) msleep(10);
    crx_5k_results[i].pending=0;crx_5k_head++;
}
