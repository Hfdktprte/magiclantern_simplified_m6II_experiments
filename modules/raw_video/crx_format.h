/* CRX v1 sample headers shared by recording and playback. */
#ifndef ML_CRX_FORMAT_H
#define ML_CRX_FORMAT_H
#include <stdint.h>
#include <string.h>
#define CRX_CMP1_SIZE 52u
#define CRX_MAX_SUBBANDS 80u
struct crx_layout {
    uint32_t header_size, data_size, count;
    uint16_t sub[CRX_MAX_SUBBANDS];
    uint8_t plane[CRX_MAX_SUBBANDS];
    uint16_t tile_header[2], plane_header[8];
    uint32_t tiles, bands;
};
static inline uint32_t crx_read32(const uint8_t *p)
{ return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | (uint32_t)p[2]<<8 | p[3]; }
static inline void crx_write32(uint8_t *p, uint32_t v)
{ p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }
/* available bounds header reads; payload data need not be contiguous yet. */
static inline int crx_parse_tiles(const uint8_t *h, uint32_t available,
                      uint32_t levels, uint32_t tiles, struct crx_layout *layout)
{
    if (!h || levels>3 || !tiles || tiles>2) return -1;
    uint32_t pos=0,total=0,count=0,bands=3*levels+1;
    layout->tiles=tiles; layout->bands=bands;
    for (uint32_t t=0;t<tiles;t++)
    {
        if (pos>available || available-pos<12 || h[pos]!=255 || h[pos+1]!=1 ||
            h[pos+2]!=0 || h[pos+3]!=8) return -1;
        layout->tile_header[t]=pos;
        uint32_t tile_size=crx_read32(h+pos+4),tile_total=0;
        pos+=12;
        for (uint32_t plane=0;plane<4;plane++)
        {
            if (pos>available || available-pos<12 || h[pos]!=255 || h[pos+1]!=2 ||
                h[pos+2]!=0 || h[pos+3]!=8) return -1;
            layout->plane_header[t*4+plane]=pos;
            uint32_t plane_size=crx_read32(h+pos+4),sum=0;
            pos+=12;
            for (uint32_t band=0;band<bands;band++,pos+=12)
            {
                if (pos>available || available-pos<12 || h[pos]!=255 || h[pos+1]!=3 ||
                    h[pos+2]!=0 || h[pos+3]!=8) return -1;
                uint32_t size=crx_read32(h+pos+4),pad=crx_read32(h+pos+8)&0x7ff;
                if (pad>size || size>UINT32_MAX-sum) return -1;
                sum+=size; layout->sub[count]=pos; layout->plane[count++]=t*4+plane;
            }
            if (sum!=plane_size || sum>UINT32_MAX-tile_total) return -1;
            tile_total+=sum;
        }
        if (tile_total!=tile_size || tile_total>UINT32_MAX-total) return -1;
        total+=tile_total;
    }
    layout->header_size=(pos+7)&~7u;
    layout->data_size=total; layout->count=count;
    return 0;
}
static inline int crx_parse_header(const uint8_t *h, uint32_t available,
                            uint32_t levels, struct crx_layout *layout)
{ return crx_parse_tiles(h,available,levels,1,layout); }
static inline uint32_t crx_packet_tiles(const uint8_t *cmp)
{
    uint32_t w=crx_read32(cmp+8),h=crx_read32(cmp+12);
    uint32_t tw=crx_read32(cmp+16),th=crx_read32(cmp+20);
    if (!w || !h || !tw || !th || tw>w || th>h) return 0;
    uint32_t x=(w+tw-1)/tw,y=(h+th-1)/th;
    return x<=2 && y<=2 && x*y<=2 ? x*y : 0;
}
/* Copy playback-only scratch, placing every subband on a 128-byte boundary.
 * The recorded packet is unchanged. Padding is represented in CRX headers. */
static inline int crx_align_sample(uint8_t *dst, uint32_t capacity,
                            const uint8_t *src, uint32_t size,
                            const struct crx_layout *layout, uint32_t *used)
{
    uint32_t h=layout->header_size, in=h, out=h, plane_size[8]={0};
    if (h>size || h>capacity || layout->data_size>size-h ||
        ((uintptr_t)(dst+h)&127u)) return -1;
    memcpy(dst,src,h);
    for (uint32_t i=0; i<layout->count; i++)
    {
        uint32_t off=layout->sub[i], n=crx_read32(src+off+4);
        uint32_t flags=crx_read32(src+off+8);
        uint32_t pad=i+1<layout->count ? (-(out-h+n))&127u : 0;
        if (in>size || n>size-in || out>capacity || n>capacity-out ||
            pad>capacity-out-n || (flags&0x7ff)+pad>0x7ff) return -1;
        memcpy(dst+out,src+in,n); memset(dst+out+n,0,pad);
        crx_write32(dst+off+4,n+pad);
        crx_write32(dst+off+8,(flags&~0x7ffu)|((flags&0x7ff)+pad));
        plane_size[layout->plane[i]]+=n+pad;
        in+=n; out+=n+pad;
    }
    for (uint32_t t=0;t<layout->tiles;t++)
    {
        uint32_t tile_size=0;
        for (uint32_t p=0;p<4;p++)
        {
            uint32_t n=plane_size[t*4+p]; tile_size+=n;
            crx_write32(dst+layout->plane_header[t*4+p]+4,n);
        }
        crx_write32(dst+layout->tile_header[t]+4,tile_size);
    }
    *used=out;
    return 0;
}
#endif
