/* CRX v1 sample headers shared by recording and playback. */
#ifndef ML_CRX_FORMAT_H
#define ML_CRX_FORMAT_H
#include <stdint.h>
#include <string.h>
#define CRX_CMP1_SIZE 52u
#define CRX_MAX_SUBBANDS 40u
struct crx_layout {
    uint32_t header_size, data_size, count;
    uint16_t sub[CRX_MAX_SUBBANDS];
    uint8_t plane[CRX_MAX_SUBBANDS];
};
static inline uint32_t crx_read32(const uint8_t *p)
{ return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | (uint32_t)p[2]<<8 | p[3]; }
static inline void crx_write32(uint8_t *p, uint32_t v)
{ p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }
/* available bounds header reads; payload data need not be contiguous yet. */
static inline int crx_parse_header(const uint8_t *h, uint32_t available,
                            uint32_t levels, struct crx_layout *layout)
{
    if (!h || available < 12 || levels > 3 || h[0]!=255 || h[1]!=1 ||
        h[2]!=0 || h[3]!=8) return -1;
    uint32_t pos=12, total=0, count=0, bands=3*levels+1;
    for (uint32_t plane=0; plane<4; plane++)
    {
        if (pos>available || available-pos<12 || h[pos]!=255 || h[pos+1]!=2 ||
            h[pos+2]!=0 || h[pos+3]!=8) return -1;
        uint32_t plane_size=crx_read32(h+pos+4), sum=0;
        pos+=12;
        for (uint32_t b=0; b<bands; b++,pos+=12)
        {
            if (pos>available || available-pos<12 || h[pos]!=255 || h[pos+1]!=3 ||
                h[pos+2]!=0 || h[pos+3]!=8) return -1;
            uint32_t size=crx_read32(h+pos+4), pad=crx_read32(h+pos+8)&0x7ff;
            if (pad>size || size>UINT32_MAX-sum) return -1;
            sum+=size; layout->sub[count]=pos; layout->plane[count++]=plane;
        }
        if (sum!=plane_size || sum>UINT32_MAX-total) return -1;
        total+=sum;
    }
    if (total!=crx_read32(h+4)) return -1;
    layout->header_size=(pos+7)&~7u;
    layout->data_size=total; layout->count=count;
    return 0;
}
/* Copy playback-only scratch, placing every subband on a 128-byte boundary.
 * The recorded packet is unchanged. Padding is represented in CRX headers. */
static inline int crx_align_sample(uint8_t *dst, uint32_t capacity,
                            const uint8_t *src, uint32_t size,
                            const struct crx_layout *layout, uint32_t *used)
{
    uint32_t h=layout->header_size, in=h, out=h, plane_size[4]={0};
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
    for (uint32_t i=0;i<layout->count;i++)
        if (!i || layout->plane[i]!=layout->plane[i-1])
            crx_write32(dst+layout->sub[i]-8,plane_size[layout->plane[i]]);
    crx_write32(dst+4,out-h); *used=out;
    return 0;
}
#endif
