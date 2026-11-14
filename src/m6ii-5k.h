/* M6II 1.1.1 native Mechaless movie source; shared with stream5k. */
#ifndef M6II_5K_H
#define M6II_5K_H
#define M6II_5K_WIDTH 5376
#define M6II_5K_HEIGHT 3560
#define M6II_5K_PITCH 9408
#define M6II_5K_CROP_LEFT 144
#define M6II_5K_CROP_WIDTH 5232
#define M6II_5K_CROP_TOP 344
#define M6II_5K_CROP_HEIGHT 2944
/* Transition blocks recorder allocation/start until Canon owns its 45 MiB. */
extern volatile int m6ii_5k_enabled, m6ii_5k_transition, m6ii_5k_selected;
/* Native zoom handoff: 0 idle, 1 requested, 2 GUI queued, 3 Canon zoom. */
#define M6II_5K_ZOOM_EVENT (-0x5A10)
extern volatile int m6ii_5k_zoom;
static inline int m6ii_5k_bits(void)
{ return 10+2*((MEM(0xD0422124u)>>4)&3); }
static inline int m6ii_5k_source_valid(void)
{
    return (MEM(0x4962Cu)&255)==8 &&
        (MEM(0xD0420050u)>>16)+1==M6II_5K_HEIGHT &&
        (m6ii_5k_bits()==14 || m6ii_5k_bits()==12) &&
        MEM(0xD042005Cu)==M6II_5K_WIDTH*m6ii_5k_bits()/8 && MEM(0xD04200A0u);
}
/* Native Mechaless RAW is LSB-first, unlike the movie tap's
 * MSB-first 16-bit words. Read only bytes belonging to this pixel. */
static inline uint16_t m6ii_5k_pixel_bits(const void *row, int x, unsigned bits)
{
    unsigned bit=(unsigned)x*bits, shift=bit&7;
    /* CPU overlays need fresh DMA pixels. Keep this alias local to the
     * pixel reader; the recorder retains its established RAW buffer contract. */
    const uint8_t *p=(const uint8_t *)UNCACHEABLE(row)+(bit>>3);
    uint32_t value=p[0]|((uint32_t)p[1]<<8);
    if (shift+bits>16) value|=(uint32_t)p[2]<<16;
    return (value>>shift)&((1u<<bits)-1);
}
static inline uint16_t m6ii_5k_pixel(const void *row, int x)
{ return m6ii_5k_pixel_bits(row,x,m6ii_5k_bits()); }
/* Same RAW threshold and channel rule for zebras and clipping dots. */
static inline unsigned m6ii_raw_clipping_bits(int r,int g1,int g2,int b,int white)
{
    return (r>=white) | ((g1>=white || g2>=white)<<1) | ((b>=white)<<2);
}
#endif
