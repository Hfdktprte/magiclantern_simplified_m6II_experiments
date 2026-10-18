#ifndef M6II_CRX_DECODE_H
#define M6II_CRX_DECODE_H
#include <stdint.h>
/* Stage 1: calling ROM; 2: request returned, awaiting callback;
 * 3: callback arrived; 4: decode ended; 5: ROM request rejected. */
extern volatile uint32_t m6ii_crx_rom_stage;
extern volatile uint32_t m6ii_crx_rom_return;
extern volatile uint32_t m6ii_crx_rom_wait_seconds;
extern volatile uint32_t m6ii_crx_rom_option;

/* Single-tile CRX v1 lossless to packed 14-bit Bayer RAW. */
int m6ii_crx_decompress_raw(const void *compressed, uint32_t compressed_size,
                            void *dst, uint32_t dst_capacity,
                            uint32_t width, uint32_t height);
#endif
