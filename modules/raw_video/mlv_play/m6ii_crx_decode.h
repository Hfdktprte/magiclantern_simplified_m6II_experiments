#ifndef M6II_CRX_DECODE_H
#define M6II_CRX_DECODE_H

#include <stdint.h>

void m6ii_crx_decoder_begin(void);
void m6ii_crx_decoder_end(void);

int m6ii_crx_decompress_raw(const void *compressed, uint32_t compressed_size,
                            void *dst, uint32_t dst_capacity,
                            uint32_t width, uint32_t height, uint32_t bits);

#endif
