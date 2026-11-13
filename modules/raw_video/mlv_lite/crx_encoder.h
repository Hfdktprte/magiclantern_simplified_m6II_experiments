#ifndef CRX_ENCODER_H
#define CRX_ENCODER_H

#include <stdint.h>

void crx_encoder_begin(int lossy, int bits);
void crx_encoder_end(void);

int crx_encode_frame(
    void *source, uint32_t source_width, uint32_t source_height,
    uint32_t source_pitch,
    uint32_t crop_x, uint32_t crop_y, uint32_t width, uint32_t height,
    void *destination, uint32_t destination_size,
    uint32_t *compressed_size);

int crx_5k_prepare(void (*ready)(int));
int crx_5k_submit(void *source,uint32_t pitch,uint32_t x,uint32_t y,uint32_t w,uint32_t h,uint64_t timestamp);
int crx_5k_collect(int ticket,void *dst,uint32_t capacity,uint32_t *size);
uint32_t crx_5k_payload(int ticket,uint64_t *timestamp);
void crx_5k_discard(int ticket);
int crx_5k_pending(void);
int crx_5k_check_deadline(void);
#endif
