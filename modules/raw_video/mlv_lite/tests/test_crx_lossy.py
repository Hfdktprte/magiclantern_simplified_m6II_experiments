"""Run actual recorder/player C with mocked Canon calls; no firmware is built."""
from pathlib import Path
import tempfile, subprocess, shutil, os
ROOT=Path(__file__).resolve().parents[2]
HEADERS={
'module.h':'#pragma once\n#define MIN(a,b) ((a)<(b)?(a):(b))\n#include <stdint.h>\n#include <string.h>\n#define SIZE_CHECK_STRUCT(t,n) _Static_assert(sizeof(struct t)==n,"size")\n',
'dryos.h':'''#pragma once
struct semaphore { int count; };
struct semaphore *create_named_semaphore(const char*,int);
int take_semaphore(struct semaphore*,int);
int take_semaphore_now(struct semaphore*);
void give_semaphore(struct semaphore*);
void msleep(int);
int is_camera(const char*,const char*);
#define SEM_CREATE_LOCKED 0
''',
'mem_defs.h':'''#include <stdint.h>
uint32_t mock_mem(uint32_t);
#define MEM(a) mock_mem(a)
#define CACHEABLE(p) ((void*)((uintptr_t)(p)&~(uintptr_t)0x40000000))
#define UNCACHEABLE(p) (p)
''',
'mem.h':'void *fio_malloc(unsigned long);\nvoid fio_free(void*);\n',
'edmac-memcpy.h':'int edmac_copy_rectangle_cbr_start(void*,void*,...);\n',
}
TEST=r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#ifdef _WIN32
#include <windows.h>
static void map_at(uintptr_t p,size_t n){assert(VirtualAlloc((void*)p,n,MEM_RESERVE|MEM_COMMIT,PAGE_READWRITE)==(void*)p);}
#else
#include <sys/mman.h>
static void map_at(uintptr_t p,size_t n){assert(mmap((void*)p,n,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS|MAP_FIXED,-1,0)==(void*)p);}
#endif
ENCODER
PLAYER
static struct semaphore sems[8];
static int sem_count,lossy,freed,decode_calls,decode_setups,allocations,live_allocations;
static uint32_t packet_size,ring_n;
static unsigned char expected[32768];
uint32_t mock_mem(uint32_t a){if(a==0x5bbc)return 0x40001000;if(a==0xe750)return 0x40010000;return 0;}
struct semaphore *create_named_semaphore(const char*n,int c){(void)n;assert(sem_count<8);sems[sem_count].count=c;return &sems[sem_count++];}
int take_semaphore(struct semaphore*s,int t){(void)t;if(!s->count)return 1;--s->count;return 0;}
int take_semaphore_now(struct semaphore*s){return take_semaphore(s,1);}
void give_semaphore(struct semaphore*s){++s->count;}
void msleep(int t){(void)t;}
int is_camera(const char*a,const char*b){(void)a;(void)b;return 1;}
void *fio_malloc(unsigned long n){assert(n<0x20000&&allocations<16);live_allocations++;return(void*)(uintptr_t)(0x45000000+allocations++*0x20000);}
void fio_free(void*p){assert(p);--live_allocations;}
void edmac_memcpy_res_lock(void){}
void edmac_memcpy_res_unlock(void){}
int edmac_copy_rectangle_cbr_start(void*d,void*s,...){va_list a;va_start(a,s);(void)va_arg(a,int);for(int i=0;i<5;i++)(void)va_arg(a,int);int w=va_arg(a,int),h=va_arg(a,int);va_end(a);memcpy(d,s,(size_t)w*h);return 1;}
uint32_t algsmgr_start_encode(struct crx_encode_descriptor*d,uint32_t n,void(*cb)(void*,void**,uint32_t),void*c){
 assert(n==1&&d->bits_per_pixel==14&&d->width==1920&&d->height==1080&&d->stride_pixels==2384);
 assert(d->type==(lossy?3u:0u)&&d->split_path==(lossy?1u:0u));
 assert(d->offset_x==(lossy?8u:0u)&&d->source==0x43000000+34*4172+(lossy?80u:88u)*14/8);
 if(lossy){for(int i=0;i<6;i++)assert(d->unused[i]==0);assert(crx_manager[0x138/4+3]==0);}
 else{assert(d->unused[0]==0x1d52c0&&d->unused[1]==0xe0109595&&d->unused[5]==0xffffffff);}
 crx_manager[0x138/4+(lossy?3:0)]=1;void*h=(void*)0x60000000;cb(c,&h,1);return 0;
}
uint32_t algsmgr_get_main_buffer(void*h,void**p,uint32_t*n){(void)h;*p=(void*)0x40100000;*n=52;return 0;}
uint32_t algsmgr_get_ring_list(void*h,uint32_t*n,void***p,uint32_t**s){(void)h;*n=ring_n;*p=(void*)0x40200000;*s=(void*)0x40200800;return 0;}
uint32_t algsmgr_free_enc_buffer(void*h,uint32_t a,uint32_t b){assert(h==(void*)0x60000000&&!a&&!b);freed++;return 0;}
static uint32_t mock_decode(const void*s,uint32_t n,void*d,uint32_t pitch,uint32_t x,uint32_t y,const void*c,uint32_t cn,crx_callback_fn cb,void*ctx,uint32_t a,uint32_t b){
 const uint8_t*cmp=c;assert(cn==52&&pitch==1920&&!x&&!y&&!a);decode_calls++;
 if(cmp[26]){
  struct crx_layout l;assert(crx_parse_header(s,n,3,&l)==0);assert(l.count==40&&l.header_size==544);
  uint32_t off=l.header_size;const uint8_t*data=s;uint32_t original=52+l.header_size;
  assert(((uint32_t*)0x40001000)[0x68/4]==1920&&!b);
  for(uint32_t i=0;i<l.count;i++){
   assert(!((uintptr_t)(data+off)&127));uint32_t z=crx_read32(data+l.sub[i]+4),f=crx_read32(data+l.sub[i]+8);
   uint32_t original_size=crx_read32(expected+52+l.sub[i]+4),original_pad=crx_read32(expected+52+l.sub[i]+8)&0x7ff;
   assert(z-(f&0x7ff)==original_size-original_pad);
   assert(memcmp(data+off,expected+original,original_size)==0);
   original+=original_size;off+=z;
  }
  uint32_t*flags=(void*)(0x40001000+0x138);if(!flags[7])decode_setups++;flags[7]=1;
 }else{assert(n==packet_size-52);}
 cb(ctx,d,1920*1080*14/8);return 0;
}
static void packet(int mode){
 lossy=mode;uint8_t*cmp=(void*)0x40100000,*h=(void*)0x40101000;memset(cmp,0,52);memset(h,0,544);
 cmp[0]=255;cmp[3]=0x30;cmp[4]=1;cmp[24]=14;cmp[25]=mode?0x41:0x40;cmp[26]=mode?3:0;
 crx_write32(cmp+8,1920);crx_write32(cmp+12,1080);crx_write32(cmp+16,1920);crx_write32(cmp+20,1080);
 uint32_t bands=mode?10:1,pos=12,total=0;void**r=(void*)0x40200000;uint32_t*s=(void*)0x40200800;
 r[0]=h;ring_n=1;
 for(uint32_t p=0;p<4;p++){
  uint32_t pp=pos,sz=0;h[pos]=255;h[pos+1]=2;h[pos+3]=8;pos+=12;
  for(uint32_t j=0;j<bands;j++,pos+=12){
   uint32_t len=35+p*10+j;h[pos]=255;h[pos+1]=3;h[pos+3]=8;crx_write32(h+pos+4,len);crx_write32(h+pos+8,0x200000|(j%8));sz+=len;
   for(int part=0;part<2;part++){
    uint8_t*bytes=(void*)(uintptr_t)(0x80000000+ring_n*256);uint32_t count=part?len-len/2:len/2;
    for(uint32_t k=0;k<count;k++){bytes[k]=(uint8_t)(ring_n+k);}
    r[ring_n]=bytes;s[ring_n++]=count;
   }
  }
  crx_write32(h+pp+4,sz);total+=sz;
 }
 h[0]=255;h[1]=1;h[3]=8;crx_write32(h+4,total);s[0]=pos;uint32_t hdr=(pos+7)&~7u;
 crx_write32(cmp+28,pos);memcpy(expected,cmp,52);crx_write32(expected+28,hdr);memcpy(expected+52,h,pos);memset(expected+52+pos,0,hdr-pos);
 packet_size=52+hdr;for(uint32_t i=1;i<ring_n;i++){memcpy(expected+packet_size,r[i],s[i]);packet_size+=s[i];}
 if(!mode){s[0]=hdr;crx_write32(cmp+28,hdr);}
}
static int encode(uint32_t cap,uint32_t*n){return crx_encode_frame((void*)0x43000000,2384,1348,4172,88,34,1920,1080,(void*)0x41000000,cap,n);}
int main(void){
 map_at(0x40000000,0x1000000);map_at(0x41000000,0x10000);map_at(0x45000000,0x200000);map_at(0x46000000,0x400000);map_at(0x80000000,0x10000);
 volatile uint32_t*m=(void*)0x40001000;m[0]=1;m[0x5c/4]=222;m[0x68/4]=2592;
 packet(0);crx_encoder_begin(0);uint32_t n;assert(encode(32768,&n)==0&&n==packet_size&&!memcmp(expected,(void*)0x41000000,n));crx_encoder_end();
 m6ii_crx_decoder_begin();assert(m6ii_crx_decompress_raw((void*)0x41000000,n,(void*)0x46000000,0x400000,1920,1080)==0);m6ii_crx_decoder_end();
 packet(1);crx_encoder_begin(1);assert(encode(32768,&n)==0&&n==packet_size&&!memcmp(expected,(void*)0x41000000,n));crx_encoder_end();assert(!m[0x138/4+3]);
 m6ii_crx_decoder_begin();for(int i=0;i<2;i++)assert(m6ii_crx_decompress_raw((void*)0x41000000,n,(void*)0x46000000,0x400000,1920,1080)==0);
 assert(decode_setups==1&&m[0x68/4]==2592&&!live_allocations);m6ii_crx_decoder_end();assert(!m[0x138/4+7]);
 uint8_t*out=(void*)0x41000000;out[52+15]=9;int before=decode_calls;assert(m6ii_crx_decompress_raw(out,n,(void*)0x46000000,0x400000,1920,1080)==-36&&decode_calls==before);
 packet(1);crx_encoder_begin(1);assert(encode(512,&n)<0);crx_encoder_end();assert(freed==3);
 struct crx_layout l;uint8_t*h=(void*)0x40101000;for(unsigned k=0;k<540;k++)assert(crx_parse_header(h,k,3,&l)!=0);
 assert(crx_parse_header(h,540,3,&l)==0);crx_write32(h+28,1);crx_write32(h+32,2);assert(crx_parse_header(h,540,3,&l)!=0);
 puts("PASS: unchanged lossless packet; 14-bit type-3 descriptor; wrapped subbands; CMP1 envelope; padding normalization; C-RAW player ABI/alignment/profile reuse; malformed/truncated headers; capacity bounds");
}
'''
def run():
    with tempfile.TemporaryDirectory(prefix='crx_lossy_') as d:
        tmp=Path(d)
        for name,value in HEADERS.items():(tmp/name).write_text(value)
        encoder=(ROOT/'mlv_lite/crx_encoder.c').read_text()
        encoder=encoder.replace('#include "crx_encoder.h"', '#include "'+(ROOT/'mlv_lite/crx_encoder.h').as_posix()+'"')
        encoder=encoder.replace('#include "../crx_format.h"', '#include "'+(ROOT/'crx_format.h').as_posix()+'"')
        for name in ['crx_sem','crx_mode_mask','crx_mode_flags']:
            encoder=encoder.replace(name, 'enc_'+name)
        player=(ROOT/'mlv_play/m6ii_crx_decode.c').read_text()
        player=player.replace('#include "m6ii_crx_decode.h"','#include "'+(ROOT/'mlv_play/m6ii_crx_decode.h').as_posix()+'"')
        player=player.replace('#include "../crx_format.h"','#include "'+(ROOT/'crx_format.h').as_posix()+'"')
        player=player.replace('#define ROM_START_INNER ((crx_start_inner_fn)0xE06666BBu)', 'static uint32_t mock_decode(const void*,uint32_t,void*,uint32_t,uint32_t,uint32_t,const void*,uint32_t,crx_callback_fn,void*,uint32_t,uint32_t);\n#define ROM_START_INNER mock_decode')
        code=TEST.replace('ENCODER',encoder).replace('PLAYER',player)
        (tmp/'test.c').write_text(code);exe=tmp/('test.exe' if os.name=='nt' else 'test')
        subprocess.run([shutil.which('gcc'),'-std=gnu11','-Wall','-Wextra','-Werror','-Wno-pointer-to-int-cast','-Wno-int-to-pointer-cast','-I',str(tmp),str(tmp/'test.c'),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
if __name__=='__main__':run()
