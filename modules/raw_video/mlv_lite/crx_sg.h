/* M6II 1.1.1 HPCopy/Xdmac path used by review, 5K output only.
 * Descriptors, pool entry and DMA owners survive delayed callbacks. */
#ifndef CRX_SG_H
#define CRX_SG_H
#define CRX_SG_POOL_GET ((uint32_t *(*)(void))0xE028CE4Fu)
#define CRX_SG_POOL_RELEASE ((void (*)(uint32_t *))0xE028D411u)
#define CRX_SG_PREP ((void (*)(uint32_t *))0xE030BE87u)
#define CRX_SG_START ((int (*)(uint32_t *,int,void (*)(int,void *),void *,int))0xE0332F37u)
struct crx_sg {
    uint32_t desc[8][10] __attribute__((aligned(8)));
    uint32_t xfer[3], *entry;
    struct semaphore *sem;
    volatile int status;
    int inflight;
};
static void crx_sg_done(int status,void *context)
{
    struct crx_sg *s=context;
    s->status=status;
    give_semaphore(s->sem);
}
/* 1 copied, 0 not launched (safe fallback), -1 pending, -2 completed error. */
static int crx_sg_transfer(struct crx_sg *s,void **dst,void **src,uint32_t *size,int n)
{
    if (!s->inflight)
    {
        if (!s->sem) s->sem=create_named_semaphore("5k_copy",0);
        if (!s->sem || n<1 || n>8) return 0;
        s->entry=CRX_SG_POOL_GET();
        if (!s->entry) return 0;
        /* Canon's fallback asserts for multiple descriptors plus a callback. */
        if (n>1 && !MEM(0x35FCCu+s->entry[0]*4))
        { CRX_SG_POOL_RELEASE(s->entry);s->entry=0;return 0; }
        while (take_semaphore_now(s->sem)==0) {}
        for (int i=0;i<n;i++)
        {
            s->desc[i][0]=(uint32_t)UNCACHEABLE(dst[i]);
            s->desc[i][1]=(uint32_t)src[i];s->desc[i][2]=size[i];s->desc[i][3]=0;
            CRX_SG_PREP(s->desc[i]);
        }
        s->xfer[0]=s->entry[0];s->xfer[1]=(uint32_t)s->desc;s->xfer[2]=n;
        s->status=-1;s->inflight=1;
        if (CRX_SG_START(s->xfer,1,crx_sg_done,s,0))
        { CRX_SG_POOL_RELEASE(s->entry);s->entry=0;s->inflight=0;return 0; }
    }
    if (take_semaphore(s->sem,100)) return -1;
    int result=s->status ? -2 : 1;
    CRX_SG_POOL_RELEASE(s->entry);s->entry=0;s->inflight=0;
    return result;
}
#endif
