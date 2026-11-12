/* Native source/timing from m6ii-review preshoot.c; no sensor recipe invention. */
#include <dryos.h>
#include <module.h>
#include <menu.h>
#include <config.h>
#include <property.h>
#include <propvalues.h>
#include <raw.h>
#include <lens.h>
#include <notify_box.h>
#include <timer.h>
#include <gui-common.h>
#include <m6ii-5k.h>
#include <patch.h>

static CONFIG_INT("5k.enabled",requested,0);
static int running,quitting,fault,stop_confirmed;
static volatile int canon_exit,zoom_returned,lv_stop_ack;
static volatile uint32_t lv_stop_at;
static int source_mode;
static uint32_t exposure_owner;
static int iris_policy_patched;
/* AE's burst-only veto becomes the ordinary LiveView iris calculation.
 * This is relocated RAM, not a ROM/MMU patch. Keep all remaining checks and
 * the shared DTS54 sensor flag; clearing that recipe flag breaks capture.
 * 022A7554: cbz r6,755c -> b 755c. Preserve the shared zero-return
 * at 7556, which the remaining native checks also use. */
static struct patch iris_policy[]={
  {
    .addr=(uint8_t *)0x022A7554u,
    .old_value=0x2000B116u, .new_value=0x2000E002u,
    .size=4, .description="5K LiveView iris policy", .is_instruction=1
  },
  {
    /* r4 is input+0x98 here: [r4+0x128] is the same DTS54 burst
     * flag at input+0x1c0. Select Canon's ordinary LiveView exposure
     * interpolation instead of the burst calculator's fixed rate 400. */
    .addr=(uint8_t *)0x022FBC3Cu,
    .old_value=0x1128F8D4u, .new_value=0x0100F04Fu,
    .size=4, .description="5K LiveView iris interpolation", .is_instruction=1
  }
};
static volatile uint32_t resume_at;
static uint32_t po_command;
static uint32_t tg, tg_original;
static uint8_t *tg_copy;
#define TG_TABLE_BYTES 0x13F4
static uint16_t saved_vd, saved_vm;
static uint32_t saved_period;
static int compatible(void)
{
    return lv && is_movie_mode() && lv_dispsize == 1 &&
        video_mode_resolution == 5 && video_mode_fps_x100 == 2398 &&
        !video_mode_crop && !RECORDING_H264 && !get_config_var("fps.override");
}
/* Canon's LvCtrl owns its state machine and POCOM completion slots.
 * ROM table E0CE07E4: event 46, state 1 -> 12 (E0317850);
 * event 47, state 12 -> stop (E03178A2); completion 58 -> state 1.
 * Direct E054AE80 calls bypass this and replace Canon's callback. */
static int lv_state(void)
{
    uint32_t controller=MEM(0xC66Cu);
    return controller ? ((int (*)(uint32_t))0xE0585C6Bu)(MEM(controller)) : -1;
}
/* The state can return to 1 before the cached Mechaless drive ID clears.
 * Wait for both instead of treating that brief handoff as a timing fault. */
static int lv_ready(void)
{
    return lv_state()==1 && (MEM(0x4962Cu)&255)!=8;
}
/* Canon defers inactivate/suspend while LvCtrl is in Mechaless state 12
 * (E0316768/E031677E). Mode properties follow completion, so waiting for
 * PROP_SHOOTING_MODE_2 here would wait on our own STOP. */
static int lv_exit_pending(void)
{
    uint32_t controller=MEM(0xC66Cu);
    uint32_t pending=controller ? MEM(controller+8) : 0;
    return lv_state()==12 && (pending==4 || pending==5);
}
static int po_pending(uint32_t command)
{
    uint32_t bus=MEM(0xC628u);
    uint32_t table=bus ? MEM(bus+0x48) : 0;
    return table && MEM(table+(command&0xffff)*16+8);
}
static int pocom(uint32_t command)
{
    int state=lv_state();
    if (state<0) return 0;
    if (!po_command)
    {
        if (command==0x30034 && state!=12)
            return !po_pending(0x30033) && !po_pending(0x30034);
        if (command==0x30033 && state!=1) return 0;
        /* An ongoing Canon stop already owns its completion; just observe it. */
        if (command==0x30033 || !po_pending(0x30034))
            ((void (*)(unsigned,unsigned,uint32_t,uint32_t))0xE04CE1CBu)
                (8,command==0x30033 ? 46 : 47,0,0);
        po_command=command;
        return 0;
    }
    if (po_command!=command || po_pending(command)) return 0;
    if (command==0x30033 ? (state!=12 && !canon_exit) : state==12) return 0;
    po_command=0;return 1;
}
static int timing(int on)
{
    /* Drive ID is cached after a stop; STOP acknowledgement, not a
     * changed ID, proves the native reader is quiescent. */
    if ((MEM(0x4962Cu)&255)==8 && (on || !stop_confirmed)) return 0;
    if (on)
    {
        /* DTS key 30 is AE's photo/movie classification (02248440).
         * Native recipe 11 selects photo (1), freezing still exposure during
         * Mechaless readout. Keep movie AE (2), as in recipe 2; leave the
         * sensor, readout and Mechaless fields intact. Restore after STOP. */
        uint32_t po=MEM(0x969Cu+4);
        if (!po || MEM(po+0x584+11*104+10*4)!=1 ||
            MEM(po+0x584+2*104+10*4)!=2) return 0;
        uint32_t t=MEM(0x9CD8u+0x78);
        uint32_t ram=(uint32_t)CACHEABLE(t);
        if ((t&3) || !((ram>=0x10000 && ram<=0x3fffe000) || t==0xF05B6A64u)) return 0;
        /* Some Canon initializations retain the factory ROM property. Never
         * write it or reserve another ROM/MMU page: redirect a private copy. */
        if (t==0xF05B6A64u)
        {
            if (!tg_copy) tg_copy=malloc(TG_TABLE_BYTES);
            if (!tg_copy) return 0;
            memcpy(tg_copy,(void *)t,TG_TABLE_BYTES);
            tg_original=t; t=(uint32_t)tg_copy;
        }
        volatile uint16_t *vd=(void *)(t+8*0x1c+2*2);
        volatile uint16_t *vm=(void *)(t+0x690+8*0x1c+2*2);
        volatile uint32_t *per=(void *)(t+0xf50+8*0x38+2*4);
        if (*vd!=2149 || *vm!=2008 || *per!=0x8063) return 0;
        if (apply_patches(iris_policy,COUNT(iris_policy))) return 0;
        iris_policy_patched=1;
        saved_vd=*vd; saved_vm=*vm; saved_period=*per; tg=t;
        MEM(po+0x584+11*104+10*4)=2;exposure_owner=po;
        *vd=2687; *vm=2546; *per=0xa0f9;
        if (tg_original) MEM(0x9CD8u+0x78)=tg;
    }
    else if (tg)
    {
        *(volatile uint16_t *)(tg+8*0x1c+2*2)=saved_vd;
        *(volatile uint16_t *)(tg+0x690+8*0x1c+2*2)=saved_vm;
        MEM(tg+0xf50+8*0x38+2*4)=saved_period;
        if (tg_original && MEM(0x9CD8u+0x78)==tg) MEM(0x9CD8u+0x78)=tg_original;
        tg=0; tg_original=0;
        if (exposure_owner && MEM(0x969Cu+4)==exposure_owner &&
            MEM(exposure_owner+0x584+11*104+10*4)==2)
            MEM(exposure_owner+0x584+11*104+10*4)=1;
        exposure_owner=0;
        if (iris_policy_patched)
        {
            for (int i=COUNT(iris_policy)-1;i>=0;i--)
                if (unpatch_memory((uintptr_t)iris_policy[i].addr))
                {fault=1;NotifyBox(5000,"5K iris restore failed: restart camera");return 0;}
            iris_policy_patched=0;
        }
    }
    return 1;
}
/* Same scoped native call and restart delays as review's lv_mode.c.
 * PROP_LV_ACTION is deliberately absent from M6II's global write allow-list. */
static void lv_action(int action)
{
    ((void (*)(unsigned,const void *,size_t))0xE058C401u)
        (PROP_LV_ACTION,&action,4);
}
/* Stop ML's reader at the mode notification, before the slow worker poll.
 * PropMgr must never wait for encoder/POCOM completion. */
PROP_HANDLER(PROP_SHOOTING_MODE_2)
{
    if (len>=4 && requested) resume_at=get_ms_clock()+2000;
    if (len>=4 && (int)buf[0]!=source_mode) {m6ii_5k_zoom=0;zoom_returned=0;}
    if (len>=4 && (m6ii_5k_enabled || m6ii_5k_transition) && (int)buf[0]!=source_mode)
    {
        canon_exit=1;
        m6ii_5k_transition=1;
    }
}
PROP_HANDLER(PROP_LV_DISPSIZE)
{
    if (len>=4 && buf[0]==1 && m6ii_5k_zoom==3)
    {
        zoom_returned=1;resume_at=get_ms_clock();
    }
}
/* Same acknowledgement + handoff as PauseLiveView in powersave.c.
 * PROP_LV_ACTION is a ControlSrv request, not a LvCtrl state-0 command. */
PROP_HANDLER(PROP_LV_ACTION)
{
    if (len>=4 && buf[0]==1)
    {
        lv_stop_at=get_ms_clock();lv_stop_ack=1;
    }
}
static int recorder_idle(void)
{
    int idle=-1;ml_notify_cbr("5k_source_idle",&idle);
    if (idle<0) {fault=1;NotifyBox(3000,"Load mlv_lite for 5K Stream");}
    return idle>0;
}
static void stream_task(void *unused)
{
    enum {OFF,START,CHECK,ACTIVE,STOP,REBUILD,RESUME,SETTLE} state=OFF;
    uint32_t deadline=0;
    running=1;
    while (!quitting || state!=OFF)
    {
        m6ii_5k_selected=requested;
        if ((m6ii_5k_enabled || m6ii_5k_transition) && lv_exit_pending())
        {
            canon_exit=1;m6ii_5k_transition=1;
            m6ii_5k_zoom=0;zoom_returned=0;
            resume_at=get_ms_clock()+2000;
        }
        if (m6ii_5k_zoom==3 && zoom_returned && lv_dispsize==1 && lv_ready() &&
            (int32_t)((uint32_t)get_ms_clock()-resume_at)>=0)
        {m6ii_5k_zoom=0;zoom_returned=0;}
        int want=requested && !quitting && !fault && !m6ii_5k_zoom && compatible() &&
            (int32_t)((uint32_t)get_ms_clock()-resume_at)>=0;
        switch (state)
        {
            case OFF:
                m6ii_5k_transition=0;
                if (!want || lens_info.job_state || !lv_ready()) break;
                m6ii_5k_transition=1;
                if (!recorder_idle()) break;
                source_mode=shooting_mode;canon_exit=0;
                if (!timing(1))
                {fault=1;m6ii_5k_transition=0;NotifyBox(4000,"5K timing table rejected");break;}
                stop_confirmed=0;state=START;
                break;
            case START:
                if ((!want || canon_exit) && !po_command)
                {
                    stop_confirmed=1;timing(0);
                    state=SETTLE;deadline=get_ms_clock()+2000;
                    break;
                }
                if (pocom(0x30033)) {deadline=get_ms_clock()+1500;state=CHECK;}
                break;
            case CHECK:
                if (!want || canon_exit) {state=STOP;break;}
                if (m6ii_5k_source_valid() && MEM(0x9CD8u+0x78)==tg)
                {
                    raw_info.bits_per_pixel=14;m6ii_5k_enabled=1;
                    m6ii_5k_transition=0;raw_set_dirty();state=ACTIVE;
                }
                else if ((int32_t)((uint32_t)get_ms_clock()-deadline)>=0)
                {fault=1;state=STOP;NotifyBox(4000,"5K source rejected");}
                break;
            case ACTIVE:
                if (want && !canon_exit) break;
                m6ii_5k_transition=1;
                if (!recorder_idle()) break;
                raw_info.buffer=0;state=STOP;
                break;
            case STOP:
                m6ii_5k_transition=1;
                if (!recorder_idle() || !pocom(0x30034)) break;
                /* Canon has finished the readout and released its buffer.
                 * The cached drive ID may still be 8 until LiveView rebuilds. */
                stop_confirmed=1;m6ii_5k_enabled=0;raw_info.buffer=0;
                timing(0);raw_set_dirty();
                if (m6ii_5k_zoom==1 && !canon_exit)
                {
                    /* Canon zoom itself rebuilds the preview; no 4K restart. */
                    state=SETTLE;deadline=0;
                }
                else if (canon_exit)
                {
                    /* Canon already owns the photo-mode transition. Do not
                     * inject a second LV stop/start into its startup sequence. */
                    state=SETTLE;deadline=get_ms_clock()+2000;
                }
                else state=REBUILD;
                break;
            case REBUILD:
                if (canon_exit) {state=SETTLE;deadline=get_ms_clock()+2000;break;}
                if (!quitting)
                {
                    if (gui_state!=GUISTATE_IDLE) break;
                    lv_stop_ack=0;lv_action(1);
                    deadline=get_ms_clock()+1500;state=RESUME;
                    break;
                }
                state=SETTLE;deadline=0;
                break;
            case RESUME:
                if (canon_exit) {state=SETTLE;deadline=get_ms_clock()+2000;break;}
                /* Keep the working restart as a bounded fallback if Canon
                 * does not publish a fresh acknowledgement. Never wait on
                 * an unrelated LvCtrl state: it need not become 0 here. */
                if ((int32_t)((uint32_t)get_ms_clock()-deadline)<0 &&
                    (!lv_stop_ack || (uint32_t)(get_ms_clock()-lv_stop_at)<100)) break;
                lv_action(0);
                deadline=get_ms_clock()+2000;state=SETTLE;
                break;
            case SETTLE:
                /* An accepted property is not a completed LiveView restart.
                 * Keep recorder/overlays out until Canon has settled. */
                if (!quitting && ((int32_t)((uint32_t)get_ms_clock()-deadline)<0 || (!lv && !canon_exit))) break;
                ml_notify_cbr("5k_source_done",0);
                raw_set_dirty();m6ii_5k_transition=0;state=OFF;
                if (m6ii_5k_zoom==1)
                {
                    if (requested && !quitting && !canon_exit && compatible())
                    {zoom_returned=0;m6ii_5k_zoom=2;fake_simple_button(M6II_5K_ZOOM_EVENT);}
                    else m6ii_5k_zoom=0;
                }
                break;
        }
        msleep(m6ii_5k_transition ? 20 : 100);
    }
    m6ii_5k_transition=0;m6ii_5k_selected=0;m6ii_5k_zoom=0;running=0;
}
static MENU_SELECT_FUNC(select_stream)
{
    requested=!requested;fault=0;m6ii_5k_selected=requested;
    if (!requested) {m6ii_5k_zoom=0;ml_notify_cbr("5k_source_off",0);}
}
static MENU_UPDATE_FUNC(update_stream)
{
    MENU_SET_VALUE(requested ? "Enable" : "Disable");
}
static struct menu_entry menu[]={{
    .name="5K Stream", .priv=&requested, .max=1,
    .select=select_stream, .update=update_stream,
    .help="1:1 RAW sensor stream, up to 5232x2944 at 23.980 fps.",
    .help2="2.22x crop. Use 14-bit lossy mode."
}};
static unsigned int init(void)
{
    if (!is_camera("M6II","1.1.1")) return 1;
    m6ii_5k_selected=requested;
    menu_add("Movie",menu,COUNT(menu));
    running=1;
    task_create("5k_stream",0x1c,0x1000,stream_task,0);
    return 0;
}
static unsigned int deinit(void)
{
    quitting=1;
    while (running) msleep(100);
    menu_remove("Movie",menu,COUNT(menu));
    if (tg_copy && !tg) { free(tg_copy); tg_copy=0; }
    return 0;
}
static ml_cbr_action stop_source(const char *event,void *data)
{
    quitting=1;
    return ML_CBR_STOP;
}
static unsigned int keys(unsigned int key)
{
    if (!is_movie_mode()) return 1;
    if (m6ii_5k_enabled || m6ii_5k_transition)
    {
        if (key==MODULE_KEY_PRESS_FULLSHUTTER || key==MODULE_KEY_PRESS_ZOOMIN) return 0;
        if ((key==MODULE_KEY_REC || key==MODULE_KEY_LV) && !get_config_var("raw.video.enabled")) return 0;
    }
    return 1;
}
MODULE_INFO_START()
    MODULE_INIT(init)
    MODULE_DEINIT(deinit)
MODULE_INFO_END()

MODULE_CBRS_START()
    MODULE_CBR(CBR_KEYPRESS,keys,0)
    MODULE_NAMED_CBR("5k_source_stop",stop_source)
MODULE_CBRS_END()
MODULE_PROPHANDLERS_START()
    MODULE_PROPHANDLER(PROP_SHOOTING_MODE_2)
    MODULE_PROPHANDLER(PROP_LV_DISPSIZE)
    MODULE_PROPHANDLER(PROP_LV_ACTION)
MODULE_PROPHANDLERS_END()
MODULE_CONFIGS_START()
    MODULE_CONFIG(requested)
MODULE_CONFIGS_END()
