#define KEPLER_FUNCTIONAL_ONLY
#define main radar_short_suite
#include "test_radar_dsp.c"
#undef main

int main(void)
{
    radar_short_suite();
    rdr_dsp_work_t w;
    rdr_dsp_init(&w);
    rdr_dsp_result_t r;
    uint16_t raw[RDR_DSP_C * RDR_DSP_N];
    unsigned false_frames=0;
    for (unsigned f=0; f<600; f++) {
        make_synthetic_frame(raw,f,false,6,0,0,420,0);
        rdr_dsp_process(raw,&w,&r);
        false_frames += r.active;
    }
    fprintf(stderr,"Static false frames: %u/600\n",false_frames);
    assert(false_frames==0);
    for (int b=3;b<=14;b+=5) {
        for (int i=0;i<8;i++) {
            make_synthetic_frame(raw,601+i,true,(float)b,200,0.8f,420,0);
            rdr_dsp_process(raw,&w,&r);
            if(i>=2) assert(r.active && r.bins[0]==b);
        }
    }
    puts("Extended radar profiles passed");
    return 0;
}
