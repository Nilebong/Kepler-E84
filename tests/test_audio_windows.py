"""Check classifier time coverage with synthetic bucket counts and the ARM compiler."""
from pathlib import Path
import subprocess,sys
root=Path(__file__).resolve().parents[1]
gate=(root/"proj_cm55/kepler_audio_gate.h").read_text()
# Expose all 30 iterations to the ARM compiler's constant propagation pass.
start=gate.index('    for (int i = 0; i < 30; i++) {',gate.index('uint8_t drone_bkts ='))
end=gate.index('\n    }',start)+6
body=gate[gate.index('{',start)+1:end-1]
gate=gate[:start]+''.join(body.replace('[i]','[%d]'%i) for i in range(30))+gate[end:]
gate=gate.replace("static inline","static inline __attribute__((always_inline))")
test=r"""

extern void fail(void) __attribute__((error("bad window classification")));
#define CHECK(x) do{ if(!(x)) fail(); }while(0)
void verify_windows(void) {
    kt_shared_t t=KT_DEFAULT_SHARED;
    const float w[]={0.0f,0.0f,0.02f,0.98f};
    const float d[]={0.0f,0.97f,0.03f,0.0f};
    const float low[]={0.1f,0.1f,0.3f,0.5f};
    kepler_audio_ema_t a={.water_hits={0,8,8,8,8,8,8,8,13}};
    kepler_audio_ema_t b={.drone_hits={0,8,8,8,8,8,8,8,8,8,6}};
    kepler_audio_ema_t c={.water_hits={0,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4}};
    kepler_audio_ema_t f={.water_hits={0,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4}};
    kepler_audio_ema_t g={.drone_hits={0,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4,4}};
    CHECK(kepler_audio_tuned(&t,&a,w,NULL,3000,30)==K_AUDIO_UNKNOWN);
    CHECK(kepler_audio_tuned(&t,&b,d,NULL,3000,30)==K_AUDIO_UNKNOWN);
    CHECK(kepler_audio_tuned(&t,&c,low,NULL,3000,30)==K_AUDIO_UNKNOWN);
    CHECK(kepler_audio_tuned(&t,&f,w,NULL,3000,30)==K_AUDIO_WATER);
    CHECK(kepler_audio_tuned(&t,&g,d,NULL,3000,30)==K_AUDIO_DRONE);
}
"""
subprocess.run([sys.argv[1] if len(sys.argv)>1 else 'gcc','-std=c11','-O3','-fno-math-errno','-I',str(root/'proj_cm55'),'-S','-x','c','-','-o','-'],input=gate+'\n'+test,text=True,stdout=subprocess.DEVNULL,check=True)
print("PASS: short water and drone bursts rejected, faded score rejected, sustained water and drone accepted")

