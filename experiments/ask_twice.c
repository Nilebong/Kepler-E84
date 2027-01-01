/* Kepler E84 | Host experiment using the published Kepler firmware headers.
 * cc -std=c11 -Wall -Wextra ask_twice.c -lm -o ask_twice
 * ./ask_twice > ask_twice.tsv
 * Keep assertions enabled. Inputs are synthetic. Time is in seconds.
 */
#include <stdio.h>
#include <assert.h>
#include <string.h>
#include "kepler_reply.h"

int main(void)
{
    puts("gap_s\tfirst_queued\treports\tincidents\tfirst_text\tsecond_text");
    for (int gap=0; gap<=12; ++gap) {
        if (gap>0 && gap<=5) continue; /* second report must follow first question */
        for (int queued=1; queued>=0; --queued) {
            kepler_brief_t logbook={0};
            kr_memory_t memory={0};
            kr_state_t state={.memory=&memory,.monitoring=true,.fresh=true,
                              .pending=true,.radar=true,.audio=true,.now=105};
            char a[KR_CAP],b[KR_CAP];
            kepler_record(&logbook,100,32,75); /* 32 is the water-like sound flag */
            kr_render(KR_LAST,&state,&logbook,a);
            if (queued) kr_commit(&memory,KR_LAST,&state,&logbook);
            if (gap) kepler_record(&logbook,100U+(unsigned)gap,32,88);
            state.now=117;
            kr_render(KR_LAST,&state,&logbook,b);
            assert(logbook.total==(unsigned)(1+(gap>6)));
            assert(logbook.reports==(unsigned)(1+(gap!=0)));
            if (!gap && queued) assert(strstr(b,"No new incidents since you asked."));
            if (gap==6 && queued) assert(strstr(b,"1 more detection"));
            if (!queued || gap>6) assert(strstr(b,"I heard running water"));
            printf("%d\t%d\t%u\t%u\t%s\t%s\n",gap,queued,
                   (unsigned)logbook.reports,(unsigned)logbook.total,a,b);
        }
    }
    return 0;
}
