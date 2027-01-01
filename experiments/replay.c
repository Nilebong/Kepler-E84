/* KEPLER | A deterministic exercise for the real incident and reply headers.
 * Desktop, from this folder: cc -std=c11 -Wall replay.c -lm -o replay
 * Run without -DNDEBUG. This program needs no board, model or speaker.
 */
#include "kepler_reply.h"
#include <assert.h>

static kepler_brief_t logbook;
static kr_memory_t checkpoint;
static kr_state_t state = {
    .memory=&checkpoint, .monitoring=true, .fresh=true, .pending=true,
    .radar=true, .audio=true
};

static void ask(unsigned second, bool queued, const char *expected)
{
    char text[KR_CAP];
    state.now=second;
    kr_render(KR_LAST,&state,&logbook,text);
    printf("T+%03u  %s  %s\n",second,queued ? "SENT" : "DROP",text);
    assert(strstr(text,expected));
    if (queued) kr_commit(&checkpoint,KR_LAST,&state,&logbook);
}

int main(void)
{
    /* Simulated times and status chosen to reproduce the two logged replies. */
    kepler_record(&logbook,100,32,75);
    ask(105,true,"I heard running water sounds 5 seconds ago. An alert awaits review. Model confidence was 75 percent.");
    ask(117,true,"An alert awaits review. No new incidents since you asked. Last log, running water 17 seconds ago.");

    /* A different scenario. The first attempted message did not enter the queue. */
    logbook=(kepler_brief_t){0};
    checkpoint=(kr_memory_t){0};
    kepler_record(&logbook,200,32,75);
    ask(201,false,"I heard running water sounds");
    ask(202,true,"I heard running water sounds");
    kepler_record(&logbook,206,32,88);
    assert(logbook.total==1 && logbook.reports==2);
    assert(kepler_recent(&logbook,0)->peak==88);
    ask(207,true,"1 more detection of running water in the same incident.");
    kepler_record(&logbook,213,32,80);
    assert(logbook.total==2 && logbook.reports==3);
    ask(214,true,"I heard running water sounds 1 second ago.");
    ask(259,true,"No new incidents since you asked.");
    ask(305,true,"I heard running water sounds");
    puts("Replay checks passed.");
    return 0;
}

