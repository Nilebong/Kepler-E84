# Desktop Experiments & Interactive Replay

Run KEPLER-E84's real decision headers on a laptop — **no `KIT_PSE84_AI` board required**.

## 1. Interactive Browser Experiment (`Ask-Kepler.html`)

Open [`Ask-Kepler.html`](Ask-Kepler.html) directly in any browser. It embeds 16 verified outputs from `kepler_reply.h` (`ask_twice.tsv`). Move the second water-like detection from `6 s` to `7 s`, or toggle whether the speech queue accepted the first reply, to observe how the `6 s` incident merge window and reply checkpoint change Kepler's follow-up sentence.

## 2. Desktop C11 Tests

Compile from the **`experiments/`** directory with assertions enabled (do not pass `-DNDEBUG`):

```sh
# 1. Incident replay reproducing the two logged UART replies
cc -std=c11 -Wall -Wextra -I../proj_cm33_ns replay.c -lm -o replay && ./replay

# 2. 16-row matrix across gap_s and first_queued
cc -std=c11 -Wall -Wextra -I../proj_cm33_ns ask_twice.c -lm -o ask_twice && ./ask_twice

# 3. Audio gate, voice stream FSM, radar zone, and Wi-Fi gradient checks
cc -std=c11 -Wall -Wextra -I.. checks.c -lm -o checks && ./checks
```

Expected output matches [`host-results.txt`](host-results.txt) and [`ask_twice.tsv`](ask_twice.tsv). These tests exercise the real firmware headers on synthetic inputs; they bypass transducers, RTOS scheduling, and model inference.
