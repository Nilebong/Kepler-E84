# Kepler field replies

The primary firmware turns one snapshot of the instrument and its recent incident history into one phrase for the existing eSpeak queue. No cloud, new wake word, second board, or voice model export is required.

## Files

* `proj_cm33_ns/kepler_reply.h` contains the C11 response rules. It depends on the existing `kepler_brief.h` and the C library.
* `proj_cm33_ns/main.c` uses `speak_reply` to gather data and pass text to `tts_speak`. The existing command handlers still own actions such as opening the log or setting volume.
* `tests/test_reply.c` runs without a board. From the project root compile with `cc -std=c11 -Wall -Wextra -Werror tests/test_reply.c -lm -o test_reply` and run the resulting executable. The number at the start of each printed example is the character count.

## How the answers work

The 64-entry session memory merges adjacent reports with identical flags up to six seconds apart. Incident counts can therefore be lower than raw warning counts in the external log. The latest three incident descriptions are considered for history, newest first. The speech limit is 155 characters plus a terminator. Extra sentences are left out when they do not fit. Repeat reuses the last message accepted by the queue. A new alert can supersede a previous report.

When the last two incidents differ and the second begins within 1 to 30 seconds of the previous detection, recall can narrate their order. Missed reports disable that pairing. These are detection times at the primary controller, not proof of a common cause. Simultaneous alerts name up to two sensor indications. Session history is not restored after power loss.

The health count includes radar, acoustic analysis, IMU, compass, temperature/humidity, pressure, Wi-Fi and Bluetooth. The recorder has its own status. Radar needs a processed frame within 500 ms. Speech about acoustic classification requires a running model and a recent voice-processing heartbeat. Classes below 70 percent are described as uncertain. This is a narration threshold only. Detection thresholds are unchanged. The status check treats sensor updates two seconds old as stale.

Radar reports the strongest tracked return. It does not identify a person. Audio reports sound matches. A Bluetooth signal is not a verified settlement or direction. The reply library never reads an advertised device name aloud.

## Follow-up questions in version 2

* Ask for a mission report twice. The first describes this session. The next counts new incidents or further detections of the last one. A gap in the event stream is reported explicitly. Muted speech, a full queue and Repeat leave the comparison point alone. The checkpoint advances at queue acceptance. Actual sound at the speaker is not verified.
* Environment reports compare with the last accepted environment report between 5 seconds and 30 minutes ago. A temperature change of at least 0.5 degrees Celsius takes priority. Otherwise a humidity change of at least 3 percentage points is spoken. An invalid reading clears the reference when reported. This compares two readings, not a weather forecast.
* Status and reminders name the leading contributor only if it accounts for more than half the combined sensor score, the score is at least ten, the data is fresh, and the independent anomaly score did not override the sum. No detection thresholds were changed. Reminders can be skipped during speech. Escalations still attempt to enqueue immediately.
* The production adapter can be tested with `python tests/test_reply_adapter.py cc` from the full project. For Zig use `python tests/test_reply_adapter.py zig cc`. The host test extracts the current speech and startup functions from the full firmware and uses simulated hardware and queue calls.

## Bench checks after programming

1. Ask for system status and sensor health. Pause a sensor and confirm the count changes.
2. Ask "What happened?" with an empty session, then again after an acoustic incident. Compare the reported time to the instrument log.
3. Ask for a mission report, then "Repeat." Check that both utterances finish with the same sentence. Check speech duration and intelligibility in the assembled enclosure.
4. Ask for an environment report with and without valid readings. Check that missing channels are described explicitly.
5. Confirm that repeated triggers for the same incident update the log without queuing a fresh incident phrase on every hit. Periodic warning reminders retain the existing cooldown.
6. In quiet mode expect muted speech. Restore normal mode for the voice checks. UART at 115200 baud prints generated text as KEPLER REPLY. The existing question mark and lowercase h shortcuts request status and latest incident.

Host tests verify wording and memory bounds. They do not exercise recognition, audible playback or physical sensor calibration.
