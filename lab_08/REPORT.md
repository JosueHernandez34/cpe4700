# Lab 08 report: voice commands (short)

**What was demonstrated (12/09):** a Vosk offline recognizer restricted to the seven words (forward, reverse, left, right, fast, slow, stop)
turned spoken words into wheel commands on the robot held on a block. Each accepted word showed on screen, played a spoken confirmation
(`spd-say`, validated words only) and changed the left and right PWM as intended. The run is in `runs/lab08_wheels_20261209.csv` and
`.png`: forward, stop, reverse, left, right, slow, fast, forward were all recognized on the run, one recognition per word.

**What was NOT demonstrated:** the robot was not balancing during this run, so controller performance, robot speed and pitch are not
reported. A balancing build with the same voice target exists (`robot/lab08_voice`) but was not run.

**Mic install and audio setup:** USB wireless microphone receiver (WMX-RXU, ALSA card 3, PulseAudio default input, 16 kHz mono 16-bit);
USB speaker for confirmations. Running as root hears silence (peak 0), so the program listens as the logged-in user and only the motor part
runs as root.

**Parser:** the JSON `text` field is pulled out in C and compared exactly with the seven words; empty text, `[unk]`, other words and broken JSON
are ignored (checked with fake inputs in `test_voice.c`).

**Reliability, latency, noise:** one clean pass of seven words is not a reliability measurement. Latency from word to wheel was not timed
(the recognizer finishes a phrase after a short pause). Noise was not tested. Known behavior: a turn persists until stop, slow or the
opposite turn word.

**Files:** voice_cmd.c/h (parser, targets), voice_thread.c/h (speech thread), wheel_demo.c (voice to wheels), voice_demo.c (echo + CSV),
test_voice.c, plot_lab08.py, DEMO.md, runs/.
