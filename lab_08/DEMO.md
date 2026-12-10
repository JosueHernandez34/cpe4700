# Lab 08 demo notes (voice commands drive the wheels)

Folder: `/home/user-4700/dev/cpe4700/lab_08`

## 1. Commands, in order, from a fresh terminal
```
cd /home/user-4700/dev/cpe4700/lab_08
make test            # command logic with fake inputs, prints "all passed" (no audio, no motors)
make wheel_demo      # builds the voice + wheels demo
sudo ./wheel_demo    # ROBOT ON A BLOCK. Voice only, no gamepad.
```
Check the microphone alone (no motors, no sudo): `./speech_test /home/user-4700/vosk-models/vosk-model-small-en-us-0.15`
or `./voice_demo` (echo + CSV). Do NOT use sudo for those two; root cannot hear the user's microphone.
Speaker check: `spd-say forward`. Microphone check: `arecord -f S16_LE -r 16000 -c 1 -d 4 /tmp/mic_check.wav && aplay /tmp/mic_check.wav`.

## 2. What to say and what you see
Say one word at a time and wait for the confirmation voice. Screen shows `hearing: ...` while you talk, then `HEARD: "word"`,
`command: word -> speed .., turn ..`, `wheels: left .. right ..`. A moving `mic level` bar means sound reaches the program.

| Say | Left wheel | Right wheel | Robot does |
|---|---|---|---|
| forward | +0.25 | +0.25 | both wheels forward |
| reverse | -0.25 | -0.25 | both wheels back |
| left | -0.15 | +0.15 | pivots left |
| right | +0.15 | -0.15 | pivots right |
| fast | adds 0.10 duty in the current direction | | faster |
| slow | halves speed and turn (never below 0.08, the motor deadband) | | slower |
| stop | 0 | 0 | wheels stop |

## 3. Logs and plots
CSV `lab08_wheels.csv` (written in the folder you run from; owned by root because of sudo). The 12/09 run is saved as
`runs/lab08_wheels_20261209.csv`. Columns: time_ms, recognized_command, audio_feedback, target_speed, target_turn, pitch_deg,
pitch_target_deg, left_pwm, right_pwm (pitch columns are 0: no IMU in this demo).
Plot: `python3 plot_lab08.py runs/lab08_wheels_20261209.csv` -> `runs/lab08_wheels_20261209.png`.

## 4. Known limits and what to do
- Wheels stop by themselves 4 s after the last accepted word. Ctrl+C stops them at once. If the program hangs, `sudo pkill wheel_demo`.
- Say words clearly with a pause between them. Two words in one breath, or background talk, are ignored (exact match only).
- A turn stays on until you say stop, slow, or the opposite direction: "forward" after "right" drives forward AND curves.
  Say "stop" first for clean forward/reverse.
- Mic bar flat at 0: wrong user (sudo path is handled by the program), mic transmitter off, or receiver unplugged.
- Quiet confirmation voice uses `spd-say`; espeak was not installed and nothing was installed.

## 5. What was tested where
- On the robot (on a block, 12/09): voice recognition of all seven words, confirmation voice, wheel directions from `wheel_demo`.
  Josue confirmed it worked; the log shows forward, stop, reverse, left, right, slow, fast, forward in that order.
- Off the robot only: the command logic (`test_voice`: empty, [unk], wrong case, two words, broken JSON).
- NOT tested: balancing while taking voice commands. `robot/lab08_voice` (lab_07 threaded controller with the voice target) is built
  but never run, and it needs the gamepad as a stop button, so it is set aside. Latency and noise were not measured.
