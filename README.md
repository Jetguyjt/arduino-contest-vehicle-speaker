# RevAlert

E-bikes and electric scooters are pretty quiet, so I wanted to make something that would let pedestrians hear them coming.

I had already recreated the exhaust sound of a Cadillac CT5-V Blackwing in Python for my [RPM Sound Synthesis project](https://github.com/Jetguyjt/rpm-sound-synthesis), so I decided to see if I could get it running on an Arduino and put it on a bike.

## How it works

I used an accelerometer to pick up vibrations as you ride and used those to control the engine RPM. One limitation is that riding slowly on a rough road can make the engine rev higher than riding fast on a smooth road.

An ultrasonic sensor detects objects ahead and revs the engine to alert anyone nearby.

There are two knobs for volume and sensitivity and four buttons for the horn, mute, proximity alert and detection range.

## Hardware

- Arduino UNO R4 WiFi
- MPU-6050 accelerometer and gyroscope
- HC-SR04 ultrasonic sensor
- PAM8302 amplifier and 3W speaker
- LCD1602 display
- RGB LED, potentiometers and push buttons
- USB power bank

## Arduino code

I went through six versions before settling on the final design. I tried a few different control layouts, including a joystick and a rotary encoder, before going back to regular knobs and buttons.

All six versions are in the [arduino](arduino/) folder. The final version is [revalert_v6.ino](arduino/revalert_v6/revalert_v6.ino).

To compile it, open the sketch in Arduino IDE, install the Arduino UNO R4 Boards package, select Arduino UNO R4 WiFi and click Verify.

## Try the sound yourself

You can try the desktop sound model without any Arduino hardware. You'll need Python with Tkinter and a working audio output.

On macOS, open a terminal in the project folder and run:

```bash
python3.13 -m venv .venv
.venv/bin/python -m pip install numpy scipy soundfile sounddevice
.venv/bin/python src/synth.py
```

Move the RPM slider around to hear how the sound changes.

The desktop synth in this repository is the earlier version I used to develop RevAlert. I continued working on the sound model separately afterward.
