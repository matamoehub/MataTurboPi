# MataTurboPi V2 Robot — Movement & Expression Guide
### Paste this into Claude to generate robot video scripts

---

## Setup — Every Script Starts With This

```python
from lesson_header import *
import time

# myRobot is already created by lesson_header
# base_speed=300 is the default — tunable per script
```

To use a different base speed for the whole script:
```python
myRobot = bot(base_speed=250)   # slower, more controlled
myRobot = bot(base_speed=400)   # faster, more dramatic
```

Always end every script with:
```python
myRobot.stop()
myRobot.eyes.off()
myRobot.camera.center()
```

---

## 1. MOVEMENT — myRobot.move.*

All movement commands block until complete (robot finishes moving before next line runs).
Default speed is 300 if not specified.

### Basic Moves

```python
myRobot.move.forward(seconds=1.0)               # move forward 1 second
myRobot.move.forward(seconds=0.5, speed=200)    # slower forward

myRobot.move.backward(seconds=1.0)
myRobot.move.backward(seconds=0.5, speed=150)

myRobot.move.left(seconds=0.5)                  # STRAFE left (sideways, no rotation)
myRobot.move.right(seconds=0.5)                 # STRAFE right (sideways, no rotation)

myRobot.move.turn_left(seconds=0.5)             # ROTATE left on the spot
myRobot.move.turn_right(seconds=0.5)            # ROTATE right on the spot

myRobot.move.stop()                             # immediate stop
```

### Speed Reference

| Speed value | Feel |
|---|---|
| 100–150 | Very slow, precise |
| 200–250 | Slow, controlled |
| 300 | Default — good general movement |
| 350–400 | Fast |
| 450–500 | Very fast — use short durations |

### Diagonal Moves (Mecanum Wheels)

```python
myRobot.move.diagonal_left(seconds=0.8)         # forward + strafe left simultaneously
myRobot.move.diagonal_left(seconds=0.8, speed=250)

myRobot.move.diagonal_right(seconds=0.8)        # forward + strafe right simultaneously
myRobot.move.diagonal_right(seconds=0.8, speed=250)
```

### Drift Moves — Arcing Curves

Drift combines strafe + rotation for a smooth arc. The `turn_blend` controls the arc tightness.

```python
myRobot.move.drift_left(seconds=1.0)                          # gentle arc left (default blend 0.55)
myRobot.move.drift_left(seconds=1.0, turn_blend=0.3)          # wide sweeping arc left
myRobot.move.drift_left(seconds=1.0, turn_blend=0.8)          # tight arc left

myRobot.move.drift_right(seconds=1.0)                         # gentle arc right
myRobot.move.drift_right(seconds=1.5, speed=250, turn_blend=0.4)
```

| turn_blend | Arc shape |
|---|---|
| 0.0 | Pure strafe — no rotation |
| 0.3 | Wide, sweeping arc |
| 0.55 | Default — balanced arc |
| 0.8 | Tight, sharp arc |
| 1.0 | Heavy spin with slight strafe |

### Polar/Vector Move — Any Direction

Drive in any direction using degrees. Combine with rotation.

```python
myRobot.move.drive_for(vx=1.0, vy=0.0, seconds=0.5)          # forward (vx=forward/back)
myRobot.move.drive_for(vx=0.0, vy=1.0, seconds=0.5)          # strafe right
myRobot.move.drive_for(vx=0.7, vy=0.7, seconds=0.8)          # diagonal forward-right
```

For the most flexible directional control (good for smooth video choreography):
```python
# direction_deg: 90=forward, 270=backward, 0=strafe right, 180=strafe left
# angular_rate: positive=rotate right, negative=rotate left (-1.0 to +1.0)
myRobot.move.set_velocity(speed=300, direction_deg=90, angular_rate=0.0, seconds=0.5)  # forward
myRobot.move.set_velocity(speed=300, direction_deg=45, angular_rate=0.0, seconds=0.8)  # diagonal
myRobot.move.set_velocity(speed=250, direction_deg=90, angular_rate=0.3, seconds=1.0)  # curve right while moving forward
myRobot.move.set_velocity(speed=200, direction_deg=180, angular_rate=-0.2, seconds=0.8) # curve-strafe left
```

### Timing Tips for Video

```python
# Pause between moves — gives camera time and looks natural on video
myRobot.move.forward(seconds=0.8)
time.sleep(0.2)                     # brief pause
myRobot.move.turn_right(seconds=0.4)
time.sleep(0.2)

# Very short moves for emphasis/jitter effect
myRobot.move.forward(seconds=0.15)
myRobot.move.backward(seconds=0.15)

# Slow + deliberate for dramatic effect
myRobot.move.forward(seconds=2.0, speed=150)
```

---

## 2. EYES — myRobot.eyes.*

Eyes are the two RGB LEDs on the front of the robot.

### Set Colours

```python
myRobot.eyes.color(255, 0, 0)          # red
myRobot.eyes.color(0, 255, 0)          # green
myRobot.eyes.color(0, 0, 255)          # blue
myRobot.eyes.color(255, 165, 0)        # orange
myRobot.eyes.color(255, 255, 0)        # yellow
myRobot.eyes.color(128, 0, 128)        # purple
myRobot.eyes.color(0, 255, 200)        # cyan-green (default "on" colour)
myRobot.eyes.color(255, 255, 255)      # white
myRobot.eyes.color(0, 0, 0)            # off (same as eyes.off())
myRobot.eyes.off()                     # turn off

# Set each eye independently
myRobot.eyes.left(255, 0, 0)           # left eye red
myRobot.eyes.right(0, 0, 255)          # right eye blue
```

### Common Colour Palette for Scripts

```python
RED    = (255, 0,   0)
GREEN  = (0,   255, 0)
BLUE   = (0,   0,   255)
YELLOW = (255, 255, 0)
ORANGE = (255, 165, 0)
PURPLE = (128, 0,   128)
CYAN   = (0,   255, 200)
WHITE  = (255, 255, 255)
OFF    = (0,   0,   0)

# Use with:
myRobot.eyes.color(*RED)
myRobot.eyes.color(*PURPLE)
```

### Animated Eye Effects

```python
# Blink continuously in background (eyes flash off briefly every N seconds)
myRobot.eyes.blink(every_s=3.0, blank_s=0.3)      # slow blink — idle/thinking
myRobot.eyes.blink(every_s=1.0, blank_s=0.15)     # faster blink — alert
myRobot.eyes.stop_blink()                          # stop background blink

# Single blink
myRobot.eyes.blink_once(blank_s=0.4)               # one slow blink
myRobot.eyes.blink_once(blank_s=0.15)              # one fast blink

# Wink (one eye goes off briefly)
myRobot.eyes.wink(side="left",  blank_s=0.3)
myRobot.eyes.wink(side="right", blank_s=0.3)
```

### Eye Colour Sequences (use in loops for video)

```python
# Sweep through colours
colours = [(255,0,0), (255,165,0), (255,255,0), (0,255,0), (0,0,255), (128,0,128)]
for colour in colours:
    myRobot.eyes.color(*colour)
    time.sleep(0.3)

# Pulse effect — alternate two colours
for _ in range(4):
    myRobot.eyes.color(0, 255, 0)
    time.sleep(0.2)
    myRobot.eyes.color(0, 50, 0)    # dim green
    time.sleep(0.2)

# Split eyes — different colour each side
for _ in range(3):
    myRobot.eyes.left(255, 0, 0)
    myRobot.eyes.right(0, 0, 255)
    time.sleep(0.3)
    myRobot.eyes.left(0, 0, 255)
    myRobot.eyes.right(255, 0, 0)
    time.sleep(0.3)
```

---

## 3. CAMERA HEAD — myRobot.camera.*

The camera is mounted on a pan-tilt head. Servo center = 1500 (range ~1000–2000).
Amplitude values in the V2 API are offset from center (so 250 = move 250 units from center).

### Pan and Tilt

```python
myRobot.camera.center()                    # return to center (home position)

myRobot.camera.left(amplitude=250)         # look left
myRobot.camera.right(amplitude=250)        # look right
myRobot.camera.up(amplitude=200)           # look up
myRobot.camera.down(amplitude=200)         # look down

# Amplitude reference:
# 100  = subtle glance
# 250  = clear look (default)
# 400  = near-maximum turn
# 500  = maximum (hardware limit)
```

### Glance Moves (look and hold briefly)

```python
myRobot.camera.glance_left(amplitude=250, hold_s=0.3)    # glance left, pause, return
myRobot.camera.glance_right(amplitude=250, hold_s=0.3)   # glance right, pause, return
myRobot.camera.glance_left(amplitude=150, hold_s=0.5)    # subtle sideways glance
```

### Expressive Gestures

```python
# Nod — down-up-down (yes / agreement / greeting)
myRobot.camera.nod(depth=250)              # standard nod
myRobot.camera.nod(depth=150)              # subtle nod
myRobot.camera.nod(depth=350)              # emphatic nod

# Shake — left-right-left (no / disagreement)
myRobot.camera.shake(width=250)            # standard headshake
myRobot.camera.shake(width=150)            # subtle shake
myRobot.camera.shake(width=350)            # emphatic no

# Wiggle — multi-cycle side-to-side (excited / happy)
myRobot.camera.wiggle(cycles=2, amplitude=200)     # 2 wiggles
myRobot.camera.wiggle(cycles=3, amplitude=150)     # fast little wiggles

# Tiny wiggle — continuous small movement (thinking / alive)
myRobot.camera.tiny_wiggle(seconds=2.0, amplitude=90, speed_s=0.12)
```

---

## 4. VOICE — myRobot.voice.*

Text-to-speech. `block=True` means the robot waits until speaking is done before continuing.
`block=False` means it speaks in the background while the next line runs immediately.

```python
# Basic speech
myRobot.voice.say("Hello! I am a robot.")
myRobot.voice.say("Watch this!", block=True)      # wait until finished
myRobot.voice.say("Here I go.", block=False)      # speak while doing something else

# Speak + move at the same time
myRobot.voice.say("I am moving forward now.", block=False)
myRobot.move.forward(seconds=1.5)

# Speak + nod at the same time
myRobot.voice.say("Yes, I agree!", block=False)
myRobot.camera.nod(depth=250)

# Change voice
myRobot.voice.select(number=0)    # first available voice
myRobot.voice.select(number=1)    # second voice
myRobot.voice.voices()            # print list of available voices

# Volume control
myRobot.voice.set_volume(80)      # 0–100
```

### Speech Tips for Video

```python
# Short punchy lines work better on video than long sentences
myRobot.voice.say("Ready.")
myRobot.voice.say("Watch this!")
myRobot.voice.say("Did you see that?")

# Pause after speaking for impact
myRobot.voice.say("Here I come!", block=True)
time.sleep(0.5)
myRobot.move.forward(seconds=1.0, speed=400)

# Speak WHILE doing an eye/camera effect
myRobot.voice.say("Scanning...", block=False)
myRobot.camera.glance_left(amplitude=300, hold_s=0.4)
myRobot.camera.glance_right(amplitude=300, hold_s=0.4)
myRobot.camera.center()
```

---

## 5. BUZZER / SOUND — myRobot.buzzer.*

```python
# Horn — plays the meepmeep horn sound file
myRobot.buzzer.horn()                    # plays horn (blocking)
myRobot.buzzer.horn(block=False)         # plays in background

# Simple beep
myRobot.buzzer.beep(frequency=2000, duration_s=0.2)    # short high beep
myRobot.buzzer.beep(frequency=800,  duration_s=0.5)    # longer low beep

# Play musical notes
# Format: "NOTE:BEATS NOTE:BEATS R:BEATS"
# Notes: C4 D4 E4 F4 G4 A4 B4 C5 etc.
# R = rest
# Beats: 1 = one beat, 2 = two beats, 0.5 = half beat
myRobot.buzzer.play_notes("C4:1 E4:1 G4:2", bpm=120)              # C major chord arpeggio
myRobot.buzzer.play_notes("C4:1 D4:1 E4:1 F4:1 G4:2", bpm=140)   # scale run
myRobot.buzzer.play_notes("G4:1 G4:1 G4:1 Eb4:2", bpm=100)       # dramatic 4-note motif
myRobot.buzzer.play_notes("C5:1 R:0.5 C5:1 R:0.5 C5:2", bpm=180) # three beeps (alert)

# Play a melody from a list of (note, beats) tuples
fanfare = [("C4",1),("E4",1),("G4",1),("C5",2)]
myRobot.buzzer.play_melody(fanfare, bpm=140)
```

---

## 6. COMBINED EXPRESSION — myRobot.anim.*

The animation library coordinates multiple systems at once.
Use it for personality moments that need eyes + movement + speech together.

```python
# Stop all background animations and movement
myRobot.anim.stop()

# Background eye blinking (runs independently of other code)
myRobot.anim.start_blinking(every_s=4.0, blank_s=0.3)
myRobot.anim.stop_blinking()
myRobot.anim.blink_once(blank_s=0.4)
myRobot.anim.wink(side="left", blank_s=0.3)

# Camera gestures via anim (same as camera.* but through animation layer)
myRobot.anim.nod(depth=250)
myRobot.anim.shake(width=250)

# Horn through animation layer
myRobot.anim.horn_normal(block=True)

# Speak through animation layer (preferred — handles voice availability)
myRobot.anim.speak("Hello world!", block=True)
myRobot.anim.speak("I am thinking...", block=False)
```

---

## 7. SONAR — myRobot.sonar.*

Read distance to nearest obstacle. Useful for reactive video moments.

```python
distance = myRobot.sonar.distance_cm()   # returns int, centimetres
distance = myRobot.sonar.distance_mm()   # returns int, millimetres

# React to distance
if myRobot.sonar.is_closer_than(threshold_cm=30):
    myRobot.eyes.color(255, 0, 0)        # red = too close
    myRobot.move.stop()
```

---

## 8. SCRIPT PATTERNS FOR VIDEO

### Pattern A — Entrance

```python
# Robot starts still, wakes up, moves in
myRobot.eyes.off()
time.sleep(0.5)
myRobot.eyes.color(0, 255, 200)           # eyes come on
time.sleep(0.3)
myRobot.camera.nod(depth=200)             # brief nod (waking up)
myRobot.voice.say("Hello!", block=True)
time.sleep(0.3)
myRobot.move.forward(seconds=1.0, speed=250)
```

### Pattern B — Celebration / Victory

```python
# Spin + colour cycle + voice
myRobot.voice.say("Yes! I did it!", block=False)
for colour in [(255,0,0),(255,165,0),(255,255,0),(0,255,0),(0,0,255),(128,0,128)]:
    myRobot.eyes.color(*colour)
    time.sleep(0.2)
myRobot.move.turn_right(seconds=0.8, speed=350)
myRobot.move.turn_left(seconds=0.8, speed=350)
myRobot.buzzer.play_notes("C5:1 E5:1 G5:2", bpm=160)
```

### Pattern C — Thinking / Curious

```python
# Tiny wiggle + blink + glance around
myRobot.eyes.color(0, 100, 255)           # cool blue = thinking
myRobot.anim.start_blinking(every_s=2.0, blank_s=0.5)
myRobot.voice.say("Hmm, interesting...", block=False)
myRobot.camera.glance_left(amplitude=200, hold_s=0.5)
myRobot.camera.glance_right(amplitude=200, hold_s=0.5)
myRobot.camera.tiny_wiggle(seconds=1.5)
myRobot.anim.stop_blinking()
myRobot.camera.center()
```

### Pattern D — Alert / Warning

```python
# Flash red + beep + stop
myRobot.move.stop()
for _ in range(3):
    myRobot.eyes.color(255, 0, 0)
    myRobot.buzzer.beep(frequency=2500, duration_s=0.1)
    time.sleep(0.15)
    myRobot.eyes.off()
    time.sleep(0.1)
myRobot.voice.say("Warning! Obstacle detected.", block=True)
```

### Pattern E — Dance Sequence

```python
# Choreographed routine — good for a demo reel
DANCE_SPEED = 300

myRobot.eyes.color(0, 255, 200)
myRobot.move.forward(seconds=0.5,  speed=DANCE_SPEED)
myRobot.move.left(seconds=0.4,     speed=DANCE_SPEED)
myRobot.move.backward(seconds=0.5, speed=DANCE_SPEED)
myRobot.move.right(seconds=0.4,    speed=DANCE_SPEED)
time.sleep(0.1)
myRobot.move.turn_left(seconds=0.6,  speed=350)
myRobot.move.turn_right(seconds=0.6, speed=350)
myRobot.move.drift_left(seconds=1.0,  turn_blend=0.5)
myRobot.move.drift_right(seconds=1.0, turn_blend=0.5)
myRobot.camera.wiggle(cycles=3, amplitude=200)
myRobot.voice.say("Ta-da!", block=True)
```

### Pattern F — Patrol / Scan

```python
# Move + look around — good for showcase of vision
myRobot.eyes.color(0, 200, 255)
myRobot.voice.say("Scanning the area.", block=False)
myRobot.move.forward(seconds=1.0, speed=200)
myRobot.camera.glance_left(amplitude=300, hold_s=0.4)
myRobot.move.forward(seconds=0.8, speed=200)
myRobot.camera.glance_right(amplitude=300, hold_s=0.4)
myRobot.move.turn_right(seconds=0.5)
myRobot.camera.nod(depth=200)
myRobot.move.forward(seconds=1.0, speed=200)
```

### Pattern G — Smooth Direction Changes (set_velocity)

```python
# Use set_velocity for fluid, cinematic movement
# direction_deg: 90=forward, 270=backward, 0=right, 180=left, 45=diagonal
import time

SPEED = 280

# Glide in a gentle curve
for angle in range(90, 130, 5):      # sweep direction from 90 to 130 degrees
    myRobot.move.set_velocity(speed=SPEED, direction_deg=angle, seconds=0.1)

# Circle (constant angular rate while moving forward)
for _ in range(20):
    myRobot.move.set_velocity(speed=250, direction_deg=90, angular_rate=0.25, seconds=0.1)
```

---

## 9. QUICK REFERENCE CHEAT SHEET

```
MOVEMENT
  forward / backward        (seconds, speed)
  left / right              (seconds, speed)          ← STRAFE
  turn_left / turn_right    (seconds, speed)          ← ROTATE
  diagonal_left / right     (seconds, speed)
  drift_left / right        (seconds, speed, turn_blend=0.0–1.0)
  set_velocity              (speed, direction_deg=90, angular_rate=0, seconds)
  stop                      ()

EYES
  color                     (r, g, b)
  left / right              (r, g, b)
  off / on                  ()
  blink                     (every_s, blank_s)
  stop_blink / blink_once   ()
  wink                      (side="left"/"right", blank_s)

CAMERA
  center                    ()
  left / right / up / down  (amplitude=250)
  glance_left / right       (amplitude=250, hold_s=0.3)
  nod                       (depth=250)
  shake                     (width=250)
  wiggle                    (cycles=2, amplitude=200)
  tiny_wiggle               (seconds=2.0)

VOICE
  say / speak               (text, block=True/False, voice=None)
  set_volume                (0–100)
  select                    (number=0)

BUZZER
  horn                      (block=True)
  beep                      (frequency, duration_s)
  play_notes                ("C4:1 D4:1 E4:2 R:1", bpm=120)
  play_melody               ([(note,beats), ...], bpm=120)
```

---

## 10. HOW TO ASK CLAUDE TO WRITE A VIDEO SCRIPT

Paste this entire document into a new Claude chat, then ask:

> "Using the V2 robot API above, write a Python script for a 30-second video where the robot:
> - Enters from the left, stops in the middle
> - Scans around looking for something
> - Spots it, eyes go green, drives forward
> - Does a celebratory spin with colour-cycling eyes
> - Says 'Mission complete' and bows (camera nod)
> Include comments explaining each beat."

Or more open-ended:

> "Write a robot dance routine script — about 20 seconds, upbeat and fun, using movement, eye colours, camera gestures and the buzzer. The robot should feel alive and playful."

Or for a lesson demo:

> "Write a script that demonstrates all 8 movement types (forward, backward, left, right, turn_left, turn_right, diagonal, drift) one at a time, with the robot announcing each move using voice.say() before doing it."
