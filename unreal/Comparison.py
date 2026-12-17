"""Render the square comparison from the two Unreal cameras and their flight samples."""
import csv
from functools import lru_cache
import os
from pathlib import Path
import subprocess
import wave

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SAVED = Path(__file__).resolve().parent / "Saved"
FRAMES = SAVED / "Screenshots" / "WindowsEditor"
FONTS = Path(os.environ["WINDIR"]) / "Fonts"
FPS, COUNT = 30, 1350
BG, INK, SUB, GRID = "#0b1118", "#f5f7fa", "#a7b7c8", "#2b3744"
BLUE, AMBER, GREEN, RED = "#76caff", "#ffc062", "#86e0bc", "#ff9179"
# Columns in Comparison.csv. Contact rows retain the last measurement.
FRAME, SIDE, CLOCK, TIME, TRUE, BEAM, AHEAD, KF, DOWN, POWER, STATE, CONTACT, CONTROL = range(13)


@lru_cache(None)
def font(size, weight):
    return ImageFont.truetype(str(FONTS / (weight + ".ttf")), size)


def label(draw, x, y, text, size, color=INK, weight="seguisb", anchor="lm"):
    draw.text((x, y), text, font=font(size, weight), fill=color, anchor=anchor)


def load():
    with (SAVED / "Comparison.csv").open(encoding="utf-8-sig") as f:
        rows = np.array([list(map(float, row)) for row in csv.reader(f)])
    samples = rows.reshape(-1, 2, 13)
    assert (samples[:, :, FRAME] == np.arange(len(samples))[:, None]).all()
    assert (samples[:, :, SIDE] == [0, 1]).all()
    return samples


def headline(t, cutoff, speeds):
    # Frame times include the two slow-motion sections and the 6x braking leg.
    cards = [
        (0, "One cliff. Two very different landings.",
         "Both landers start 600 m up, flying sideways at 30 m/s."),
        (3.5, "The ground drops 40 metres.",
         "The forward beam on the right sees the edge first."),
        (6.7, "A faulty sensor could look just like this.",
         "A single beam gives the same jump for a +40 m bias."),
        (9.5, "The left controller rejects the reading.",
         "It treats the jump as a sensor fault and stops using the altimeter."),
        (13.1, "The right controller accepts the drop.",
         "The forward beam saw it 1.1 seconds earlier. The map agrees."),
        (17.1, "Watch the blue estimate on the left.",
         "It stays about 40 m below the actual clearance in white."),
        (21.2, "Both landers are braking.",
         "On the left, the estimate is near zero with almost 40 m to go."),
        (26.95, f"The left engine shuts off {cutoff:.1f} m up.",
         "Five consecutive height estimates at or below 0.5 m trigger cutoff."),
        (30.45, f"Soft touchdown at {speeds[1]:.2f} m/s.",
         "The right lander settles onto its struts. The left is in free fall."),
        (34.15, "The landing limit is 3 m/s vertically.",
         "With no thrust, the left lander keeps accelerating."),
        (36.7, f"Impact at {speeds[0]:.2f} m/s.",
         "The landing gear collapses in the simulated impact."),
        (40.2, "The altimeter was right.",
         "The map and the second beam confirmed a real change in terrain."),
    ]
    return next(card for card in reversed(cards) if t >= card[0])


def pace(t):
    for end, rate in [(3, "1"), (11, "0.25"), (15, "1"), (21, "6"),
                      (27, "1"), (31, "0.5"), (34, "1"), (38, "0.4"), (42.42, "1")]:
        if t < end:
            return rate + "\u00d7"
    return "END"


def chart(d, history, side, bounds):
    start, end, bottom, top, step = bounds
    x0, x1 = side * 720 + 103, side * 720 + 668
    y0, y1 = 1050, 1254

    def x(t):
        return round(x0 + (x1-x0)*(t-start)/(end-start))

    def y(h):
        return round(y1 - (y1-y0)*(h-bottom)/(top-bottom))

    for value in range(bottom, top+1, step):
        v = y(value)
        d.line((x0, v, x1, v), "#677786" if value == 0 else GRID, 2)
        label(d, x0-15, v, f"{value}", 25, SUB, "consola", "rm")
    for t in np.linspace(start, end, 5):
        u = x(t)
        d.line((u, y0, u, y1), GRID, 1)
        label(d, u, y1+32, f"{t:.0f}s", 25, SUB, "consola", "mm")

    rows = history[(history[:, TIME] >= start) & (history[:, TIME] <= end)]
    if not len(rows):
        return
    for col, color, width in [(TRUE, INK, 8), (AHEAD, GREEN, 4), (KF, BLUE, 5), (BEAM, AMBER, 3)]:
        if col == AHEAD and not side:
            continue
        points = [(x(r[TIME]), y(r[col])) for r in rows if col == TRUE or not r[CONTACT]]
        if len(points) > 1:
            if col == BEAM:
                for pt in points[::max(1, len(points)//44)]:
                    d.ellipse((pt[0]-3, pt[1]-3, pt[0]+3, pt[1]+3), color)
            else:
                d.line(points, fill=color, width=width, joint="curve")
        if points:
            u, v = points[-1]
            rad = 6 if col == TRUE else 4
            d.ellipse((u-rad, v-rad, u+rad, v+rad), color)
    for col, color in [(STATE, GREEN if side else RED), (POWER, AMBER)]:
        changed = np.flatnonzero(np.diff(rows[:, col]))
        for i in changed:
            u = x(rows[i+1, TIME])
            for v in range(y0, y1, 14):
                d.line((u, v, u, v+6), color, 2)


def bounds(clock):
    if clock <= 8:
        return 0, 8, 400, 640, 60
    if clock < 45:
        return 0, 48, 0, 600, 150
    return 42, 58, -40, 60, 20


def frame(i, samples, cutoff, speeds):
    t = i/FPS
    rows = samples[i]
    clock = rows[0, CLOCK]
    canvas = Image.new("RGB", (1440,1440), BG)
    with Image.open(FRAMES / f"pair-{i:04d}.png") as shot:
        canvas.paste(shot.crop((0,91,1440,719)), (0,218))
    d = ImageDraw.Draw(canvas)
    credit = "github.com/Zsalh/lander-terrain-or-fault" if t >= 40.2 else "LUNAR DESCENT    /    6-DOF SIMULATION"
    label(d, 46, 43, credit, 26, SUB)
    label(d, 1392, 43, f"{pace(t)}   T+ {clock:05.2f} s", 30, SUB, "consola", "rm")
    stamp, title, sub = headline(t, cutoff, speeds)
    offset = round(10*max(0,1-(t-stamp)/.18)**2)
    label(d, 44, 109+offset, title, 55, INK, "segoeuib")
    label(d, 46, 175+offset, sub, 36, "#ccd6e0", "segoeui")
    d.line((720,218,720,1310), GRID, 3)
    for side, row in enumerate(rows):
        x = side*720
        done = row[CONTACT]
        color = GREEN if side else RED
        mode = "Adaptive" if side else "Latch"
        status = "Map + two beams" if side else "Single beam"
        if row[STATE]:
            status = "Terrain accepted" if side else "Range rejected"
        if not row[POWER]:
            status = "Engine off"
        if done:
            status = "Safe touchdown" if side else "Hard impact"
        d.rectangle((x+31,239,x+689,306), "#0a1119")
        d.rectangle((x+31,239,x+37,306), color if row[STATE] else SUB)
        label(d, x+54, 270, mode, 38, INK, "segoeuib")
        label(d, x+667, 272, status, 31, color if row[STATE] else SUB, "seguisb", "rm")
        values = [("TRUE", f"{row[TRUE]:.1f} m", INK), ("KALMAN", f"{row[KF]:.1f} m", BLUE),
                  ("AT CONTACT" if done else "DOWN", f"{row[DOWN]:.2f} m/s", color if done else INK)]
        for xx, (key, value, ink) in zip([47,263,478], values):
            label(d, x+xx, 889, key, 24, SUB)
            label(d, x+xx, 944, value, 37, ink)
        # Show each 10 Hz sample once even while the clocks are slowed or held.
        history = samples[:i+1,side]
        history = history[np.r_[True, np.diff(history[:, TIME])>0]]
        chart(d, history, side, bounds(clock))
    d.line((44,992,1396,992), GRID, 2)
    label(d, 46, 1363, "ALTITUDE  (m)", 26, SUB)
    for x, color, name in [(297, INK, "True"), (489, BLUE, "Kalman"), (718, AMBER, "Altimeter"),
                           (985, GREEN, "Forward beam")]:
        if color == AMBER:
            for j in range(4):
                d.ellipse((x+13*j,1359,x+13*j+7,1366), color)
        else:
            d.line((x,1363,x+48,1363),color,6)
        label(d,x+65,1361,name,30,color)
    d.rectangle((0,1432,1440,1440),GRID)
    d.rectangle((0,1432,round(1440*(i+1)/COUNT),1440),BLUE)
    return canvas


def soundtrack(samples):
    """Original instrumental bed. All cues are timed to the simulation clock."""
    rate = 48000
    mix = np.zeros((rate*COUNT//FPS, 2))

    def tone(start, seconds, note, gain, pan=0., attack=.09, tail=1.6):
        k = round(start*rate)
        part = mix[k:k+round(seconds*rate)]
        t = np.arange(len(part))/rate
        envelope = (1-np.exp(-t/attack))*np.exp(-tail*t/seconds)*np.minimum(1., (seconds-t)*3.)
        frequency = 440*2**((note-69)/12)
        phase = 2*np.pi*frequency*t
        for channel, sign in enumerate([-1,1]):
            part[:,channel] += gain*(1+sign*pan)*envelope*(
                np.sin(phase*(1+sign*.0008)) + .18*np.sin(phase*2.001) + .06*np.sin(phase*3.002))

    for bar, chord in enumerate([(38,45,53,60,64), (34,41,53,60,65), (36,43,52,55,62),
                                 (33,45,52,57,60), (38,45,53,60,64), (34,41,53,57,60),
                                 (36,43,50,55,62), (33,45,52,57,59), (38,45,53,57,64)]):
        at = 5*bar
        for i, note in enumerate(chord):
            tone(at+.025*i, 6., note, .068 if i<2 else .034, (i-2)*.17, .65)
        for beat, index in enumerate([2,4,3,1,2,3,4,3]):
            if (bar in (0,8) and beat%2) or (bar==7 and beat>1):
                continue
            tone(at+beat*.625, 1.9, chord[index]+12, .021, .38*(-1)**beat, .014, 5)
    for side, pitch in [(0,62), (1,69)]:
        commit = np.argmax(samples[:,side,STATE]>0)/FPS
        touch = np.argmax(samples[:,side,CONTACT]>0)/FPS
        tone(commit, 2., pitch+12, .052, .35 if side else -.35, .008, 6)
        tone(touch, 2.8, pitch if side else 33, .14, .32 if side else -.32, .012, 4)
        tone(touch+.12, 2., pitch+7 if side else 40, .066, 0, .03, 4)
    mix[:rate] *= np.linspace(0,1,rate)[:,None]
    mix[-2*rate:] *= np.linspace(1,0,2*rate)[:,None]
    audio = SAVED / "Comparison.wav"
    with wave.open(str(audio),"wb") as output:
        output.setparams((2,2,rate,0,"NONE",""))
        output.writeframes((mix*(23800/np.max(np.abs(mix)))).astype("<i2").tobytes())
    return audio


def render():
    samples = load()
    if len(samples) != COUNT or not samples[-1,:,CONTACT].all():
        raise ValueError("Incomplete capture. Run Play.ps1 -Comparison first.")
    cutoff = samples[np.argmax(samples[:,0,POWER]==0),0,TRUE]
    speeds = samples[-1,:,DOWN]
    audio = soundtrack(samples)
    movie = SAVED / "LunarComparison.mp4"
    args = ["ffmpeg","-v","error","-y","-f","rawvideo","-pixel_format","rgb24",
            "-video_size","1440x1440","-framerate",str(FPS),"-i","-","-i",str(audio),
            "-c:v","libx264","-preset","fast","-crf","16","-pix_fmt","yuv420p",
            "-vf","scale=out_color_matrix=bt709","-colorspace","bt709",
            "-color_primaries","bt709","-color_trc","bt709","-c:a","aac","-b:a","192k",
            "-movflags","+faststart","-metadata","title=Lunar descent | Terrain change or sensor fault?",
            "-metadata","artist=Zsalh",str(movie)]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
        for i in range(COUNT):
            canvas = frame(i, samples, cutoff, speeds)
            encoder.stdin.write(canvas.tobytes())
            if i % 150 == 0:
                print(f"Frame {i} / {COUNT}", flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("FFmpeg could not encode the comparison")
    print(movie)


if __name__ == "__main__":
    render()
