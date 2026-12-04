"""EV3 tyre contact checks. Select SECTIONS, then run with pbrun.cmd."""

import config
from common import aread, wait_for_button, wait_for_motion
from hardware import drive, ev3, touch
from pybricks.tools import StopWatch, run_task, wait

SECTIONS = "bc"  # lab-final: static offsets and a separately armed 1 m push.
POLL_MS = 10


async def live_readings():
    raw = touch.pressed()  # aread-ok: inspect type, then consume this value below.
    print("type(touch.pressed()):", type(raw))
    clock = StopWatch()
    pressed = await aread(raw)
    while clock.time() < 10000:
        print("TOUCH", clock.time(), pressed)
        await wait(100)
        pressed = await aread(touch.pressed())


async def static_seating():
    for position in ("centred", "20 mm left", "20 mm right"):
        await wait_for_button(ev3, prompt="Seat tyre " + position + ". RIGHT = sample")
        pressed = await aread(touch.pressed())
        print("STATIC", position, "pressed", "yes" if pressed else "no")


async def log_releases(label, distance, angle=None):
    await wait_for_motion(ev3, prompt=label + " | Seat tyre and clear path. RIGHT = go")
    if not await aread(touch.pressed()):
        print(label, "SKIPPED: touch was open at start")
        return
    clock = StopWatch()
    releases = []
    opened = None
    complete = False
    timeout = (3000 + int(2000 * distance / config.CARRY_SPEED)) if angle is None else 5000
    start_distance = drive.distance()
    start_angle = drive.angle()
    try:
        if angle is None:
            drive.settings(straight_speed=config.CARRY_SPEED)
            drive.straight(distance, wait=False)
        else:
            drive.settings(turn_rate=config.TURN_RATE, turn_acceleration=config.TURN_ACCEL)
            drive.turn(angle, wait=False)
        while True:
            pressed = await aread(touch.pressed())
            now = clock.time()
            if not pressed and opened is None:
                opened = now
            elif pressed and opened is not None:
                releases.append((opened, now - opened, False))
                opened = None
            complete = drive.done()
            if complete or drive.stalled() or now >= timeout:
                break
            await wait(POLL_MS)
    finally:
        drive.brake()
    if opened is not None:
        releases.append((opened, now - opened, True))
    # Print after braking so terminal I/O cannot stretch a motor command or poll.
    longest = 0
    for start, length, open_at_stop in releases:
        print("RELEASE", label, "start_ms", start, "length_ms", length, "open_at_stop", open_at_stop)
        longest = max(longest, length)
    print(label, "completed", complete, "distance_mm", drive.distance() - start_distance,
          "angle_deg", drive.angle() - start_angle, "released", bool(releases),
          "longest_observed_release_ms", longest)


async def angled_contact():
    await wait_for_motion(ev3, prompt="Stage 30 deg approach. Clear path. RIGHT = go")
    if await aread(touch.pressed()):
        print("e SKIPPED: touch was already pressed")
        return
    clock = StopWatch()
    start = drive.distance()
    pressed = False
    try:
        drive.settings(straight_speed=config.SEEK_SPEED)
        drive.straight(250, wait=False)
        while True:
            pressed = await aread(touch.pressed())
            if pressed or drive.done() or drive.stalled() or clock.time() >= 9000:
                break
            await wait(POLL_MS)
    finally:
        drive.brake()
    print("e touch_fired", pressed, "distance_mm", drive.distance() - start,
          "time_ms", clock.time())


async def main():
    if touch is None:
        print("Touch sensor unavailable on", config.TOUCH_SENSOR_PORT)
        return
    if "a" in SECTIONS:
        await live_readings()
    if "b" in SECTIONS:
        await static_seating()
    if "c" in SECTIONS:
        await log_releases("c 1000 mm push", 1000)
    if "d" in SECTIONS:
        await log_releases("d +90 turn", 0, angle=90)
    if "e" in SECTIONS:
        await angled_contact()


run_task(main())
