"""Measure free-turn drift on the EV3 using a heading line marked on the floor."""

import config
from common import wait_for_motion
from hardware import drive, ev3
from pybricks.tools import StopWatch, run_task, wait

PAIRS = 10
PAUSE_MS = 500


async def turn(angle):
    clock = StopWatch()
    drive.turn(angle, wait=False)
    while not drive.done():
        if drive.stalled() or clock.time() >= 5000:
            return False
        await wait(10)
    return True


async def measure(label, bias):
    print(label, "bias correction deg/turn:", bias)
    await wait_for_motion(ev3, prompt=label + " | Align axle to tape. Clear area. RIGHT = go")
    start = drive.angle()
    try:
        drive.settings(turn_rate=config.TURN_RATE, turn_acceleration=config.TURN_ACCEL)
        for _ in range(PAIRS):
            for target in (90, -90):
                if not await turn(target - bias):
                    drive.brake()
                    print(label, "ABORTED: turn stall or timeout")
                    return False
                await wait(PAUSE_MS)
    finally:
        drive.brake()
    raw = drive.angle() - start
    print(label, "encoder_heading_deg", raw,
          "compensated_odom_heading_deg", raw + 2 * PAIRS * bias)
    print("Record physical residual degrees and CW/CCW from the tape before moving the robot.")
    return True


async def main():
    if await measure("Baseline", 0.0):
        bias = config.GRID_TURN_BIAS_COMPENSATION_DEG
        if bias:
            await measure("Compensated, " + config.TURN_BIAS_DIR, bias)
        else:
            print("Compensated pass requires lab1203 with a positive TURN_BIAS_DEG.")


run_task(main())
