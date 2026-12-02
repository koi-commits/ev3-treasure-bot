from sim import SIM_HOLDER
from .tools import wait


class _Buttons:
    def pressed(self):
        return SIM_HOLDER.sim.buttons_pressed()


class _Light:
    def on(self, c):
        SIM_HOLDER.sim.light = c

    def off(self):
        SIM_HOLDER.sim.light = None

    def blink(self, c, d):
        SIM_HOLDER.sim.light = c


class _Speaker:
    def beep(self, frequency=500, duration=100):
        sim = SIM_HOLDER.sim
        sim.beeps.append((sim.t, frequency))
        cost = sim.demo_frame_cost_ms if duration == 65 else 0
        sim.demo_io_ms += cost
        return wait(duration + cost)

    def volume(self, v=None):
        return 50


class _Screen:
    width, height = 178, 128

    def clear(self):
        pass

    def print(self, *a, sep=" ", end="\n"):
        SIM_HOLDER.sim.screen.append(sep.join(str(x) for x in a))

    def draw_text(self, x, y, text):
        sim = SIM_HOLDER.sim
        assert not (sim.v or sim.w or sim.man or sim.cmd_v or sim.cmd_w), "moving screen update"
        if y == 0:
            sim.demo_frames.append(text)
            sim.demo_io_ms += sim.demo_frame_cost_ms
            if text not in ("ARMING", "DONE") and sim.demo_frame_cost_ms:
                # The plant is stationary. Elapse wall time without extra
                # physics samples or draws from the controller's noise stream.
                sim.t += sim.demo_frame_cost_ms

    def draw_line(self, *a, **k):
        SIM_HOLDER.sim.demo_lines += 1

    def draw_box(self, *a, **k):
        pass

    def draw_circle(self, *a, **k):
        pass

    def set_font(self, f):
        pass


class _Battery:
    def voltage(self):
        return SIM_HOLDER.sim.battery_voltage()

    def current(self):
        return 150


class _System:
    def info(self):
        return {"name": "SimHamster", "host_connected_usb": True}

    def set_stop_button(self, b):
        pass


class EV3Brick:
    def __init__(self):
        self.buttons = _Buttons()
        self.light = _Light()
        self.speaker = _Speaker()
        self.screen = _Screen()
        self.battery = _Battery()
        self.system = _System()
