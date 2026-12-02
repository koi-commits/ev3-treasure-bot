from sim import SIM_HOLDER


class _Sleep:
    def __init__(self, ms):
        self.ms = ms

    def __await__(self):
        yield ("sleep", self.ms)

    __iter__ = __await__   # MicroPython 的 await 走迭代器协议


def wait(ms):
    return _Sleep(ms)


class StopWatch:
    def __init__(self):
        self._t0 = SIM_HOLDER.sim.t

    def time(self):
        return int(SIM_HOLDER.sim.t - self._t0)

    def reset(self):
        self._t0 = SIM_HOLDER.sim.t


def run_task(coro):
    SIM_HOLDER.sim.run(coro)


class _Multitask:
    def __init__(self, coros):
        self.coros = coros

    def __await__(self):
        yield ("multitask", self.coros)

    __iter__ = __await__


async def multitask(*coros, race=False):
    if race:
        raise NotImplementedError("multitask race not mocked")
    await _Multitask(coros)
