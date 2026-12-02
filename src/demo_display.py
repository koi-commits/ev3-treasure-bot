"""Read-only presentation for the grid mission."""
from pybricks.tools import wait


TONES = {"red": 970, "capture": 740, "loss": 330, "replan": 540, "delivered": 1180}
TONE_MS = 65


async def play_events(speaker, pending, finished):
    """Run beside the controller so tone duration never delays its next command."""
    while not finished() or pending:
        if pending:
            await speaker.beep(TONES[pending.pop(0)], TONE_MS)
        else:
            await wait(20)


class MiniMap:
    def __init__(self, screen):
        self.screen = screen
        self.lanes = []

    def add_lane(self, start, end):
        # Keep the most recent traversals across orthogonal passes.
        if len(self.lanes) == 32:
            self.lanes.pop(0)
        self.lanes.append((start, end))

    def draw(self, state, arena=None, pose=None, goal=None, result=None, lane_coords=None):
        screen = self.screen
        screen.clear()
        screen.draw_text(2, 0, state)
        if result:
            screen.draw_text(2, 111, result[:27])
        if arena is None:
            return
        (lo, hi), (bottom, top) = arena
        if hi <= lo or top <= bottom:
            return
        scale = min(162 / (hi - lo), 86 / (top - bottom))
        x0 = (178 - (hi - lo) * scale) / 2
        y0 = 22 + (86 - (top - bottom) * scale) / 2

        def pixel(point):
            x, y = point
            return (int(x0 + (max(lo, min(hi, x)) - lo) * scale),
                    int(y0 + (max(bottom, min(top, y)) - bottom) * scale))

        left, upper = pixel((lo, top))
        right, lower = pixel((hi, bottom))
        screen.draw_box(left, upper, right, lower)
        for start, end in self.lanes:
            x1, y1 = pixel(lane_coords(start))
            x2, y2 = pixel(lane_coords(end))
            screen.draw_line(x1, y1, x2, y2)
        if goal is not None:
            x, y = pixel(goal)
            screen.draw_line(x - 4, y - 4, x + 4, y + 4)
            screen.draw_line(x - 4, y + 4, x + 4, y - 4)
        if pose is not None:
            centre, nose = pose
            x, y = pixel(centre)
            nx, ny = pixel(nose)
            screen.draw_line(x, y, nx, ny, width=2)
            screen.draw_circle(x, y, 3, fill=True)
