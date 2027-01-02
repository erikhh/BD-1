"""Scoring rules for a penalty. Plain facts in, no simulator or device imports."""

GOAL, INVALID = "goal", "invalid"
MISSES = ("fall", "no touch", "wide", "trapped", "stopped short", "out of time")
GOALS_PER_POSITION = 8  # Of ten attempts.
POSITIONS_TO_PASS = 7  # Of nine.
RECENT_TOUCH = 0.5  # Seconds
AT_REST = 0.01  # m/s


class Referee:
    """Follow the ball for one attempt.

    The goal line is a plane at x = line. The ball has crossed it when all of it is
    past the plane. Only the first crossing counts.
    """

    def __init__(self, line, width, height, radius):
        self.line, self.width, self.height, self.radius = line, width, height, radius
        self.first_touch = self.last_touch = None
        self.hit_frame = False
        self.crossed = None  # "in" or "out"
        self.crossed_at = None
        self.x = -float("inf")
        self.inside = False

    def contacts(self, t, touched, hit_frame):
        if touched:
            self.last_touch = t
            if self.first_touch is None:
                self.first_touch = t
        self.hit_frame |= bool(hit_frame)

    def see(self, t, ball):
        x, y, z = ball
        if self.crossed is None:
            if self.x <= self.line < x:
                # The posts are solid, so the ball's centre settles which side it passed.
                self.inside = abs(y) < self.width / 2 and z < self.height
            if x - self.radius > self.line:
                self.crossed = "in" if self.inside else "out"
                self.crossed_at = t
        self.x = x


def outcome(referee, *, fallen, under, time, ball_speed):
    """Return "goal" or the first reason in MISSES that applies.

    under: the ball is between his feet or under him at the end.
    """
    if fallen:
        return "fall"
    if referee.first_touch is None or (
        referee.crossed and referee.first_touch >= referee.crossed_at
    ):
        return "no touch"
    if referee.crossed == "in":
        return GOAL
    if referee.crossed == "out" or referee.hit_frame:
        return "wide"
    if under and time - referee.last_touch <= RECENT_TOUCH:
        return "trapped"
    if ball_speed < AT_REST:
        return "stopped short"
    return "out of time"


def position_passes(outcomes):
    """None if an attempt was invalid."""
    if INVALID in outcomes:
        return None
    return outcomes.count(GOAL) >= GOALS_PER_POSITION


def verdict(positions):
    """None if a position has no valid result."""
    if None in positions:
        return None
    return sum(positions) >= POSITIONS_TO_PASS
