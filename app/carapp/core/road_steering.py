"""Straight-road preview and steering prediction. No ROS or desktop dependencies."""
from bisect import bisect_right
import math


LOOKAHEAD = .14
MAX_LOOKAHEAD = .20
BLEND_DISTANCE = .25
YAW_DECEL = .50  # rad/s², also used to configure the downstream smoother
ODOM_MAX_AGE = .15


def lookahead_target(cruise, straight_left, offset=0., heading=0., blend=BLEND_DISTANCE):
    """Use the selected speed, not a transient RPP slowdown caused by steering."""
    # 10/15/20/25/35 cm/s -> 14/16/17/18/20 cm. Blend down *before* a bend.
    straight = min(MAX_LOOKAHEAD, .13 + .20 * cruise, .10 + .40 * cruise)
    fraction = max(0., min(1., (straight_left - LOOKAHEAD) / blend))
    # Don't keep aiming far ahead while the nose is drifting farther out.
    # Blend back toward 14 cm over 2–4 cm projected offset and 0–5° yaw.
    if offset * heading > 0.:
        drift = abs(offset + LOOKAHEAD * math.sin(heading))
        fraction *= 1. - max(0., min(1., (drift - .02) / .02,
                                      abs(heading) / math.radians(5.)))
    return round(LOOKAHEAD + fraction * max(0., straight - LOOKAHEAD), 2)


def straight_section(bends, index, pose, blend=BLEND_DISTANCE):
    """Return straight metres left, signed lateral offset and heading error.

    Only inspect the current visit to this section, never a nearer parallel
    road or a later lap. Keep connectors, rounded corners and the goal short.
    """
    s = bends.station(index, pose)
    left = bends.stations[-1] - s
    bend = bends.ahead(s)
    if bend is not None:
        left = min(left, bend)
    if left <= LOOKAHEAD:
        return None
    i = bisect_right(bends.stations, s) - 1
    xy = bends.xy
    axis = xy[i+1] - xy[i]
    if abs(axis) < 1e-9:
        return None
    axis /= abs(axis)
    # A rounded transition can start before its classified edge. Never aim
    # down the incoming tangent once the preview would see the next turn.
    for j in range(i, len(xy)-1):
        ahead = bends.stations[j] - s
        if ahead >= min(left, LOOKAHEAD + blend):
            break
        edge = (xy[j+1] - xy[j]) * axis.conjugate()
        if ((bends.profile and bends.profile[j] == '?') or
                abs(math.atan2(edge.imag, edge.real)) > math.radians(3.)):
            left = min(left, ahead)
            break
    if left <= LOOKAHEAD:
        return None
    offset = ((complex(*pose[:2]) - xy[i]) * axis.conjugate()).imag
    heading = math.remainder(pose[2] - math.atan2(axis.imag, axis.real), math.tau)
    return left, offset, heading


def predict_return(forward, turn, velocity, yaw_rate, offset, heading, lookahead, age=0.):
    """Ease off an existing turn before the vehicle swings across the line.

    Project the odometry through a small command delay plus the equivalent
    turn time while ramping yaw rate to zero. Evaluate the pursuit curvature
    in that future pose. Only attenuate: never add, reverse or revive a turn.
    """
    if (not 0. <= age <= ODOM_MAX_AGE or forward <= 0.
            or not 0. < velocity <= .50 or turn * yaw_rate <= 0.
            or not math.isfinite(yaw_rate) or abs(yaw_rate) > .50
            or abs(offset) >= .10 or abs(heading) > math.radians(30.)):
        return turn
    horizon = .08 + age + abs(yaw_rate) / (2. * YAW_DECEL)
    angle = yaw_rate * horizon
    future = offset + velocity * horizon * math.sin(heading + angle / 2.)
    if abs(future) >= lookahead:
        return turn
    along = math.sqrt(lookahead**2 - future**2)
    lateral = -future * math.cos(heading + angle) - along * math.sin(heading + angle)
    predicted = 2. * forward * lateral / lookahead**2
    if predicted * turn <= 0.:
        return 0.
    return math.copysign(min(abs(turn), abs(predicted)), turn)
