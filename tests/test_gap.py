"""The estimate itself: wheel slip caught by the GPS's Doppler velocity; RTK believed only when FIXED (not float)."""
import math

from rtk_fallback import Gap

ANT = (0.637, 0.932)


def antenna(x, y, h):
    return x + ANT[0] * math.cos(h) - ANT[1] * math.sin(h), y + ANT[0] * math.sin(h) + ANT[1] * math.cos(h)


def with_rtk(g, metres=15.0, v=0.5, t=0.0, x=0.0):
    """Drive north to x = metres with the filter up and RTK fixed: -> (t, x) at the end."""
    while x < metres:
        t += 0.1
        x += v * 0.1
        g.wheels(t, v / 0.93)                   # (the wheels count 7 % too many)
        g.filter(t, x, 0.0, 0.0, True)
        if round(t * 10) % 4 == 0:
            g.fix(t, *antenna(x, 0.0, 0.0), 0.014, 2, (v, 0.0, 0.05))
    return t, x


def lose(g, t, x, seconds, wheel_v, true_v, doppler=True, carr=0):
    """RTK gone: the wheels say wheel_v, the robot really goes true_v. -> (t, true x)"""
    for _ in range(int(seconds * 10)):
        t += 0.1
        x += true_v * 0.1
        g.wheels(t, wheel_v)
        g.filter(t, x, 0.0, 0.0, False)
        if round(t * 10) % 4 == 0:
            g.fix(t, *antenna(x, 0.0, 0.0), 0.8, carr, (true_v, 0.0, 0.05) if doppler else None)   # (plain fix: too bad to use)
    return t, x


def test_doppler_catches_wheel_slip():
    for doppler, most in ((True, 0.2), (False, None)):     # (the first 0.4 s still has the velocity from before)
        g = Gap(ANT)
        t, x = with_rtk(g)
        t, x = lose(g, t, x, 10.0, 0.5 / 0.93, 0.1, doppler)    # wheels spin: 5 m counted, 1 m driven
        err = g.pose()[0] - x
        if doppler:
            assert abs(err) < most and g.slip_s > 8.0
        else:
            assert err > 3.0 and g.slip_s == 0.0


def test_wheels_kept_while_doppler_agrees():
    g = Gap(ANT)
    t, x = with_rtk(g)
    t, x = lose(g, t, x, 10.0, 0.5 / 0.93, 0.5)
    assert g.slip_s == 0.0 and abs(g.pose()[0] - x) < 0.15


def test_float_is_not_rtk():
    g = Gap(ANT)
    t, x = with_rtk(g)
    assert not g.lost and g.ready()
    for i in range(30):                          # RTK goes float, the filter still says converged (it accepts 0.5 m)
        t += 0.1
        x += 0.05
        g.wheels(t, 0.5 / 0.93)
        if i % 4 == 0:                           # (the float fix first: the filter's jump comes from it)
            g.fix(t, *antenna(x, 0.0, 0.0), 0.3, 1)
        g.filter(t, x + 1.2, 0.3, 0.0, True)    # ... and its place has jumped (its heading hadn't, in the real one)
    assert g.lost and abs(g.pose()[0] - x) < 0.1 and abs(g.pose()[1]) < 0.1
    for i in range(30):                          # fixed again: believed after FIXED_HOLD_S
        t += 0.1
        x += 0.05
        g.wheels(t, 0.5 / 0.93)
        g.fix(t, *antenna(x, 0.0, 0.0), 0.014, 2)
        g.filter(t, x, 0.0, 0.0, True)
    assert not g.lost


def test_short_float_keeps_it_ready():
    g = Gap(ANT)
    t, x = with_rtk(g)
    t, x = lose(g, t, x, 0.5, 0.5 / 0.93, 0.5, carr=1)
    t, x = with_rtk(g, metres=x + 2.0, t=t, x=x)
    assert g.ready() and g.seen_m >= 10.0


def test_without_the_carrier_the_filter_decides():
    g = Gap(ANT)
    t = 0.0
    for i in range(300):                         # a caller that never says the carrier (always 0)
        t += 0.1
        g.wheels(t, 0.5 / 0.93)
        g.filter(t, i * 0.05, 0.0, 0.0, True)
        if i % 4 == 0:
            g.fix(t, *antenna(i * 0.05, 0.0, 0.0), 0.02, 0)
    assert not g.lost and g.ready()


def test_more_unsure_after_a_turn():
    sig = {}
    for turn in (False, True):
        g = Gap(ANT)
        t, x = with_rtk(g)
        h = 0.0
        for i in range(60):                      # 3 m without RTK, straight or a half turn (pi rad in 6 s)
            t += 0.1
            h += math.pi / 60 if turn else 0.0
            g.wheels(t, 0.5 / 0.93)
            g.filter(t, x, 0.0, h, False)
        sig[turn] = g.side_sigma()
    assert sig[True] > sig[False] + 0.2         # ~0.1 m a radian on top


def lose_with_hole(g, t, x, hole_s, v=0.5):
    """RTK gone, 2 s driving, then no wheel speeds for hole_s (the app stalled) while it goes on, then 2 s more."""
    t, x = lose(g, t, x, 2.0, v / 0.93, v)
    t += hole_s
    x += v * hole_s
    g.filter(t, x, 0.0, 0.0, False)
    return lose(g, t, x, 2.0, v / 0.93, v)


def test_missed_wheel_speeds_are_counted_and_doubted():
    sig = {}
    for hole in (0.0, 1.5):
        g = Gap(ANT)
        t, x = with_rtk(g)
        t, x = lose_with_hole(g, t, x, hole)
        assert abs(g.pose()[0] - x) < 0.1        # the metres of the hole counted from the speeds either side
        sig[hole] = g.side_sigma()
    assert sig[1.5] > sig[0.0] + 0.02 and g.gap_doubt_m > 0.07


def test_a_long_hole_while_moving_stops_it():
    g = Gap(ANT)
    t, x = with_rtk(g)
    t, x = lose_with_hole(g, t, x, 5.0)
    assert g.side_sigma() > 0.9                  # where it is isn't known: far past any limit


def test_a_hole_doesnt_spoil_the_scale():
    g = Gap(ANT)
    t, x = with_rtk(g, metres=40.0)
    k = g.k
    for _ in range(3):                           # three holes of 1.5 s while learning, RTK on
        t += 1.5
        x += 0.75
        t, x = with_rtk(g, metres=x + 6.0, t=t, x=x)
    assert abs(g.k - k) < 0.01


def test_a_heading_set_anew_is_not_a_turn():
    g = Gap(ANT)
    t, x = with_rtk(g)
    t, x = lose(g, t, x, 2.0, 0.5 / 0.93, 0.5)
    t += 0.1
    g.wheels(t, 0.5 / 0.93)
    g.filter(t, x, 0.0, math.radians(15.0), False)     # the filter comes back on float, its heading 15 deg wrong at once
    t, x = lose(g, t, x, 0.0, 0.5 / 0.93, 0.5)
    assert abs(math.degrees(g.pose()[2])) < 1.0 and g.headings_set == 1
    for _ in range(20):                                  # a real turn of 10 deg/s is still followed
        t += 0.1
        g.wheels(t, 0.5 / 0.93)
        g.filter(t, x, 0.0, math.radians(15.0 + 10.0 * (_ + 1) * 0.1), False)
    assert abs(math.degrees(g.pose()[2]) - 20.0) < 1.0
