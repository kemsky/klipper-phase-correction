"""linkguard: the tolerance governor that keeps the corrected step stream
within what an MCU link carries (CAN "Timer too close", #26 / #28).

    python -m unittest discover tests
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _pc import load  # noqa: E402

lg = load("linkguard")


class FakeStepper:
    def __init__(self, attached=True, name="stepper_x", mcu=None):
        self.attached = attached
        self.errors = []
        self.name = name
        self.stepper = FakeKStepper(mcu)

    def set_max_error(self, e):
        self.errors.append(e)


class FakeKStepper:
    def __init__(self, mcu):
        self.mcu = mcu

    def get_mcu(self):
        return self.mcu


class FakeLink:
    """Serial statistics of a link that generates `rate` bytes per s of
    print time; `backlog` bytes due but unsent."""

    def __init__(self):
        self.sent = 0.0
        self.backlog = 0
        self.upcoming = 300
        self.ok = True

    def stats(self):
        if not self.ok:
            return None
        return {"bytes_write": self.sent, "ready_bytes": self.backlog,
                "upcoming_bytes": self.upcoming}


def run(guard, link, rate_fn, t0, t1, dt=lg.WINDOW, backlog_fn=None):
    """Advance print time, feeding rate_fn(error) bytes/s; returns events."""
    out = []
    t = t0
    i = 0
    while t < t1 - 1e-9:
        t += dt
        i += 1
        link.sent += rate_fn(guard.error, i) * dt if \
            rate_fn.__code__.co_argcount == 2 else rate_fn(guard.error) * dt
        if backlog_fn is not None:
            link.backlog = backlog_fn(i)
        ch = guard.update(t)
        if ch:
            out.append(ch)
    return out


def traffic(err):
    """Measured shape: 36 KB/s at 2 us, ~error**-1/3."""
    return 36000.0 * (err / 2e-6) ** (-1.0 / 3)


class TestParse(unittest.TestCase):
    def test_stats(self):
        st = lg.parse_stats("bytes_write=123 ready_bytes=4 srtt=0.001 "
                            "freq=520000000 name=foo junk")
        self.assertEqual(st["bytes_write"], 123)
        self.assertEqual(st["ready_bytes"], 4)
        self.assertNotIn("name", st)

    def test_budget(self):
        self.assertIsNone(lg.parse_budget("auto"))
        self.assertIsNone(lg.parse_budget(None))
        self.assertEqual(lg.parse_budget("28000"), 28000.0)
        self.assertEqual(lg.parse_budget("0"), 0.0)
        for bad in ("-1", "fast", "nan", "inf", "-inf"):
            with self.assertRaises(ValueError):
                lg.parse_budget(bad)

    def test_link_kind(self):
        self.assertEqual(lg.link_kind({"canbus_uuid": "abc"},
                                      {"CANBUS_FREQUENCY": 1000000}),
                         ("CAN", 33.0))
        self.assertEqual(lg.link_kind({"canbus_uuid": "abc"},
                                      {"CANBUS_FREQUENCY": "500000"}),
                         ("CAN", 16.5))
        self.assertEqual(lg.link_kind({"canbus_uuid": "abc"}), ("CAN", 33.0))
        # the USB-CAN bridge MCU itself talks over USB (black2)
        self.assertEqual(lg.link_kind({"canbus_uuid": "d7080b765aa8"},
                                      {"CANBUS_BRIDGE": 1})[0],
                         "USB-CAN bridge")
        self.assertEqual(lg.link_kind({"serial": "/dev/ttyACM0"})[0], "USB")
        self.assertEqual(lg.link_kind({"serial": "/dev/ttyAMA0",
                                       "baud": 250000}), ("UART", 22.5))
        # #30: the Leviathan over USB (by-id path, resolves to ttyACM)
        self.assertEqual(lg.link_kind(
            {"serial": "/dev/serial/by-id/usb-Klipper_stm32h743xx_1-if00"}),
            ("USB", 500.0))
        # settings not readable: not "UART at 250000" (#30)
        self.assertEqual(lg.link_kind({}), ("unknown", None))
        self.assertIsNone(lg.auto_budget("unknown", None))

    def test_auto_budget(self):
        self.assertAlmostEqual(lg.auto_budget("CAN", 33.0), 28050.0)
        self.assertAlmostEqual(lg.auto_budget("UART", 22.5), 19125.0)
        self.assertIsNone(lg.auto_budget("USB", 500.0))
        self.assertIsNone(lg.auto_budget("USB-CAN bridge", 500.0))


class TestGuard(unittest.TestCase):
    def make(self, budget=28000.0, use_backlog=True, steppers=None):
        self.sts = steppers or [FakeStepper(), FakeStepper()]
        self.link = FakeLink()
        return lg.Guard("mcu", self.sts, 2e-6, 25e-6, budget,
                        self.link.stats, use_backlog=use_backlog)

    def test_under_budget_untouched(self):
        g = self.make()
        ev = run(g, self.link, lambda e: 20000.0, 0, 20)
        self.assertEqual(ev, [])
        self.assertEqual(g.error, 2e-6)
        self.assertEqual(self.sts[0].errors, [])

    def test_raises_until_under_budget(self):
        g = self.make()
        ev = run(g, self.link, traffic, 0, 10)
        self.assertTrue(ev)
        self.assertGreater(g.error, 2e-6)
        self.assertLess(traffic(g.error), 28000.0)
        # applied to every attached stepper
        self.assertEqual(self.sts[0].errors[-1], g.error)
        self.assertEqual(self.sts[1].errors[-1], g.error)
        # converges, does not run away to the stock tolerance
        self.assertLess(g.error, 10e-6)

    def test_never_above_stock(self):
        g = self.make()
        run(g, self.link, lambda e: 200000.0, 0, 30)
        self.assertAlmostEqual(g.error, 25e-6)

    def test_lowers_when_calm(self):
        g = self.make()
        run(g, self.link, traffic, 0, 10)
        raised = g.error
        ev = run(g, self.link, lambda e: 5000.0, 10, 40)
        self.assertTrue(any(r == "calm" for _, _, r in ev))
        self.assertEqual(g.error, 2e-6)
        self.assertEqual(g.peak_error, raised)

    def test_alternating_overload_does_not_lower(self):
        """Astra's case: 90 / 7 KB/s in alternate windows, 48 KB/s on
        average against 28 KB/s.  An overloaded window inside a settle
        window must still break the calm streak."""
        g = self.make()
        run(g, self.link, lambda e: 200000.0, 0, 10)
        self.assertAlmostEqual(g.error, 25e-6)
        # calm until the first step down, then the alternating load
        t = 10.0
        while g.error == 25e-6:
            t += lg.WINDOW
            self.link.sent += 5000.0 * lg.WINDOW
            g.update(t)
        ev = run(g, self.link,
                 lambda e, i: 90000.0 if i % 2 else 7000.0, t, t + 60)
        self.assertFalse([c for c in ev if c[2] == "calm"], ev)
        self.assertGreater(g.error, 20e-6)

    def test_idle_gap_restarts_rate(self):
        g = self.make()
        g.update(0.0)
        self.link.sent += 40000.0       # 10 s idle, then one busy window
        self.assertIsNone(g.update(10.0))
        self.assertEqual(g.rate, 0.0)   # not 4 KB/s averaged over the gap
        ev = run(g, self.link, traffic, 10, 12)
        self.assertTrue(ev)

    def test_noisy_window_bounded(self):
        g = self.make()
        g.update(0.0)
        self.link.sent += 1e6     # one absurd reading
        ch = g.update(lg.WINDOW)
        self.assertIsNotNone(ch)
        self.assertLessEqual(ch[1] / ch[0], lg.MAX_STEP + 1e-9)

    # backlog ---------------------------------------------------------------
    def test_backlog_on_quiet_link_ignored(self):
        """Slow sections showed a standing 2-3 KB queue at 10-15 KB/s that
        did not shrink with a coarser tolerance: with a budget, the backlog
        only counts while the link is busy."""
        g = self.make()
        self.link.backlog = 2500
        self.assertEqual(run(g, self.link, lambda e: 12000.0, 0, 20), [])
        self.assertEqual(g.error, 2e-6)

    def test_standing_backlog_does_not_hold_raised(self):
        """Astra's case: at 10 us, 12 KB/s and a standing 2.5 KB queue the
        guard must come back down (the queue is not step data)."""
        g = self.make()
        run(g, self.link, lambda e: 200000.0, 0, 3)
        self.assertGreater(g.error, 8e-6)
        self.link.backlog = 2500
        run(g, self.link, lambda e: 12000.0, 3, 60)
        self.assertEqual(g.error, 2e-6)

    def test_backlog_on_busy_link_raises(self):
        """The bed mesh on the printer: 3.3 KB at 18-33 KB/s."""
        g = self.make()
        self.link.backlog = 3300
        ev = run(g, self.link, lambda e: 20000.0, 0, 3)
        self.assertTrue(ev)
        self.assertIn("backlog", ev[0][2])
        self.assertEqual(g.changes, len(ev))

    def test_single_backlog_window_ignored(self):
        """A move-start burst that drains within a window."""
        g = self.make()
        ev = run(g, self.link, lambda e: 20000.0, 0, 10,
                 backlog_fn=lambda i: 3000 if i == 5 else 50)
        self.assertEqual(ev, [])

    def test_standing_backlog_without_budget_ignored(self):
        """USB / UART without a budget: a flat queue is not chased."""
        g = self.make(budget=None)
        self.link.backlog = 2500
        self.assertEqual(run(g, self.link, lambda e: 12000.0, 0, 30), [])

    def test_growing_backlog_without_budget_raises(self):
        g = self.make(budget=None)
        ev = run(g, self.link, lambda e: 30000.0, 0, 4,
                 backlog_fn=lambda i: 800 * i)
        self.assertTrue(ev)
        self.assertIn("backlog", ev[0][2])
        # drained: back down
        self.link.backlog = 0
        run(g, self.link, lambda e: 1000.0, 4, 60)
        self.assertEqual(g.error, 2e-6)

    def test_severe_growing_backlog_raises_at_once(self):
        """The TTC traces: 2.3 -> 3.1 -> 6.6 KB."""
        g = self.make(budget=None)
        seq = {1: 2300, 2: 3100, 3: 6600}
        ev = run(g, self.link, lambda e: 30000.0, 0, 1.5,
                 backlog_fn=lambda i: seq.get(i, 0))
        self.assertTrue(ev)

    # over USB a backlog has to last in real time ---------------------------
    def usb(self):
        self.sts = [FakeStepper()]
        self.link = FakeLink()
        self.now = 0.0
        return lg.Guard("mcu", self.sts, 2e-6, 25e-6, None, self.link.stats,
                        kind="USB", clock=lambda: self.now)

    def batches(self, g, n, left, real_gap=1.0, drained=0):
        """n batches of 1.5 s of print time, planned in flushes of 0.25 s
        of print time but 2 ms of real time; `left` bytes of the batch are
        still queued after its first flush, `drained` when the next batch
        starts."""
        ev, t = [], 0.0
        for _ in range(n):
            for k in range(6):
                t += 0.25
                self.now += 0.002
                self.link.sent += 8000
                self.link.backlog = drained if k == 0 else left
                ev.append(g.update(t))
            self.now += real_gap
        return [e for e in ev if e]

    def test_usb_batch_burst_ignored(self):
        """Phoenix, 11 Dec 2026: 4.1-4.6 KB, round trip under 1 ms."""
        for left in (1500, 4636, 12000):
            g = self.usb()
            self.assertEqual(self.batches(g, 40, left), [], left)
            self.assertEqual(g.error, 2e-6)

    def test_burst_raised_without_the_clock(self):
        """The same trace on the old criterion (other links)."""
        g = self.usb()
        g.clock = None
        self.assertTrue(self.batches(g, 40, 4636))

    def test_usb_stuck_backlog_raises(self):
        """A queue that does not drain between the batches."""
        g = self.usb()
        self.assertTrue(self.batches(g, 2, 6000, drained=6000))

    def test_usb_lasting_backlog_raises(self):
        """Steady flushes in real time: the TTC traces still act, at the
        first check after BACKLOG_LAST_S."""
        g = self.usb()
        seq = {1: 100, 2: 2300, 3: 4500, 4: 6600}

        def backlog(i):
            self.now += lg.WINDOW
            return seq.get(i, 9000)
        ev = run(g, self.link, lambda e: 30000.0, 0, 1.5, backlog_fn=backlog)
        self.assertTrue(ev)

    def test_usb_slow_growth_raises(self):
        g = self.usb()

        def backlog(i):
            self.now += lg.WINDOW
            return 400 * i
        ev = run(g, self.link, lambda e: 30000.0, 0, 4, backlog_fn=backlog)
        self.assertTrue(ev)
        self.assertLess(int(ev[0][2].split()[1]), lg.BACKLOG_SEVERE)

    def test_backlog_ignored_in_batch_mode(self):
        g = self.make(budget=None, use_backlog=False)
        ev = run(g, self.link, lambda e: 1000.0, 0, 5,
                 backlog_fn=lambda i: 2000 * i)
        self.assertEqual(ev, [])

    # statistics ------------------------------------------------------------
    def test_missing_statistics(self):
        g = self.make()
        self.link.ok = False
        self.assertEqual(run(g, self.link, traffic, 0, 5), [])
        self.assertIs(g.status()["stats"], False)
        self.link.ok = True
        self.assertTrue(run(g, self.link, traffic, 5, 10))
        self.assertIs(g.status()["stats"], True)

    def test_no_ready_bytes_no_backlog_check(self):
        g = self.make(budget=None)
        link = self.link

        def stats():
            return {"bytes_write": link.sent}
        g.stats_fn = stats
        self.assertEqual(run(g, link, lambda e: 1000.0, 0, 5), [])

    # detach / measurements -------------------------------------------------
    def test_detached_keeps_then_decays(self):
        """A bed mesh detaches at every probe point: the raised tolerance
        must survive until the next travel, and decay only when calm."""
        sts = [FakeStepper(), FakeStepper()]
        g = self.make(steppers=sts)
        run(g, self.link, traffic, 0, 10)
        raised = g.error
        self.assertGreater(raised, 2e-6)
        for st in sts:
            st.attached = False
        # detached, a short probe: still raised; no raise from other data
        run(g, self.link, lambda e: 90000.0, 10, 11)
        self.assertEqual(g.error, raised)
        run(g, self.link, lambda e: 500.0, 11, 13)
        self.assertEqual(g.error, raised)
        # a long idle period brings it back down
        run(g, self.link, lambda e: 500.0, 13, 60)
        self.assertEqual(g.error, 2e-6)

    def test_hold_keeps_configured_tolerance(self):
        g = self.make()
        run(g, self.link, traffic, 0, 10)
        self.assertGreater(g.error, 2e-6)
        g.hold()
        self.assertEqual(g.error, 2e-6)
        self.assertEqual(self.sts[0].errors[-1], 2e-6)
        self.assertEqual(run(g, self.link, traffic, 10, 20), [])
        self.assertEqual(g.error, 2e-6)
        note = g.release()
        self.assertIn("budget", note)
        self.assertIn("kept the configured tolerance", note)
        # printing again: the guard acts
        self.assertTrue(run(g, self.link, traffic, 20, 25))

    def test_hold_severe_backlog_raises_and_is_reported(self):
        g = self.make()
        g.hold()
        ev = run(g, self.link, lambda e: 30000.0, 0, 3,
                 backlog_fn=lambda i: 1000 + 2000 * i)
        self.assertTrue(ev)
        note = g.release()
        self.assertIn("had to be raised", note)

    def test_quiet_measurement_no_note(self):
        g = self.make()
        g.hold()
        run(g, self.link, lambda e: 5000.0, 0, 10)
        self.assertIsNone(g.release())

    def test_status(self):
        g = self.make()
        run(g, self.link, traffic, 0, 5)
        st = g.status()
        for k in ("error_us", "base_us", "peak_us", "rate_kbs", "budget_kbs",
                  "backlog", "changes", "raised_pct", "holding", "stats",
                  "failed", "kind", "mcus"):
            self.assertIn(k, st)
        self.assertEqual(st["budget_kbs"], 28.0)
        self.assertGreater(st["raised_pct"], 0)


# LinkGuard: links from the printer's MCUs -----------------------------------
class FakeMcu:
    def __init__(self, name, consts, link=None):
        self.name, self.consts = name, consts
        self.link = link or FakeLink()

    def get_name(self):
        return self.name

    def get_constants(self):
        return self.consts

    def stats(self, eventtime):
        st = self.link.stats()
        return False, " ".join("%s=%d" % kv for kv in st.items())


class FakeReactor:
    def monotonic(self):
        return 0.0


class FakePrinter:
    def __init__(self, mcus, debugoutput=None):
        self.mcus = mcus
        self.args = {"debugoutput": debugoutput} if debugoutput else {}

    def lookup_objects(self, module=None):
        return [("mcu" if m.name == "mcu" else "mcu " + m.name, m)
                for m in self.mcus]

    def get_reactor(self):
        return FakeReactor()

    def get_start_args(self):
        return self.args


class FakePC:
    compression_error = 2e-6
    max_compression_error = 25e-6

    def __init__(self, mcus, sections, steppers, debugoutput=None):
        self.printer = FakePrinter(mcus, debugoutput)
        self.sections = sections
        self.steppers = {st.name: st for st in steppers}

    def mcu_section(self, name):
        return self.sections.get(name, {})

    def notify(self, msg):
        pass


def printer(budget=None, debugoutput=None):
    """black2-like: the main MCU is the USB-CAN bridge (X, Y), two CAN
    nodes on can0 (one with a corrected Z), a UART MCU (corrected E)."""
    bridge = FakeMcu("mcu", {"CANBUS_BRIDGE": 1})
    head = FakeMcu("nhk", {"CANBUS_FREQUENCY": 1000000})
    zb = FakeMcu("zboard", {"CANBUS_FREQUENCY": 500000})
    ua = FakeMcu("uart", {})
    sections = {"mcu": {"canbus_uuid": "d7080b765aa8"},
                "nhk": {"canbus_uuid": "aa", "canbus_interface": "can0"},
                "zboard": {"canbus_uuid": "bb"},
                "uart": {"serial": "/dev/ttyAMA0", "baud": 250000}}
    sts = [FakeStepper(name="stepper_x", mcu=bridge),
           FakeStepper(name="stepper_y", mcu=bridge),
           FakeStepper(name="stepper_z", mcu=zb),
           FakeStepper(name="stepper_z1", mcu=bridge),
           FakeStepper(name="extruder", mcu=ua)]
    pc = FakePC([bridge, head, zb, ua], sections, sts, debugoutput)
    guard = lg.LinkGuard(pc, budget)
    guard.setup()
    return pc, guard


class TestLinks(unittest.TestCase):
    def test_links(self):
        pc, guard = printer()
        g = guard.guards
        self.assertEqual(sorted(g), ["can0", "mcu", "uart"])
        self.assertEqual(g["mcu"].kind, "USB-CAN bridge")
        self.assertIsNone(g["mcu"].budget)          # bridge: backlog only
        # only there the backlog has to last in real time
        self.assertIsNotNone(g["mcu"].clock)
        self.assertIsNone(g["can0"].clock)
        self.assertIsNone(g["uart"].clock)
        self.assertEqual(g["can0"].mcus, ["nhk", "zboard"])
        # one budget for the whole bus, from its slowest node
        self.assertAlmostEqual(g["can0"].budget, 0.85 * 16500.0)
        self.assertAlmostEqual(g["uart"].budget, 0.85 * 22500.0)

    def test_numeric_budget_not_for_usb(self):
        pc, guard = printer(budget=20000.0)
        self.assertIsNone(guard.guards["mcu"].budget)
        self.assertEqual(guard.guards["can0"].budget, 20000.0)
        self.assertEqual(guard.guards["uart"].budget, 20000.0)

    def test_batch_mode(self):
        pc, guard = printer(debugoutput="out.serial")
        for g in guard.guards.values():
            self.assertIsNone(g.budget)
            self.assertFalse(g.use_backlog)
        # an explicit budget still acts (replays of the guard itself)
        pc, guard = printer(budget=20000.0, debugoutput="out.serial")
        self.assertEqual(guard.guards["can0"].budget, 20000.0)

    def test_bus_rate_summed(self):
        pc, guard = printer()
        nhk = pc.printer.mcus[1]
        zb = pc.printer.mcus[2]
        g = guard.guards["can0"]
        t = 0.0
        for _ in range(4):
            t += lg.WINDOW
            # 9 KB/s each: under budget alone, over it together
            nhk.link.sent += 9000.0 * lg.WINDOW
            zb.link.sent += 9000.0 * lg.WINDOW
            guard.update(t)
        self.assertAlmostEqual(g.rate, 18000.0)
        self.assertGreater(g.error, 2e-6)

    def test_each_link_its_own_tolerance(self):
        # no motor groups in the K1 edition: every corrected stepper gets
        # the tolerance of its own link (z1 on the bridge stays at 2 us)
        pc, guard = printer()
        guard.guards["can0"].error = 6e-6
        guard.apply()
        z = pc.steppers["stepper_z"]
        z1 = pc.steppers["stepper_z1"]         # on the bridge
        self.assertEqual(z.errors[-1], 6e-6)
        self.assertEqual(z1.errors[-1], 2e-6)
        self.assertEqual(pc.steppers["stepper_x"].errors[-1], 2e-6)

    def test_failure_isolated(self):
        pc, guard = printer()
        g = guard.guards["uart"]
        g.error = 9e-6

        def boom(t):
            raise RuntimeError("x")
        g.update = boom
        guard.update(1.0)
        self.assertEqual(g.failed, "error (klippy.log)")
        self.assertEqual(pc.steppers["extruder"].errors[-1], 2e-6)
        # the others keep working
        self.assertIsNone(guard.guards["can0"].failed)
        guard.update(2.0)

    def test_hold_release(self):
        pc, guard = printer()
        guard.guards["can0"].error = 6e-6
        guard.hold()
        self.assertTrue(guard.held)
        self.assertEqual(guard.guards["can0"].error, 2e-6)
        self.assertEqual(guard.release(), [])
        self.assertFalse(guard.held)


if __name__ == "__main__":
    unittest.main()
