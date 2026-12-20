# Phase correction tables and their provenance
#
# The one place that changes the live tables.  Tables are
#   {stepper: {dir (0 = negative, 1 = positive): {harmonic: [(speed mm/s,
#    magnitude rad, phase rad), ...]}}}
# and each stepper's provenance is the setup its tables were measured on:
#   None                                    no tables
#   {"fingerprint": None, ...}              set by hand / unknown origin
#   {"fingerprint": {...}, "calibrated", "model", "source", "adopted"}
# A change replaces all tables of one stepper at once: validated and
# limit-checked first (nothing changes on an error), then copied to the C
# helper once (push).
#
# No klippy imports: unit-tested offline.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath

from . import profiles
from .profiles import ProfileError

KEEP = object()     # replace(): leave the provenance as it is
DIRS = (0, 1)


class TableStore:
    def __init__(self, names, harmonics, error=ProfileError):
        self.names = list(names)
        self.harmonics = list(harmonics)
        self.error = error             # exception class raised to callers
        self.tables = {n: profiles.empty_tables(self.harmonics)
                       for n in self.names}
        self.provenance = {n: None for n in self.names}
        self.push = lambda name: None  # copies a stepper's tables to C

    # queries ---------------------------------------------------------------
    def has(self, name=None):
        """Any table of this stepper (or of any stepper)?"""
        names = [name] if name else self.names
        return any(profiles.has_tables(self.tables[n]) for n in names)

    def copy(self, name):
        return {d: {h: list(self.tables[name][d][h]) for h in self.harmonics}
                for d in DIRS}

    def snapshot(self, names=None):
        """State of these steppers for restore()."""
        return {n: (self.copy(n), self.provenance[n])
                for n in (names or self.names)}

    # changes (caller: flushed standstill) -----------------------------------
    def replace(self, name, tables, provenance=KEEP):
        """All tables of a stepper; harmonics missing in 'tables' are
        cleared."""
        new = {d: {h: list(tables.get(d, {}).get(h, []))
                   for h in self.harmonics} for d in DIRS}
        try:
            for d in DIRS:
                for h in self.harmonics:
                    new[d][h] = profiles.validate_points(
                        new[d][h], "%s H%d" % (name, h))
            profiles.check_limits(new, self.harmonics, name)
        except ProfileError as e:
            err = self.error(str(e))
            err.table_limits = True     # nothing changed: a calibration
            raise err                   # keeps this motor's old tables
        self.tables[name] = new
        if provenance is not KEEP:
            self.provenance[name] = provenance
        self.push(name)

    def restore(self, snap):
        """Back to a snapshot().  Every stepper is attempted; the first
        error is raised afterwards."""
        first = None
        for n, (tables, prov) in snap.items():
            try:
                self.replace(n, tables, prov)
            except Exception as e:
                first = first or e
        if first is not None:
            raise first

    def set_by_hand(self, name, dirs, h, pts):
        """One harmonic of some directions; the stepper's tables count as
        set by hand from then on (no fingerprint)."""
        new = self.copy(name)
        for d in dirs:
            new[d][h] = pts
        self.replace(name, new, {"fingerprint": None, "calibrated": None})

    def set_constant(self, name, cs):
        """Speed-independent correction {h: complex rad} on both directions
        (identification probes); provenance unchanged."""
        t = {}
        for h in self.harmonics:
            c = cs.get(h, 0j)
            t[h] = [(0.0, abs(c), cmath.phase(c))] if c else []
        self.replace(name, {d: t for d in DIRS})

    def clear(self, name):
        self.replace(name, {}, None)

    def adopt(self, name, fingerprint, when):
        """Accept the current driver setup for the existing tables."""
        prov = dict(self.provenance[name] or {})
        prov["fingerprint"] = fingerprint
        prov["adopted"] = when
        self.provenance[name] = prov
