"""All servo drivers in use, seen by servo_controller.py as one.

A joint is moved by the driver named in its settings (``driver``), or else in
``servos.driver``, so kinds of servos can be mixed on one robot. A driver that
does not start leaves only its own joints out.
"""

import drivers


class ServoBank:
    def __init__(self, cfg):
        self._default = cfg.get("servos.driver") or "pca9685"
        self._drivers = {}      # name -> Servos
        self.failed = {}        # name -> the exception it did not start with
        self.on_problem = None  # called as (name, exception) when it fails, (name, None) when it works again
        self._bad = set()       # drivers that failed when last used
        names = {self._default}
        for spec in (cfg.get("servos.joints") or {}).values():
            names.add(self._name(spec))
        for name in sorted(names):
            try:
                self._drivers[name] = drivers.load("servo", name)(cfg)
            except Exception as e:
                self.failed[name] = e

    def _name(self, spec):
        return spec.get("driver") or self._default

    def joints(self, joints):
        """Those of ``joints`` whose driver works."""
        return {n: s for n, s in joints.items() if self._name(s) in self._drivers}

    def _use(self, spec, call):
        name = self._name(spec)
        try:
            out = call(self._drivers[name])
        except Exception as e:
            if name not in self._bad:
                self._bad.add(name)
                if self.on_problem:
                    self.on_problem(name, e)
            return None
        if name in self._bad:
            self._bad.discard(name)
            if self.on_problem:
                self.on_problem(name, None)
        return out

    def write(self, spec, angle):
        self._use(spec, lambda d: d.write(spec, angle))

    def off(self, spec):
        self._use(spec, lambda d: d.off(spec))

    def reads(self, spec):
        """Whether the joint's driver can tell where the joint is."""
        return hasattr(self._drivers.get(self._name(spec)), "read")

    def read(self, spec):
        """Where the joint is (deg, as in ``write``); None when it did not answer."""
        return self._use(spec, lambda d: d.read(spec))

    def alive(self):
        """Whether every driver answers now (GET /status)."""
        def ok(d):
            try:
                return bool(d.alive()) if hasattr(d, "alive") else True
            except Exception:
                return False
        return not self.failed and all(ok(d) for d in self._drivers.values())
