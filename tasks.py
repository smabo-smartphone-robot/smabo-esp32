"""Named asyncio tasks: start one once, cancel it by name or by name prefix."""

from compat import asyncio


class TaskSet:
    """The running tasks by name. ``name in tasks``, ``tasks[name]`` and
    iterating over the names work as on a dict."""

    def __init__(self):
        self._tasks = {}

    def spawn(self, name, coro):
        """Start ``coro`` as task ``name``, unless one of that name runs already."""
        if name in self._tasks:
            return
        self._tasks[name] = asyncio.create_task(coro)

    def kill(self, name):
        """Cancel and forget task ``name`` if it exists."""
        t = self._tasks.pop(name, None)
        if t is not None:
            try:
                t.cancel()
            except Exception:
                pass

    def kill_prefix(self, prefix):
        """Cancel every task whose name starts with ``prefix`` (e.g. ``"random_"``)."""
        for name in [k for k in self._tasks if k.startswith(prefix)]:
            self.kill(name)

    def __contains__(self, name):
        return name in self._tasks

    def __getitem__(self, name):
        return self._tasks[name]

    def __iter__(self):
        return iter(self._tasks)
