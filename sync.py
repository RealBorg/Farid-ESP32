"""Small reentrant mutex for nested GNSS/clock methods; never used in IRQs."""
import _thread

class RLock:
    def __init__(self):
        self.lock = _thread.allocate_lock()
        self.owner = None
        self.depth = 0

    def __enter__(self):
        ident = _thread.get_ident()
        if self.owner != ident:
            self.lock.acquire()
            self.owner = ident
        self.depth += 1
        return self

    def __exit__(self, *exc):
        self.depth -= 1
        if not self.depth:
            self.owner = None
            self.lock.release()


def guarded(fn):
    def call(self, *args, **kwargs):
        with self.lock:
            return fn(self, *args, **kwargs)
    return call
