"""Decision-time component measurements."""
import time

class Timer(object):
    def __init__(self):
        self.t = {}
        self._k = None
        self._s = 0.0

    def start(self, k):
        self.stop()
        self._k, self._s = k, time.perf_counter()

    def stop(self):
        if self._k is not None:
            self.t[self._k] = self.t.get(self._k, 0.0) + time.perf_counter() - self._s
            self._k = None
