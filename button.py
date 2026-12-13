"""Interrupt-driven active-low USER button; dispatch gestures outside IRQ."""
from time import ticks_ms, ticks_diff
from machine import Pin

SHORT = 1
LONG = 2
DEBOUNCE_MS = 30
LONG_MS = 2000
MAX_EDGES = 32


class Button:
    def __init__(self, pin):
        self.edges = []
        self.overflow = False
        self.level = 1
        self.pressed_at = None
        self.release_at = None
        self.pin = pin
        # Ignore a button already held during boot until it is released.
        pin.irq(trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING, handler=self.irq)

    def irq(self, pin):
        # ESP32 MicroPython uses a scheduled (soft) GPIO callback.
        # Only capture events here; no UI, radio or network work.
        if len(self.edges) < MAX_EDGES:
            self.edges.append((ticks_ms(), pin.value()))
        else:
            self.overflow = True

    def _settle(self, now):
        if self.release_at is None or ticks_diff(now, self.release_at) < DEBOUNCE_MS:
            return None
        duration = ticks_diff(self.release_at, self.pressed_at)
        self.release_at = self.pressed_at = None
        if duration >= DEBOUNCE_MS:
            return LONG if duration > LONG_MS else SHORT
        return None

    def poll(self):
        # Consume captured edges, not physical GPIO samples. A pending
        # release is committed after the debounce interval.
        if self.overflow:
            self.edges[:] = []
            self.overflow = False
            self.level = 1
            self.pressed_at = self.release_at = None
            return None
        while self.edges:
            now, level = self.edges[0]
            gesture = self._settle(now)
            if gesture is not None:
                return gesture  # preserve this edge for the next call
            self.edges.pop(0)
            if level == self.level:
                continue
            self.level = level
            if level == 0:
                if self.release_at is not None:
                    # A falling edge during release debounce is bounce.
                    self.release_at = None
                else:
                    self.pressed_at = now
            elif self.pressed_at is not None:
                self.release_at = now
        now = ticks_ms()
        if self.edges or self.overflow:
            return None
        return self._settle(now)

    def close(self):
        self.pin.irq(handler=None)
