"""Bounded volatile event log. No file handlers or persistent writes."""

import time
from scheduler import unix_seconds

CAPACITY = 64
MAX_LINE = 192


def clean(text, limit):
    text = str(text)
    # One physical line per event, including untrusted radio/error text.
    text = ''.join(c if 32 <= ord(c) <= 126 else ' ' for c in text[:limit+1])
    return text if len(text) <= limit else text[:limit-3]+'...'


class Log:
    def __init__(self):
        self._ring = [None]*CAPACITY
        self._next = 0
        self.count = 0
        self.clock = None

    def add(self, *parts, short=None, epoch=None):
        line = clean(' '.join(str(p) for p in parts), MAX_LINE)
        if epoch is None:
            epoch = (self.clock() or None) if self.clock else None
        self._ring[self._next] = (line, clean(line if short is None else short, 25), epoch)
        self._next = (self._next+1)%CAPACITY
        self.count = min(CAPACITY, self.count+1)

    def lines(self):
        return [self._ring[(self._next-self.count+i)%CAPACITY][0] for i in range(self.count)]

    def records(self):
        return [{'time':self._ring[(self._next-self.count+i)%CAPACITY][2],
                 'message':self._ring[(self._next-self.count+i)%CAPACITY][0]} for i in range(self.count)]

    def oled(self):
        # Seven 25-character rows in the technical font; newest first.
        return [self._ring[(self._next-1-i)%CAPACITY][1] for i in range(min(7,self.count))]
