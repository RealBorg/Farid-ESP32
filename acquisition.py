"""Minute-average positions only; previous/current fix kept for motion screens."""
from store import position_ok
from scheduler import bucket

class Acquisition:
    def __init__(self,store):
        self.store=store; self.minute=None; self.current=None; self.previous=None
        self.count=0; self.sums=[0,0,0]
    def pending_record(self):
        if not self.count: return None
        a,b,h=((x+self.count//2)//self.count for x in self.sums)
        b=(b+1800000000)%3600000000-1800000000
        return self.minute,a,b,h
    def flush(self):
        row=self.pending_record()
        if row is not None: self.store.add(*row)
        self.count=0; self.sums=[0,0,0]
    def fix(self,row):
        if not position_ok(row) or (self.current and row['time']<=self.current['time']): return
        self.previous,self.current=self.current,row
        minute=bucket(row['time'],60)
        if self.minute is not None and minute<self.minute: return
        if self.minute!=minute:
            self.flush(); self.minute=minute
        a,b,h=round(row['lat']*10000000),round(row['lng']*10000000),round(row['alt']*100)
        # Unwrap longitude around existing mean for antimeridian crossings.
        if self.count:
            mean=self.sums[1]//self.count
            b=mean+(b-mean+1800000000)%3600000000-1800000000
        self.sums[0]+=a; self.sums[1]+=b; self.sums[2]+=h; self.count+=1
