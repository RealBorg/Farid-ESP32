"""GNSS position and demand-driven coordinate/ephemeris snapshots.

No background jobs or network/display dependencies. Epoch provider returns
Unix UTC seconds from the application's virtual clock. Heights are metres
above mean sea level in observations, ellipsoid height for calculations.
"""
from scheduler import utc, valid
from astronomy import observation_frames, horizontal, days, ecef, event_steps, phase_steps


def vector(v):
    return dict(zip(('x','y','z'),v)) if v is not None else None


class Position:
    def __init__(self, epoch, live, track=None):
        self.epoch = epoch
        self.live = live
        self.track = track
        self.record = None
        self.previous = None
        self._daily = {}
        self._phase = None
        self._instant = {}

    def update(self, row):
        """Store a coherent GNSS fix. No derived calculations here."""
        if row is None or row is self.record or row == self.record:
            return
        if self.record is not None:
            if row['time'] > self.record['time']:
                self.previous = self.record
            elif row['time'] < self.record['time']:
                self.previous = None
        self.record = row
        self._instant.clear()
        if self.track is not None:
            self.track.fix(row)

    def _frame(self, body):
        r = self.record
        live = bool(self.live()) if r else False
        epoch = self.epoch() if body == 'eci' and r else None
        if r:
            a,b,v,w = observation_frames(r,self.previous,epoch,not live,only=body)
            xyz,speed = (a,v) if body == 'ecef' else (b,w)
        else:
            xyz,speed = None,None
        return {body:vector(xyz),body+'_speed_kmh':speed,
                'time':r['time'] if r else None,'live':live}

    def ecef(self):
        return self._frame('ecef')

    def eci(self):
        return self._frame('eci')

    @staticmethod
    def _event(body, t, lat, lon, observer):
        if t is None:
            return {'time':None,'azimuth':None,'elevation':None}
        d=utc(t)
        az,el=horizontal(body,days(d),d[3]*3600+d[4]*60+d[5],lat,lon,observer)
        return {'time':t,'azimuth':az,'elevation':el}

    def _events(self, body, now, date, lat, lon, height):
        # Same spatial/day invalidation thresholds as the previous Daily class.
        entry=self._daily.get(body)
        key=(tuple(date[:3]),lat,lon,height)
        if entry is not None:
            old,result=entry
            if (old[0]==key[0] and abs(lat-old[1])<0.02 and
                    abs((lon-old[2]+180)%360-180)<0.02 and abs(height-old[3])<100):
                return result
        values={}
        for _ in event_steps(date,lat,lon,height,values,(body,)):
            pass
        midnight=now-(date[3]*3600+date[4]*60+date[5])
        observer=ecef(lat,lon,height)
        result={}
        for name,sec in zip(('rise','high','set'),values[body]):
            result[name]=self._event(body,None if sec is None else midnight+int(sec+0.5),lat,lon,observer)
        self._daily[body]=(key,result)
        return result

    def _lunar(self, now):
        entry=self._phase
        if entry is not None:
            started,result=entry
            future=[result[k] for k in ('new','full') if result.get(k) is not None]
            if started-60 <= now < started+86400 and all(now<t for t in future):
                return result
        result={}
        for _ in phase_steps(now,result):
            pass
        self._phase=(now,result)
        return result

    def _body(self, body):
        r=self.record
        now=self.epoch()
        if not r or not valid(now):
            out={k:self._event(body,None,0,0,None) for k in ('rise','high','set','now')}
            if body=='MOON': out.update(age={'days':None,'percent':None},full=None,new=None)
            return out
        date=utc(now)
        lat,lon,height=r['lat'],r['lng'],r['alt']+(r.get('geoid') or 0)
        # Cache instantaneous result for the same second and coordinates.
        key=(now,lat,lon,height)
        entry=self._instant.get(body)
        if entry is not None and entry[0]==key:
            return entry[1]
        out=self._events(body,now,date,lat,lon,height).copy()
        out['now']=self._event(body,now,lat,lon,ecef(lat,lon,height))
        if body=='MOON':
            phase=self._lunar(now)
            p,n,f=(phase.get(k) for k in ('previous','new','full'))
            age=(now-p)/86400 if p is not None and p<=now else None
            percent=100*(now-p)/(n-p) if age is not None and n is not None and p<n and now<n else None
            out.update(age={'days':age,'percent':percent},full=f,new=n)
        self._instant[body]=(key,out)
        return out

    def sun(self):
        return self._body('SUN')

    def moon(self):
        return self._body('MOON')
