"""Small offline WGS84 and low-precision solar/lunar ephemeris.
Orbital elements and perturbation coefficients: Paul Schlyter,
https://www.stjarnhimlen.se/comp/ppcomp.html (sections 4, 9).
All dates UTC; UT1 approximated by UTC; no polar motion or nutation.
"""
from math import sin, cos, sqrt, atan2, asin, pi

RAD = pi / 180
A = 6378.137  # km
F = 1 / 298.257223563
E2 = F * (2-F)
OMEGA = 7.292115e-5  # rad/s
AU = 149597870.7  # km


def days(date):
    """Integer days since 2000-01-01 00 UTC; independent of port epoch."""
    y,m,d = date[:3]
    a = (14-m)//12
    y,m = y+4800-a,m+12*a-3
    jdn = d+(153*m+2)//5+365*y+y//4-y//100+y//400-32045
    return jdn-2451545


def gmst(day, seconds=0):
    # Separate integer days from fraction to limit cancellation.
    t = (day-0.5+seconds/86400)/36525
    angle = (99.967794686855 + 0.98564736629*day
             + 360.98564736629*(seconds/86400)
             + 0.000387933*t*t-t*t*t/38710000)
    return (angle % 360)*RAD


def ecef(lat, lon, height_m):
    p,l = lat*RAD,lon*RAD
    n = A/sqrt(1-E2*sin(p)**2)
    h = height_m/1000
    return ((n+h)*cos(p)*cos(l),(n+h)*cos(p)*sin(l),
            (n*(1-E2)+h)*sin(p))


def rotate(v, angle):
    x,y,z = v
    c,s = cos(angle),sin(angle)
    return (c*x-s*y,s*x+c*y,z)


def frames(lat, lon, height_m, utc, speed_knots=None, course=None, fraction=0):
    """km, km, km/h, km/h. RMC horizontal speed/course; vertical assumed zero."""
    fixed = ecef(lat,lon,height_m)
    theta = gmst(days(utc),utc[3]*3600+utc[4]*60+utc[5]+fraction)
    inertial = rotate(fixed,theta)
    if speed_knots is None:
        return fixed,inertial,None,None
    speed = speed_knots*1.852
    if course is None and speed_knots != 0:
        return fixed,inertial,speed,None
    c = (course or 0)*RAD
    p,l = lat*RAD,lon*RAD
    east,north = speed*sin(c),speed*cos(c)
    vx = -east*sin(l)-north*sin(p)*cos(l)
    vy = east*cos(l)-north*sin(p)*sin(l)
    vz = north*cos(p)
    x,y,_ = fixed
    # Rotation preserves the velocity vector's norm.
    vi = sqrt((vx-3600*OMEGA*y)**2+(vy+3600*OMEGA*x)**2+vz*vz)
    return fixed,inertial,speed,vi


def angle(x):
    return (x % 360)*RAD


def orbit(m,e,a):
    # Newton solve of Kepler equation (elliptical orbits only).
    u = m+e*sin(m)
    for _ in range(4):
        u -= (u-e*sin(u)-m)/(1-e*cos(u))
    x,y = a*(cos(u)-e),a*sqrt(1-e*e)*sin(u)
    return atan2(y,x),sqrt(x*x+y*y)


def celestial(body, day, sec):
    """Geocentric equatorial vector, km, mean equinox of date."""
    d = day+1+sec/86400  # Schlyter epoch: 1999-12-31 00 UTC
    ms = angle(356.0470+0.9856002585*d)
    ws = angle(282.9404+0.0000470935*d)
    ob = (23.4393-0.0000003563*d)*RAD
    if body == 'SUN':
        v,r = orbit(ms,0.016709-0.000000001151*d,AU)
        lon,lat = v+ws,0
    else:
        node = angle(125.1228-0.0529538083*d)
        w = angle(318.0634+0.1643573223*d)
        m = angle(115.3654+13.0649929509*d)
        v,r = orbit(m,0.054900,60.2666)
        inc = 5.1454*RAD
        v += w
        x = cos(node)*cos(v)-sin(node)*sin(v)*cos(inc)
        y = sin(node)*cos(v)+cos(node)*sin(v)*cos(inc)
        z = sin(v)*sin(inc)
        lon,lat = atan2(y,x),asin(z)
        D = m+w+node-ms-ws
        B = m+w
        lon += RAD*(-1.274*sin(m-2*D)+0.658*sin(2*D)-0.186*sin(ms)
                    -0.059*sin(2*m-2*D)-0.057*sin(m-2*D+ms)+0.053*sin(m+2*D)
                    +0.046*sin(2*D-ms)+0.041*sin(m-ms)-0.035*sin(D)
                    -0.031*sin(m+ms)-0.015*sin(2*B-2*D)+0.011*sin(m-4*D))
        lat += RAD*(-0.173*sin(B-2*D)-0.055*sin(m-B-2*D)-0.046*sin(m+B-2*D)
                    +0.033*sin(B+2*D)+0.017*sin(2*m+B))
        r = (r-0.58*cos(m-2*D)-0.46*cos(2*D))*A
    x,y,z = r*cos(lat)*cos(lon),r*cos(lat)*sin(lon),r*sin(lat)
    return x,y*cos(ob)-z*sin(ob),y*sin(ob)+z*cos(ob)


def horizontal(body, day, sec, lat, lon, observer):
    """Topocentric geometric centre azimuth (north clockwise), elevation, degrees."""
    v = rotate(celestial(body,day,sec),-gmst(day,sec))
    x,y,z = (v[i]-observer[i] for i in range(3))
    p,l = lat*RAD,lon*RAD
    q = x*cos(l)+y*sin(l)
    east = -x*sin(l)+y*cos(l)
    north = -q*sin(p)+z*cos(p)
    up = q*cos(p)+z*sin(p)
    return (atan2(east,north)/RAD)%360, atan2(up,sqrt(east*east+north*north))/RAD


def horizon(body, day, sec, lat, lon, observer):
    """Upper-limb horizon residual and topocentric hour angle sine.
    Standard 34 arcmin refraction; no terrain or horizon dip.
    """
    v = rotate(celestial(body,day,sec),-gmst(day,sec))
    x,y,z = (v[i]-observer[i] for i in range(3))
    p,l = lat*RAD,lon*RAD
    q = x*cos(l)+y*sin(l)
    east = -x*sin(l)+y*cos(l)
    north = -q*sin(p)+z*cos(p)
    up = q*cos(p)+z*sin(p)
    dist = sqrt(x*x+y*y+z*z)
    alt = atan2(up,sqrt(east*east+north*north))
    radius = 695700 if body=='SUN' else 1737.4
    limb = asin(radius/dist)
    return alt+limb+34/60*RAD,-east/dist,q/dist


def event_steps(date,lat,lon,height_m,result,bodies=('SUN','MOON')):
    """Cooperative calculation. Each next() does one ephemeris evaluation.
    Result: body -> (rise, upper transit, set), UTC seconds or None.
    """
    day = days(date)
    observer = ecef(lat,lon,height_m)
    for body in bodies:
        events = [None,None,None]
        start = 0
        old = horizon(body,day,start,lat,lon,observer)
        yield None
        for end in range(900,86401,900):
            new = horizon(body,day,end,lat,lon,observer)
            yield None
            tests = []
            if old[0] <= 0 < new[0]: tests.append((0,0,1))
            if old[0] >= 0 > new[0]: tests.append((2,0,-1))
            if old[1] <= 0 < new[1] and (old[2]>0 or new[2]>0):
                tests.append((1,1,1))
            for slot,index,sign in tests:
                if events[slot] is not None: continue
                lo,hi = start,end
                while hi-lo>1:
                    mid = (lo+hi)/2
                    v = horizon(body,day,mid,lat,lon,observer)[index]
                    yield None
                    if sign*v>0: hi=mid
                    else: lo=mid
                event = (lo+hi)/2
                if event<86400: events[slot]=event
            start,old=end,new
        result[body] = tuple(events)


def hhmm(seconds):
    if seconds is None: return '--:--'
    m = min(1439,int((seconds+30)//60))
    return '%02d:%02d' % (m//60,m%60)


class Daily:
    """Refresh on UTC day change or movement of ~0.02 degrees; yield to IO."""
    def __init__(self,body=None):
        self.bodies=(body,) if body else ('SUN','MOON')
        self.key = None
        self.result = {}
        self.job = None

    def poll(self,date,lat,lon,height_m):
        if lat is None or lon is None or not 2020<=date[0]<=2099:
            self.key,self.job,self.result = None,None,{}
            return
        key=(tuple(date[:3]),lat,lon,height_m)
        old=self.key
        if (old is None or old[0]!=key[0] or abs(lat-old[1])>=0.02
                or abs((lon-old[2]+180)%360-180)>=0.02 or abs(height_m-old[3])>=100):
            self.key=key
            self.result={}
            self.job=event_steps(date,lat,lon,height_m,self.result,self.bodies)
        if self.job is not None:
            try: next(self.job)
            except StopIteration: self.job=None

    def lines(self):
        if self.key is None: return ['Need position and date']
        lines=['%04d-%02d-%02d UTC' % self.key[0], '      RISE  HIGH  SET']
        for body in ('SUN','MOON'):
            ev=self.result.get(body)
            lines.append('%-4s  %s' % (body,' '.join(hhmm(x) for x in ev)) if ev is not None else body+'   calculating')
        return lines


def vector_speed(a,b,seconds):
    """Cartesian displacement in km / elapsed seconds -> km/h."""
    if seconds<=0: return None
    return sqrt(sum((x-y)**2 for x,y in zip(a,b)))*3600/seconds


def at_epoch(fixed,epoch):
    from scheduler import utc
    t=utc(epoch)
    return rotate(fixed,gmst(days(t),t[3]*3600+t[4]*60+t[5]+epoch%1))


def observation_frames(row, previous, epoch, stationary=False, only=None):
    """Evaluate only requested coordinate frame; preserve the original units."""
    from scheduler import valid
    a=ecef(row['lat'],row['lng'],row['alt']+(row.get('geoid') or 0))
    b=at_epoch(a,epoch) if only!='ecef' and valid(epoch) else None
    if stationary:
        return a,b,0,vector_speed(at_epoch(a,epoch-1),b,1) if b else None
    if previous is None: return a,b,None,None
    dt=row['time']-previous['time']
    if not 0<dt<=30: return a,b,None,None
    p=ecef(previous['lat'],previous['lng'],previous['alt']+(previous.get('geoid') or 0))
    return a,b,vector_speed(p,a,dt) if only!='eci' else None,vector_speed(at_epoch(p,previous['time']),at_epoch(a,row['time']),dt) if b else None


def phase_angle(epoch):
    """Geocentric ecliptic longitude difference, radians."""
    from scheduler import utc
    t=utc(epoch); day=days(t); sec=t[3]*3600+t[4]*60+t[5]+epoch%1
    ob=(23.4393-0.0000003563*(day+1+sec/86400))*RAD
    lon=[]
    for body in ('SUN','MOON'):
        x,y,z=celestial(body,day,sec)
        lon.append(atan2(y*cos(ob)+z*sin(ob),x))
    return (lon[1]-lon[0])%(2*pi)


def phase_steps(now,result):
    # Scan both sides of now. Longitude conjunction/opposition, not illumination.
    start=int(now)-35*86400; end=int(now)+35*86400
    old=phase_angle(start); yield None
    prev_new=next_new=next_full=None
    for t in range(start+21600,end+1,21600):
        new=phase_angle(t); yield None
        target=None
        if old>1.5*pi and new<0.5*pi: target=0
        elif old<pi<=new: target=pi
        if target is not None:
            lo,hi=t-21600,t
            while hi-lo>30:
                mid=(lo+hi)//2; v=phase_angle(mid); yield None
                if (v-target+pi)%(2*pi)-pi>=0: hi=mid
                else: lo=mid
            event=(lo+hi)//2
            if target==0:
                if event<=now: prev_new=event
                elif next_new is None: next_new=event
            elif event>now and next_full is None: next_full=event
        old=new
        if prev_new is not None and next_new is not None and next_full is not None: break
    result.update({'previous':prev_new,'new':next_new,'full':next_full})


class LunarPhase:
    def __init__(self): self.result={}; self.job=None; self.started=None
    def poll(self,now):
        from scheduler import valid
        if not valid(now): self.result={}; self.job=None; self.started=None; return
        if self.started is None or now<self.started-60 or (self.job is None and (now-self.started>=86400 or now>=min(self.result.get('new') or now,self.result.get('full') or now))):
            self.started=now; self.result={}; self.job=phase_steps(now,self.result)
        if self.job is not None:
            try: next(self.job)
            except StopIteration: self.job=None
    def lines(self,now):
        from scheduler import stamp
        p,n,f=(self.result.get(k) for k in ('previous','new','full'))
        if p is None or n is None or f is None: return ['AGE: --%','NEW: --','FULL: --']
        age=max(0,min(99,int(100*(now-p)/(n-p))))
        return ['AGE: %d%%'%age,'NEW: '+stamp(n)[:10],'FULL: '+stamp(f)[:10]]
