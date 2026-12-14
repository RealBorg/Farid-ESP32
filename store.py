"""Packed RAM track, explicit persistent CSV archive, bounded-memory export."""
import struct, gc, os
from scheduler import valid, stamp
FMT='>Iiii'
SIZE=16
DEFAULT_TRACK_RECORDS=16384
HEADER=b'time,lat,lng,alt\n'


def position_ok(row):
    try: return valid(row['time']) and -90<=row['lat']<=90 and -180<=row['lng']<=180 and -15000<=row['alt']<=100000
    except (KeyError,TypeError): return False


def fixed(value, places):
    n,frac=divmod(abs(value),10**places)
    digits=str(frac)
    return ('-' if value<0 else '')+str(n)+'.'+'0'*(places-len(digits))+digits


def csv_row(record):
    t,a,b,h=record
    return ('%sZ,%s,%s,%s\n'%(stamp(t),fixed(a,7),fixed(b,7),fixed(h,2))).encode()


def write_all(f, data):
    if f.write(data)!=len(data): raise OSError('short track write')


def sync():
    fn=getattr(os,'sync',None)
    if fn: fn()


class Store:
    def __init__(self, max_records=DEFAULT_TRACK_RECORDS, memory=None, archive=None):
        gc.collect()
        free=gc.mem_free() if memory is None and hasattr(gc,'mem_free') else (256*1024 if memory is None else memory)
        # Reserve 64 KiB, then spend at most one quarter of the rest.
        # Fragmentation may require a smaller contiguous allocation.
        n=max(0,min(max_records, max(0,free-65536)//(4*SIZE)))
        while n:
            try:
                self.buf=bytearray(n*SIZE); break
            except MemoryError: n//=2
        if not n: self.buf=bytearray()
        self.capacity=n; self.sequence=0; self.evicted=0
        self.archive=archive; self.saved_sequence=0; self.saved_records=0
        self.unsaved_evicted=0; self.archive_error=None
        self.archive_size=0
        self.failed_append_at=None
        # No writes at boot. Recount when an external tool changes the file.
        try: self.inspect_archive()
        except OSError as e: self.archive_error=str(e)

    def inspect_archive(self):
        f=self.open_archive()
        if f is None:
            self.archive_size=self.saved_records=0
            return 0
        with f:
            f.seek(0,2)
            size=f.tell()
            f.seek(-1,2)
            if f.read(1)!=b'\n': raise OSError('incomplete track archive')
            if size!=self.archive_size:
                f.seek(len(HEADER))
                count=0
                for row in f:
                    if not row.endswith(b'\n'): raise OSError('incomplete track archive')
                    count+=1
                self.saved_records=count
                self.archive_size=size
        return size

    @property
    def count(self): return min(self.sequence-self.saved_sequence,self.capacity)
    @property
    def unsaved_start(self): return max(self.saved_sequence,self.sequence-self.count)
    @property
    def unsaved_count(self): return self.sequence-self.unsaved_start

    def add(self, minute, lat, lng, alt):
        if not self.capacity: return
        struct.pack_into(FMT,self.buf,(self.sequence%self.capacity)*SIZE,minute,lat,lng,alt)
        if self.count>=self.capacity:
            self.evicted+=1
            self.unsaved_evicted+=1
        self.sequence+=1

    def manifest(self):
        return {'records':self.count,'capacity':self.capacity,'bytes':len(self.buf),'evicted':self.evicted,
                'interval_seconds':60,'volatile':True,'saved_records':self.saved_records,
                'unsaved_records':self.unsaved_count,'unsaved_evicted':self.unsaved_evicted,
                'archive_error':self.archive_error}

    def status(self):
        return ['RAM TRACK: %d/%d'%(self.count,self.capacity),'FLASH: %d'%self.saved_records,
                'UNSAVED: %d'%self.unsaved_count,'LOST: %d'%self.unsaved_evicted,
                'HTTP: /nav_track.csv']

    def open_archive(self):
        if not self.archive: return None
        try: f=open(self.archive,'rb')
        except OSError as e:
            if e.args and e.args[0]==2: return None
            raise
        try:
            if f.readline()!=HEADER: raise OSError('invalid track archive header')
        except Exception:
            f.close(); raise
        return f

    def rows(self,start,end):
        chunk=[]
        for seq in range(start,end):
            if seq<self.sequence-self.count: raise OSError('track overwritten during download')
            row=struct.unpack_from(FMT,self.buf,(seq%self.capacity)*SIZE)
            chunk.append(csv_row(row))
            if len(chunk)==12:
                yield b''.join(chunk); chunk=[]
        if chunk: yield b''.join(chunk)

    def recent(self, limit=6):
        """Newest completed records, RAM first then bounded archive tail."""
        limit=max(0,min(6,limit))
        if not limit: return []
        rows=[]
        for seq in range(self.sequence-1,max(self.unsaved_start,self.sequence-limit)-1,-1):
            record=struct.unpack_from(FMT,self.buf,(seq%self.capacity)*SIZE)
            rows.append(csv_row(record).decode().strip())
        if len(rows)<limit:
            f=self.open_archive()
            if f:
                with f:
                    f.seek(0,2)
                    end=f.tell()
                    start=max(len(HEADER),end-1024)
                    f.seek(start)
                    if start>len(HEADER): f.readline()
                    tail=f.read(1024).split(b'\n')
                    # Only newline-terminated archive records are complete.
                    for row in reversed(tail[:-1]):
                        if len(rows)>=limit: break
                        if row: rows.append(row.decode().strip())
        return rows

    def csv(self):
        # Freeze sequence bounds at request. All archive access and ring writes
        # belong to the main thread; HTTP streams are synchronous.
        return self._csv(self.unsaved_start,self.sequence)

    def _csv(self,start,end):
        yield HEADER
        f=self.open_archive()
        if f:
            with f:
                while True:
                    data=f.read(1024)
                    if not data: break
                    yield data
        for data in self.rows(start,end): yield data

    def save(self, extra=None):
        """Append new rows, sync, then logically clear the RAM ring.

        A failed append leaves RAM intact. Roll back if supported; otherwise
        refuse a retry against the altered file to avoid duplicate records.
        """
        start,end=self.unsaved_start,self.sequence
        count=end-start+int(extra is not None)
        if not count: return 0
        if not self.archive: raise OSError('track archive not configured')
        original=None
        try:
            original=self.inspect_archive()
            if self.failed_append_at is not None:
                if original not in (0,self.failed_append_at):
                    raise OSError('previous append incomplete; recover archive with mpremote')
                self.failed_append_at=None
            written=0
            with open(self.archive,'ab') as out:
                if not original:
                    write_all(out,HEADER)
                    written+=len(HEADER)
                for data in self.rows(start,end):
                    write_all(out,data); written+=len(data)
                if extra is not None:
                    data=csv_row(extra); write_all(out,data); written+=len(data)
                out.flush()
            sync()
        except Exception as e:
            self.archive_error=str(e)
            # Never touch an archive rejected by preflight or an earlier failure.
            if original is not None and self.failed_append_at is None:
                try:
                    if not original:
                        try: os.remove(self.archive)
                        except OSError as err:
                            if not err.args or err.args[0]!=2: raise
                    elif os.stat(self.archive)[6]!=original:
                        with open(self.archive,'r+b') as out:
                            out.truncate(original)
                            out.flush()
                    sync()
                except Exception:
                    self.failed_append_at=original
            raise
        self.saved_sequence=end  # clear logical ring, reuse allocated storage
        self.saved_records+=count
        self.archive_size=original+written
        self.archive_error=None
        return count
