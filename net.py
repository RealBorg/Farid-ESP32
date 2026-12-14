"""Nonblocking TCP services, direct sends without application TX queues."""
import socket
import errno
import select
import sys
from time import ticks_ms, ticks_diff
from clocksvc import daytime, time_packet, ntp_reply, now_ns
from pages import PAGES, PAGE_ORDER, HTML_ROUTES, JSON_ROUTES, CSV_ROUTES


# CPython returns file descriptors, MicroPython returns registered streams.
# ipoll avoids allocating an event list on MicroPython.
class Readiness:
    def __init__(self):
        self.poller = select.poll()
        self.poll = getattr(self.poller, 'ipoll', self.poller.poll)
        self.fd = {} if sys.implementation.name == 'cpython' else None

    def register(self, stream, mask=select.POLLIN):
        self.poller.register(stream, mask)
        if self.fd is not None: self.fd[stream.fileno()] = stream

    def modify(self, stream, mask):
        self.poller.modify(stream, mask)

    def unregister(self, stream):
        self.poller.unregister(stream)
        if self.fd is not None: self.fd.pop(stream.fileno(), None)

    def events(self, timeout=0, stable=False):
        # A stable result allows stream removal during dispatch (on error).
        if stable:
            events = self.poller.poll(timeout)
            if self.fd is None: return events
            return [(self.fd[event[0]], event[1]) for event in events]
        events = self.poll(timeout)
        if self.fd is None:
            return events
        return ((self.fd[event[0]], event[1]) for event in events)


def would_block(exc):
    return bool(exc.args) and exc.args[0] in (errno.EAGAIN, getattr(errno, 'EWOULDBLOCK', errno.EAGAIN))


def escape(s):
    return s.replace('&','&amp;').replace('<','&lt;').replace('>','&gt;').replace('"','&quot;')


class Client:
    def __init__(self, sock, kind):
        self.sock, self.kind = sock, kind
        self.buf = bytearray()
        self.created = ticks_ms()
        self.telnet = 0
        self.verb = 0
        self.discard = False
        self.skip_cr_tail = False

    def write(self, data):
        # The TCP stack owns retransmission and buffering. Never retry a
        # short write or EAGAIN: the caller closes this client immediately.
        if data and self.sock.send(data) != len(data):
            raise OSError('short TCP write')

    def stream(self, source):
        try:
            for chunk in source:
                self.write(chunk)
        finally:
            # No iterator or unsent tail survives the request handler.
            close = getattr(source, 'close', None)
            if close is not None:
                close()

    def telnet_byte(self, b):
        # Return application byte or None; reject all optional TELNET modes.
        if self.telnet == 0:
            if b == 255:
                self.telnet = 1
                return None
            return b
        if self.telnet == 1:
            if b == 255:
                self.telnet = 0
                return 255
            if b in (251,252,253,254):
                self.verb = b
                self.telnet = 2
            elif b == 250:
                self.telnet = 3
            else:
                self.telnet = 0
            return None
        if self.telnet == 2:
            if self.verb == 251:  # WILL -> DONT
                self.write(bytes((255,254,b)))
            elif self.verb == 253:  # DO -> WONT
                self.write(bytes((255,252,b)))
            self.telnet = 0
        elif self.telnet == 3 and b == 255:
            self.telnet = 4
        elif self.telnet == 4:
            self.telnet = 0 if b == 240 else 3
        return None


class Services:
    def __init__(self, ports, max_clients, max_message, on_tx, page_text, on_nmea=None, gps=None, udp_ports=(), store=None, webui=None, status_json=None, wake_poll=None):
        self.listeners = []
        self.udp = []
        self.ntp_ready = Readiness() if wake_poll is None else None
        self.udp_ready = Readiness() if wake_poll is None else wake_poll
        self.tcp_ready = Readiness() if wake_poll is None else wake_poll
        self.wake_poll = wake_poll
        self.wake_sockets = []
        self.udp_kind = {}
        self.listener_kind = {}
        self.gps = gps
        self.store = store
        self.webui = webui
        self.status_json = status_json
        self.clients = []
        self.max_clients = max_clients
        self.max_message = max_message
        self.on_nmea = on_nmea
        self.on_tx = on_tx
        self.page_text = page_text
        try:
            for kind, port in ports:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.listeners.append((s, kind))
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind(('0.0.0.0', port))
                s.listen(3)
                s.setblocking(False)
                self.tcp_ready.register(s)
                self.listener_kind[s] = kind
            for kind, port in udp_ports:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.udp.append((s, kind))
                s.bind(('0.0.0.0', port))
                s.setblocking(False)
                if self.wake_poll is not None:
                    self.wake_poll.register(s, select.POLLIN)
                    self.wake_sockets.append(s)
                else:
                    (self.ntp_ready if kind == 'ntp' else self.udp_ready).register(s)
                self.udp_kind[s] = kind
        except Exception:
            self.close()
            raise

    def drop(self, c):
        if c in self.clients:
            self.clients.remove(c)
        self.tcp_ready.unregister(c.sock)
        c.sock.close()

    def close(self):
        for c in self.clients[:]:
            self.drop(c)
        self.wake_sockets = []
        for s, _ in self.listeners:
            if s in self.listener_kind: self.tcp_ready.unregister(s)
            s.close()
        self.listeners = []
        for s, kind in self.udp:
            if s in self.udp_kind:
                (self.wake_poll if self.wake_poll is not None else self.ntp_ready if kind == 'ntp' else self.udp_ready).unregister(s)
            s.close()
        self.udp = []
        self.udp_kind.clear()
        self.listener_kind.clear()

    def broadcast(self, kind, data):
        if kind == 'lora':
            data = data.replace(b'\xff', b'\xff\xff')
        for c in self.clients[:]:
            if c.kind == kind:
                try:
                    c.write(data)
                except OSError:
                    self.drop(c)

    def http(self, c, body=b'', content_type=b'application/x-www-form-urlencoded'):
        first = bytes(c.buf).split(b'\n',1)[0].split()
        uri = first[1].split(b'?',1) if len(first) >= 2 else [b'']
        path = uri[0]
        query = uri[1] if len(uri)>1 else b''
        if len(first)>=2 and path in (b'/lora_send',b'/config') and self.webui is not None and first[0] in (b'GET',b'POST'):
            try:
                status,body=self.webui.handle(first[0],path,body,content_type,query)
            except (ValueError,OSError):
                status,body='500 Internal Server Error','Web interface unavailable; check local settings.'
        elif len(first) < 2 or first[0] != b'GET':
            status, body = '400 Bad Request', 'Bad request'
        elif getattr(self,'status_json',None) is not None and path in JSON_ROUTES:
            import json
            try:
                obj=self.status_json(path.decode())
                payload=obj if isinstance(obj,bytes) else json.dumps(obj).encode()
                status='200 OK'
            except (ValueError,TypeError,OSError,MemoryError,OverflowError):
                payload=b'{"error":"snapshot unavailable"}'; status='503 Service Unavailable'
            c.write(('HTTP/1.1 %s\r\nContent-Type: application/json\r\nContent-Length: %d\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n'%(status,len(payload))).encode())
            c.stream(self.chunks(payload))
            return
        elif path in CSV_ROUTES:
            self.data_http(c,path)
            return
        elif path not in HTML_ROUTES:
            status, body = '404 Not Found', 'See / for instrument pages'
        else:
            # Chunked framing lets a browser detect an interrupted response.
            c.write(b'HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nTransfer-Encoding: chunked\r\nConnection: close\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\n\r\n')
            c.stream(self.chunked(self.status_html(HTML_ROUTES[path])))
            return
        body = body.encode('utf-8')
        mime = 'text/html; charset=utf-8'
        header = ('HTTP/1.1 %s\r\nContent-Type: %s\r\n'
                  'Content-Length: %d\r\nConnection: close\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\n\r\n') % (status,mime,len(body))
        c.write(header.encode())
        c.stream(self.chunks(body))

    def status_html(self, page=1):
        yield (b'<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">'
               b'<style>body{background:#111;color:#b9eaff;font-family:monospace;margin:1em}a{color:#b9eaff}pre{white-space:pre-wrap;overflow-wrap:anywhere}</style><nav>')
        for i in PAGE_ORDER:
            title,html,route=PAGES[i-1]
            yield ('<a href="%s">%s</a> | '%(html,title)).encode()
        yield b'<a href="/lora_send">Send LoRa</a> | <a href="/config">Configuration</a> | <a href="/gnss.json">GNSS JSON</a> | <a href="/sys_perf.json">Performance JSON</a></nav>'
        title,html,route=PAGES[page-1]
        yield ('<h1>%s</h1><pre>'%title).encode()
        content=self.page_text(page)
        for chunk in self.chunks(escape(content).encode()): yield chunk
        yield b'</pre><a href="">Refresh</a>'
        yield (' | <a href="%s">%s</a>'%(route,'CSV' if page==10 else 'JSON')).encode()

    def data_http(self,c,path):
        if self.store is None:
            c.write(b'HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n')
        else:
            # Stream archive plus unsaved ring, without a full-track allocation.
            c.write(b'HTTP/1.1 200 OK\r\nContent-Type: text/csv; charset=utf-8\r\nTransfer-Encoding: chunked\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n')
            c.stream(self.chunked(self.store.csv()))

    def chunked(self, source):
        # If the ring is overwritten during export, no terminating chunk is
        # sent: HTTP clients can detect an incomplete transfer.
        try:
            for chunk in source:
                yield ('%x\r\n'%len(chunk)).encode()+chunk+b'\r\n'
            yield b'0\r\n\r\n'
        finally:
            close=getattr(source,'close',None)
            if close is not None: close()

    def chunks(self,data):
        for i in range(0,len(data),1024): yield data[i:i+1024]

    def directory(self,path,names):
        yield ('<!doctype html><meta charset="utf-8"><title>Index of %s</title><h1>Index of %s</h1><pre><a href="../">../</a>\n' % (escape(path),escape(path))).encode()
        for name in names:
            yield ('<a href="%s%s">%s</a>\n' % (path,escape(name),escape(name))).encode()
        yield b'</pre>'

    def consume(self, c, data):
        if c.kind == 'http':
            c.buf.extend(data)
            raw=bytes(c.buf)
            sep=b'\r\n\r\n' if b'\r\n\r\n' in raw else b'\n\n'
            if sep not in raw:
                if len(raw)>4096: raise OSError('HTTP header too large')
                return
            head,body=raw.split(sep,1)
            if len(head)>4096 or len(body)>4096: raise OSError('HTTP request too large')
            lines=head.split(b'\n'); first=lines[0].split()
            if len(first)<2: raise OSError('bad HTTP request')
            headers={}
            for line in lines[1:]:
                if b':' not in line: raise OSError('bad HTTP header')
                k,v=line.split(b':',1); k=k.strip().lower()
                if k in headers and k in (b'content-length',b'transfer-encoding',b'content-type'): raise OSError('duplicate HTTP header')
                headers[k]=v.strip()
            if b'transfer-encoding' in headers: raise OSError('unsupported transfer encoding')
            length=headers.get(b'content-length',b'0')
            if not length.isdigit() or len(length)>5 or int(length)>4096: raise OSError('invalid HTTP body length')
            n=int(length)
            if first[0]==b'POST' and b'content-length' not in headers: raise OSError('missing content length')
            content_type=headers.get(b'content-type',b'').split(b';',1)[0].strip().lower()
            if first[0]==b'POST':
                path=first[1].split(b'?',1)[0]
                if content_type!=b'application/x-www-form-urlencoded': raise OSError('invalid POST content type')
            if len(body)<n: return
            if len(body)!=n: raise OSError('unexpected HTTP body')
            self.http(c,body,content_type)
            return True
        if c.kind not in ('lora','nmea') or (c.kind == 'nmea' and self.on_nmea is None):
            return
        limit = 250 if c.kind == 'nmea' else self.max_message
        for b in data:
            b = c.telnet_byte(b)
            if b is None:
                continue
            if c.skip_cr_tail:
                c.skip_cr_tail = False
                if b in (0,10):
                    continue
            if b in (10,13):
                c.skip_cr_tail = b == 13
                if c.discard:
                    c.discard = False
                    if c.kind == 'nmea':
                        raise OSError('NMEA command too long')
                    c.write(b'ERR: line too long\r\n')
                elif c.buf:
                    msg = bytes(c.buf)
                    c.buf = bytearray()
                    if c.kind == 'nmea':
                        # Keep the NMEA output stream free of invented ACKs.
                        if not self.on_nmea(msg):
                            raise OSError('GNSS command failed')
                    else:
                        result = self.on_tx(msg)
                        c.write((result+'\r\n').encode())
                continue
            if c.discard:
                continue
            if b in (8,127):
                if c.buf:
                    c.buf.pop()
            elif len(c.buf) >= limit:
                c.buf = bytearray()
                c.discard = True
            elif b >= 32 and b != 255:
                if c.kind == 'nmea' and b >= 127:
                    raise OSError('Non-ASCII GNSS command')
                c.buf.append(b)

    def receive_udp(self, sock, flags):
        # Consume the readiness result directly, at most one datagram per event.
        if flags & (select.POLLERR | select.POLLHUP | getattr(select, 'POLLNVAL', 0)):
            raise OSError('UDP poll error')
        if not flags & select.POLLIN:
            return
        kind = self.udp_kind[sock]
        try:
            data, addr = sock.recvfrom(512)
            if kind == 'ntp':
                received=self.gps.clock.now_us()
                response=ntp_reply(data,received,self.gps)
            else:
                received=now_ns(self.gps)
                response=daytime(received) if kind=='daytime' else time_packet(received)
            if response is not None:
                sock.sendto(response, addr)
        except OSError as e:
            if not would_block(e):
                # Datagram loss or transient routing failure is not fatal.
                pass

    def poll_udp(self, ntp_only=False, other_only=False):
        # Standalone service tests only; shared mode is dispatched by App.run.
        if self.wake_poll is not None:
            return
        groups = ((self.ntp_ready,) if ntp_only else (self.udp_ready,) if other_only
                  else (self.ntp_ready, self.udp_ready))
        for group in groups:
            for event in group.events():
                self.receive_udp(event[0], event[1])

    def owns_tcp(self, sock):
        return sock in self.listener_kind or any(c.sock is sock for c in self.clients)

    def expire(self, now):
        for c in self.clients[:]:
            if c.kind == 'http' and ticks_diff(now,c.created) > 5000:
                self.drop(c)

    def receive_tcp(self, stream, flags):
        errors = select.POLLERR | select.POLLHUP | getattr(select, 'POLLNVAL', 0)
        kind = self.listener_kind.get(stream)
        if kind is not None:
            if flags & errors:
                raise OSError('listener poll error')
            if not flags & select.POLLIN:
                return
            try:
                sock, addr = stream.accept()
            except OSError as e:
                if not would_block(e): raise
                return
            if len(self.clients) >= self.max_clients or (kind=='nmea' and sum(1 for c in self.clients if c.kind==kind)>=4) or (kind=='http' and sum(1 for c in self.clients if c.kind==kind)>=2):
                sock.close()
                return
            # One-shot protocols have no incoming request on the accepted
            # socket: send and close without adding it to the readiness set.
            if kind in ('daytime','time'):
                try:
                    sock.setblocking(False)
                    stamp = now_ns(self.gps)
                    packet = daytime(stamp) if kind=='daytime' else time_packet(stamp)
                    if packet is not None: Client(sock, kind).write(packet)
                except OSError:
                    pass
                finally:
                    sock.close()
                return
            try:
                sock.setblocking(False)
                c = Client(sock, kind)
                self.tcp_ready.register(sock)
            except Exception:
                sock.close()
                raise
            self.clients.append(c)
            try:
                if kind == 'lora':
                    c.write(b'LoRa terminal. Enter a line to TX.\r\n')
            except OSError:
                self.drop(c)
            return
        c = next((c for c in self.clients if c.sock is stream), None)
        if c is None:
            return  # stale event after a broadcast dropped a slow client
        if flags & (select.POLLERR | getattr(select,'POLLNVAL',0)):
            self.drop(c)
            return
        if flags & select.POLLHUP and not flags & select.POLLIN:
            self.drop(c)
            return
        if not flags & select.POLLIN:
            return
        try:
            data = c.sock.recv(512)
        except OSError as e:
            if not would_block(e): self.drop(c)
            return
        if not data:
            self.drop(c)
            return
        try:
            # HTTP returns True after sending its complete response. Streaming
            # services remain connected for further commands and broadcasts.
            if self.consume(c, data):
                self.drop(c)
        except OSError:
            # Includes EAGAIN from writes; never keep an unsent tail.
            self.drop(c)

    def poll_tcp(self):
        if self.wake_poll is not None:
            return
        self.expire(ticks_ms())
        for event in self.tcp_ready.events(stable=True):
            self.receive_tcp(event[0],event[1])

    def poll(self):
        self.poll_udp(); self.poll_tcp()
