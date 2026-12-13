"""Small server-rendered forms; local validation, no external assets, no secret echo."""
import os, binascii, json
from webconfig import FIELDS, read, save


def escape(s):
    return str(s).replace('&','&amp;').replace('<','&lt;').replace('>','&gt;').replace('"','&quot;').replace("'",'&#39;')


def decode_value(raw):
    out=bytearray(); i=0
    while i<len(raw):
        x=raw[i]; i+=1
        if x==43: out.append(32)
        elif x==37:
            if i+2>len(raw) or any(b not in b'0123456789abcdefABCDEF' for b in raw[i:i+2]): raise ValueError('bad percent escape')
            out.append(int(raw[i:i+2],16)); i+=2
        else: out.append(x)
    return bytes(out).decode('utf-8')


def parse_form(raw):
    fields={}
    for item in raw.split(b'&'):
        if b'=' not in item: raise ValueError('invalid form')
        k,v=item.split(b'=',1); k=decode_value(k)
        if k in fields or len(fields)>=40: raise ValueError('duplicate or too many fields')
        fields[k]=decode_value(v)
    return fields


NAV='<nav><a href="/">Status</a> | <a href="/send">Send LoRa</a> | <a href="/config">Configuration</a> | <a href="/data/">RAM data</a></nav>'


def page(title,body):
    return ('<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">'
            '<title>'+escape(title)+'</title><style>body{background:#111;color:#b9eaff;font-family:monospace;margin:1em;max-width:54em}'
            'a{color:#b9eaff}nav{margin-bottom:1.5em}h1{font-size:1.4em}label{display:block;margin:.8em 0}input:not([type=checkbox]),select{display:block;box-sizing:border-box;width:100%;max-width:36em;padding:.5em;background:#222;color:#eee;border:1px solid #678;font:inherit}'
            'button{padding:.6em 1em;font:inherit}fieldset{border:1px solid #456;margin:1em 0}pre{white-space:pre-wrap;overflow-wrap:anywhere}</style></head><body>'+NAV+'<h1>'+escape(title)+'</h1>'+body+'</body></html>')


class WebUI:
    def __init__(self, app, config, path='/frd-settings.json'):
        self.app,self.config,self.path=app,config,path
        self.token=binascii.hexlify(os.urandom(16)).decode()

    def hidden(self):
        return '<input type="hidden" name="token" value="'+self.token+'">'

    def send_page(self,notice=''):
        lo,hi=self.app.web_power_bounds()
        def field(name,title,value,low,high):
            return ('<label>%s (%d..%d)<input type="text" name="%s" value="%s" required inputmode="%s" pattern="-?[0-9]+" data-min="%d" data-max="%d" autocomplete="off"></label>'
                    %(title,low,high,name,escape(value),'text' if low<0 else 'numeric',low,high))
        c=self.config
        encrypt=('<label><input type="checkbox" name="encrypt" value="1" checked> Encrypt (AES-SIV)</label>' if self.app.beacon.encrypted else '')
        validation=('<script>for(const e of document.querySelectorAll("input[data-min]")){const check=()=>{const v=Number(e.value);e.setCustomValidity(/^-?[0-9]+$/.test(e.value)&&Number.isInteger(v)&&v>=Number(e.dataset.min)&&v<=Number(e.dataset.max)?"":"Enter an integer from "+e.dataset.min+" to "+e.dataset.max);};e.addEventListener("input",check);check();}</script>')
        enabled=bool(self.app.radio and not self.app.tx_power_error and c.LORA_TX_ENABLED)
        return page('Send LoRa', ('<p>'+escape(notice)+'</p>' if notice else '')+
                    '<form method="post" action="/send">'+self.hidden()+
                    '<label>Message (printable ASCII)<input type="text" name="message" required maxlength="%d" pattern="[ -~]+" autocomplete="off"></label>'%c.MAX_MESSAGE+
                    field('netid','NETID',c.LORA_NETID,0,255)+field('addr','ADDR',c.LORA_ADDR,0,65535)+field('pwr','TX power (nominal connector dBm)',c.LORA_PWR,lo,hi)+encrypt+
                    '<button type="submit"'+(' disabled' if not enabled else '')+'>Send</button></form>'+validation+
                    '<p>TX started does not mean delivered. No automatic duty-cycle or ERP limit: operator responsible for lawful RF operation.</p><h2>Recent LoRa messages</h2><pre>'+escape(self.app.page_text(3))+'</pre>')

    def config_page(self,notice=''):
        if not getattr(self.config,'WEB_CONFIG_ENABLED',True): return page('Configuration','<p>Disabled in config.py.</p>')
        values=read(self.config,self.path)
        fields=[]
        for k,title,kind in FIELDS:
            v=values[k]
            if kind=='secret':
                field='<input type="password" name="%s" maxlength="256" autocomplete="new-password" placeholder="%s">'%(k,'Configured; blank keeps it' if v else 'Not configured')
                field+='</label><label><input type="checkbox" name="%s_clear" value="1"> Clear %s'%(k,escape(title))
            elif kind=='bool':
                field='<select name="%s"><option value="1"%s>Yes</option><option value="0"%s>No</option></select>'%(k,' selected' if v else '',' selected' if not v else '')
            else:
                field='<input name="%s" value="%s"%s>'%(k,escape(v),'' if kind=='ip' else ' required')
            fields.append('<label>'+escape(title)+field+'</label>')
        return page('Configuration',('<p>'+escape(notice)+'</p>' if notice else '')+
                    '<p>Save settings for the next application start. No automatic reboot. Blank passwords keep the current value. Technician mode: RF parameters are not checked against regulatory allocations; the operator is responsible for compliance.</p>'+
                    '<form method="post" action="/config">'+self.hidden()+''.join(fields)+'<button type="submit">Save configuration</button></form>'+
                    '<p>Trusted LAN only. HTTP is not encrypted. Board profile, pins, RF calibration, ports and paths remain in config.py.</p>')

    def send_fields(self,fields,query,json_send):
        # URI options and body options are equivalent; reject duplicate values.
        if query:
            q=parse_form(query)
            if any(k not in ('netid','addr','pwr') or k in fields for k in q):
                raise ValueError('invalid or duplicate URI option')
            fields.update(q)
        if any(k not in ('token','message','netid','addr','pwr','encrypt') for k in fields):
            raise ValueError('invalid send field')
        if not isinstance(fields.get('message'),str): raise ValueError('invalid message')
        enc=fields.get('encrypt',False if json_send else '0')
        if json_send:
            if type(enc) not in (int,bool) or enc not in (0,1): raise ValueError('invalid encrypt')
        elif enc not in ('0','1'): raise ValueError('invalid encrypt')
        opts=[]
        lo,hi=self.app.web_power_bounds()
        for k,low,high in (('netid',0,255),('addr',0,65535),('pwr',lo,hi)):
            if k not in fields:
                opts.append(None); continue
            v=fields[k]
            if isinstance(v,str) and (not json_send or (query and k in q)):
                digits=v[1:] if v.startswith('-') else v
                if not digits or len(digits)>5 or any(ch not in '0123456789' for ch in digits): raise ValueError(k)
                v=int(v)
            if type(v) is not int or not low<=v<=high: raise ValueError(k)
            opts.append(v)
        return self.app.web_send(fields['message'].encode('utf-8'),bool(enc) if json_send else enc=='1',*opts)

    def handle(self,method,path,body,content_type=b'application/x-www-form-urlencoded',query=b''):
        if method==b'GET':
            return '200 OK',self.send_page() if path==b'/send' else self.config_page()
        if path==b'/config' and not getattr(self.config,'WEB_CONFIG_ENABLED',True): return '403 Forbidden',page('Configuration','Disabled')
        json_send = path==b'/send' and content_type==b'application/json'
        try:
            if json_send:
                fields=json.loads(body.decode('utf-8'))
                if not isinstance(fields,dict) or 'token' in fields: raise ValueError('invalid send JSON fields')
            else:
                fields=parse_form(body)
                if (path!=b'/send' or 'token' in fields) and fields.get('token')!=self.token: return '403 Forbidden',page('Forbidden','Invalid form token; reload the page.')
            if path==b'/send':
                result=self.send_fields(fields,query,json_send)
                ok=result=='OK: TX started'
                status='200 OK' if ok else '409 Conflict'
                return status,json.dumps({'ok':ok,'result':result}) if json_send else self.send_page(result)
            save(self.config,fields,self.path)
            return '200 OK',self.config_page('Saved. Restart the application to apply settings.')
        except (ValueError,KeyError,UnicodeError,OverflowError,TypeError):
            if json_send: return '400 Bad Request',json.dumps({'ok':False,'result':'ERR: invalid send request'})
            return '400 Bad Request',page('Invalid request','Check message, NETID, ADDR and board power range.')
        except OSError:
            if json_send: return '500 Internal Server Error',json.dumps({'ok':False,'result':'ERR: radio service unavailable'})
            return '500 Internal Server Error',page('Error','Settings could not be read or saved.')
