"""LMS1xx CoLa A/B framing, DIST1 decoding and fixed-axis projection."""
import socket
import struct
from functools import reduce
from operator import xor
import numpy as np

MAGIC = b'\x02'*4

def frame(data, binary=False):
    if binary:
        return MAGIC + struct.pack('>I', len(data)) + data + bytes([reduce(xor,data,0)])
    return b'\x02'+data+b'\x03'

def packets(chunks):
    buf = bytearray()
    for chunk in chunks:
        buf.extend(chunk)
        while buf:
            if buf[0] != 2:
                raise ValueError("Expected CoLa STX. Check port and input format.")
            if len(buf)<2:
                break
            binary = buf[1]==2
            if binary:
                if len(buf)<8:
                    break
                n = int.from_bytes(buf[4:8],'big')
                if buf[:4]!=MAGIC or not 1<=n<=1048576:
                    raise ValueError("Bad CoLa B header")
                if len(buf)<9+n:
                    break
                payload=bytes(buf[8:8+n])
                if reduce(xor,payload,0)!=buf[8+n]:
                    raise ValueError("CoLa B checksum mismatch")
                del buf[:9+n]
            else:
                end=buf.find(b'\x03')
                if end<0:
                    if len(buf)>1048576:
                        raise ValueError("Oversized CoLa A packet")
                    break
                payload=bytes(buf[1:end])
                del buf[:end+1]
            if payload.startswith(b'sFA'):
                raise ValueError(f'Sensor error {payload!r}')
            if payload.startswith((b'sRA LMDscandata ',b'sSN LMDscandata ')):
                yield payload,binary
    if buf:
        raise ValueError("Truncated telegram")

def request(host,port,binary):
    with socket.create_connection((host,port),timeout=4) as sock:
        stream=packets(iter(lambda:sock.recv(65536),b''))
        while True:
            sock.sendall(frame(b'sRN LMDscandata',binary))
            scan=next(stream,None)
            if scan is None:
                raise ConnectionError('LiDAR closed the connection')
            yield scan

def parse_line(line):
    line=line.strip().replace('<STX>','').replace('<ETX>','').strip()
    if line.startswith(('sRA ','sSN ')):
        return line.encode(),False
    raw=bytes.fromhex(line.replace('0x','').replace('0X',''))
    if raw.startswith(b'\x02'):
        items=list(packets([raw]))
        if len(items)!=1:
            raise ValueError('Expected one complete scan per line')
        return items[0]
    if raw.startswith((b'sRA ', b'sSN ')) and raw.isascii() and b'\0' not in raw:
        return raw,False
    raise ValueError('Use ASCII LMDscandata or complete framed HEX bytes')

def decode(data,binary):
    if binary:
        j=data.find(b'DIST1')
        if j<0 or len(data)<j+21:
            raise ValueError('Missing DIST1 channel')
        scale,offset,start,step,n=struct.unpack_from('>ffiHH',data,j+5)
        raw=np.frombuffer(data,dtype='>u2',count=n,offset=j+21)
    else:
        fields=data.split()
        i=fields.index(b'DIST1')+1
        a,b,start,step,n=[int(v,16) for v in fields[i:i+5]]
        scale,offset=struct.unpack('>ff',struct.pack('>II',a,b))
        if start>=2**31:
            start-=2**32
        raw=np.array([int(v,16) for v in fields[i+5:i+5+n]],dtype=float)
    if not (0<n<=20000 and len(raw)==n and 0<step<=65535 and
            np.isfinite(scale) and scale>0 and np.isfinite(offset)):
        raise ValueError('Invalid or incomplete DIST1 data')
    return (start+step*np.arange(n))/10000, np.where(raw>0,(raw.astype(float)*scale+offset)/1000,0)

def project(scan, height=0, forward=90, limits=(.5,20)):
    """Horizontal LMS111 plane, all coordinates in metres."""
    angles, ranges = decode(*scan)
    valid = (ranges >= limits[0]) & (ranges <= limits[1]) & (ranges > 0)
    theta = np.deg2rad(angles[valid] - forward)
    r = ranges[valid]
    return np.column_stack((r*np.cos(theta), r*np.sin(theta), np.full(len(r), height)))
