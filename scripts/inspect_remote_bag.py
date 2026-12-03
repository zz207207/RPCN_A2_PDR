#!/usr/bin/env python
"""Inspect a ROS1 bag on a WebDAV/HTTP share WITHOUT downloading it (HTTP Range: header + index tail only).
Prints topics, types, message counts and start/end time. Usage: inspect_remote_bag.py <url> <user>"""
import sys, struct, subprocess, collections

def rng(url, user, a, b):
    return subprocess.run(['curl', '-s', '-u', f'{user}:', '-r', f'{a}-{b}', url], capture_output=True, check=True).stdout

def records(buf):
    i = 0
    while i + 4 <= len(buf):
        hl = struct.unpack('<I', buf[i:i+4])[0]; i += 4
        h = buf[i:i+hl]; i += hl
        dl = struct.unpack('<I', buf[i:i+4])[0]; i += 4
        d = buf[i:i+dl]; i += dl
        f = {}; j = 0
        while j < len(h):
            n = struct.unpack('<I', h[j:j+4])[0]; j += 4
            k, _, v = h[j:j+n].partition(b'='); j += n
            f[k.decode()] = v
        yield f, d

def main(url, user, size):
    head = rng(url, user, 0, 8191)
    assert head.startswith(b'#ROSBAG V2.0\n'), head[:20]
    f, _ = next(records(head[13:]))
    idx, nconn, nchunk = struct.unpack('<q', f['index_pos'])[0], struct.unpack('<I', f['conn_count'])[0], struct.unpack('<I', f['chunk_count'])[0]
    tail = rng(url, user, idx, size - 1)
    conns, counts, t0, t1 = {}, collections.Counter(), None, None
    for f, d in records(tail):
        op = f['op'][0]
        if op == 7:
            cid = struct.unpack('<I', f['conn'])[0]
            _, _, hd = d, 0, d
            ch = {}; j = 0
            while j < len(d):
                n = struct.unpack('<I', d[j:j+4])[0]; j += 4
                k, _, v = d[j:j+n].partition(b'='); j += n; ch[k.decode()] = v
            conns[cid] = (f['topic'].decode(), ch.get('type', b'').decode(), ch.get('md5sum', b'').decode())
        elif op == 6:
            s = struct.unpack('<II', f['start_time']); e = struct.unpack('<II', f['end_time'])
            s = s[0] + s[1] * 1e-9; e = e[0] + e[1] * 1e-9
            t0 = s if t0 is None else min(t0, s); t1 = e if t1 is None else max(t1, e)
            for k in range(struct.unpack('<I', f['count'])[0]):
                c, n = struct.unpack('<II', d[8*k:8*k+8]); counts[c] += n
    print(f'{url.split("/public.php/webdav/")[-1]} size={size} chunks={nchunk} connections={nconn} duration={t1-t0:.2f}s start_epoch={t0:.3f}')
    for c, (t, ty, md5) in sorted(conns.items(), key=lambda x: x[1][0]):
        print(f'   {t:40s} {ty:36s} n={counts[c]}')

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], int(sys.argv[3]))
