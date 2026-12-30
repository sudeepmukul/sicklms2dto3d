"""LMS111 desktop mapper. Run python mapper.py --help."""
import argparse
from pathlib import Path
import queue
import threading
import time
import numpy as np
import sick

def demo(config):
    # Synthetic horizontal cross sections of a room and a low cabinet.
    a=np.deg2rad(np.arange(-135,135.01,.5))
    x,y=np.cos(a),np.sin(a)
    with np.errstate(divide='ignore',invalid='ignore'):
        walls=np.minimum(np.where(x>0,4/x,-3/x),3/np.abs(y))
        for i in range(71):
            h = config.height + i*config.step_cm/100
            d=walls.copy()
            if h<config.height+0.55:
                near=np.maximum(1.6/x,0.45/y)
                far=np.minimum(2.6/x,1.65/y)
                d=np.where((x>0)&(y>0)&(near<=far),near,d)
            values=' '.join(f'{round(r*1000):X}' for r in d)
            data='sRA LMDscandata 1 1 1 0 0 1 1 0 0 0 0 0 0 0 9C4 0 0 1 DIST1 3F800000 0 FFF92230 1388 21D '+values+' 0 0 0 0 0 0'
            yield 0,h,(data.encode(),False)

def acquire(a, q, stop):
    """Wait for physical positioning before requesting a fresh scan."""
    log = None
    try:
        if a.record:
            log = open(a.record, 'x', encoding='ascii')
        replay = None
        if a.replay:
            def records():
                with open(a.replay, encoding='utf-8-sig') as f:
                    for line in f:
                        if not line.strip() or line.lstrip().startswith('#'):
                            continue
                        tilt, height, raw = line.split('|', 2)
                        if float(tilt) != 0:
                            raise ValueError('Use only horizontal height logs')
                        yield float(height), sick.parse_line(raw)
            replay = records()
        if a.demo:
            replay = ((a.height+i*a.step_cm/100, scan)
                      for i,(_,_,scan) in enumerate(demo(a)))
        i = 0
        while not stop.is_set():
            if replay is not None:
                item = next(replay, None)
                if item is None:
                    break
                height, scan = item
                if not np.isfinite(height):
                    raise ValueError('Invalid height')
                points = sick.project(scan, height, a.forward, a.range)
                if not len(points):
                    continue
            else:
                height = a.height + i*a.step_cm/100
                action = input(f'Layer {i+1} | Z = {height*100:.2f} cm | Enter to capture, q to finish > ').strip().lower()
                if action == 'q':
                    break
                if action:
                    print('Press Enter alone to capture at the displayed height.')
                    continue
                stream = sick.request(a.host, a.port or (2112 if a.binary else 2111), a.binary)
                try:
                    scan = next(stream)
                    points = sick.project(scan, height, a.forward, a.range)
                    if not len(points):
                        raise ValueError('No valid distances in range')
                except (OSError, ValueError, StopIteration, OverflowError) as exc:
                    print(f'Capture failed ({exc}). Keep the same height and retry.')
                    continue
                finally:
                    stream.close()
            if log:
                print(f'0|{height}|{sick.frame(*scan).hex()}', file=log, flush=True)
            q.put((height, points))
            i += 1
            print(f'Captured {len(points)} points at {height*100:.2f} cm.', flush=True)
            if a.count and i >= a.count:
                break
            if replay is not None and not a.headless:
                time.sleep(.06)
    except Exception as exc:
        q.put(exc)
    finally:
        if log:
            log.close()
        q.put(None)

def colors(p):
    t=(p[:,2]-p[:,2].min())/max(np.ptp(p[:,2]),.02)
    return np.column_stack((.12+.85*t**2,.56+.4*np.sin(np.pi*t),1-.85*t))

def save(path,p):
    if not len(p):
        raise ValueError('No valid points to save. Check DIST1 and range limits.')
    rgb=np.rint(colors(p)*255).astype(int)
    with open(path,'w',encoding='ascii') as f:
        f.write(f'ply\nformat ascii 1.0\nelement vertex {len(p)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
        np.savetxt(f,np.column_stack((p,rgb)),fmt='%.6f %.6f %.6f %d %d %d')
    print(f'Saved {len(p):,} points to {Path(path).resolve()}')

def run(a):
    layers={}
    q=queue.Queue(8)
    stop=threading.Event()
    def combined():
        return np.vstack(list(layers.values())) if layers else np.empty((0,3))
    vis=None
    if not a.headless:
        import open3d as o
        vis=o.visualization.VisualizerWithKeyCallback()
        if not vis.create_window('LMS111  |  S save   F fit   Q exit',1100,720):
            raise RuntimeError('Open3D needs a desktop with OpenGL. Try --headless.')
        cloud=o.geometry.PointCloud()
        opt=vis.get_render_option()
        opt.background_color=np.array([.025,.045,.075])
        opt.point_size=3.5
        vis.add_geometry(o.geometry.TriangleMesh.create_coordinate_frame(size=.5))
        def snapshot(v):
            if layers:
                save(a.output,combined())
            return False
        def fit(v):
            v.reset_view_point(True)
            view=v.get_view_control()
            view.set_front([-.7,-.8,.85])
            view.set_up([0,0,1])
            view.set_zoom(.7)
            return False
        vis.register_key_callback(ord('S'),snapshot)
        vis.register_key_callback(ord('F'),fit)
    threading.Thread(target=acquire,args=(a,q,stop),daemon=True).start()
    added=done=False
    try:
        while vis is None or vis.poll_events():
            if done:
                time.sleep(.02)
                continue
            try:
                event=q.get(timeout=.015)
            except queue.Empty:
                continue
            if isinstance(event,Exception):
                raise event
            if event is None:
                if not layers:
                    print('No scans captured.')
                    break
                save(a.output,combined())
                done=True
                if vis is None:
                    break
                fit(vis)
                vis.update_renderer()
                continue
            key,p=event
            if not len(p):
                print('Empty scan, retaining last valid display.')
                continue
            layers[key]=p
            if vis is not None:
                points=combined()
                cloud.points=o.utility.Vector3dVector(points)
                cloud.colors=o.utility.Vector3dVector(colors(points))
                if not added:
                    vis.add_geometry(cloud)
                    fit(vis)
                    added=True
                else:
                    vis.update_geometry(cloud)
                vis.update_renderer()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if vis is not None:
            vis.destroy_window()
        if layers and not done:
            save(a.output,combined())

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    src=parser.add_mutually_exclusive_group(required=True)
    src.add_argument('--demo',action='store_true')
    src.add_argument('--host',help='Scanner IPv4 address')
    src.add_argument('--replay',help='Text file of telegrams or recorded HEX')
    parser.add_argument('--port',type=int)
    parser.add_argument('--binary',action='store_true',help='Use CoLa B for live requests')
    parser.add_argument('--manual', action='store_true', help='Live acquisition already waits for Enter')
    parser.add_argument('--step-cm',type=float,default=2,help='Physical lift in cm between scans')
    parser.add_argument('--height',type=float,default=0)
    parser.add_argument('--forward',type=float,default=90,help='Telegram angle corresponding to forward')
    
    parser.add_argument('--range',type=float,nargs=2,default=(.5,20))
    parser.add_argument('--record',help='Create a new replay log')
    parser.add_argument('--output',default='height_map.ply')
    parser.add_argument('--count',type=int,default=0,help='Finish after N scans')
    parser.add_argument('--headless',action='store_true',help='No GUI or Open3D dependency')
    a=parser.parse_args()
    if not np.isfinite([a.height,a.step_cm,a.forward,*a.range]).all() or a.step_cm<=0 or not 0<=a.range[0]<a.range[1]:
        parser.error('Check height, step and distance limits')
    if a.manual and not a.host:
        parser.error('--manual needs --host')
    paths=[Path(x).resolve() for x in (a.output,a.record,a.replay) if x]
    if len(paths)!=len(set(paths)) or Path(a.output).suffix.lower()!='.ply':
        parser.error('Use distinct paths and a .ply output')
    try:
        run(a)
    except Exception as e:
        raise SystemExit(f'{type(e).__name__}: {e}') from e

if __name__=='__main__':
    main()
