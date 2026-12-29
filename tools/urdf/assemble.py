"""Builds urdf.mp4 and urdf.gif from the frames capture.js wrote: a title,
the SO-101 and the G1 takes captioned (their moves at half speed: they last
a few tenths of a second at the URDFs' own joint speeds), and a closing card."""
import json, os, re, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(D, '..', 'features'))
from assemble import caption, still  # noqa: E402  (same captions as the features montage)

INFO = json.load(open(f'{D}/info.json'))


def take(name, title, sub, slow=0.5):
    frames = json.load(open(f'{D}/{name}/frames.json'))
    lst = f'{D}/{name}/list.txt'
    with open(lst, 'w') as fh:
        for i in range(1, len(frames)):
            dur = 1 / 30 / (slow if frames[i]['moving'] else 1)
            fh.write(f"file '{D}/{name}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{D}/{name}/f_{len(frames) - 1:04d}.jpg'\n")
    out = f'{D}/{name}_take.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-vf', caption(title, sub, 1, 'moves at ½ speed') + ',fps=30,format=yuv420p',
                    '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', out], check=True)
    return out


def pieces(stats):
    return int(re.search(r'collision(\d+) convex pieces', stats).group(1))


def ms(plans):
    v = sorted(float(re.search(r'in ([\d.]+) ms', p).group(1)) for p in plans)
    return f'{v[0]:g}–{v[-1]:g} ms'


def loaded(stats):
    return float(re.search(r'loaded in(\d+) ms', stats).group(1)) / 1000


s, g = INFO['so101'], INFO['g1']
pieces = [
    still(f'{D}/so101/f_0060.jpg', 2.5, 'Any arm, from its URDF',
          'Drop the folder  ·  no SRDF, no MoveIt config package  ·  in the browser', f'{D}/title.mp4')[0],
    take('so101', 'SO-101 (LeRobot): its folder, nothing else',
         f'Meshes in {pieces(s["stats"])} convex pieces · loaded {loaded(s["stats"]):.1f} s · plans {ms(s["plans"])}'),
    take('g1', 'Unitree G1: the arm named',
         f'Base and tip typed in · loaded {loaded(g["stats"]):.1f} s · plans {ms(g["plans"])}'),
    still(f'{D}/g1/f_{len(json.load(open(f"{D}/g1/frames.json"))) - 1:04d}.jpg', 3,
          'Drop your robot', 'rsasaki0109.github.io/robot-manipulation/urdf.html  ·  files stay in your browser',
          f'{D}/end.mp4')[0],
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/urdf.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/urdf.mp4', '-vf',
                'fps=12,scale=800:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/urdf.mp4', '-i', pal, '-lavfi',
                'fps=12,scale=800:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/urdf.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/urdf.mp4'], capture_output=True, text=True).stdout.strip()
print('urdf.mp4', dur, 's;', 'urdf.gif', os.path.getsize(f'{D}/urdf.gif') // 1024, 'KiB')
