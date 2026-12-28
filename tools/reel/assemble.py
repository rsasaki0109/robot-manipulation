"""Builds reel.mp4 and reel.gif, the README's opening montage: fast cuts
of what sets this planner apart from MoveIt 2, each with a large caption.

It is cut from what the other videos captured, so capture those first
(see README.md): the frames of tools/moveit, tools/shelves and tools/urdf
(raw page frames), and docs/hand.mp4 and docs/features.mp4. Pages are
cropped to their 3D view; every number shown is one of the README's."""
import json, os, subprocess

D = os.path.dirname(os.path.abspath(__file__))
T = os.path.dirname(D)
DOCS = os.path.join(os.path.dirname(T), 'docs')
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
W, H = 1280, 720
RED, GREEN = '0xf85149', '0x3fb950'

# the 3D view of a page with the side panel (x from 340), 16:9
PANEL = 'crop=940:529:340:{y},scale=1280:720:flags=lanczos'
FULL = 'scale=1280:720'


def esc(t):
    return t.replace('\\', '\\\\').replace(':', '\\:').replace("'", '\u2019').replace('%', '\\%')


def caption(title, sub, tag=None, color=GREEN):
    f = ["drawbox=x=0:y=ih-165:w=iw:h=165:color=0x0d1117@0.82:t=fill"]
    x = 48
    if tag:
        f += [f"drawbox=x=48:y=ih-128:w={22 * len(tag) + 28}:h=40:color={color}@1:t=fill",
              f"drawtext=fontfile={BOLD}:text='{esc(tag)}':x=62:y=h-121:fontsize=26:expansion=none:fontcolor=white"]
        x = 48 + 22 * len(tag) + 28 + 22
    f += [f"drawtext=fontfile={BOLD}:text='{esc(title)}':x={x}:y=h-128:fontsize=40:expansion=none:fontcolor=white",
          f"drawtext=fontfile={FONT}:text='{esc(sub)}':x=48:y=h-66:fontsize=26:expansion=none:fontcolor=0xd0d7de"]
    return ','.join(f)


def encode(inputs, vf, out):
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *inputs, '-vf', vf + ',fps=30,format=yuv420p',
                    '-an', '-c:v', 'libx264', '-crf', '19', '-preset', 'medium', out], check=True)
    return out


def frames(src, out, view, cap, first=1, last=None, speed=1.0, hit=None, hit_speed=0.5, hold=0.0):
    """Page frames tools/<src>/f_*.jpg, first..last, at `speed`; slower
    around frames whose status names `hit`, held `hold` s on the first."""
    fr = json.load(open(f'{T}/{src}/frames.json'))
    last = min(last or len(fr), len(fr))
    hits = [i for i in range(first, last) if hit and hit in fr[i].get('status', '')]
    lst = f'{D}/{out}.txt'
    with open(lst, 'w') as fh:
        for i in range(first, last):
            dur = 1 / 30 / (hit_speed if any(abs(i - h) <= 6 for h in hits) else speed)
            if hits and i == hits[0]:
                dur += hold
            fh.write(f"file '{T}/{src}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{T}/{src}/f_{last - 1:04d}.jpg'\n")
    return encode(['-f', 'concat', '-safe', '0', '-i', lst], f'{view},{cap}', f'{D}/{out}.mp4')


def video(name, out, start, end, cap, speed=1.0, y=92):
    """docs/<name>.mp4 from start to end s, at `speed`, its caption bar cropped off."""
    return encode(['-ss', str(start), '-to', str(end), '-i', f'{DOCS}/{name}.mp4'],
                  f'setpts=PTS/{speed},{PANEL.format(y=y)},{cap}', f'{D}/{out}.mp4')


def card(img, view, secs, title, sub, url, out):
    vf = (f"{view},boxblur=8:2,drawbox=x=0:y=0:w=iw:h=ih:color=0x0d1117@0.62:t=fill,"
          f"drawtext=fontfile={BOLD}:text='{esc(title)}':x=(w-tw)/2:y=h/2-110:fontsize=68:expansion=none:fontcolor=white,"
          f"drawtext=fontfile={BOLD}:text='{esc(sub)}':x=(w-tw)/2:y=h/2-10:fontsize=34:expansion=none:fontcolor={GREEN},"
          f"drawtext=fontfile={FONT}:text='{esc(url)}':x=(w-tw)/2:y=h/2+60:fontsize=26:expansion=none:fontcolor=0xd0d7de")
    return encode(['-loop', '1', '-t', str(secs), '-i', img], vf, f'{D}/{out}.mp4')


pieces = [
    card(f'{T}/moveit/ours/f_0090.jpg', PANEL.format(y=60), 2.2, 'robot_manipulation',
         "MoveIt 2's pains, solved", 'A motion planner in Rust  ·  in the browser  ·  as a MoveIt 2 plugin', 'p00'),
    frames('moveit/moveit', 'p01', PANEL.format(y=60),
           caption('Steps through a 6 mm panel', 'OMPL checks edges at samples: 2–5% of its paths collide', 'MoveIt 2', RED),
           first=60, last=190, speed=2, hit='through it', hit_speed=0.4, hold=0.6),
    frames('moveit/ours', 'p02', PANEL.format(y=60),
           caption('Goes over it', 'Every edge checked continuously: 0 collisions, median 1.2 ms', 'ours'),
           speed=2),
    frames('shelves/moveit', 'p03', FULL,
           caption('Up through a shelf board', 'SO-101 from its URDF: 15–19% of its shelf paths collide', 'MoveIt 2', RED),
           first=50, last=150, speed=1.6, hit='through the shelf', hit_speed=0.4, hold=0.5),
    frames('shelves/ours', 'p04', FULL,
           caption('Out from under the board first', '0 of 100 collide, planned in the browser', 'ours'),
           speed=2),
    video('hand', 'p05', 7.6, 12.2,
          caption('Plans around where a hand will be', 'Its forecast, not a frozen scene: there 1.8 s sooner than waiting', 'ours'),
          speed=1.3),
    frames('moveit/why', 'p06', PANEL.format(y=60),
           caption('Says why a plan fails', 'Not PLANNING_FAILED: links 6 and 7 into the post, lit red', 'ours'),
           speed=1.4),
    frames('urdf/so101', 'p07', PANEL.format(y=60),
           caption('Any arm from its URDF', 'Drop the folder in the browser: no SRDF, no config package', 'ours'),
           first=20, speed=1.8),
    video('features', 'p08', 17.5, 31.0,
          caption('Probes before it grasps', 'Active manipulation: touches, hefts, then grasps the heavy end', 'ours'),
          speed=3.2),
    video('features', 'p09', 45.0, 66.5,
          caption('Two arms lay a towel flat', 'Cloth simulated live, at a real cell’s pace', 'ours'),
          speed=5.0),
    card(f'{T}/shelves/ours/f_0130.jpg', FULL, 3.2, 'Median 1.2 ms, 0 collisions',
         'Drop-in MoveIt 2 plugin: about 8× quicker than OMPL',
         'rsasaki0109.github.io/robot-manipulation', 'p10'),
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/reel.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-vf',
                'fps=10,scale=720:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-i', pal, '-lavfi',
                'fps=10,scale=720:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/reel.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/reel.mp4'], capture_output=True, text=True).stdout.strip()
print('reel.mp4', dur, 's;', 'reel.gif', os.path.getsize(f'{D}/reel.gif') // 1024, 'KiB')
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '9', '-i', f'{D}/reel.mp4', '-frames:v', '1',
                f'{D}/reel.png'], check=True)
