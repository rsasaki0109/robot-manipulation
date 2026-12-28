"""Builds pains.mp4 and pains.gif, the README's "MoveIt 2's pains,
measured" in 30-odd seconds, from the frames that tools/moveit,
tools/shelves and tools/urdf captured (run their capture.js first): each
pain as a card, then MoveIt 2's own trajectory and this crate's for the
same query, replayed and checked in the page. Every number is one of the
README's."""
import json, os, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))
T = os.path.dirname(D)
sys.path.insert(0, os.path.join(T, 'features'))
from assemble import BOLD, FONT, esc, still  # noqa: E402  (same type as the other videos)

RED, GREEN, GREY = '0xff7b72', '0x7ee787', '0xd0d7de'


def caption(title, sub, color):
    return ','.join([
        "drawbox=x=0:y=0:w=iw:h=92:color=0x0d1117@0.80:t=fill",
        f"drawtext=fontfile={BOLD}:text='{esc(title)}':x=28:y=14:fontsize=30:expansion=none:fontcolor={color}",
        f"drawtext=fontfile={FONT}:text='{esc(sub)}':x=28:y=56:fontsize=19:expansion=none:fontcolor={GREY}",
    ])


def take(src, out, title, sub, color, first=1, last=None, speed=1.0, hit=None, slow=0.25, hold=0.0,
         moving_slow=None):
    """Frames first..last of tools/<src> at `speed`; around frames whose
    status contains `hit`, at `slow` and held `hold` s on the first."""
    frames = json.load(open(f'{T}/{src}/frames.json'))
    last = min(last or len(frames), len(frames))
    hits = [i for i in range(first, last) if hit and hit in frames[i].get('status', '')]
    lst = f'{D}/{out}.txt'
    with open(lst, 'w') as fh:
        for i in range(first, last):
            dur = 1 / 30 / speed
            if any(abs(i - h) <= 8 for h in hits):
                dur = 1 / 30 / slow
            if moving_slow and frames[i].get('moving'):
                dur = 1 / 30 / moving_slow
            if hits and i == hits[0]:
                dur += hold
            fh.write(f"file '{T}/{src}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{T}/{src}/f_{last - 1:04d}.jpg'\n")
    p = f'{D}/{out}.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-vf', caption(title, sub, color) + ',fps=30,format=yuv420p',
                    '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', p], check=True)
    return p


def card(img, secs, title, sub, out):
    return still(f'{T}/{img}', secs, title, sub, f'{D}/{out}.mp4')[0]


thin = json.load(open(f'{T}/moveit/info.json'))
depth_cm = 100 * thin['moveit']['first']['contacts'][0]['depth_m']
pieces = [
    card('moveit/moveit/f_0020.jpg', 2.5, "MoveIt 2's pains, measured",
         'Against robot_manipulation, on the same queries, checked by MoveIt itself', 'c0'),
    # 1. paths through thin obstacles
    card('moveit/moveit/f_0100.jpg', 2.2, '1. Paths through thin obstacles',
         'OMPL checks an edge at samples: an arm can step over a board between two', 'c1'),
    take('moveit/moveit', 't1', "MoveIt 2's own trajectory: through a 6 mm panel",
         f'The hand cuts it {depth_cm:.1f} cm  ·  2–5% of the Panda\u2019s paths  (slowed at the hit)',
         RED, last=200, speed=2, hit='through it', hold=1.0),
    take('moveit/ours', 't2', 'robot_manipulation: over it',
         'Each edge checked continuously  ·  0 of 200, median 1.1–1.6 ms', GREEN, speed=1.5),
    take('shelves/moveit', 't3', 'MoveIt 2 on the SO-101: up through a shelf board',
         '15–19% of its paths on these shelves  (slowed at the hit)', RED,
         last=170, speed=2, hit='through the shelf', slow=0.33, hold=0.7),
    take('shelves/ours', 't4', 'robot_manipulation: out from under the board first',
         '0 of 100, twice  ·  planned in the browser', GREEN, speed=1.5),
    # 2. the knob
    card('shelves/ours/f_0130.jpg', 3.2, "2. MoveIt's fix: check 5–10× finer",
         'Then 15–250× slower than robot_manipulation, and still about 1 path in 100', 'c2'),
    # 3. PLANNING_FAILED
    card('moveit/why/f_0005.jpg', 2.0, '3. PLANNING_FAILED, and no reason', 'Here: what is in the way, by name',
         'c3'),
    take('moveit/why', 't5', 'robot_manipulation: why the plan fails',
         'A goal inside the post: links 6 and 7 into obstacle 1, lit red', GREEN),
    # 4. setup
    card('urdf/so101/f_0060.jpg', 2.2, '4. ROS 2, 41 config files, colcon',
         'Here: a URDF, in Rust or in the browser', 'c4'),
    take('urdf/so101', 't6', 'robot_manipulation: the SO-101 from its folder, nothing else',
         'No SRDF, no MoveIt config  ·  meshes read and split  ·  plans in a few ms', GREEN,
         speed=1.5, moving_slow=0.5),
    card('shelves/ours/f_0130.jpg', 3.0, 'Median 0.8–4.3 ms, against 7–37 ms',
         'Panda, SO-101, X2  ·  method and tables in the README', 'c5'),
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/pains.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/pains.mp4', '-vf',
                'fps=10,scale=720:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/pains.mp4', '-i', pal, '-lavfi',
                'fps=10,scale=720:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/pains.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/pains.mp4'], capture_output=True, text=True).stdout.strip()
print('pains.mp4', dur, 's;', 'pains.gif', os.path.getsize(f'{D}/pains.gif') // 1024, 'KiB')
