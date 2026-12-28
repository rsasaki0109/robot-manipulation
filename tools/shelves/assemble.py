"""Builds shelves.mp4 and shelves.gif from the frames capture.js wrote:
MoveIt 2's path slowed around where it goes through the board, then this
crate's path for the same query, each captioned, between a title and an
end card."""
import json, os, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(D, '..', 'features'))
from assemble import BOLD, FONT, esc, still  # noqa: E402  (same type as the features montage)

INFO = json.load(open(f'{D}/info.json'))
Q = json.load(open(f'{D}/query.json'))


def caption(title, sub):
    return ','.join([
        "drawbox=x=0:y=0:w=iw:h=92:color=0x0d1117@0.78:t=fill",
        f"drawtext=fontfile={BOLD}:text='{esc(title)}':x=28:y=14:fontsize=30:expansion=none:fontcolor=white",
        f"drawtext=fontfile={FONT}:text='{esc(sub)}':x=28:y=56:fontsize=19:expansion=none:fontcolor=0xd0d7de",
    ])


def take(name, title, sub, slow_near=None):
    frames = json.load(open(f'{D}/{name}/frames.json'))
    hits = [i for i, f in enumerate(frames) if slow_near and slow_near in f['status']]
    lst = f'{D}/{name}/list.txt'
    with open(lst, 'w') as fh:
        for i in range(1, len(frames)):
            dur = 1 / 30
            if hits and hits[0] - 8 <= i <= hits[-1] + 8:
                dur *= 3  # a third of the speed through the board
            fh.write(f"file '{D}/{name}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{D}/{name}/f_{len(frames) - 1:04d}.jpg'\n")
    out = f'{D}/{name}_take.mp4'
    if hits:
        sub += '  (⅓ speed)'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-vf', caption(title, sub) + ',fps=30,format=yuv420p',
                    '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', out], check=True)
    return out


b = Q['boxes'][0]
thick_mm = 1000 * (b['max'][2] - b['min'][2])
hit, states = Q['moveit_colliding_states']
o = INFO['ours']
last_ours = len(json.load(open(f'{D}/ours/frames.json'))) - 1
pieces = [
    still(f'{D}/moveit/f_0001.jpg', 2.5, 'MoveIt 2 through a shelf',
          f'SO-101 from its URDF  ·  three boards {thick_mm:.0f} mm thick  ·  one query', f'{D}/title.mp4')[0],
    take('moveit', "MoveIt 2's own path, replayed and checked",
         f"Its sampled check misses the top board  ·  MoveIt's own check: {hit} of {states} states collide",
         'through the shelf'),
    take('ours', 'robot_manipulation, the same query',
         f'Checked continuously: out from under the board first, {o["colliding"]} collisions  ·  '
         f'planned in {o["ms"]:.0f} ms in the browser'),
    still(f'{D}/ours/f_{last_ours:04d}.jpg', 3.5, '100 shelf queries, two runs each',
          'Collision-free paths: MoveIt 2 76 and 77  ·  robot_manipulation 100 and 100', f'{D}/end.mp4')[0],
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/shelves.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/shelves.mp4', '-vf',
                'fps=12,scale=800:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/shelves.mp4', '-i', pal, '-lavfi',
                'fps=12,scale=800:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/shelves.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/shelves.mp4'], capture_output=True, text=True).stdout.strip()
print('shelves.mp4', dur, 's;', 'shelves.gif', os.path.getsize(f'{D}/shelves.gif') // 1024, 'KiB')
