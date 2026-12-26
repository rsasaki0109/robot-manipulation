"""Builds moveit.mp4 and moveit.gif from the frames capture.js wrote: each
take at the page's own timing, captioned; MoveIt's hit slowed and held."""
import json, os, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(D, '..', 'features'))
from assemble import caption, still  # noqa: E402  (same captions as the features montage)

INFO = json.load(open(f'{D}/info.json'))


def take(name, title, sub, slow_near=None, hold_s=0.0):
    frames = json.load(open(f'{D}/{name}/frames.json'))
    hit = next((i for i, f in enumerate(frames) if slow_near and slow_near in f['status']), None)
    lst = f'{D}/{name}/list.txt'
    with open(lst, 'w') as fh:
        for i in range(1, len(frames)):
            dur = 1 / 30
            if hit is not None and abs(i - hit) <= 10:
                dur *= 4  # a quarter speed around the hit
            if i == hit:
                dur = hold_s
            fh.write(f"file '{D}/{name}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{D}/{name}/f_{len(frames) - 1:04d}.jpg'\n")
    out = f'{D}/{name}_take.mp4'
    tag = '¼ speed' if hit is not None else None
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-vf', caption(title, sub, 1, tag) + ',fps=30,format=yuv420p',
                    '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', out], check=True)
    return out


m, o = INFO['moveit'], INFO['ours']
depth = 100 * m['first']['contacts'][0]['depth_m']
pieces = [
    still(f'{D}/moveit/f_0020.jpg', 2.5, 'Two MoveIt 2 pains, solved',
          'Thin obstacles stepped over  ·  PLANNING_FAILED with no reason', f'{D}/title.mp4')[0],
    take('moveit', "MoveIt 2's own path, replayed and checked",
         f'6 mm panel, checked at samples: the hand cuts it {depth:.1f} cm (3–5 of 200 queries)',
         'through it', 1.8),
    take('ours', 'robot_manipulation, the same query',
         f'Checked continuously: over the panel, {o["colliding"]} collisions (0 of 200; 1.1–1.6 ms median)'),
    take('why', 'Why it fails, by name',
         'A goal inside the post: which links touch which obstacle, lit red'),
    still(f'{D}/ours/f_{len(json.load(open(f"{D}/ours/frames.json"))) - 1:04d}.jpg', 3,
          'Try it in your browser', 'rsasaki0109.github.io/robot-manipulation  ·  benchmark in the README',
          f'{D}/end.mp4')[0],
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/moveit.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/moveit.mp4', '-vf',
                'fps=12,scale=800:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/moveit.mp4', '-i', pal, '-lavfi',
                'fps=12,scale=800:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/moveit.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/moveit.mp4'], capture_output=True, text=True).stdout.strip()
print('moveit.mp4', dur, 's;', 'moveit.gif', os.path.getsize(f'{D}/moveit.gif') // 1024, 'KiB')
