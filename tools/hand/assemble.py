"""Builds hand.mp4 and hand.gif from the frames capture.js wrote: each take
at the page's own timing, captioned, the blind take held where it hits."""
import json, os, re, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(D, '..', 'features'))
from assemble import caption, still  # noqa: E402  (same captions as the features montage)


def stat(name, key):
    lines = [l.strip() for l in open(f'{D}/{name}/stats.txt').read().split('\n') if l.strip()]
    pairs = dict(re.split(r'\t', l, maxsplit=1) for l in lines if '\t' in l)
    if not pairs:
        pairs = dict(zip(lines[::2], lines[1::2]))
    return pairs.get(key, '')


def take(name, title, sub, hold_status=None, hold_s=0.0):
    frames = json.load(open(f'{D}/{name}/frames.json'))
    # up to a little after the motion ends (then the page puts the hand
    # back and the goal's handles return)
    end = next((i for i in range(3, len(frames)) if not frames[i]['status']), len(frames))
    frames = frames[:min(len(frames), end + 2)]
    lst = f'{D}/{name}/list.txt'
    held = False
    with open(lst, 'w') as fh:
        for i in range(1, len(frames)):
            nxt = frames[i + 1]['t'] if i + 1 < len(frames) else frames[i]['t'] + 1 / 30
            dur = max(nxt - frames[i]['t'], 1 / 30)
            if hold_status and not held and frames[i]['status'].startswith(hold_status):
                dur, held = hold_s, True
            fh.write(f"file '{D}/{name}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{D}/{name}/f_{len(frames) - 1:04d}.jpg'\n")
    out = f'{D}/{name}.mp4'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                    '-vf', caption(title, sub, 1) + ',fps=30,format=yuv420p',
                    '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', out], check=True)
    return out


hit = stat('blind', 'planned blind to it')
pieces = [
    still(f'{D}/around/f_0060.jpg', 2.5, 'A hand in the way',
          'The same query three ways: blind, waiting, going around', f'{D}/title.mp4')[0],
    take('blind', 'Planned blind to the hand', f'Only the static scene: it {hit}', 'hits the hand', 1.6),
    take('wait', 'Told the hand rests 2 s, then withdraws',
         f"Straight path only: {stat('wait', 'with the forecast')}, {stat('wait', 'closest to the hand')} from it"),
    take('around', 'Going around where the hand will be',
         f"ForecastDetourProposer: {stat('around', 'with the forecast')}, {stat('around', 'closest to the hand')} from it"),
    still(f'{D}/around/f_{len(json.load(open(f"{D}/around/frames.json"))) - 1:04d}.jpg', 3,
          'Try it in your browser', 'Plan tab, "A hand in the way"  ·  rsasaki0109.github.io/robot-manipulation',
          f'{D}/end.mp4')[0],
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/hand.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/hand.mp4', '-vf',
                'fps=15,scale=900:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/hand.mp4', '-i', pal, '-lavfi',
                'fps=15,scale=900:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/hand.gif'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/hand.mp4'], capture_output=True, text=True).stdout.strip()
print('hand.mp4', dur, 's;', 'hand.gif', os.path.getsize(f'{D}/hand.gif') // 1024, 'KiB')
