"""Builds reel.mp4 and reel.gif, the README's opening montage.

It opens cold on the same query side by side: MoveIt 2's own trajectory
(left) cuts through the obstacle, this planner's (right) does not. Then
quick cuts of what else it does, and the numbers.

It is cut from what the other videos captured, so capture those first
(see README.md): the frames of tools/moveit, tools/shelves and tools/urdf
(raw page frames), and docs/hand.mp4 and docs/features.mp4. Every number
shown is one of the README's."""
import json, os, subprocess

D = os.path.dirname(os.path.abspath(__file__))
T = os.path.dirname(D)
DOCS = os.path.join(os.path.dirname(T), 'docs')
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RED, GREEN, INK = '0xf85149', '0x2ea043', '0x0d1117'

PANEL = 'crop=940:529:340:60,scale=1280:720:flags=lanczos'    # a page's 3D view, 16:9
HALF_PANDA = 'crop=578:650:545:0,scale=640:720:flags=lanczos'   # half of a split screen
HALF_SHELF = 'crop=569:640:380:40,scale=640:720:flags=lanczos'


def esc(t):
    return t.replace('\\', '\\\\').replace(':', '\\:').replace("'", '\u2019').replace('%', '\\%').replace(',', '\\,')


def text(t, x, y, size, color='white', font=BOLD, box=None, enable=None):
    f = f"drawtext=fontfile={font}:text='{esc(t)}':x={x}:y={y}:fontsize={size}:expansion=none:fontcolor={color}"
    if box:
        f += f":box=1:boxcolor={box}:boxborderw=16"
    else:
        f += ":shadowcolor=black@0.6:shadowx=2:shadowy=2"
    if enable:
        f += f":enable='{enable}'"
    return f


def encode(inputs, vf, out, complex_=False):
    flt = ['-filter_complex', vf + ',fps=30,format=yuv420p'] if complex_ else ['-vf', vf + ',fps=30,format=yuv420p']
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *inputs, *flt,
                    '-an', '-c:v', 'libx264', '-crf', '19', '-preset', 'medium', out], check=True)
    return out


def frame_list(src, out, first, last, speed, hit=None, hit_speed=0.35, hold=0.0, end_status=None):
    """A concat list of tools/<src>/f_*.jpg; returns (list, seconds, hit s, end s)."""
    fr = json.load(open(f'{T}/{src}/frames.json'))
    last = min(last, len(fr))
    hits = [i for i in range(first, last) if hit and hit in fr[i].get('status', '')]
    t, t_hit, t_end = 0.0, None, None
    lst = f'{D}/{out}.txt'
    with open(lst, 'w') as fh:
        for i in range(first, last):
            if hits and i == hits[0]:
                t_hit = t
            if end_status is not None and t_end is None and i > first + 5 and fr[i].get('status', '') == end_status:
                t_end = t
            dur = 1 / 30 / (hit_speed if any(abs(i - h) <= 6 for h in hits) else speed)
            if hits and i == hits[0]:
                dur += hold
            t += dur
            fh.write(f"file '{T}/{src}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{T}/{src}/f_{last - 1:04d}.jpg'\n")
    return lst, t, t_hit, t_end


def split(name, half, left, right, title, sub):
    """MoveIt 2 (left) beside this planner (right), same query."""
    ll, lt, lhit, _ = left
    rl, rt, _, rend = right
    secs = max(lt, rt) + 0.6
    rend = max(rend if rend is not None else rt - 0.6, lhit + 0.6)
    vf = (f"[0:v]{half},tpad=stop_mode=clone:stop_duration=2,trim=duration={secs:.3f}[l];"
          f"[1:v]{half},tpad=stop_mode=clone:stop_duration=2,trim=duration={secs:.3f}[r];"
          f"[l][r]hstack,"
          f"drawbox=x=638:y=0:w=4:h=ih:color=white@1:t=fill,"
          f"drawbox=x=0:y=0:w=640:h=ih:color={RED}@0.35:t=fill:enable='between(t,{lhit:.2f},{lhit + 0.18:.2f})',"
          f"drawbox=x=24:y=24:w=170:h=46:color={RED}@1:t=fill,"
          + text('MoveIt 2', 40, 32, 30) + ","
          f"drawbox=x=664:y=24:w=372:h=46:color={GREEN}@1:t=fill,"
          + text('robot_manipulation', 680, 32, 30) + ","
          + text('COLLISION', '(640-tw)/2', 430, 72, 'white', box=f'{RED}@0.92', enable=f'gte(t,{lhit:.2f})') + ","
          + text('NO COLLISION', '640+(640-tw)/2', 432, 60, 'white', box=f'{GREEN}@0.92', enable=f'gte(t,{rend:.2f})') + ","
          f"drawbox=x=0:y=ih-118:w=iw:h=118:color={INK}@0.85:t=fill,"
          + text(title, '(w-tw)/2', 'h-104', 46) + ","
          + text(sub, '(w-tw)/2', 'h-46', 26, '0xd0d7de', FONT))
    return encode(['-f', 'concat', '-safe', '0', '-i', ll, '-f', 'concat', '-safe', '0', '-i', rl],
                  vf, f'{D}/{name}.mp4', complex_=True)


def big(title, sub):
    return (text(title, 56, 'h-170', 60, box=f'{INK}@0.72') + "," +
            text(sub, 56, 'h-78', 28, '0xd0d7de', FONT, box=f'{INK}@0.72'))


def frames(src, name, view, cap, first, last, speed):
    lst, *_ = frame_list(src, name, first, last, speed)
    return encode(['-f', 'concat', '-safe', '0', '-i', lst], f'{view},{cap}', f'{D}/{name}.mp4')


def video(src, name, start, end, cap, speed):
    """docs/<src>.mp4 from start to end s, its caption bar cropped off."""
    return encode(['-ss', str(start), '-to', str(end), '-i', f'{DOCS}/{src}.mp4'],
                  f"setpts=PTS/{speed},crop=940:529:340:92,scale=1280:720:flags=lanczos,{cap}", f'{D}/{name}.mp4')


def end_card(img, view, secs, name):
    cols = [('1.1–1.5 ms', 'median plan, inside MoveIt 2'), ('0', 'colliding paths, any query'),
            ('drop-in', 'MoveIt 2 plugin · Rust · browser')]
    f = [view, 'boxblur=10:2', f'drawbox=x=0:y=0:w=iw:h=ih:color={INK}@0.7:t=fill',
         text('robot_manipulation', '(w-tw)/2', 120, 64)]
    for k, (num, lab) in enumerate(cols):
        cx = 230 + 410 * k
        f.append(text(num, f'{cx}-tw/2', 290, 62, '0x56d364'))
        f.append(text(lab, f'{cx}-tw/2', 390, 24, '0xd0d7de', FONT))
    f.append(text('rsasaki0109.github.io/robot-manipulation', '(w-tw)/2', 560, 30, 'white', FONT))
    return encode(['-loop', '1', '-t', str(secs), '-i', img], ','.join(f), f'{D}/{name}.mp4')


pieces = [
    split('p01', HALF_PANDA,
          frame_list('moveit/moveit', 'p01l', 40, 175, 2.0, hit='through it', hold=0.7),
          frame_list('moveit/ours', 'p01r', 1, 133, 1.25, end_status=''),
          'Same query. A 6 mm panel.', "MoveIt 2's own trajectory, checked frame by frame: 2–5% of its paths collide"),
    split('p02', HALF_SHELF,
          frame_list('shelves/moveit', 'p02l', 50, 150, 1.6, hit='through the shelf', hold=0.6),
          frame_list('shelves/ours', 'p02r', 1, 134, 1.3),
          'Same query. An SO-101 from its URDF.', '15–19% of MoveIt 2’s shelf paths collide. None of ours, on any query'),
    video('hand', 'p03', 8.2, 11.8, big('Plans around where you will be', 'A forecast hand, not a frozen scene: there 1.8 s sooner'), 1.6),
    frames('moveit/why', 'p04', PANEL, big('Tells you why it failed', 'Not PLANNING_FAILED: links 6 and 7 into the post'), 1, 107, 2.0),
    frames('urdf/so101', 'p05', PANEL, big('Any arm. Just its URDF.', 'Drop the folder in the browser: no SRDF, no config package'), 20, 197, 3.0),
    video('features', 'p06', 18.0, 30.0, big('Feels before it grasps', 'Touches, hefts, then grasps the heavy end'), 5.0),
    video('features', 'p07', 54.0, 66.0, big('Two arms. Cloth.', 'Simulated live, at a real cell’s pace'), 5.0),
    end_card(f'{T}/shelves/ours/f_0130.jpg', 'scale=1280:720', 3.5, 'p08'),
]
with open(f'{D}/all.txt', 'w') as fh:
    for p in pieces:
        fh.write(f"file '{p}'\n")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                '-c', 'copy', f'{D}/reel.mp4'], check=True)
pal = f'{D}/palette.png'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-vf',
                'fps=12,scale=800:-1:flags=lanczos,palettegen=stats_mode=diff', pal], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-i', pal, '-lavfi',
                'fps=12,scale=800:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4',
                f'{D}/reel.gif'], check=True)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '3.2', '-i', f'{D}/reel.mp4', '-frames:v', '1',
                f'{D}/reel.png'], check=True)
dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0',
                      f'{D}/reel.mp4'], capture_output=True, text=True).stdout.strip()
print('reel.mp4', dur, 's;', 'reel.gif', os.path.getsize(f'{D}/reel.gif') // 1024, 'KiB')
