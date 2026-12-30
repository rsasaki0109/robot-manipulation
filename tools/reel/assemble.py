"""Builds reel.mp4 and reel.gif, the README's opening montage.

It opens cold on the same query side by side: MoveIt 2's own trajectory
(left) cuts through the obstacle, this planner's (right) does not. Then a
fast run of cuts, each pushed in on its action, joined by wipes and flashes:
cubbies, a forecast hand, a failed plan explained, any URDF arm, probing
before a grasp, pick and place, cloth with two arms, two arms planned
together (a handover, a two-handed carry); four of them at once;
and the numbers.

It is cut from page frames the capture scripts write, so run those first
(README.md): tools/reel (cubbies), tools/moveit, tools/shelves,
tools/urdf, tools/hand, tools/features and tools/dual. Every number shown is one of
the README's, or measured in the take it is shown over (info.json)."""
import json, os, subprocess

D = os.path.dirname(os.path.abspath(__file__))
T = os.path.dirname(D)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RED, GREEN, INK, BLUE = '0xf85149', '0x2ea043', '0x0d1117', '0x58a6ff'
FPS = 30


def esc(t):
    return t.replace('\\', '\\\\').replace(':', '\\:').replace("'", '\u2019').replace('%', '\\%').replace(',', '\\,')


def text(t, x, y, size, color='white', font=BOLD, box=None, enable=None, alpha=None):
    f = f"drawtext=fontfile={font}:text='{esc(t)}':x={x}:y={y}:fontsize={size}:expansion=none:fontcolor={color}"
    f += f":box=1:boxcolor={box}:boxborderw=16" if box else ":shadowcolor=black@0.6:shadowx=2:shadowy=2"
    if enable:
        f += f":enable='{enable}'"
    if alpha:
        f += f":alpha='{alpha}'"
    return f


def encode(inputs, vf, out, complex_=False):
    flt = ['-filter_complex' if complex_ else '-vf', vf + f',fps={FPS},format=yuv420p,setsar=1']
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *inputs, *flt,
                    '-an', '-c:v', 'libx264', '-crf', '18', '-preset', 'medium', out], check=True)
    return out


def secs(path):
    return float(subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', path],
                                capture_output=True, text=True).stdout)


def frame_list(src, name, first, last, speed, hit=None, hit_speed=0.35, hold=0.0, end_status=None, every=1):
    """A concat list of tools/<src>/f_*.jpg; returns (list, seconds, hit s, end s)."""
    fr = json.load(open(f'{T}/{src}/frames.json'))
    last = min(last, len(fr))
    hits = [i for i in range(first, last) if hit and hit in fr[i].get('status', '')]
    t, t_hit, t_end = 0.0, None, None
    lst = f'{D}/{name}.txt'
    with open(lst, 'w') as fh:
        for i in range(first, last):
            if hits and i == hits[0]:
                t_hit = t
            if end_status is not None and t_end is None and i > first + 5 and fr[i].get('status', '') == end_status:
                t_end = t
            dur = every / FPS / (hit_speed if any(abs(i - h) <= 6 for h in hits) else speed)
            if hits and i == hits[0]:
                dur += hold
            t += dur
            fh.write(f"file '{T}/{src}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
        fh.write(f"file '{T}/{src}/f_{last - 1:04d}.jpg'\n")
    return lst, t, t_hit, t_end


def view(x, y, w):
    """A 16:9 window of a 1280 x 720 page frame, at 1280 x 720."""
    return f'crop={w}:{round(w * 9 / 16)}:{x}:{y},scale=1280:720:flags=lanczos'


def push(x, y, w, secs_, zoom=0.12):
    """The same window, pushed in by `zoom` over the clip (a slow punch-in)."""
    n = max(1, round(secs_ * FPS))
    return (f"fps={FPS},{view(x, y, w)},scale=2560:1440,"
            f"zoompan=z='1+{zoom}*min(on/{n},1)':x='iw/2-(iw/zoom/2)':y='ih/2-(ih/zoom/2)':d=1:s=1280x720:fps={FPS}")


def big(title, sub, delay=0.12):
    """A large caption, bottom left, sliding in."""
    slide = f"if(lt(t,{delay}+0.25),-700+700*(t-{delay})/0.25,0)"
    return (f"drawbox=x=0:y=ih-232:w=iw:h=232:color={INK}@0.5:t=fill:enable='gte(t,{delay})',"
            f"drawbox=x=0:y=ih-200:w=12:h=150:color={GREEN}@1:t=fill:enable='gte(t,{delay})',"
            + text(title, f"'40+{slide}'", 'h-196', 62, enable=f'gte(t,{delay})') + "," +
            text(sub, f"'44+{slide}'", 'h-114', 30, '0xe6edf3', FONT, enable=f'gte(t,{delay})'))


def frames(src, name, vf, cap, first, last, speed, every=1):
    """Page frames tools/<src>/f_*.jpg through `vf`, captioned `cap`; a
    bare copy (no caption) is kept as <name>_bare.mp4 for the grid."""
    lst, n, *_ = frame_list(src, name, first, last, speed, every=every)
    encode(['-f', 'concat', '-safe', '0', '-i', lst], vf, f'{D}/{name}_bare.mp4')
    return encode(['-i', f'{D}/{name}_bare.mp4'], cap, f'{D}/{name}.mp4')


HALF_PANDA = 'crop=578:650:545:0,scale=640:720:flags=lanczos'
HALF_SHELF = 'crop=569:640:380:40,scale=640:720:flags=lanczos'


def split(name, half, left, right, title, sub):
    """MoveIt 2 (left) beside this planner (right), same query."""
    ll, lt, lhit, _ = left
    rl, rt, _, rend = right
    total = max(lt, rt) + 0.5
    rend = max(rend if rend is not None else rt - 0.6, lhit + 0.5)
    vf = (f"[0:v]{half},tpad=stop_mode=clone:stop_duration=2,trim=duration={total:.3f}[l];"
          f"[1:v]{half},tpad=stop_mode=clone:stop_duration=2,trim=duration={total:.3f}[r];"
          f"[l][r]hstack,"
          f"drawbox=x=638:y=0:w=4:h=ih:color=white@1:t=fill,"
          f"drawbox=x=0:y=0:w=640:h=ih:color={RED}@0.4:t=fill:enable='between(t,{lhit:.2f},{lhit + 0.15:.2f})',"
          f"drawbox=x=24:y=24:w=170:h=46:color={RED}@1:t=fill,"
          + text('MoveIt 2', 40, 32, 30) + ","
          f"drawbox=x=664:y=24:w=372:h=46:color={GREEN}@1:t=fill,"
          + text('robot_manipulation', 680, 32, 30) + ","
          + text('COLLISION', '(640-tw)/2', 430, 72, box=f'{RED}@0.92', enable=f'gte(t,{lhit:.2f})') + ","
          + text('NO COLLISION', '640+(640-tw)/2', 432, 60, box=f'{GREEN}@0.92', enable=f'gte(t,{rend:.2f})') + ","
          f"drawbox=x=0:y=ih-118:w=iw:h=118:color={INK}@0.85:t=fill,"
          + text(title, '(w-tw)/2', 'h-104', 46) + ","
          + text(sub, '(w-tw)/2', 'h-46', 26, '0xd0d7de', FONT))
    return encode(['-f', 'concat', '-safe', '0', '-i', ll, '-f', 'concat', '-safe', '0', '-i', rl],
                  vf, f'{D}/{name}.mp4', complex_=True)


def words(name, lines, secs_, bg=INK):
    """Words punched in one after another on a dark card."""
    f = [f'color=c={bg}:s=1280x720:d={secs_}']
    step = secs_ * 0.7 / len(lines)
    for k, (w, color) in enumerate(lines):
        y = 360 - 60 * len(lines) + 120 * k
        f.append(text(w, '(w-tw)/2', y, 96, color, enable=f'gte(t,{k * step:.2f})'))
    return encode(['-f', 'lavfi', '-i', f[0]], ','.join(f[1:]), f'{D}/{name}.mp4')


def grid(name, clips, label, secs_):
    """Four clips at once, 2 x 2, with a label across the middle."""
    ins = []
    for c in clips:
        ins += ['-i', c]
    vf = (''.join(f'[{k}:v]trim=duration={secs_},setpts=PTS-STARTPTS,scale=636:356,pad=640:360:2:2:white[v{k}];'
                  for k in range(4))
          + '[v0][v1]hstack[top];[v2][v3]hstack[bot];[top][bot]vstack,'
          + f"drawbox=x=0:y=318:w=iw:h=84:color={INK}@0.88:t=fill,"
          + text(label, '(w-tw)/2', 334, 46))
    return encode(ins, vf, f'{D}/{name}.mp4', complex_=True)


def end_card(img, vf, secs_, name):
    cols = [('1.1–1.5 ms', 'median plan, inside MoveIt 2'), ('0', 'colliding paths, any query'),
            ('drop-in', 'MoveIt 2 plugin · Rust · browser')]
    f = [vf, 'boxblur=10:2', f'drawbox=x=0:y=0:w=iw:h=ih:color={INK}@0.72:t=fill',
         text('robot_manipulation', '(w-tw)/2', 120, 66)]
    for k, (num, lab) in enumerate(cols):
        cx, at = 230 + 410 * k, 0.3 + 0.35 * k
        f.append(text(num, f'{cx}-tw/2', 290, 62, '0x56d364', enable=f'gte(t,{at:.2f})'))
        f.append(text(lab, f'{cx}-tw/2', 390, 24, '0xd0d7de', FONT, enable=f'gte(t,{at:.2f})'))
    f.append(text('rsasaki0109.github.io/robot-manipulation', '(w-tw)/2', 560, 30, 'white', FONT, enable='gte(t,1.4)'))
    return encode(['-loop', '1', '-t', str(secs_), '-i', img], ','.join(f), f'{D}/{name}.mp4')


def join(pieces, out, trans=0.22):
    """Pieces in order, each joined to the next by an xfade transition."""
    kinds = [k for _, k in pieces]
    paths = [p for p, _ in pieces]
    durs = [secs(p) for p in paths]
    ins = []
    for p in paths:
        ins += ['-i', p]
    chain, last, off = [], '0:v', 0.0
    for k in range(1, len(paths)):
        off += durs[k - 1] - trans
        tag = f'x{k}'
        chain.append(f'[{last}][{k}:v]xfade=transition={kinds[k]}:duration={trans}:offset={off:.3f}[{tag}]')
        last = tag
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *ins, '-filter_complex', ';'.join(chain),
                    '-map', f'[{last}]', '-an', '-c:v', 'libx264', '-crf', '19', '-preset', 'medium',
                    '-pix_fmt', 'yuv420p', out], check=True)


def main():
    info = json.load(open(f'{D}/info.json'))
    # the first reach, the one shown: its planning time and how it went
    first_reach = info['cubbies'][0]
    reach_ms = float(first_reach.split('planned in ')[1].split(' ms')[0])
    assert 'out, across, in' in first_reach, first_reach
    PANEL_VIEW = (340, 60, 940)

    clips = []


    def clip(kind, path):
        clips.append((path, kind))


    clip('fade', split('p01', HALF_PANDA,
                       frame_list('moveit/moveit', 'p01l', 40, 175, 2.0, hit='through it', hold=0.6),
                       frame_list('moveit/ours', 'p01r', 1, 133, 1.25, end_status=''),
                       'Same query. A 6 mm panel.', "MoveIt 2's own trajectory, checked frame by frame: 2–5% of its paths collide"))
    clip('fadewhite', split('p02', HALF_SHELF,
                            frame_list('shelves/moveit', 'p02l', 50, 150, 1.6, hit='through the shelf', hold=0.5),
                            frame_list('shelves/ours', 'p02r', 1, 134, 1.4),
                            'Same query. An SO-101 from its URDF.', '15–19% of MoveIt 2’s shelf paths collide. None of ours, on any query'))
    clip('fade', words('p03', [('Every motion checked.', 'white'), ('Live, in your browser.', '0x56d364')], 1.5))

    fr = json.load(open(f'{T}/reel/cubbies/frames.json'))
    # the first reach: its run of `moving` frames
    a0 = next(i for i, f in enumerate(fr) if f['status'] == 'moving')
    a1 = next((i for i in range(a0, len(fr)) if fr[i]['status'] != 'moving'), len(fr))
    s = (a1 - a0) / FPS / 3.2
    ms = f'{reach_ms:.0f} ms'
    clip('circleopen', frames('reel/cubbies', 'p04', push(*PANEL_VIEW, s),
                              big('Into 28 cm cubbies', f'Straight out, across, straight in: planned in {ms}, in the browser'),
                              a0, a1, 3.2))
    clip('slideleft', frames('hand/around', 'p05', push(*PANEL_VIEW, 2.2),
                             big('Around where you will be', 'Planned on a forecast hand: there 1.8 s sooner than waiting'),
                             1, 100, 1.4))
    clip('wipeleft', frames('moveit/why', 'p06', push(*PANEL_VIEW, 1.8),
                            big('Says why it failed', 'Not PLANNING_FAILED: links 6 and 7 into the post, lit red'),
                            1, 107, 2.0))
    clip('slideup', frames('urdf/so101', 'p07', push(*PANEL_VIEW, 1.6, 0.08),
                           big('Any arm. Just its URDF.', 'Drop the folder in the browser: no SRDF, no config package'),
                           62, 195, 2.8))
    clip('smoothleft', frames('urdf/g1', 'p08', push(*PANEL_VIEW, 1.6, 0.08),
                              big('Even a humanoid’s arm', 'The Unitree G1’s, from its URDF'),
                              165, 261, 2.0))
    clip('slideleft', frames('features/active', 'p09', push(400, 165, 760, 2.0),
                             big('Feels before it grasps', 'Touches, hefts, then grasps the heavy end'),
                             200, 520, 5.5))
    clip('wipeleft', frames('features/pick', 'p10', push(420, 60, 800, 2.0),
                            big('Pick and place', 'Grasp chosen and planned live, at a real cell’s pace'),
                            1, 355, 6.0))
    clip('circleopen', frames('features/two', 'p11', push(380, 125, 880, 3.2, 0.1),
                              big('Two arms. A towel.', 'Cloth simulated live; each move simulated before it is made'),
                              25, 495, 20.0, every=4))
    # tools/dual takes every other page frame (2/30 s each): half the speed is the same pace
    dual = json.load(open(f'{T}/dual/info.json'))
    dual_ms = {k: float(v.split('planned in ')[1].split(' ms')[0]) for k, v in dual.items()}
    clip('slideleft', frames('dual/handover', 'p11h', push(340, 60, 940, 2.8, 0.06),
                             big('Two arms, one plan', f'14 joints planned together, never closer than 2 cm: a handover in {dual_ms["handover"]:.0f} ms'),
                             1, 257, 3.5))
    clip('wipeleft', frames('dual/carry', 'p11c', push(340, 150, 940, 2.5, 0.06),
                            big('Carry it together', f'Both hands follow the box: planned in {dual_ms["carry"]:.0f} ms, in the browser'),
                            1, 262, 3.5))
    clip('fadewhite', grid('p12', [f'{D}/p04_bare.mp4', f'{D}/p11_bare.mp4', f'{D}/p11h_bare.mp4', f'{D}/p05_bare.mp4'],
                           'All of it live, in your browser', 2.4))
    clip('fade', end_card(f'{T}/features/two/f_0818.jpg', view(380, 125, 880), 3.6, 'p13'))

    join(clips, f'{D}/reel.mp4')
    pal = f'{D}/palette.png'
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-vf',
                    'fps=7,scale=560:-1:flags=lanczos,palettegen=stats_mode=diff:max_colors=96', pal], check=True)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{D}/reel.mp4', '-i', pal, '-lavfi',
                    'fps=7,scale=560:-1:flags=lanczos[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle',
                    f'{D}/reel.gif'], check=True)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '3.0', '-i', f'{D}/reel.mp4', '-frames:v', '1',
                    f'{D}/reel.png'], check=True)
    print('reel.mp4', f'{secs(f"{D}/reel.mp4"):.1f}', 's;', 'reel.gif', os.path.getsize(f'{D}/reel.gif') // 1024, 'KiB')


if __name__ == '__main__':
    main()
