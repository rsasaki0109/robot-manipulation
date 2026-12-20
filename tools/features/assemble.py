"""Builds the montage from mont/<scene>/frames.json: each scene a clip at
its real timing (sped up where labelled), captioned; then all joined."""
import json, os, subprocess, sys

D = os.path.dirname(os.path.abspath(__file__))  # frames and output go here
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'

def esc(t):
    return t.replace('\\', '\\\\').replace(':', '\\:').replace("'", "\u2019")

def caption(title, sub, speed, tag=None):
    tag = f'  ({tag})' if tag else (f'  ({speed:g}× speed)' if speed != 1 else '')
    f = [
        "drawbox=x=340:y=0:w=iw-340:h=92:color=0x0d1117@0.78:t=fill",
        f"drawtext=fontfile={BOLD}:text='{esc(title)}':x=362:y=14:fontsize=30:expansion=none:fontcolor=white",
        f"drawtext=fontfile={FONT}:text='{esc(sub + tag)}':x=362:y=56:fontsize=19:expansion=none:fontcolor=0xd0d7de",
    ]
    return ','.join(f)

def clip(name, parts, out):
    """parts: [(first_frame, last_frame_exclusive, speed, title, sub)]"""
    frames = json.load(open(f'{D}/{name}/frames.json'))
    pieces = []
    for k, (a, b, speed, title, sub, *tag) in enumerate(parts):
        b = min(b, len(frames))
        if b - a < 2:
            continue
        lst = f'{D}/{name}/part{k}.txt'
        with open(lst, 'w') as fh:
            for i in range(a, b):
                nxt = frames[i + 1]['t'] if i + 1 < len(frames) else frames[i]['t'] + 0.1
                dur = max((nxt - frames[i]['t']) / speed, 1 / 30)
                fh.write(f"file '{D}/{name}/f_{i:04d}.jpg'\nduration {dur:.4f}\n")
            fh.write(f"file '{D}/{name}/f_{b - 1:04d}.jpg'\n")
        p = f'{D}/{name}_part{k}.mp4'
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', lst,
                        '-vf', caption(title, sub, speed, *tag) + ',fps=30,format=yuv420p',
                        '-c:v', 'libx264', '-crf', '20', '-preset', 'medium', p], check=True)
        pieces.append(p)
    return pieces

def still(img, secs, title, sub, out):
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-loop', '1', '-t', str(secs), '-i', img,
                    '-vf', "drawbox=x=0:y=0:w=iw:h=ih:color=black@0.55:t=fill,"
                    f"drawtext=fontfile={BOLD}:text='{esc(title)}':x=(w-tw)/2:y=h/2-60:fontsize=54:expansion=none:fontcolor=white,"
                    f"drawtext=fontfile={FONT}:text='{esc(sub)}':x=(w-tw)/2:y=h/2+16:fontsize=26:expansion=none:fontcolor=0xd0d7de,"
                    'fps=30,format=yuv420p', '-c:v', 'libx264', '-crf', '20', out], check=True)
    return [out]

def phases(name):
    fr = json.load(open(f'{D}/{name}/frames.json'))
    return fr

if __name__ == '__main__':
    plan = json.load(open(sys.argv[1]))
    pieces = []
    for s in plan:
        if s['kind'] == 'still':
            pieces += still(f"{D}/{s['img']}", s['secs'], s['title'], s['sub'], f"{D}/{s['out']}")
        else:
            pieces += clip(s['scene'], [tuple(p) for p in s['parts']], None)
    with open(f'{D}/all.txt', 'w') as fh:
        for p in pieces:
            fh.write(f"file '{p}'\n")
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{D}/all.txt',
                    '-c', 'copy', f'{D}/montage.mp4'], check=True)
    print('montage.mp4', subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration',
                                         '-of', 'csv=p=0', f'{D}/montage.mp4'], capture_output=True, text=True).stdout.strip(), 's')
