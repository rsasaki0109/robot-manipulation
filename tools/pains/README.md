# The pains video

`docs/pains.{gif,mp4,png}`: the README's "MoveIt 2's pains, measured" in
about 40 seconds. It is cut from the frames the other videos capture, so
capture those first:

```sh
web/build.sh && python3 -m http.server 8765 -d web/site &
node tools/moveit/capture.js && node tools/shelves/capture.js && node tools/urdf/capture.js
python3 tools/pains/assemble.py
cp tools/pains/pains.{gif,mp4} docs/
ffmpeg -ss 9.5 -i tools/pains/pains.mp4 -frames:v 1 docs/pains.png
```

Each MoveIt 2 take is MoveIt's own trajectory (its time parameterization
sampled every 5 ms), replayed and checked frame by frame in the page.
The video slows down where MoveIt's trajectory hits the obstacle. Every
number on screen is one of the README's.
