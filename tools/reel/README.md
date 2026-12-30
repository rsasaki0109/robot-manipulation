# The README's opening montage

`docs/reel.{gif,mp4,png}` (36 s). It opens on the same query side by side:
MoveIt 2's own trajectory on the left cuts the obstacle, this planner's on
the right does not (a 6 mm panel on the Panda, then a shelf board on the
SO-101). A run of fast cuts follows, each pushed in on its action and
joined by wipes and flashes:
- the cubbies reach (this folder's capture);
- the forecast hand;
- a failed plan explained;
- the SO-101 and the G1 from their URDFs;
- probing before a grasp;
- pick and place;
- two arms and a towel;
- two arms planned together: a handover and a two-handed carry.

Then four of them at once, and the numbers.

It is cut from the page frames the capture scripts write, so capture
first, with the page served on port 8765:

```sh
web/build.sh && python3 -m http.server 8765 -d web/site &
(cd tools/reel && node capture.js)        # cubbies/, info.json
(cd tools/moveit && node capture.js)      # moveit/ ours/ why/
(cd tools/hand && node capture.js)        # blind/ wait/ around/
(cd tools/features && node capture.js)    # plan/ pick/ active/ crumple/ two/
(cd tools/dual && node capture.js)        # plan/ handover/ carry/, info.json
# tools/shelves and tools/urdf: see their READMEs
python3 tools/reel/assemble.py
cp tools/reel/reel.{gif,mp4,png} docs/
```

The MoveIt 2 clips are MoveIt's own trajectories (its time parameterization
sampled every 5 ms), replayed and checked frame by frame in the page. Every
number on screen is one of the README's. The cubbies caption gives the
planning time the page logged for the reach it shows (`info.json`).
