# The MoveIt comparison video (docs/moveit.*)

Captured from the page's Plan tab, then captioned with ffmpeg.

- **moveit**: MoveIt 2's own path for one query of the thin-obstacle
  benchmark (README, "Thin obstacles"), replayed in the page and checked
  there every frame. `thin_query.json` holds the query and the path:
  query 61 of `SCENES=thin panda_bench queries`, planned by MoveIt 2
  (Jazzy, OMPL RRTConnect at its default resolution) in the first run, its
  time parameterization sampled every 5 ms (`bench/moveit/README.md`).
  MoveIt's own mesh check, run on it at 0.002 rad, finds 25 of 2365
  states colliding. In the page, the hand cuts the 6 mm panel by 0.9 cm.
- **ours**: this crate's path for the same query, planned live in the page
  (`bench_plan`). Both are replayed at the same pace: the joint that moves
  most turns at 1 rad/s.
- **why**: a goal slid into the post: the page names the links that touch
  it and lights it red (`MotionProblem::diagnose`).

```sh
web/build.sh                                   # builds web/site
python3 -m http.server 8765 -d web/site &      # serve it
cd tools/moveit
node capture.js                                # frames into why/ moveit/ ours/, info.json
python3 assemble.py                            # moveit.mp4 and moveit.gif
cp moveit.mp4 moveit.gif ../../docs/
```

The page hooks `__setBoxes` and `__replay` (in `web/site/app.js`) load a
query's boxes and replay any joint path, lighting what it collides with.
As in `tools/hand`, `capture.js` takes over `requestAnimationFrame`, so
every frame advances the page by exactly 1/30 s.
