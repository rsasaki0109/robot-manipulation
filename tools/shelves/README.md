# The shelves video (docs/shelves.*)

Captured from the "Your robot" page (`web/site/urdf.html`), then
captioned with ffmpeg.

- **moveit**: MoveIt 2's own path for one SO-101 query of the shelves
  scene (README, "Against MoveIt on these URDFs"), replayed in the page
  and checked there every frame. `query.json` holds the query and the
  trajectory: query 4 of the SO-101 shelves set, planned by MoveIt 2
  (Jazzy, OMPL RRTConnect) in the first run, its time parameterization
  sampled every 5 ms (`bench/moveit/README.md`). MoveIt's own mesh check,
  run on it at 0.01 rad, finds 11 of 1185 states colliding. In the page,
  the gripper goes through the top board.
- **ours**: this crate's path for the same query, planned live in the page
  (`urdf_plan`). Both are replayed at one pace: the joint that moves most
  turns at 1 rad/s.

The query was chosen with `scan.js`, which replays each colliding MoveIt
path of both runs in the page and ranks them by the frames that collide;
`STILLS=1 node capture.js ...` renders a still of each candidate.

```sh
web/build.sh                                   # builds web/site
python3 -m http.server 8765 -d web/site &      # serve it
cd tools/shelves
SO101_DIR=/path/to/so101 node capture.js       # frames into moveit/ ours/, info.json
python3 assemble.py                            # shelves.mp4 and shelves.gif
cp shelves.mp4 shelves.gif ../../docs/
```

`SO101_DIR` holds `so101.urdf` and `meshes/` (from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100),
Apache-2.0). The page hooks `__setBoxes`, `__setArm`, `__replay` and
`__view` (in `web/site/urdf.js`) load a query's boxes, place the arm,
replay any joint path (lighting the boards it goes through) and set the
camera. As in `tools/moveit`, `capture.js` takes over
`requestAnimationFrame`, so every frame advances the page by exactly 1/30 s.
