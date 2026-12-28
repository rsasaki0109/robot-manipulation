# The README's opening montage

`docs/reel.{gif,mp4,png}` (36 s): fast cuts of what sets the planner apart
from MoveIt 2, each with a large caption.

It is cut from what the other videos captured, so capture those first:
the page frames of `tools/moveit`, `tools/shelves` and `tools/urdf`, and
`docs/hand.mp4` and `docs/features.mp4`. Then:

```sh
python3 tools/reel/assemble.py
cp tools/reel/reel.{gif,mp4,png} docs/
```

Pages are cropped to their 3D view. The MoveIt 2 clips are MoveIt's own
trajectories (its time parameterization sampled every 5 ms), replayed and
checked frame by frame in the page. Every number on screen is one of the
README's.
