# The README's opening montage

`docs/reel.{gif,mp4,png}` (24 s). It opens on the same query side by side:
MoveIt 2's own trajectory on the left cuts the obstacle, this planner's on
the right does not (a 6 mm panel on the Panda, then a shelf board on the
SO-101). Quick cuts follow of what else it does, then the numbers.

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
