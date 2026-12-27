# The "Your robot" video (docs/urdf.*)

Captured from `web/site/urdf.html`, then captioned with ffmpeg.

- **so101**: the SO-101's folder (its URDF and STL meshes, from
  [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100),
  Apache-2.0) chosen in the page, loaded (meshes split into
  convex pieces, self-collision pairs sampled), then planned to four random
  goals around the post.
- **g1**: the Unitree G1's folder (`g1_23dof.urdf` and its STL meshes,
  from [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros),
  BSD-3-Clause): the arm finder takes the torso, so the
  left arm's base and tip links are typed in and it is loaded again, then
  planned to three random goals.

The moves last a few tenths of a second at the URDFs' own joint speeds,
so the video plays them at half speed (and says so); everything else
plays at the page's pace. Times in the captions are those the page
measured in the capture's browser.

```sh
web/build.sh                                   # builds web/site
python3 -m http.server 8765 -d web/site &      # serve it
cd tools/urdf
SO101_DIR=/path/to/so101 G1_DIR=/path/to/g1_description node capture.js
python3 assemble.py                            # urdf.mp4 and urdf.gif
cp urdf.mp4 urdf.gif ../../docs/
```

`SO101_DIR` holds `so101.urdf` and `meshes/`; `G1_DIR` holds
`g1_23dof.urdf` and `meshes/`. As in `tools/moveit`, `capture.js` takes
over `requestAnimationFrame`, so every frame advances the page by exactly
1/30 s; the page's `window.__idle` says when a plan has finished playing.
