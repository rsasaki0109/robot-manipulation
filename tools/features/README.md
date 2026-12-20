# The features montage (docs/features.*)

Captured from the page itself, then captioned with ffmpeg.

```sh
web/build.sh                                   # builds web/site
python3 -m http.server 8765 -d web/site &      # serve it
cd tools/features
node capture.js                                # frames into plan/ pick/ active/ crumple/ two/
cp two/f_0571.jpg end.jpg                      # the closing card's background (the last two-arm frame)
python3 assemble.py plan_full.json             # montage.mp4
```

`capture.js` takes over the page's `requestAnimationFrame`: every frame advances the
page by exactly 1/30 s, however slowly the headless browser renders, so the motion
plays at the page's own pace. Work done in one go (a plan) is still timed in real
time. While the workers plan, page time follows real time. The frame numbers in
`plan_full.json` are for one capture: the two-arm move differs from crumple to
crumple, so after a new capture read them again from `two/frames.json`.
