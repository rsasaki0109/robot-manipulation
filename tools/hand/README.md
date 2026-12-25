# The hand demo (docs/hand.*)

Captured from the page's Plan tab, then captioned with ffmpeg. The same
query is planned three ways, with a hand resting where the straight sweep
passes and withdrawing after 2 s:

- **blind**: planned without the hand's forecast (the page's *Replay*
  button), played up to where it would hit the hand.
- **wait**: given the forecast, straight path only (*may go around it*
  off): the arm waits for the hand to leave.
- **around**: given the forecast, the default pipeline: the arm goes
  around where the hand will be (`ForecastDetourProposer`).

```sh
web/build.sh                                   # builds web/site
python3 -m http.server 8765 -d web/site &      # serve it
cd tools/hand
node capture.js                                # frames and stats into blind/ wait/ around/
python3 assemble.py                            # hand.mp4 and hand.gif
cp hand.mp4 hand.gif ../../docs/
```

As in `tools/features`, `capture.js` takes over `requestAnimationFrame`:
every frame advances the page by exactly 1/30 s, so the arm and the hand
move at the page's own pace. Captions quote the page's own numbers, read
from each take's stats.
