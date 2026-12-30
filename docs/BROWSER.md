# In the browser

The pages, what each tab does, and how they are built. Back to the [README](../README.md).


**[rsasaki0109.github.io/robot-manipulation](https://rsasaki0109.github.io/robot-manipulation/)**:
a Franka Panda planned live by this crate compiled to WebAssembly, with no
server behind it. **[Your own robot](https://rsasaki0109.github.io/robot-manipulation/urdf.html)**:
drop a robot's folder (its URDF and the STL / OBJ meshes it names) on the
page and it is planned the same way, in the browser, with no SRDF or
configuration package; the files are not uploaded.

<p align="center">
  <a href="features.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="features.png">
    <img src="features.gif" alt="A montage of the page, captured from it: Plan, the Panda goes around a post on a planned path; Pick and place, a cube is grasped, carried and set down; Active manipulation, the arm touches beside a bar twice, finds it, hefts it, then grasps it over its heavy end and lifts it; Cloth, a towel is crumpled; then two Pandas look ahead by simulating the whole move, lift the towel by its highest point, catch its lowest corner and the corner beside it, catching with the pads, hold it up as a curtain, draw the edge out and let go of it above the table so it falls flat, then slide a finger under an edge left folded and turn it back, at a real cell's pace; the closing card shows 97% predicted and 97% got, and, before the fold was turned, 89 to 96% if the table's friction is half or one and a half times what was assumed or the towel is 1 cm off" width="900">
  </picture></a>
</p>

<p align="center"><sub>Captured from the page (<a href="features.mp4">MP4</a>). Each frame
advances the page by exactly 1/30 s, so the motion plays at the page's own pace;
the parts marked sped up are sped up in the video only. The look-ahead was slower
on the capture machine than the page reports, so that part says only "sped up".</sub></p>

<p align="center">
  <a href="hand.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="hand.png">
    <img src="hand.gif" alt="Captured from the page: a hand rests where the Panda's straight sweep passes and withdraws after 2 s. Planned blind to it, the arm hits it at 0.30 s and the hand turns red; told the hand's forecast but kept to the straight path, the arm waits 1.8 s and arrives at 2.90 s, 2.4 cm from it; with the default pipeline it goes around where the hand will be and arrives at 1.10 s, 5.6 cm from it" width="900">
  </picture></a>
</p>

<p align="center"><sub>The same query three ways, captured from the page's Plan tab at its own pace
(<a href="hand.mp4">MP4</a>, <a href="../tools/hand">how</a>).</sub></p>

- **Plan**: drag the goal gripper and the obstacles; the ghost arm is the
  pose IK solution (red when it collides), and *Plan & move* runs
  `default_motion_pipeline` in the page. With *A hand in the way* a hand
  rests where you drag it and withdraws after the time you set; the
  planner is given that forecast, and the arm, at a real cell's joint
  speeds, goes around where the hand will be or waits for it, whichever
  arrives first (`ForecastDetourProposer` against the straight path;
  untick *may go around it* to see it wait). The same query planned blind
  to the hand is checked against it: the page says when it would hit, and
  *Replay* plays it up to there. The hand can also really leave later or
  sooner than forecast: the arm is played against the hand as it goes,
  and each step where the hand is seen more than 2 cm from its forecast it
  is forecast again from what is seen (still resting: another second;
  on its way: from when its progress says it left) and the arm replanned
  from where it will be a step later. With replanning off, the first plan
  plays into a hand that stays, which turns red. Replans start from the
  arm in motion as from rest (the retiming knows positions and speeds,
  not accelerations). *Benchmark* plans 100 random
  queries (start and goal clear of the scene as it stands, obstacles you
  moved or added included), times the planner alone, draws every path,
  and checks each path again every 0.01 rad to report the least
  clearance found. In WebAssembly it runs about twice as slow as native.
- **Pick & place**: choose a cube, a tea box, a can, a bottle, a ball, a
  domino or a box too wide for the jaws, scale and turn it, and drag it and
  a place marker. Grasps are antipodal pairs sampled on the object's
  surface, certified by IK, and kept where the palm clears the object (a
  bottle is held near its top); the reach is planned around the table and
  the object (the held object is not collision-checked while carried).
- **Active grasp**: a bar whose pose is uncertain and whose heavy end is
  hidden. Step through `ObjectBelief::choose_action`, grasp reactively, or
  click the table to touch it yourself, and watch the belief shrink.
- **Cloth**: a towel, a napkin, a long scarf, a ribbon or a stiff felt
  sheet, simulated live by `Cloth` (XPBD: stiff stretch, soft bending and
  shear that set where they lie on the table so folds stay folded (slowly
  in the air, so a hanging cloth does not set into a sail), table
  friction, self-contact; the
  felt adds curvature constraints, `Cloth::set_stiffness`, so it hangs
  stiffer and springs back open when folded). Fold it corner to corner, in half or a corner
  to the middle, lift it and drop it, or click where to pinch and where to
  lay it; the arm follows the pinch point over an arc by IK. The gripper
  closes its pads as a Franka Hand does (`Cloth::grasp_between`): it holds
  what lies between its open jaws (3 cm along the closing axis, 2 cm pad
  width, from just under the fingertips to 2 cm up), of the top layer and
  next to the nearest point in the weave, as a patch; above the cloth or
  beside the jaws it closes on nothing. *Spread it
  out* looks ahead: `Cloth::choose_spread` tries pulling the most
  out-of-place points to where a flat towel would have them, each in
  simulation, and does the best (a diagonal fold goes back from 48% to
  over 90% of the flat area in two or three moves, with predictions within
  a few points; a crumple only to about 68% on average, since one
  gripper cannot reach a layer tucked under another). Only the pinch
  touches the towel: the rest of the gripper and the arm pass through it.
- **Two arms**: *Spread with two arms* brings in a second Panda across the
  table for what one gripper cannot do: `Cloth::hang_and_lay` lifts the
  towel by its highest point, catches the lowest point of what hangs (a
  corner, or near one) with the other hand, catches the corner beside it,
  holds that edge up as a curtain and lays it drawing back, like a
  tablecloth. Where the flat towel fits, that edge is held along the line
  between the two arms, each hand at its own end. The whole move is
  simulated before either arm moves, at the pace the arms can keep
  (below), with one arm lifting first, then the other, then both again
  with the hands turned a little each sample toward a quarter turn,
  where two Panda hands come closer without touching; it stops at the
  first way that leaves it at least 90% flat with the arms apart. The
  turned ways replay the cloth's take worked out for the plain ones
  (simulating it afresh only where the turned hands cannot play it), and
  a way whose joint paths run more than 3 cm into each other is not
  played through. A cloth already 98% flat is left alone. The
  page does the flattest whose arms stay at least 1 cm apart
  (collision capsules, checked at every sample, `SerialChain::gap_to`),
  and refuses if the arms would touch every way. The hands come at a
  hanging cloth level from their own side; where an arm cannot follow its
  fingertips smoothly while holding nothing, it re-poses in joint space
  (the cloth only feels a holding hand). The corner catch uses the
  cloth's own grid numbering: it stands in for the corner detector a real
  robot would need. The hands hold up only an edge at least 15 cm long
  between them, so a 10 × 60 cm scarf is held by its long edge.

| 24 random crumples (45% of the flat area on average; 47% now), simulated | mean | ≥ 90% |
|---|---|---|
| one arm: `choose_spread`, up to 6 moves | 62% (68% now: the pads, layer friction below) | 0 of 24 |
| two arms (`hang_and_lay`, fingertips only), arm 1 lifting first | 87% (94% now) | 18 of 24 (22 now) |
| two arms (`hang_and_lay`, fingertips only), the better of either arm first | 93% (96.5% now) | 22 of 24, worst 54% (24 of 24, worst 94%, now) |

  The table moves the fingertips only. The page plans what two Pandas
  can actually play, within their joint speed and acceleration limits:
  `Cloth::hang_and_lay_timed` makes each move as long as the arms need
  for it (from the IK joint path at 60% of the limits), so the cloth is
  simulated at the robot's pace; the joint paths are retimed to the
  limits with the arms at rest where a gripper closes; and the take is
  played again as the arms would, the cloth stepped by their own
  fingertips. Each catching hand is servoed onto the cloth as it now is,
  following a swinging corner, and waits for it (up to 2 s) until it is
  within 1 cm; each arm's joints are held to 90% of the limits all the
  way (the check after resampling allows up to 100%). Planned at the fingertips' own pace instead, the cloth hung and
  laid differently at the arms' pace (one take: 95% planned, 31% played),
  so the prediction meant little.

  **A real cell's pace.** Held to 90% of the Panda's datasheet limits,
  the arms moved the fingertips at up to 0.45 m/s and the wrist joints at
  90% of their top speed, and each hand closed in an instant while its
  arm moved on: faster than a Panda working beside people would run (a
  move took about 37 s). The limits are now a real cell's, everything
  else held to its shares of them as before:

  | | before | now |
  |---|---|---|
  | joint speed / acceleration | 100% of the datasheet | 50% / 30% (MoveIt scales a plan's the same way; its generated configs default to 10%) |
  | fingertip speed | not limited (up to 0.45 m/s) | 0.25 m/s at most, the reduced speed of ISO 10218-1 (0.15 m/s planned, the rest for the catch servo) |
  | the gripper | closes in an instant, the arm moving | closes (or opens) in 0.3 s, both arms still: 15 mm at 50 mm/s per finger, the Franka Hand's speed |
  | one spread | 28–43 s | 61–90 s |

  At this pace the cloth hangs and lays differently: of the 22 crumples
  above, the towels came out about as flat (87% against 86%), but the
  scarves less so (79% on average, 88% before), and one more crumple is
  refused (18 of 22 against 19). All 22 took 816 s to plan one way after
  another natively, against 634 s.

  **One arm at the same pace.** The other tabs still moved at the
  Panda's datasheet speeds, the fingertips up to 1.4 m/s. Every one-arm
  move (plan, pick and place, active grasp, the cloth) is now retimed the
  same way, only ever slowed: the same path from rest to rest, the joints
  within 95% of the cell's limits, the fingertips within 95% of 0.25 m/s,
  and the arm still for as long as the Franka Hand takes to open or close.
  A test checks every mode.

  | one example of each | before: time, fastest fingertip | now |
  |---|---|---|
  | plan around the post | 0.7 s, 0.86 m/s | 7.1 s, 0.19 m/s |
  | pick and place a cube | 5.0 s, 1.36 m/s | 12.0 s, 0.24 m/s |
  | active grasp, 4 probes to a lift | 11.0 s, 0.53 m/s | 14.6 s, 0.24 m/s |
  | fold a towel corner to corner | 6.6 s, 0.42 m/s | 8.4 s, 0.24 m/s |

  Before, the joints were held to no acceleration limit at all (the moves
  needed up to 28 times the cell's). The cloth's carry arc
  (`ClothMove::arc`) now peaks at 0.24 m/s too. At that speed the old
  arc, as high as half the distance, let the cloth swing: one spread
  predicted 82% and got 57%. The arc is now a quarter of the distance high
  (at least 6 cm). The look-ahead also simulates the carry as the arm
  will really play it, the paced joint path's fingertips
  (`Cloth::rollout_along`). From a diagonal fold, a half fold, a corner
  fold and a crumple, spreading ended at 84% flat on average (82% with
  the old, faster arc), and at 89% with the pads and layer friction below.
  Each move comes out within 1 point of its prediction on average, 5 at
  worst.

  **Checked against what the cell does not know.** A planner that only
  plans collision-free paths cannot say how a cloth will come out; this
  one predicts it, and then asks how far to trust that. While the arms
  play the chosen plan, the two planning workers play the very same joint
  paths (the catches servoed onto the cloth as it is) on four cells it
  might really be: the table half or one and a half times as grippy, and
  the cloth 1 cm off, in x or in y, from where it was seen. The page shows
  the range beside the prediction and what it got. On one towel: 73%
  predicted, 50–82% across the four, the worst a 1 cm error across the
  table; on another, 85% predicted and got, 38–92%, the worst a grippier
  table.

  Shown, not used to choose, because choosing by it does not pay. On the
  22 crumples below, every way was also played on the four checks and on
  four cells the checks never try (friction ×0.7 and ×1.3, the cloth
  1 cm off in −x and in −y). Choosing among the page's candidate ways by
  the checks' mean changes the choice on 7 of 18. It raises the checks
  themselves (82% → 87% on average) but not what the plan gets on the
  other four (84% either way, the worst of the four 76% either way); by
  the worst of the five, or their mean, the same. With the pads in the
  air (below), on 19 crumples, likewise: 76% against 77% on the other
  four, the worst of them 70% either way; and letting go of the edge
  above the table, 84% by the page's rule against 83% by the checks
  (worst 74% against 72%). The checks say how far
  to trust the plan, not which plan to trust.

  **Tried for the weak scarves and napkins, and not kept.** Trying the
  ways held up between the arms also where the best of the first four
  leaves the cloth under 85% (or 90%) flat changes the choice on 3 of 19
  (napkin0 73% → 95%, scarf3 71% → 85%, towel3 83% → 91%) and raises
  what the page plans from 89.6% to 91.8%, but lowers what those plans
  get on the four cells the checks never try from 84.2% to 82.9% (the
  worst of the four 73.6% → 71.5%): the best of more ways is luckier on
  the cloth it was chosen on, not better. Spreading with one arm after
  the lay (the page's "flat" button, each pull chosen on the cloth as it
  then lies) does little for them either: on napkin0, napkin3, scarf2,
  scarf3 and towel7 and their held-out cells (25 cloths), the best of
  the 12–13 pulls offered is predicted to help once (scarf2, 80% → 84%,
  and it got that); on the rest even the best leaves it less flat, most
  by 20–40 points, since the jaws close on every layer of a fold and
  drag the light cloth whole (`probe_spread_after_two`).

  **Turning a fold back with two arms.** What does help them: after the
  lay, the page looks for an edge lying folded back over the cloth (its
  particles on top of another layer, nearer the opposite edge than the
  flat cloth has them, by 3 cm or more), and if there is one, each hand
  slides a finger under that free edge (the most folded point of it, and
  the most folded at least 25 cm or half the edge away), the two carry
  it over the fold in a half circle to where the flat cloth has it, and
  let go just above the table (`Cloth::flip_fold`; either arm taking
  either point, the flatter of those that keep the arms 1 cm apart). It
  is done only if predicted to leave the cloth at least a point flatter
  (`FLIP_GAIN`). Of the 19 crumples it turned back 6 (scarf3 71% → 80%,
  napkin0 73% → 80%, towel3 83% → 92%, towel5 90% → 94%, towel8 93% →
  96%, towel9 92% → 95%): 89.6% → 91.3% flat on average, the towels
  91.7% → 93.5%. On the four held-out cells, planned on each as it then
  lies without knowing its table's friction and played with it, 84.2%
  → 85.9% on average (the worst of the four 73.6% → 74.9%), and none of
  the 76 cells less flat (`probe_spread_after_two` with `FLIP`). The
  finger under the edge holds the top layer's edge alone (the particle
  it slides under, `TwoHandScript::edge`), where the pads would close on
  every layer: a nail or a flat finger under a free edge does that, but
  it is not checked against a real gripper. A half-folded towel is
  refused (either way round the arms would touch), and so are
  napkin3's folds (its edge is 20 cm).

  **Looking again.** A cell that looks at the cloth once the arms are
  done can spread it again from how it then lies. The page does that,
  once, where the cloth lies under 90% flat: the whole look-ahead again
  (and the fold, after), on the cloth as it then is. On the 19 crumples
  it spreads 3 again (napkin3 78% → 86%, towel7 85% → 95%, napkin0 80%
  → 84%): 91.3% → 92.5% flat on average, the towels 93.5% → 94.5%, every
  towel at least 90%. It matters most where the cell is not as planned:
  on the four held-out cells, the second spread planned on each cloth as
  it then lies, the table's friction not known, and played with it, 23
  of the 76 were spread again, 22 left flatter and one less (scarf0, 74%
  → 73%); on average 85.9% → 89.0%, the worst of the four 74.9% → 80.4%
  (`probe_retry`; towel1 at friction ×0.7 35% → 50%, ribbon1 1 cm off
  58% → 93% and 43% → 92%). Where it still lies under 90%, no way of
  spreading it is predicted to leave it flatter (scarf2 and scarf3 80%,
  towel8 at 1 cm off 78%).

  Measuring it found a take the arms could only play at a crawl: a
  scarf held up between the arms, one frame of it paced at 2·10¹⁴ s (the
  retiming at a standstill), which the simulation would never get
  through, in a planning worker as here. A take paced over 4 times as
  long as the cloth's own (as played, 1.3 to 1.7 times) is now refused
  (`MAX_PACED`).

  **The scarves let go of above the table, too.** Two scarves stayed at
  80%: their ends bunched, and scarf3 a pleat along its length. Mapped,
  they had been laid as before letting go of the edge above the table:
  laid with its 60 cm edge across, drawn 3 cm out the edge would have
  been let go of at x = 0.369 m, out of the reach both arms share (from
  0.38 m), so the hands laid it onto the table instead. The flat place
  is now chosen, nearest the cloth's centre, where the place the edge is
  let go of fits as well (else, as before, where the cloth alone fits).
  scarf2 80% → 95%, scarf3 80% → 97% (scarf3 laid 71% → 97%, towel7
  85% → 95%); 92.5% → 94.1% flat on average through the page; on the
  held-out cells 89.0% → 90.0%, the worst of the four 80.4% → 81.2%
  (11 cells flatter, 6 less: scarf1 at friction ×0.7 86% → 74%, scarf3
  at ×1.3 92% → 80%, among them; towel8 1 cm off 78% → 91%). Tried
  first and not kept: drawing a scarf out by its two ends, which narrows
  it (80% → 84% on scarf2, 80% → 78% on scarf3), and other ways to let
  go of a long edge (3 or 10 cm up, 6 or 0 cm out, the hands 2 or 4 cm
  further apart: the four scarves by the best way each 81–86% on
  average against 86%).

  **Feeling the table's friction, measured and not kept.** The cells
  still worst are those whose table is not as slippery as planned on
  (friction ×0.7 or ×1.3). Judged from how the cloth lies after the
  first spread, against that spread simulated at five frictions (×0.5,
  0.75, 1, 1.25, 1.5; neither held-out one among them), the friction
  comes out no better than chance, often the wrong way (towel0 at ×0.7
  judged 1.5), and planning the fold and the second spread on it threw
  towel7 at ×1.3 from 90% to 32%: from the first catch on, a cloth's
  way is too unsteady to tell its table by. A short drag tells it: one
  hand catches the highest point and drags it 3 cm over the table, and
  the cloth as it then lies picks out the nearest of the five frictions
  for 57 of 57 cloths and frictions (×0.7, 1, 1.3), with each coordinate
  of what is seen off by up to ±5 mm too (independent per particle,
  kinder than a camera's errors) (`probe_feel`). Planned on what it
  felt, everything after on the 19 crumples (`probe_retry` with `FEEL`):
  on the 38 cells at the other frictions, 22 flatter and 11 less than
  planned as if the friction were as expected, the held-out cells 87.5%
  → 89.1% on average and the worst of the four 77.4% → 82.0%. But the
  drag moves the cloth before the spread is planned, and with it every
  outcome: against not feeling at all, 94.1% → 93.3% flat on average,
  90.0% → 89.1% on the held-out cells, the worst of the four 81.2% →
  82.0%, within what any change moves these by. Felt only once the
  first spread has left the cloth flat, for the fold and the second
  spread alone (the first spread as now, `FEEL_AFTER`), likewise:
  94.1% → 94.0% on average, 90.0% → 90.6% on the held-out cells, the
  worst of the four 81.2% → 81.8%, 31 of the 95 cells flatter and 34
  less. The page does not feel.

  **In air, at real fabric weights.** The page's cloths weighed what
  their bending had been tuned at, 500–900 g/m², and fell as if in a
  vacuum but for a damping that slowed them every way alike. They now
  weigh what such fabrics do (towel 400 g/m², napkin 200, scarf 150,
  felt 900, ribbon 100) and move through air: each particle's patch of
  cloth meets quadratic drag across it, ½ ρ C_d A v² (ρ = 1.2 kg/m³, a
  flat plate's C_d = 1.2), so a light cloth falls and swings slower,
  broadside, and less so edge-on (`Cloth::air_density`, off by default:
  the library's own results above are unchanged). The lighter cloth keeps
  how it drapes (`Cloth::set_mass_keeping_drape` softens every compliant
  constraint in proportion: a towel held by its middle hangs within a
  millimetre of before, felt within 2 cm). Dropped from 30 cm, a ribbon
  now takes 1.3 s to settle instead of 0.4 s, and a towel lands more
  crumpled. The crumples differ in air, so the rows are not the same 22
  starting states.

  **Friction from weight, not tension.** A crumpled scarf could end in a
  tangle held 10% stretched (9% still after 10 s), where real cloth would
  slip. The friction between layers grew with how hard the solver pushed
  them apart, and a stiff stretch link pulling a particle into the layer
  below counted as pressing: friction grew with the cloth's own tension.
  It now grows with what presses layers together, what each particle
  brings in a substep on its own (its momentum, its weight, a hand)
  before any constraint. Every cloth now ends within 2.4% (the tests
  hold it to 5%), and folds still stay folded. Layers in contact also buzz
  in place by a fraction of a millimetre, so a folded towel's speed never
  fell below 2 mm/s and the page never saw it at rest. Rest is now judged
  by how far the particles move on average over half a second (under
  1 mm), in the page and in the prediction alike. The crumples fall
  differently again: through the page's planner, the towels come out a
  little less flat than before (85% against 87%) and one is refused; with
  the fingertips alone (the library's table of 24 above), two arms now
  leave every crumple at least 91% flat.

  The slower move takes longer to simulate, so the page simulates the
  ways side by side, either arm first in a planning worker of its own
  (a Web Worker, one per core), each keeping its cloth take for the
  turned hands; the cloth goes to the workers as JSON, parsed back
  exactly (`float_roundtrip`), so what a worker predicts is what the page
  gets.

| 22 crumples of every material, through the page's planner | done | flat area after (towels) | joint limits | catch miss | move |
|---|---|---|---|---|---|
| fingertips only, not retimed (before; the earlier cloth model) | 19 of 22 | 10 of 10 towels, 96.5% | not checked (up to ~3× speed, ~10× acceleration) | — | ~16 s |
| within the Panda's joint limits | 12 of 22 | 8 of 10 towels, 88% (4 of 8 ≥ 90%) | ≤ 92% | ≤ 1 cm | 27–35 s |
| and a scarf by its long edge | 15 of 22 (all 4 scarves) | 8 of 10 towels, 88% | ≤ 92% | ≤ 1 cm | 27–43 s |
| and the hands turned where the plain ways fall short | 18 of 22 (3 of 4 napkins) | 9 of 10 towels, 86% (6 of 9 ≥ 90%) | ≤ 93% | ≤ 1 cm | 29–43 s |
| and the take shared by the turned ways | 19 of 22 (all 10 towels; the 2 felts already flat) | 10 of 10 towels, 86% (5 of 10 ≥ 90%) | ≤ 95% | ≤ 1 cm | 28–43 s |
| at a real cell's pace (below) | 18 of 22 (all 4 scarves, 3 of 4 napkins; the 2 felts already flat) | 9 of 10 towels, 87% (4 of 9 ≥ 90%) | ≤ 100% of the cell's (≤ 50% / 30% of the datasheet) | ≤ 1 cm | 61–90 s |
| and in air, at real fabric weights (below) | 19 of 22 (none refused but 3 already flat) | 10 of 10 towels, 87% (4 of 10 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 51–123 s |
| and layer friction from weight, rest by drift (below) | 18 of 22 (3 already flat; a towel refused, the arms 0–4 mm into each other every way) | 9 of 10 towels, 85% (5 of 9 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 56–86 s |
| and the catches in the air with the pads | 17 of 22 (a napkin and that towel refused) | 9 of 10 towels, 80% (none ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 56–90 s |
| and held up between the arms where no way keeps them apart (below) | 19 of 22 (none refused but 3 already flat) | 10 of 10 towels, 80% (none ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 56–90 s |
| and the edge let go of 6 cm up, drawn 3 cm out (below) | 19 of 22 (none refused but 3 already flat) | 10 of 10 towels, 92% (8 of 10 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 62–92 s |
| and a fold turned back where it is predicted to help (below) | 19 of 22 (none refused but 3 already flat; 6 folds turned back) | 10 of 10 towels, 93.5% (9 of 10 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 62–92 s, and 14–26 s to turn a fold back |
| and spread again, once, from how it lies where under 90% flat (below) | 19 of 22 (none refused but 3 already flat; 3 spread again) | 10 of 10 towels, 94.5% (10 of 10 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 62–92 s, twice that where spread again |
| and the edge let go of above the table on the scarves too (now, below) | 19 of 22 (none refused but 3 already flat; 2 spread again) | 10 of 10 towels, 94.5% (10 of 10 ≥ 90%) | ≤ 100% of the cell's | ≤ 1 cm | 62–92 s, twice that where spread again |

  **Pads in the air, too.** The hands caught a hanging cloth by one
  point; now they close their pads on it there too, holding what lies
  between them as the hand is turned when it closes (the jaws' closing
  axis and the way the fingers point, from the arm's own kinematics,
  recorded in `TwoHandScript::jaws`). It costs flatness, measured: played
  with the pads, the first two ways leave the 19 crumples 73% flat on
  average, against 82% caught by a point. The pads hold the caught
  corners upright as they hung, and the edge between them is laid folded
  back over the cloth (on a towel, its last 3 to 4 rows along the whole
  edge); by a point it unfolds as it falls. The page's
  choice among the ways made up some of it: the towels came out 80%
  flat against 85%, and as the four held-out cells above play them, 76%
  against 84% on average.

  **Letting go of the edge above the table.** The hands laid the edge
  onto the table and let go of it there, so the upright patch stood and
  fell back over the cloth. They now let go of it 6 cm over the table,
  having drawn it 3 cm out, away from the rest (`LAY_RELEASE_M`,
  `LAY_DRAW_M`): it falls outward, flat. Ten ways were tried on the 19
  crumples, the first two ways each (let go of 0 to 9 cm up, drawn −3
  to 6 cm out): laid onto the table 73% flat on average, 3 cm up 77%,
  6 cm up 82%, 6 cm up and 3 cm out 83%, the best (its neighbours 79–83%);
  pushed in instead of drawn out, 66–71%. Through the page, the 22
  crumples then come out as in the last row: the towels 92% flat (8 of
  10 at least 90%, against 85% and 5 of 9 caught by a point), and as the
  four held-out cells play them, which played no part in choosing, 84%
  on average (the worst of the four 74%), against 76% (70%) laid onto
  the table. With the fingertips alone (the library's table of 24 above),
  two arms now leave every crumple at least 94% flat.

  **The towel the arms refused.** On it, each way brought the arms 3 to
  9 mm into each other as one hand caught the cloth hanging from the
  other: it lay on one arm's side, the cloth was held up over where it
  lay, and the other arm caught its lowest point 33 cm from its own
  base, so close that its hand pointed straight down and its wrist rose
  to the holding hand, 7 cm away. Held up midway between the arms, the
  catches keep 7 to 12 cm apart. Held there every time, though, the 22
  crumples came out less sure (17 done, the worst of four held-out cells
  70% → 65% flat on average), so the page tries it only where none of
  the four ways keeps the arms 1 cm apart and leaves the cloth flatter:
  the four again, held between the arms. That towel is now spread from
  52% to 79%, a napkin refused before from 77% to 79%, and no other
  crumple changes.

  At the earlier pace (the row before last): none is refused for
  touching arms. The turned hands took 2 of the 3
  that collided before (a towel, whose lowest point hung under the
  other hand, spread only to 59%, and a 20 cm napkin); the third, a
  napkin, keeps the arms apart but would be left no flatter (66% → 37%;
  one arm leaves it at 66% too), the one refused. Sharing the take
  changes which way wins on some: a towel refused before is spread to
  87%, a towel from 85% to 94%, a napkin from 85% to 96%; two towels
  go from 96% and 90% to 88%.
  Planning a way natively took 10–20 s at that pace (each take is
  simulated and then played again; the cloth's solver is most of it),
  about twice as long at a real cell's (below), where the page plans two
  ways at a time. The page shows what it predicted against what it got.

<p align="center">
  <img src="two-arms.gif" alt="Two Pandas across a table: one lifts a crumpled towel by its highest point, the other catches its lowest corner, the first catches the corner beside it, they hold the edge up as a curtain and lay it flat on the table" width="540">
</p>

<p align="center">
  <img src="web-cloth.png" alt="The Cloth tab: the Panda has pinched a corner of a white towel with blue bands and is lifting it to fold it onto the opposite corner, marked by a blue ring" width="900">
</p>

### Two arms, planned together

The **Two arms** tab stands two Pandas facing each other across one table.
Every free move is one move of both arms, planned by `DualArmPlanner` (14
joints): checked along all of it against the table, each arm itself, and
the other arm, which it keeps 2 cm away (collision capsules). It is paced
like a real cell: joints at 50% of the Panda's top speed and fingertips
at most 0.25 m/s.
- **Random goals**, then **Plan & move both**: a goal for each hand over
  the table. The page says whether the arms would have touched moving
  straight.
- **Hand over a bar**: arm 1 picks the bar and brings it to the middle, arm 2
  grasps it beside arm 1's hand, arm 1 lets go and backs off, and arm 2
  sets it down on its side.
- **Carry a box together**: both hands grasp the ends of a 44 cm box and
  follow it as it is lifted, carried across while turning 40°, and set down.
  So the hands keep its length between them.

The held object is not collision-checked. In the module's tests, natively,
random goals for both hands plan in a median 2–3 ms; 15 of 40 needed
RRT-Connect, because moving straight the arms would touch. Each task plans
in 10–17 ms. In the browser, in the take the README's montage shows, the handover planned in
28 ms, the carry in 16 ms and the random goals in 18 ms.

### Cubbies: a hard scene

Choose **cubbies (narrow, hard)** in the Plan tab. It is a 3 x 3 cabinet
of cells 28 cm wide and 26 cm tall. The hand is 21 cm across, so it clears
each side by about 3.5 cm. The arm starts with its hand level in one cell,
and the goal is another; Random goal picks another cell. The page plans it
the way a cell would be programmed (`plan_reach`):
- straight out along the hand's approach;
- across the cabinet's face, straight if that is clear, else a planned
  transit;
- straight in.

Every leg is checked continuously. If a straight leg is not clear, the
whole move becomes one planned transit. It plans in 7–25 ms on a desktop
(the module's tests, natively), and somewhat slower in the browser.

### How it is drawn

The arm is drawn from the Panda's visual meshes (`web/site/panda_visual.glb`,
built by `tools/visual/panda_glb.py` from moveit_resources_panda_description;
BSD, meshes from Franka Emika, Apache-2.0). The planner checks it as convex
hulls of its collision meshes: add `?hulls` to the page's address to see
those instead.
Both pages stand their robots in the same cell (`web/site/cell.js`):
- a floor mat inside safety tape and a keep-out line, and a fence of clear
  panels with warning signs and a stack light;
- walls with high windows and ceiling panels;
- parts racks, an electrical cabinet (screen and emergency stop), a
  workbench with a monitor, a pallet of boxes, a door and a fire
  extinguisher;
- the robot's cable along the floor to the cabinet.

Both pages render with ground-truth ambient occlusion (three.js
`GTAOPass`), which gives contact shadows under the robot and in corners;
`?ao=0` turns it off. On the "Your robot" page the cell is sized to the
arm's reach.
The page is `web/site`, the module `web/src/lib.rs`; build it with
`web/build.sh` (Rust's `wasm32-unknown-unknown` target and npm, for
three.js) and serve `web/site` with any static server.

