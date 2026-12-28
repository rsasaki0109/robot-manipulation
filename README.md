# robot-manipulation

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/hero.png">
    <img src="docs/hero.gif" alt="Two 6-DOF arms share a workspace with a resting hand that is forecast to withdraw at t = 2 s. The classical direct sweep stops in front of the hand, waits 1.8 s and arrives at 3.00 s; the learned via-point route swings under the hand's forecast, certifies, and arrives at 1.40 s" width="900">
  </picture>
  <br><sub>Rendered with the <a href="https://github.com/rsasaki0109/RobotNativeEngine">Robot Native Engine</a> wgpu renderer from the planned trajectories of <code>examples/arm_shared_workspace.rs</code>. The arm is drawn as its collision model; the learned route keeps at least 0.21 m from the hand. Rendered before <code>ForecastDetourProposer</code>: the example now selects that classical route around where the hand will be, arriving at 1.10 s.</sub>
</p>

Arm motion and grasp planning around a world that keeps moving, with learned
and classical stages behind the same certifiers. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

A motion planner that treats the workspace as static has two options when a
person reaches into it: stop, or replan from scratch. `robot_manipulation`
plans against the person's forecast instead:

- `SerialChain`: a serial arm of revolute and prismatic joints, from DH
  parameters or URDF (`SerialChain::from_urdf`; `from_urdf_file` also
  finds the arm and reads its collision meshes), with forward kinematics,
  capsule collision geometry (from URDF collision primitives or meshes, or
  a sphere chain along the links), optional exact convex hulls that decide near
  contact (`SerialChain::from_urdf_with_hulls`; GJK lower bounds against
  the arm itself and the scene), self-collision checking (pairs from an
  SRDF, as MoveIt does, or sampled) and damped-least-squares position and
  full-pose IK. `assets/panda_arm.urdf` is a Franka Panda whose capsules
  contain MoveIt's collision meshes, and `assets/panda_hulls.txt` those
  meshes themselves (they are convex); `tests/urdf.rs` checks its
  kinematics against Franka's published DH parameters (to 1e-12) and plans
  around a self-collision.
- `MotionProblem`: a static `ManipScene` plus a `robot_foresight::ForecastSet`
  of predicted agents (hands, people, other arms). `segment_is_clear` checks
  a straight joint motion against the scene and the arm itself along its
  whole length, not at samples (conservative advancement with per-link
  motion bounds); planner edges and retimed paths go through it.
- `time_scale_path`: path-velocity decomposition. Any geometric joint path is
  retimed by a search over (path position, time), so the arm slows, waits and
  resumes around the predicted motion. Every motion proposer reuses it.
- Motion proposers `DirectJointProposer`, `RrtConnectProposer`,
  `ForecastDetourProposer` (RRT-Connect around where forecast agents will
  be over the next few seconds, retimed against the forecast itself) and
  `LearnedViaPointProposer`, gated by `MotionCertifier`.
- Grasps: `AntipodalGraspSampler`, `AntipodalQualityCritic`,
  `LearnedGraspScorer` and `ReachabilityCertifier`, which certifies the
  pre-grasp and grasp tool poses (approach and jaw direction, not only
  position) by IK and returns the joint configurations.
- Active grasping: `ObjectBelief` is a particle belief over a bar's planar
  pose and centre of mass. `best_grasp` picks the top-down grasp most likely
  to lift it; `grasp_outcome` is the quasi-static contact model (a finger
  lands on the top face, the jaws close on air, the bar slips or holds), and
  each outcome is an observation (`observe_over`, `observe_clear`,
  `observe_jaws_aligned`, `observe_wrist_torque`). `choose_action` probes
  before it grasps: it touches the bar or hefts it (`ManipAction`), picking
  the probe expected to raise the best grasp's success probability most,
  and grasps once that probability is high.
- Moving while perceiving: `run_episode` picks a box off a conveyor with a
  wrist camera (`WristCamera`: rate, latency, range-dependent noise), a
  Kalman filter that fuses delayed frames at their capture time and predicts
  forward (`MotionFilter`), a task-space MPC (`TaskSpaceMpc`) and a joint
  servo, all on one simulated clock at their own rates. `Architecture`
  chooses between re-planning continuously (`Streaming`) and stopping to
  look, then running one open-loop plan (`StopAndGo`).
- `default_motion_pipeline` and `default_grasp_pipeline` assemble the
  classical stages of a `robot_foresight::HybridPipeline`.
- `tuning` and the `robot-manipulation-mcp` server (feature `mcp`): tunable
  parameters and deterministic train/test benchmark suites, for an AI agent
  to tune (see [Tuning with an agent](#tuning-with-an-agent)).

## MoveIt 2's pains, measured

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/pains.png">
    <img src="docs/pains.gif" alt="MoveIt 2's own trajectories replayed and checked in the browser: the Panda's hand cuts a 6 mm panel and the SO-101's gripper goes up through a shelf board, while this crate's paths for the same queries go over the panel and out from under the board; then MoveIt's fix and what it costs, a failed plan explained by name, and the SO-101 planned from its URDF folder alone" width="720">
  </picture>
  <br><sub>MoveIt 2's own trajectories and this crate's, for the same queries, replayed and checked frame by frame in the browser demo (<a href="docs/pains.mp4">MP4</a>; <code>tools/pains</code>).</sub>
</p>

Each claim below is measured against MoveIt 2 (ROS 2 Jazzy, OMPL
RRT-Connect, its default configuration) on the same queries, with every
path checked by MoveIt's own collision checker on the meshes. The method
and every table are in [Against MoveIt 2](#against-moveit-2).

| MoveIt 2 | here | measured on |
|---|---|---|
| Returns paths through thin obstacles: OMPL checks an edge at samples, so a link can step over a board between two: 2–5% of the Panda's paths, 15–19% on the SO-101's shelves | None, on every query of every set: each edge is checked continuously (clearance against how far the arm can sweep) | Panda, SO-101, X2 |
| The fix is a finer `longest_valid_segment_fraction`, which costs time in proportion and still leaves about one path in a hundred (the corners its time parameterization rounds off) | No knob to set. Against MoveIt at 1/5 and 1/10 of its default spacing this crate is 55–170× quicker on the Panda's thin obstacles, 15–40× on the SO-101's shelves and 120–250× on the X2's | Panda, SO-101, X2 |
| Median 7–37 ms per plan; misses 3–5% of the Panda's queries (`ValidateSolution` rejects its own trajectory) | Median 0.8–4.3 ms; solves every Panda query, and all but one of the SO-101's and X2's 1000 | Panda, SO-101, X2 |
| `PLANNING_FAILED`, with no reason | `MotionProblem::diagnose`: which link hits which box or link, how deep, where along the straight path | Panda |
| Switching planners means rewriting the code around them | A MoveIt planner plugin: keep MoveIt and its configuration, name the pipeline `robot_manipulation`. Through MoveIt's own pipeline and its own check: every query solved, none colliding, median 1.1–1.5 ms against OMPL's 8.6–11.9 ms (1.3–1.7 ms against 23–25 ms for pose goals) | Panda |
| ROS 2, a Setup Assistant package (41 files for the Panda), colcon, launch files | A URDF: the arm, its meshes and its self-collision pairs are read from it, in Rust or in [a browser](https://rsasaki0109.github.io/robot-manipulation/urdf.html) | Panda, SO-101, X2, G1 |

The two collision models agree: on 3000 random Panda configurations
the two checkers give the same verdict on every one. Where this crate
loses: [plainmp](#against-plainmp) plans 6–14× quicker by the median
(with a sphere model that disagrees with MoveIt's on 13% of states), and the
[limits](#limits) list what is not modelled.

## Try it in your browser

**[rsasaki0109.github.io/robot-manipulation](https://rsasaki0109.github.io/robot-manipulation/)**:
a Franka Panda planned live by this crate compiled to WebAssembly, with no
server behind it. **[Your own robot](https://rsasaki0109.github.io/robot-manipulation/urdf.html)**:
drop a robot's folder (its URDF and the STL / OBJ meshes it names) on the
page and it is planned the same way, in the browser, with no SRDF or
configuration package; the files are not uploaded.

<p align="center">
  <a href="docs/features.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/features.png">
    <img src="docs/features.gif" alt="A montage of the page, captured from it: Plan, the Panda goes around a post on a planned path; Pick and place, a cube is grasped, carried and set down; Active manipulation, the arm touches beside a bar twice, finds it, hefts it, then grasps it over its heavy end and lifts it; Cloth, a towel is crumpled; then two Pandas look ahead by simulating the whole move, lift the towel by its highest point, catch its lowest corner and the corner beside it, catching with the pads, hold it up as a curtain, draw the edge out and let go of it above the table so it falls flat, at a real cell's pace; the closing card shows 43% to 95% predicted, 95% got, and 71 to 96% if the table's friction is half or one and a half times what was assumed or the towel is 1 cm off" width="900">
  </picture></a>
</p>

<p align="center"><sub>Captured from the page (<a href="docs/features.mp4">MP4</a>). Each frame
advances the page by exactly 1/30 s, so the motion plays at the page's own pace;
the parts marked sped up are sped up in the video only. The look-ahead was slower
on the capture machine than the page reports, so that part says only "sped up".</sub></p>

<p align="center">
  <a href="docs/hand.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/hand.png">
    <img src="docs/hand.gif" alt="Captured from the page: a hand rests where the Panda's straight sweep passes and withdraws after 2 s. Planned blind to it, the arm hits it at 0.30 s and the hand turns red; told the hand's forecast but kept to the straight path, the arm waits 1.8 s and arrives at 2.90 s, 2.4 cm from it; with the default pipeline it goes around where the hand will be and arrives at 1.10 s, 5.6 cm from it" width="900">
  </picture></a>
</p>

<p align="center"><sub>The same query three ways, captured from the page's Plan tab at its own pace
(<a href="docs/hand.mp4">MP4</a>, <a href="tools/hand">how</a>).</sub></p>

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
  <img src="docs/two-arms.gif" alt="Two Pandas across a table: one lifts a crumpled towel by its highest point, the other catches its lowest corner, the first catches the corner beside it, they hold the edge up as a curtain and lay it flat on the table" width="540">
</p>

<p align="center">
  <img src="docs/web-cloth.png" alt="The Cloth tab: the Panda has pinched a corner of a white towel with blue bands and is lifting it to fold it onto the opposite corner, marked by a blue ring" width="900">
</p>

The arm is drawn from the same convex hulls it is collision-checked with.
The page is `web/site`, the module `web/src/lib.rs`; build it with
`web/build.sh` (Rust's `wasm32-unknown-unknown` target and npm, for
three.js) and serve `web/site` with any static server.

## Showcase

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/montage.png">
    <img src="docs/montage.gif" alt="Four planned scenes: a hand reaches into the arm's sweep and out again, and the retimed sweep waits 1.2 s and arrives at 2.40 s; the classical sweep and the learned via-point route around a resting hand; RRT-Connect goes over a post that blocks the direct sweep and arrives at 1.10 s; antipodal grasp candidates on a box, the selected one certified by IK and reached around the table and the object" width="900">
  </picture>
  <br><sub>Every pose is planner output, rendered with the Robot Native Engine. Scenes 1, 3 and 4 plan against the floor, the mount and the table drawn with them. In scene 4 only the final approach, where the gripper meets the object, ignores the object.</sub>
</p>

### Active manipulation

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/probe.png">
    <img src="docs/probe.gif" alt="Split view of the same bar, whose camera estimate is about 3 cm off and whose steel-headed end is heavy, from the same starting belief. Left, reactive: grasp 1 lands a finger on the top face, grasp 2 closes on the bar but it turns in the grip, grasp 3 lifts it: two failed grasps. Right, active: it touches beside the believed bar and finds nothing, touches again, hefts the bar 2 cm to read the wrist torque and sets it down, then grasps over the centre of mass once and lifts it: no failed grasp, but it finishes about 2 s later. A closing card gives the 200-bar statistics" width="900">
  </picture>
  <br><sub>Both panels start from the same belief over the bar's pose and centre of mass. Left grasps where success is likeliest and learns only from its failures. Right runs <code>ObjectBelief::choose_action</code>: each touch or heft is the probe expected to raise the chance of a good grasp most, and it grasps once that chance is 90 %. Every reading is <code>action_reading</code> on the hidden true state. Red dot: a touch that met the bar; grey: one that went past it. Blue dots: possible bar centres; orange: possible centres of mass.</sub>
</p>

`cargo run --release --example active_probe` over 200 random bars (position
±2.2 × 1.5 cm, yaw ±0.12 rad, centre of mass ±6 cm, at most 12 actions):

| policy | lifted | lifted on the 1st grasp | failed grasps per bar | probes per bar | actions per bar |
|---|---|---|---|---|---|
| one-shot | 18.0 % | 18.0 % | 0.82 | 0 | 1.00 |
| reactive | 100 % | 18.0 % | 1.19 | 0 | 2.19 |
| active | 99.5 % | 94.5 % | 0.12 | 3.25 | 4.36 |

Probing first trades failed grasps for more, gentler actions: the active
policy takes twice as many actions, and in the video it lifts the bar about
2 s later than the reactive one. It pays off where a failed grasp costs
more than a touch (a bar that is dropped, knocked over or damaged), which
this model does not price.

The world here is the same simplified model the planner scores with, not
a physics engine: the video shows the belief loop, not sim-to-real
robustness.

### Moving while perceiving

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/conveyor.png">
    <img src="docs/conveyor.gif" alt="Split view of a box on a conveyor whose speed wobbles by 15 %. Left, stop-look-plan-move: the arm stops, looks for 0.5 s, runs its intercept plan blind, misses, lifts, looks again and grasps at 3.93 s. Right, perception, MPC and servo running at once: the arm tracks the box, descends once the estimate is sharp and grasps at 1.57 s. A closing card gives the 50-seed statistics" width="900">
  </picture>
  <br><sub>Both panels run <code>run_episode</code> on the same scene, seed and camera noise; only the architecture differs. Blue dots: camera frames as they reach the estimator (grey: frames the stop-and-go arm ignores while moving). Ring: the estimate the planner acts on. Coloured dots: the tool path it intends.</sub>
</p>

`cargo run --release --example conveyor_pick` over 50 seeds (camera 30 Hz
with 60 ms latency, MPC 50 Hz, servo 500 Hz, tool limits 0.6 m/s and
3 m/s², both filters told that the belt runs along y):

| belt | architecture | grasped | median | p90 |
|---|---|---|---|---|
| steady 15 cm/s | stop-and-go, look 0.5 s | 50/50 | 1.93 s | 4.23 s |
| steady 15 cm/s | stop-and-go, look 1.0 s | 49/50 | 2.30 s | 2.30 s |
| steady 15 cm/s | streaming | 50/50 | 1.69 s | 1.77 s |
| ±15 % wobble | stop-and-go, look 0.5 s | 37/50 | 1.95 s | 4.35 s |
| ±15 % wobble | stop-and-go, look 1.0 s | 26/50 | 2.28 s | 2.33 s |
| ±15 % wobble | streaming | 50/50 | 1.71 s | 2.15 s |

On a steady belt a careful stop-and-go arm gets there, about 0.6 s later.
When the belt's speed wanders, a plan extrapolated from one look goes stale
before it lands, and retrying costs a full stop-look-plan cycle each time;
the streaming arm keeps correcting and does not notice. It is not faster on
every seed (stop-and-go wins seeds 1 and 9 with the 0.5 s look), and the
video's seed 5 is one where stop-and-go misses once. The world is a
kinematic simulation with the same contact model the planners use, not a
physics engine; planning compute time is charged to neither architecture.

## Example

```bash
cargo run --example arm_shared_workspace
```

An antipodal grasp is chosen by friction and a learned scorer and certified by
IK. The swing across the table must pass where a hand rests until t = 2 s: the
classical direct sweep waits 1.8 s and arrives at 3.00 s, while a learned
via-point route swings the arm under the hand, certifies, and arrives at
1.40 s. The models are labelled stand-ins with the shapes a trained network
would have.

The GIF above is rendered from this example's planned trajectories by
[`tools/hero`](tools/hero), a separate Rust crate (it pulls in wgpu) that
draws the 3D frames with RNE's renderer, adds the labels and timeline from the
same trace, and encodes the GIF and a still poster:

```bash
cargo run --example arm_shared_workspace -- --trace > target/hero-trace.jsonl
cargo run --release --manifest-path tools/hero/Cargo.toml -- target/hero-trace.jsonl docs/hero.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- montage docs/montage.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- probe docs/probe.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- conveyor docs/conveyor.gif
```

The montage and the active-manipulation video plan and simulate their scenes in
the tool itself (`tools/hero/src/montage.rs`, `tools/hero/src/active.rs`, `tools/hero/src/active/probe.rs`);
the conveyor video renders two `run_episode` runs (`tools/hero/src/conveyor.rs`).

No GPU is needed: Mesa's lavapipe Vulkan driver (`mesa-vulkan-drivers`)
renders it on the CPU in about 30 s.

## Use

```toml
[dependencies]
robot_manipulation = { git = "https://github.com/rsasaki0109/robot-manipulation" }
```

```bash
cargo test
cargo bench --bench planning
```

`benches/planning.rs` times the example's swing past a resting hand
(`shared_workspace`, where retiming around the forecast dominates) and a post
that forces RRT-Connect to search (`post`). On one cloud CPU core the full
motion pipeline takes about 2.5 ms and 0.3 ms respectively; the grasp
pipeline, which solves full-pose IK for each candidate, about 0.8 ms.

Dependencies: `robot_foresight`, `glam`, `serde`, `roxmltree`.

## Against MoveIt 2

![Median planning time against the share of queries answered with a collision-free path, for robot_manipulation, MoveIt 2 and plainmp](docs/planner_comparison.svg)

Each dot is one run of one query set (details below and in "Against
plainmp"); up and left is better. The same picture on two other arms
loaded from their URDFs, the SO-101 and the AgiBot X2, is in "Against
MoveIt on these URDFs". A query counts when the planner
returned a path that MoveIt's own collision checker finds free; plainmp's
share includes the queries it does not attempt because their start or
goal collides in its sphere model. Drawn by `bench/plot_comparison.py`.

`bench/moveit` plans the same Franka Panda queries with this crate and with
MoveIt 2 (ROS 2 Jazzy, OMPL RRTConnect, `moveit_resources_panda`), in three
scenes (no obstacles, a table with a post, a bookcase), and checks every
returned path with MoveIt's own collision checker on the Panda's meshes
(waypoints interpolated at 0.01 rad). One machine, single-threaded.
The same comparison on URDFs read as they are, the SO-101 and AgiBot's
X2 Ultra arm, is in "Against MoveIt on these URDFs" below: medians of
1.2–1.6 ms against MoveIt's 7–37 ms, every path collision-free against
95–100% of MoveIt's; on queries sampled free in MoveIt's model it solves
99% (SO-101) and all (X2) of them.

The collision models agree: on 3000 random configurations (1000 per scene)
this crate and MoveIt give the same verdict on every one. Capsules are the
quick first test and the Panda's convex collision meshes decide near
contact, so nothing MoveIt calls colliding is free here and nothing it
calls free is lost.

Three runs of each planner (this crate with three seeds, MoveIt three
times), ranges across the runs; the times vary as much between two runs
of the same seed on this machine (median 3.0–3.9 ms, p95 27–35 ms for
this crate on the second set, before the change below).

Queries sampled free in this crate's model (300, all free for MoveIt):

| | solved | median | p95 | median path | collision-free paths |
|---|---|---|---|---|---|
| robot_manipulation | 300/300 ×3 | 1.1–1.4 ms | 9–14 ms | 5.26–5.28 rad | 300/300 ×3 |
| MoveIt 2 | 286–292/300 | 9.6–11.9 ms (own `planning_time` 4.5–5.6 ms) | 28–30 ms | 5.23–5.28 rad | 278–284 |

Queries sampled free in MoveIt's model (300):

| | solved | median | p95 | median path | collision-free paths |
|---|---|---|---|---|---|
| robot_manipulation | 300/300 ×3 | 1.1 ms | 8–10 ms | 5.29–5.30 rad | 300/300 ×3 |
| MoveIt 2 | 288–292/300 | 10.4–10.8 ms (own `planning_time` 4.8–5.4 ms) | 25–29 ms | 5.34–5.39 rad | 278 ×3 |

So this crate solves every query with a collision-free path, MoveIt
misses 3–5% and returns a colliding path for a further 2–5%, and the
median is about 10× quicker (most queries need only the straight joint
path, which this crate checks, retimes and certifies in about 1 ms). The
p95, set by the queries that need a search, is about a third of MoveIt's
(8–14 ms against 25–30 ms).

MoveIt's failures are trajectories its own `ValidateSolution` rejected, and
its colliding paths are ones that check passed: both come from collisions
between the discretely checked states of OMPL and the time-parameterized
trajectory.

How MoveIt's trajectories are checked here: its pipeline ends with a time
parameterization (TOTG) that rounds the path's corners (up to 0.1 rad off
the path OMPL checked) and samples the result every 0.1 s, then checks
those samples (`ValidateSolution`). Straight lines between 0.1 s samples
are not the trajectory: on a fast arm they cut its curves, and they can
both report collisions it does not have and miss ones it has. So
`moveit_bench.py` and `urdf_bench.py` run the same parameterization (MoveIt's
defaults) themselves after planning, timed with it, and keep its samples
every 5 ms; the 0.1 s samples among them are checked as `ValidateSolution`
checks them (a collision fails the plan), and the 5 ms samples are what
is validated. (MoveIt's `planning_time` above leaves the parameterization
out.) Earlier versions of this README validated straight lines between
MoveIt's 0.1 s samples: on the Panda that changed MoveIt's counts by a
few queries either way; on the SO-101, whose joints turn 10 rad/s, it
had counted collisions the trajectory does not have (below, "Against
MoveIt on these URDFs"). `SPARSE=1` keeps MoveIt's own output. Every path this crate returned was free in MoveIt's own check,
because edges and retimed paths are checked continuously, not at samples.

The queries the straight joint path cannot solve are where the planners
differ (74 of the first set):

| straight path blocked | solved | median | p95 | median path | collision-free paths |
|---|---|---|---|---|---|
| robot_manipulation | 74/74 ×3 | 6.3–10 ms | 17–26 ms | 6.53–6.72 rad | 74/74 ×3 |
| MoveIt 2 | 60–66/74 | 18–21 ms | 34–40 ms | 6.72–7.04 rad | 52–58 |

MoveIt's times and lengths are over the queries it solved, which leaves
out the hardest. The paths are short because shortcuts run between
random points anywhere on the path, not only between its vertices
(RRT-Connect with a 1.5 rad step leaves three or four), and they are
quick to find because edges that pass within 2 mm of an obstacle count
as blocked instead of being chased to contact (less where the start or
goal is closer than that). The search gives up after 20 000 samples (about
1 s at worst); with 5 000, one query of the table scene failed for one
seed in twelve (4 of 50), and with 20 000 for none of 50. Restarting the
trees every 2 000 or 5 000 samples instead of growing them did no better.

The edge check advanced at most 0.05 rad a step, a cap left from when
edges were checked only at samples; the check is exact at any step, and
capped at 0.5 rad, as the retimed path's check already was, the search
takes the same decisions (the same paths, seed for seed) about a quarter
sooner (blocked queries: median 17.5 → 13.3 ms, p95 about 41 → 33 ms over
three seeds of each set). Kept from the same search: the three points in
the middle each edge check looks at first (none or one is slower by a
fifth to a half, seven is the same), the 2 mm edge slack (1 or 5 mm is
the same), and edges kept whole (adding the clear part of a blocked edge
to the tree is a quarter slower).

Each step of the edge check measured every collision sphere against the
scene and every self-collision pair, though a sphere or pair with slack
s stays clear for the next s / rate of the motion whatever the others
do. Now each is measured again only when that runs out, with those due
within three of the last step's length (one at a time is slower than
measuring all: the steps get many and short), and capsules are measured
again by their hulls only within 1 cm (5 cm before; farther, the capsule
gap gives about as long a step without a hull distance). The search takes
the same decisions bar a few grazing edges, and the blocked queries take
median 8.5–9.8 ms (from 13–15), p95 17–24 ms (from 32–41), the slowest
query 0.5 s instead of 1 s.

Three more cuts, each measured by instruction count as well, as the
wall-clock times of single runs vary by a third: the links are placed once
per step of the check for the spheres, the capsules and the hulls alike
(it was up to four times, about a tenth of the check); RRT-Connect's paths
are retimed without checking their edges again, which the search had
already found clear with slack to spare (an eighth of the planning; the
certifier still checks the result); and in the default pipeline
RRT-Connect stays out of queries the straight path solves
(`DetourProposer`), where it only proposed that path again and it was
retimed, priced and certified twice. Most queries take half as long
(median 1.1 ms from 2.2).

Lazy RRT-Connect (trees grown with only their new configurations
checked, a path's edges checked once it joins the trees, a blocked edge
cut off with all beyond it) was no quicker: a configuration's full
clearance now costs about as much as an edge check, and trees grown
across obstacles find many paths that fail. On the blocked queries the
median was 7–10 ms against 6–9 ms, the p95 13–27 ms against 11–22 ms, and
the slowest query 4.2 s against 0.6 s.

Vectorizing the checks found little to vectorize: the instructions spread
over link placement, sphere-box distances, GJK on the hulls and the self
pairs, none above 5%. Placing only the capsules with a sphere due cut
5% of the instructions; scanning hull vertices four lanes at a time
(coordinates stored as columns) added 4% and ran slower. Neither was
kept; plainmp's lead comes from checking points of a sphere model rather
than whole motions of the meshes' hulls, not from vector instructions.
A sphere screen in front of the exact check (an edge refused where a
capsule's axis enters a box at 1, 3 or 7 evenly spaced points) changed
no path and saved nothing: the exact check already looks at the middle
of an edge first, and an edge that is clear has to be checked whole
either way. Blocked-query medians were 6.8–9.7 ms against 6.3–6.5 ms.

On the blocked queries: about 3 % shorter paths, a median a third to a
half of MoveIt's and a p95 about half (17–26 ms against 34–40 ms), from
one machine. Durations are not compared (velocity
limits only here, velocity and acceleration in MoveIt). Setup and caveats:
`bench/moveit/README.md`.

### Inside MoveIt 2: the planner as a plugin

`ros/robot_manipulation_moveit` is a MoveIt 2 planner plugin
(`robot_manipulation/Planner`, C++ over this crate through a C
interface). It replaces OMPL in MoveIt's planning pipeline, and nothing
else changes: MoveIt's request adapters run before it and its
`ValidateSolution` checks the result. It takes joint-space goals or a
pose of the hand (turned into joints by this crate's IK), and the
planning scene's boxes. The trajectory is timed by the plugin on the path
it checked: from rest to rest along each straight stretch, within the
joints' velocity and acceleration limits. It is sampled every 0.1 s and at
each corner, so the straight motion between two samples is the checked
path. MoveIt's time parameterization is left out, because it would round
those corners off the checked path. Build and setup are in
[its README](ros/robot_manipulation_moveit/README.md).

The same queries as above, planned through `moveit_py` with
`PIPELINE=robot_manipulation` (`moveit_bench.py`), against the OMPL
pipeline (three runs, from the tables above). Times are of the whole
`plan()` call, MoveIt's adapters and its check included. Every path was
then checked with MoveIt's mesh checker, at 0.002 rad for the thin
scenes. Two runs each:

| set | pipeline | solved | median | p95 | collision-free paths | trajectory (median) |
|---|---|---|---|---|---|---|
| first (300) | robot_manipulation | 300, 300 | 1.1–1.2 ms | 7.5–7.6 ms | 300, 300 | 2.35 s |
| first (300) | OMPL | 286–292 | 9.6–11.9 ms | 28–30 ms | 278–284 | 2.32–2.34 s |
| MoveIt-free (300) | robot_manipulation | 300, 300 | 1.4 ms | 7.7–8.3 ms | 300, 300 | 2.41 s |
| MoveIt-free (300) | OMPL | 288–292 | 10.5–10.8 ms | 26–29 ms | 278 ×3 | 2.40 s |
| thin (200) | robot_manipulation | 200, 200 | 1.2–1.4 ms | 4.8–6.2 ms | 200, 200 | 2.31 s |
| thin (200) | OMPL | 195–197 | 8.6–10.2 ms | 23–28 ms | 189–192 | 2.27 s |
| thin shelves (100) | robot_manipulation | 100, 100 | 1.5 ms | 6.1–6.6 ms | 100, 100 | 2.41 s |
| thin shelves (100) | OMPL | 94–95 | 9.7–11.4 ms | 27 ms | 89–93 | 2.37–2.41 s |

The trajectories take about as long as OMPL's after TOTG. Where the
straight path is free they are the same to the hundredth of a second;
around obstacles they stop at each corner, where TOTG blends, so they can
take longer. In 15 queries tried, the ones around an obstacle took 1.4–1.8×
TOTG's time.

The same queries with the goal given as the pose of `panda_hand` instead
of the joints (`POSE=1`: moveit_py's pose goal, within 1 mm and 0.01 rad
about each axis). The planner chooses the goal's joints: OMPL samples
them with MoveIt's IK, and the plugin uses this crate's. Two runs each:

| pose goals | pipeline | solved | median | p95 | collision-free paths | trajectory (median) |
|---|---|---|---|---|---|---|
| first (300) | robot_manipulation | 300, 300 | 1.3–1.7 ms | 6.7–7.2 ms | 300, 300 | 2.03 s |
| first (300) | OMPL | 288, 285 | 23–24 ms | 48–57 ms | 278, 277 | 2.28–2.32 s |
| thin (200) | robot_manipulation | 200, 200 | 1.4 ms | 5.3–5.5 ms | 200, 200 | 2.00 s |
| thin (200) | OMPL | 196, 194 | 24–25 ms | 45–48 ms | 192, 190 | 2.28–2.29 s |
| thin shelves (100) | robot_manipulation | 100, 100 | 1.4–1.6 ms | 6.2–7.4 ms | 100, 100 | 2.00 s |
| thin shelves (100) | OMPL | 94, 98 | 23 ms | 39–47 ms | 89, 89 | 2.25–2.41 s |

The plugin's goals end within 0.9 mm and 0.01 rad of the pose, and most
exactly on it. Its IK starts from the current joints, so it finds the
goal nearest the start, and its trajectories are about 12% shorter in
time.

### Thin obstacles: MoveIt's speed–safety knob, not needed here

![MoveIt 2's own path for a thin-panel query, replayed in the page: the gripper cuts a 6 mm panel; this crate's path for the same query goes over it; then a goal inside a post, with the links that touch it named and the post lit red](docs/moveit.gif)

MoveIt 2's own trajectory for one of the queries below (its time
parameterization sampled every 5 ms), replayed in the browser demo and
checked there frame by frame: the hand cuts the 6 mm panel by 0.9 cm. This crate's path for the same query goes over it. Then a goal
inside the post, explained (next section). Captured by `tools/moveit`
([MP4](docs/moveit.mp4)).

MoveIt checks a motion at samples along it, so an arm can step over
anything thinner than the gap between two samples. The documented fix is
to lower `longest_valid_segment_fraction`, which costs planning time
roughly in proportion. This crate checks each edge continuously (a
motion is accepted only where the clearance left covers how far the arm
can sweep), so there is no such knob and nothing thin gets stepped over.

`SCENES=thin panda_bench queries` makes two scenes on the table: a 6 mm
panel standing across it, and a 1 cm bar above it with a 1 cm post. 100
queries each, all free in MoveIt's model too. MoveIt's paths are checked
by MoveIt on the meshes at 0.002 rad, five times finer than above. Three
runs of each (this crate with three seeds; MoveIt with `LVSF` set in
`moveit_bench.py`):

| thin scenes (200) | solved | median | p95 | colliding paths |
|---|---|---|---|---|
| robot_manipulation | 200/200 ×3 | 1.1–1.6 ms | 6–9 ms | 0 ×3 |
| MoveIt 2, default 0.005 | 195–197 | 8.6–10.2 ms | 23–28 ms | 8, 3, 3 |
| MoveIt 2, 0.001 | 200/200 ×3 | 88–94 ms | 163–173 ms | 0, 2, 2 |
| MoveIt 2, 0.0005 | 200/200 ×3 | 174–183 ms | 323–366 ms | 0, 1, 1 |

(MoveIt's trajectories checked at 5 ms samples, as above.) At its
default MoveIt returns a path through a thin obstacle for 2–4% of the
queries. Ten times the resolution takes 10–20× the time and still leaves
one or two: the finer check covers OMPL's path, not the corners the time
parameterization rounds off it. This crate is about 100× quicker than
MoveIt at that resolution, with none.

The same queries make a third scene, three 1 cm shelves in front of the
arm (0.4 m deep, 0.6 m wide, at 0.15, 0.4 and 0.65 m; listed last, so
the queries above are unchanged). 100 queries, all free in MoveIt's model
too, checked the same way, at MoveIt's default resolution:

| thin shelves (100) | solved | median | p95 | colliding paths |
|---|---|---|---|---|
| robot_manipulation | 100/100 ×3 | 0.8–0.9 ms | 5.7–6.7 ms | 0 ×3 |
| MoveIt 2, default 0.005 | 94, 95, 95 | 9.7–11.4 ms | 27 ms | 3, 2, 5 |

### Why a plan failed, not just that it did

Where MoveIt answers `PLANNING_FAILED` (or "Unable to solve the planning
problem"), `MotionProblem::diagnose` says what is in the way, by name:
joints of the start or goal outside their limits; which link touches
which box, sphere or other link at the start and goal, and how deep;
which stretches of the straight joint motion collide, and with what; and
how boxed in the start and goal are (the share of configurations within
0.2 rad that are free, low where a search struggles to get out).
`Diagnosis::summary` puts it in sentences:

```text
The goal collides: panda_hand into box 1 (3.6 cm).
The straight joint motion is blocked: 66–77% of the way, panda_link6 into box 1 (0.4 cm).
The goal collides: panda_link5 into panda_hand (6.0 cm), panda_link5 into panda_link7 (4.8 cm).
```

It takes 10–20 ms for the Panda in the benchmark's scenes. The verdicts
are those of the planner's own check (the exact convex link meshes near
contact); the depths come from the capsules, as an estimate. In the
browser demo a goal in collision, or a plan that fails, is explained the
same way and what is in the way is lit red.

### Setup: a URDF, nothing else

MoveIt 2 needs ROS 2, then a configuration package made with its Setup
Assistant, built with colcon and launched. For the Panda that package
(`moveit_resources_panda_moveit_config`) holds 41 files: SRDF, kinematics,
joint limits, a planning config per planner (OMPL, CHOMP, STOMP, Pilz),
controllers, ros2_control xacros and launch files.

Here a URDF is enough. The arm's base and tip are found in it
(`SerialChain::urdf_arm_ends`: from the root link to where the fingers or
jaw branch off; the fingers ride on the hand, closed). The collision
meshes it names are read (`SerialChain::from_urdf_file`: STL or OBJ,
`package://` paths found above or beside the URDF or through
`AMENT_PREFIX_PATH` / `ROS_PACKAGE_PATH`) and split into convex pieces
where a mesh is concave: each piece's hull decides near contact, inside a
capsule for the quick first test.
Self-collision pairs are sampled the way the Setup Assistant builds its
allowed-collision matrix (`with_self_collision`), so no SRDF is needed:

```sh
cargo run --release --example plan_urdf -- robot.urdf
```

```text
arm: panda_link0 -> panda_hand, 7 joints (panda_joint1, ..., panda_joint7)
collision: 11 convex pieces of the collision meshes (1204 vertices), each in a capsule; 38 self-collision pairs; loaded in 247 ms
scene: a post at 0.59 m (half the arm's 1.17 m reach)
planned 20/20 random queries: median 1.1 ms, slowest 5.9 ms; 7 needed a way around
```

Or drop the robot's folder on
[the page](https://rsasaki0109.github.io/robot-manipulation/urdf.html):
in a browser the SO-101 loads in 3.0 s and plans 20 random queries around
a post with a median of 3–4 ms; the G1's left arm (its links typed in),
1.1 ms; AgiBot's X2 Ultra's 7-joint left arm, loaded in 3.5 s, 3.5 ms.
The page can put the benchmark's three thin shelves in front of the arm
instead: 20 random queries among them, all solved, median 4.7 ms for the
SO-101 and 1.7 ms for the Panda sample.

<p align="center">
  <a href="docs/urdf.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/urdf.png">
    <img src="docs/urdf.gif" alt="The Your robot page: the SO-101's folder is chosen, its meshes are split into 28 convex pieces and it is loaded in 2.4 s, then planned to four random goals around a post in milliseconds; then the Unitree G1's folder: the arm finder takes the torso, the left arm's base and tip links are typed in, and the arm is planned to three goals in about a millisecond each" width="800">
  </picture></a>
</p>

<p align="center"><sub>Captured from the page (<a href="docs/urdf.mp4">MP4</a>,
<a href="tools/urdf">how</a>); the moves play at half speed.</sub></p>

In code:

```rust
let arm = SerialChain::from_urdf_file(Path::new("robot.urdf"), None)?;
let arm = Arc::new(arm.with_self_collision(1000, 1));
let p = static_problem(&arm, &boxes, start, goal);
let plan = default_motion_pipeline(0).decide(&p);
match plan.selected() {
    Some(sel) => run(&sel.candidate.solution), // a timed, certified trajectory
    None => eprintln!("{}", p.diagnose().summary()),
}
```

Read this way, MoveIt's own Panda URDF (`moveit_resources_panda_description`,
with its SRDF for the pairs) gives the same verdict as the bundled Panda
model, which agrees with MoveIt, on all 3000 random configurations of the
benchmark scenes, and plans the same 300 queries (all solved) a little
quicker: median 0.6–1.4 ms against 0.8–1.7 ms, as one capsule per mesh
makes fewer spheres than the hand-fitted ones
(`examples/mesh_agreement.rs`).

URDFs it was tried on, unmodified (20 random queries around a post, each
planned 20/20):

| URDF | arm found | collision model | median |
|---|---|---|---|
| MoveIt's Panda (`panda.urdf`) | `panda_link0` → `panda_hand`, 7 joints | 11 meshes, convex: 11 hulls, loaded in 0.25 s | 1.1 ms |
| `assets/panda_arm.urdf` | `panda_link0` → `panda_hand_tcp`, 7 joints | 17 capsules (primitives) | 0.9 ms |
| SO-101 (LeRobot) | `base_link` → `gripper_link`, 5 joints (jaw on the hand) | 17 meshes in 40 pieces, loaded in 1.6 s | 2.0 ms |
| Unitree G1, left arm | `--base torso_link --tip left_wrist_roll_rubber_hand`, 5 joints | 4 meshes in 11 pieces, loaded in 0.5 s | 0.3 ms |
| AgiBot X2 Ultra, left arm | `--base torso_link --tip left_wrist_roll_link`, 7 joints (the hand on the wrist) | meshes in 40 pieces, loaded in 1.2 s | 2.5 ms |
| AgiBot G1 (Genie Sim's `G1_omnipicker.urdf`), left arm | `--base arm_base_link --tip arm_l_link7`, 7 joints | 7 cylinders (primitives; the URDF has no body collision) | 0.2 ms |

How much room the pieces give back, as the volume a collision model
claims beyond the link's own solid (`convex_pieces` in `src/mesh.rs`),
counted link by link on a 1 mm grid: the union of the pieces against the
union of the link's meshes (a motor sits in its holder's hollow, so the
hollow is no room to give back):

| links | one hull per mesh | halved across the axes (before) | cut along the shape (now) |
|---|---|---|---|
| SO-101 (7 links, 13 meshes) | +78% | +50% (28 pieces) | +33% (40 pieces) |
| Unitree G1, left arm (3 links with meshes) | +98% | +24% (10 pieces) | +22% (10 pieces) |
| MoveIt's Panda (10 meshes, convex) | +0% | +0% (not split) | +0% (not split) |

A mesh is cut where its hull stands more than 5 mm off its surface, best
cut first: of the pieces still standing off, the one whose cut saves the
most volume, while a cut saves at least 4 cm³ and 1% of the mesh's hull,
up to 16 pieces. A piece's cut is the plane, across its three axes or its
three principal axes at seven places along each, whose two sides' hulls
hold the least: the planes are ranked by a quick estimate (supporting
planes in 30 directions, on a sample of 4000 triangles) and the best four
judged by their hulls. The pieces cover the surface, and a link is
reached through its surface, so a motion from a clear start meets a
piece first.

Limits, honestly: the pieces are still fuller than the mesh, where
MoveIt checks the mesh itself (+33% on the SO-101), though two pieces
near contact are judged by their mesh triangles ("Against MoveIt on
these URDFs" below), and the scene is still checked against the pieces; cuts are planes
through whole triangles, not a search over the shape as V-HACD or CoACD
do. The tighter fit makes more pairs: the SO-101's 40 pieces make 452
self-collision pairs (199 with 28 halved pieces). A pair of two pieces
near contact is refined by the distance between those two hulls (not
between all the hulls of their links), and a planned trajectory's
certificate refines pairs in the order of their capsule gaps only until
none can be closer, with warm starts from one sample to the next (the
same margin, found with half the work or less). The SO-101's median
plan is 2.0 ms on the command line (2.8 ms with the links' hulls; six
runs of the 20 queries each) and the X2's 2.5 ms (from 9.0 ms); in the
browser the SO-101 plans in 3–4 ms, about as with the halved pieces
(3 ms). The cuts cost load time (0.13 s for the Panda, 1.6 s for the
SO-101).
Pieces of more than 5000 points, or whose hull has over 1000 vertices,
are bounded by their supporting planes in 156 directions, about 1% of
their size fuller at the corners. COLLADA (`.dae`)
meshes are not read; a URDF with one falls back to a 5 cm sphere chain
along the links. Sampled self-collision pairs leave out pairs whose
capsules overlap in most poses (38 for the Panda, where its SRDF allows
91); give the SRDF when there is one. The arm finder follows a single
path, so a humanoid's links have to be named (left alone on the H1 it
picks a leg). And MoveIt is much more than a planner (perception,
controllers, execution); this compares only what it takes to plan.

#### Against MoveIt on these URDFs

![Median planning time against the share of queries answered with a collision-free path on the SO-101 and the AgiBot X2, for robot_manipulation and MoveIt 2](docs/urdf_comparison.svg)

The Panda benchmark's method on two of the URDFs above
(`examples/urdf_bench.rs`, `bench/moveit/urdf_bench.py`): 100 random
queries in free space and 100 around the post, sampled free in this crate's
model (every one is free in MoveIt's mesh model too). MoveIt 2 is given a
configuration built from the same URDF: an SRDF that checks the same link
pairs as this crate (every other pair disabled), OMPL RRT-Connect with the
Panda configuration's defaults, and the URDF's velocity limits. It checks
the meshes themselves with FCL. Every returned trajectory (sampled every
5 ms, as in the Panda benchmark) was then checked at 0.01 rad with
MoveIt's own checker on the meshes. Two runs each:

| robot | planner | solved | median ms | p95 ms | collision-free paths (mesh) |
|---|---|---|---|---|---|
| SO-101 | robot_manipulation | 200/200, 200/200 | 1.25, 1.25 | 9.8, 8.4 | 200/200, 200/200 |
| SO-101 | MoveIt 2 (OMPL RRTConnect) | 200/200, 199/200 | 8.98, 6.87 | 24.5, 24.9 | 191/200, 193/199 |
| AgiBot X2 Ultra, left arm | robot_manipulation | 200/200, 200/200 | 1.55, 1.56 | 2.8, 2.9 | 200/200, 200/200 |
| AgiBot X2 Ultra, left arm | MoveIt 2 (OMPL RRTConnect) | 200/200, 200/200 | 32.05, 37.11 | 57.3, 60.5 | 199/200, 199/200 |

Where the straight joint path is blocked (34 SO-101 queries, 5 of the
X2's), MoveIt's paths collided in 6–8 of 33–34 on the SO-101 and in 1 of
5 on the X2: OMPL checks each edge at samples (MoveIt's default
resolution), so a thin piece of a link can step over the post between two
of them (see "Thin obstacles" above). Times are of planning and the time
parameterization, as in the Panda benchmark. The slowest of this crate's plans took 16–19 ms
(SO-101) and 15 ms (X2). The queries are sampled free in this crate's model; the
poses it gives up are measured next. MoveIt loads the X2's whole humanoid; its links
off the chain were allowed to touch the post, as this crate does not
model them.

What the model gives up, from MoveIt's side: of 1000 random poses per
scene, those MoveIt finds free that this crate finds free too were all
of them and 99.7% on the SO-101 (free space, post) and all of them on
the X2. No
pose free here collides in MoveIt. Queries made from poses free in
MoveIt's model (`urdf_bench states`, `urdf_bench.py states` and
`moveit-queries`), two runs of each:

| robot | planner | solved | median ms | collision-free paths (mesh) |
|---|---|---|---|---|
| SO-101 | robot_manipulation | 199/200, 199/200 | 1.21, 1.21 | 199/199, 199/199 |
| SO-101 | MoveIt 2 (OMPL RRTConnect) | 199/200, 198/200 | 7.60, 8.23 | 194/199, 193/198 |
| AgiBot X2 Ultra, left arm | robot_manipulation | 200/200, 200/200 | 1.58, 1.57 | 200/200, 200/200 |
| AgiBot X2 Ultra, left arm | MoveIt 2 (OMPL RRTConnect) | 200/200, 200/200 | 35.19, 35.62 | 199/200, 200/200 |

Three thin shelves in front of the arm (boards 2% of the reach thick,
0.4 of it deep and 0.7 wide, at heights of 0.1, 0.35 and 0.6 of it; the
third scene of `urdf_bench queries`), 100 queries each, two runs of each
planner:

| robot | planner | solved | median ms | p95 ms | collision-free paths (mesh) |
|---|---|---|---|---|---|
| SO-101 | robot_manipulation | 100/100, 100/100 | 4.26, 3.71 | 19.6, 25.0 | 100/100, 100/100 |
| SO-101 | MoveIt 2 (OMPL RRTConnect) | 99/100, 97/100 | 12.03, 15.12 | 29.8, 37.6 | 84/99, 79/97 |
| AgiBot X2 Ultra, left arm | robot_manipulation | 100/100, 100/100 | 1.72, 1.72 | 10.0, 10.7 | 100/100, 100/100 |
| AgiBot X2 Ultra, left arm | MoveIt 2 (OMPL RRTConnect) | 100/100, 100/100 | 32.69, 36.60 | 58.1, 67.8 | 99/100, 98/100 |

15–19% of MoveIt's SO-101 paths pass through a board between two of
the states OMPL checks; on the 50 queries whose straight path is
blocked, 30–38% do. Where that comes from was traced on these queries:
OMPL's own path (before the time parameterization) goes through a board
on 20 of 100 at MoveIt's default resolution and on none at a fifth of it
(LVSF 0.001, 3–4× the planning time), so it is the spacing of OMPL's
checks. On the Panda's shelves (above) the same planner collides on 2–5%.

Why so much more on the SO-101: not the spacing of the checks, which is
finer there (0.098 rad of summed joint motion against the Panda's
0.167 rad), nor its boards (8.8 mm, against 10 mm). It is where the arm
is. `examples/shelf_exposure.rs` measures it in this crate's model:

| shelves | query ends within 2 cm of a board | MoveIt's paths within 1 cm of one | their length within 1 cm | MoveIt's paths colliding |
|---|---|---|---|---|
| SO-101 (above) | 33/200 | 97/196 | 17.6% | 15–19% |
| Panda, "Thin obstacles" | 6/200 | 50/284 | 1.5% | 2–5% |
| Panda, these shelves scaled to its reach | 5/200 | 39/193 | 2.1% | 6/97, 6/96 |

A random free pose of the SO-101 is five times as likely as the Panda's
to sit by a board, and MoveIt's paths spend eight to twelve times as much
of their length there, where a step between two checks can cross one.
The same shelves at the Panda's scale (`urdf_bench` on
`moveit_resources_panda_description/urdf/panda.urdf`, base `panda_link0`,
tip `panda_hand`) do not make the Panda dwell there, so it is the arm, not
the proportions of the scene. (There this crate solved all 100, every
path collision-free, median 0.6 ms. The Panda's URDF gives soft joint
limits (`<safety_controller>`), and MoveIt plans within them; a URDF's
joints are now read within them here too, so the queries are drawn where
MoveIt plans. Before that, 23 of 100 MoveIt plans failed at once, 19 of
them with an end outside the soft limits.)
An earlier version of this README said a quarter: it checked straight
lines between MoveIt's 0.1 s samples, which on the SO-101 (joints at
10 rad/s, samples up to a radian apart) cut through boards the
trajectory goes round.

MoveIt can be made to check finer, as in "Thin obstacles" (`LVSF` in
`urdf_bench.py`; same shelf queries, two runs each):

| shelves (100) | planner | solved | median | p95 | colliding paths |
|---|---|---|---|---|---|
| SO-101 | robot_manipulation | 100, 100 | 3.7–4.3 ms | 20–25 ms | 0, 0 |
| SO-101 | MoveIt 2, default 0.005 | 99, 97 | 12–15 ms | 30–38 ms | 15, 18 |
| SO-101 | MoveIt 2, 0.001 | 100, 100 | 66–67 ms | 176–185 ms | 0, 1 |
| SO-101 | MoveIt 2, 0.0005 | 100, 100 | 136–146 ms | 344–403 ms | 0, 1 |
| X2 | robot_manipulation | 100, 100 | 1.7 ms | 10–11 ms | 0, 0 |
| X2 | MoveIt 2, default 0.005 | 100, 100 | 33–37 ms | 61–71 ms | 1, 2 |
| X2 | MoveIt 2, 0.001 | 100, 100 | 205–211 ms | 356–374 ms | 1, 0 |
| X2 | MoveIt 2, 0.0005 | 100, 100 | 427 ms | 701–774 ms | 0, 0 |

Where its paths stop going through the boards (a fifth of the default
spacing or finer), MoveIt is 15–40× slower than this crate on the
SO-101 and 120–250× on the X2, and one path in a hundred can still go
through (the corners the time parameterization rounds off, as on the
Panda).

![One SO-101 shelf query in the "Your robot" page: MoveIt 2's own path, replayed and checked at every frame, takes the gripper up through the top board; this crate's path, planned in the page, draws it out from under the board first](docs/shelves.gif)

One of them, replayed in the "Your robot" page and checked at every frame
(query 4; MoveIt's own mesh check finds 11 of the trajectory's 1185
states in collision), then this crate's path for the same query, planned in the
page ([MP4](docs/shelves.mp4); `tools/shelves`). This crate's hardest SO-101 queries go
around the boards, where MoveIt's paths go through; its p95 there was
38–47 ms until the scene check measured a link's pieces nearest first,
each bounded by its sphere and by its box turned into the world, and
skipped every piece that could not come nearer than one already measured
(the same clearances, so the same paths, with 44% fewer instructions
on its five slowest queries).

The SO-101 query this crate fails has its start or goal within 0.2 mm of
contact in its model; it says so at once (the search does not run when
an end is within the margin).

The X2's wrist was where the pieces cost most: its yaw and roll links
interlock like a universal joint, a few millimetres apart, and the
pieces of a mesh stand up to 5 mm off it, so they overlapped where the
meshes do not (7 of 200 queries refused, 2% of the poses MoveIt finds
free). Two pieces whose hulls come within 1 mm are now judged by the
mesh triangles inside them (`src/tri.rs`: a tree of boxes over each
piece's triangles, the other piece's boxes turned into its frame and
boxed again, nearest pairs first, triangles culled by their own boxes
and the exact distance between triangles at the leaves), worked out to 2 mm and to within 0.2 mm + 10%,
or as far as 8192 pairs of triangles allow; what comes back is always a
lower bound on the meshes' distance, and never less than the hulls'. Before this
the X2 solved 193 of those 200 queries (and took 6 s to give up on each
of the 7); now all 200, every path collision-free on the meshes, and
the SO-101 one more. Load time grows by about 0.2 s (the trees). Bounding
spheres first made the slowest plans 40–47 ms, where the arm passes
close to itself and each step of the check measures triangles: flat
faces a few millimetres apart sit in spheres far wider than the gap.
Boxes hug those faces; the slowest plans are 15–20 ms again (one X2
query that used to fail now takes 33–39 ms). The scene is still checked
against the pieces: judging the obstacles by the meshes too changed no
verdict on 1000 random poses per scene (post and shelves; the few poses
MoveIt finds free and this crate does not are within 0.2 mm of contact,
the tolerance of the mesh check) and made the slowest plans ten times
slower, so it was left out.

## Against plainmp

[plainmp](https://github.com/HiroIshida/plainmp) (C++ with Python
bindings) is a planner built for speed. Its README reports Panda queries
in 0.17–0.65 ms and timings within 1.1–12.5× of VAMP's.
`bench/plainmp/plainmp_bench.py` plans the same queries with it (0.3.9,
its default `PlainmpRRTC`, 0.05 rad between checked states as in its own
benchmark, 5 s timeout; with and without its shortcut), on the same
machine, three runs each, and the paths are checked with MoveIt's
collision checker as above. Times are of the whole `solve()` call and
over the queries solved, as in the MoveIt tables. This crate's times also
include retiming and certification, about 3 ms; plainmp returns a
geometric path only.

| first set (300) | solved | collision-free paths (MoveIt) | median | p95 | median path |
|---|---|---|---|---|---|
| robot_manipulation | 300 | 300 | 1.1–1.4 ms | 9–14 ms | 5.26–5.28 rad |
| MoveIt 2 | 286–292 | 278–284 | 9.6–11.9 ms | 28–30 ms | 5.23–5.28 rad |
| plainmp | 256 | 213–220 | 0.08–0.18 ms | 0.2–0.4 ms | 6.5–6.9 rad |
| **straight path blocked (74)** | | | | | |
| robot_manipulation | 74 | 74 | 6.3–10 ms | 17–26 ms | 6.53–6.72 rad |
| MoveIt 2 | 60–66 | 52–58 | 18–21 ms | 34–40 ms | 6.72–7.04 rad |
| plainmp | 62 | 28–32 | 0.10–0.24 ms | 0.2–0.5 ms | 7.9–9.0 rad |

On the second set (sampled free in MoveIt's model), plainmp solves 263
and 214–225 of its paths are collision-free, in a median of 0.08–0.16 ms
(p95 0.2–0.4 ms) with paths of 6.8–7.2 rad.

plainmp is 6–14× quicker by the median over all queries and 30–100× on
the blocked ones, and per query this crate is not close to it. What the time buys differs:

- plainmp models the arm with spheres and checks the self-collision pairs
  its configuration lists. On the 3000 random states, 265 that MoveIt
  finds colliding (76, 119 and 70 by scene) are free for plainmp, and
  138 that MoveIt finds free collide. This crate agrees with MoveIt on
  every one.
- So 44 queries of the first set and 37 of the second start or end in
  collision for plainmp and are not attempted, and 14–17% of the paths it
  returns collide in MoveIt's check (half of those of the blocked
  queries), most in the table scene. This crate returns a collision-free
  path for every query.
- Its paths are 25–30% longer, with the shortcut too.

Caveats: plainmp loads the Panda URDF from scikit-robot's models, which
this machine could not download; it was given MoveIt's
(`moveit_resources_panda_description`), and a difference in link frames
between the two would misplace its spheres. plainmp's README notes its
dependence on the sphere approximation. A finer resolution or larger
spheres would trade some of its speed for validity, and were not tried.

## Tuning with an agent

`robot-manipulation-mcp` is a [Model Context Protocol](https://modelcontextprotocol.io)
server over stdio. An agent such as Claude Code reads the parameters, sets
them, scores them on a benchmark suite and keeps the history:

```bash
cargo build --release --features mcp
claude mcp add robot-manipulation -- target/release/robot-manipulation-mcp --log tuning.jsonl
```

| tool | does |
|---|---|
| `list_suites` | the suites and what their metrics mean |
| `get_parameters` | name, description, bounds, default and current value of each |
| `set_parameters` / `reset_parameters` | change them (bounds enforced, integers rounded) |
| `evaluate` | score the current values on the `train` or `test` split |
| `get_history` | every evaluation with its parameters and metrics |

Two suites, deterministic except for timings:

- `panda_planning`: the Panda in the three scenes above, random collision-free
  queries; planner, retiming and certifier parameters. Metrics: solved rate,
  median and p95 planning time, path length, duration, and paths that
  collide when re-checked every 0.005 rad and 2 ms (must stay 0).
- `conveyor`: the conveyor pick of the showcase with a wobbling belt; filter,
  MPC, servo and grasp parameters. Metrics: success rate, time to grasp,
  failed grasps, and RMS and peak joint acceleration (so a faster setting
  cannot hide that it drives the arm harder).

The agent tunes on `train` and confirms on `test`. One session (Claude Code
as the agent, 150 queries per scene, 200 episodes; the planning rows predate
the convex hulls and the point-to-point shortcuts):

| suite | setting | split | result |
|---|---|---|---|
| `panda_planning` | defaults | test | solved 99.6 %, median 1.5 ms, p95 23.5 ms, 0 colliding |
| | `rrt.step_rad` 0.3 → 1.5 | test | solved 99.8 %, median 1.5 ms, p95 8.7 ms, 0 colliding, path +2.4 %, duration 1.5 → 1.6 s |
| `conveyor` | defaults | test | 200/200, grasp 1.69 s, joint accel RMS 8.7 / peak 18.4 rad/s² |
| | `mpc.effort_weight` 1e-4 → 0, `servo.control_hz` 500 → 1000 | test | 200/200, grasp 1.45 s, RMS 5.1 / peak 15.2 rad/s² |

Settings that only helped on `train` (a 0.05 s retiming step, more shortcut
attempts) were dropped. Dropping the MPC effort weight alone is 10 % faster
but drives the arm harder (peak 24 rad/s²); with the faster servo it is both
faster and gentler. 750 Hz scores the same as 1000 Hz because the servo runs
on the simulation's 1 ms tick.

The held-out split also found a bug, not just a setting: with the defaults,
2 of 450 test paths collided when re-checked densely. Planner edges had been
checked at samples 0.05 rad apart, and the retimed path only at its samples.
Both now use `MotionProblem::segment_is_clear`, which bounds how fast each
link (and, for a self-collision pair, each link relative to the other) can
move and certifies the whole motion; the first version cost over 10x in planning
time, the per-link bounds brought it back to about where it was.

## Limits

- IK is local (damped least squares from a seed, with seeded restarts in
  `ReachabilityCertifier`).
- Collision geometry is capsules (or a sphere chain along the links) and
  convex hulls. URDF `<collision>` meshes (STL, OBJ) are read and split
  into convex pieces by planes (`SerialChain::from_urdf_file`), still
  fuller than a concave mesh (+33% on the SO-101). COLLADA meshes are not read. For the bundled Panda, capsules were fitted to its meshes and
  hulls taken of them offline (`bench/moveit/fit_capsules.py`, `fit_hulls.py`).
  Agents (forecast hands and people) are checked against the capsules only.
- URDF: one serial base-to-tip path; mimic, floating and planar joints are
  rejected on it; links beyond the tip (such as the Panda's fingers) ride
  on the last link at their joints' zero.
- The collision-probability model assumes isotropic Gaussian error and
  independent agents.

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-manipulation`, ADR 037) with its history.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
