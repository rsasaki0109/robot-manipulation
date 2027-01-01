# Against MoveIt 2 and plainmp

Every comparison in full, with the method. The summary is in the [README](../README.md#against-moveit-2-measured).

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="pains.png">
    <img src="pains.gif" alt="MoveIt 2's own trajectories replayed and checked in the browser: the Panda's hand cuts a 6 mm panel and the SO-101's gripper goes up through a shelf board, while this crate's paths for the same queries go over the panel and out from under the board; then MoveIt's fix and what it costs, a failed plan explained by name, and the SO-101 planned from its URDF folder alone" width="720">
  </picture>
  <br><sub>MoveIt 2's own trajectories and this crate's, for the same queries, replayed and checked frame by frame in the browser demo (<a href="pains.mp4">MP4</a>; <code>tools/pains</code>).</sub>
</p>


## Against MoveIt 2

![Median planning time against the share of queries answered with a collision-free path, for robot_manipulation, MoveIt 2 and plainmp](planner_comparison.svg)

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
[its README](../ros/robot_manipulation_moveit/README.md).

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

![MoveIt 2's own path for a thin-panel query, replayed in the page: the gripper cuts a 6 mm panel; this crate's path for the same query goes over it; then a goal inside a post, with the links that touch it named and the post lit red](moveit.gif)

MoveIt 2's own trajectory for one of the queries below (its time
parameterization sampled every 5 ms), replayed in the browser demo and
checked there frame by frame: the hand cuts the 6 mm panel by 0.9 cm. This crate's path for the same query goes over it. Then a goal
inside the post, explained (next section). Captured by `tools/moveit`
([MP4](moveit.mp4)).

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

### Two arms: where the arms meet

Two Pandas stand 0.9 m apart, facing the same way, over one table
(`examples/dual_bench.rs`). This crate plans both at once with
`DualArmPlanner` (14 joints). MoveIt 2 plans them as one group of 14
joints: OMPL RRTConnect on a robot made of two `moveit_resources_panda`
arms with their hands. Each arm keeps the Panda's own disabled pairs, and
nothing between the two arms is disabled (`bench/moveit/dual_bench.py`
builds the URDF and SRDF). The timing and the time parameterization are
as above.

The 100 queries are random. In each one, every arm's own straight
motion is clear of the table, but the two arms would come within 2 cm
of each other if both moved straight at once (this crate's capsules).
Every start and goal is free in MoveIt's mesh model too. There, moving
straight collides in 74 of the 100. Every returned path is checked by
MoveIt on the meshes at 0.01 rad. A path that collides with the arms
still colliding once the table is removed has the arms touching each
other. Three runs of each planner (this crate with three seeds):

| two arms (100) | solved | median | p90 | median path | colliding paths | of them, arms touching |
|---|---|---|---|---|---|---|
| robot_manipulation | 100/100 ×3 | 10.2–10.4 ms | 22–26 ms | 7.7–8.0 rad | 0 ×3 | 0 ×3 |
| MoveIt 2, default 0.005 | 97, 92, 87 | 24–31 ms | 38–45 ms | 8.3–8.4 rad | 13, 12, 8 | 13, 12, 8 |
| MoveIt 2, 0.001 | 100/100 ×3 | 152–162 ms | 203–248 ms | 8.4–8.6 rad | 1, 2, 3 | 1, 2, 3 |

At its default, 8–13% of MoveIt's trajectories put one arm through the
other, in MoveIt's own collision model. Its time parameterization's
check (`ValidateSolution`, every 0.1 s) catches some more, the 3–13
queries it fails. OMPL's path itself, before the time parameterization
(`RAW=1`, one run), has the arms touching in 25 of 100: the edge check
at 0.005 of a 14-joint space's extent steps over the moment two links
pass. Five times the resolution takes about 6× the time and still
leaves 1–3. This crate checks the gap between the arms continuously, as
it checks the scene, so none of its paths has the arms touching.

Its paths are also shorter, and quicker to run. The straight motion's
length (which no path can beat) has a median of 7.56 rad on these
queries. This crate's paths have a median of 7.7–8.0 rad, MoveIt's
8.3–8.4 rad. The planner first tries a detour through one via point
drawn around the middle of the straight motion, then shortcuts it.
RRT-Connect, whose paths wander more, is left for when no via point
works; none of these 100 queries needed it. Timed the same way (MoveIt's
TOTG, its defaults, `dual_bench.py totg`), this crate's paths run in a
median of 2.71–2.74 s, MoveIt's in 3.19–3.24 s. Query by query, against
each MoveIt run, this crate's path is shorter on 53–65 and quicker to run
on 62–74 of the queries both solved (87–97). Where it loses: its slowest
plans (58–88 ms) are slower than MoveIt's slowest (47–58 ms).
TOTG rounds corners off both planners' paths, within 0.1 rad of them,
so these times are of the trajectories MoveIt would run. The checks
above are of the paths the planners returned (for MoveIt, its own
trajectory).

The queries were chosen in this crate's model, so they all need the
arms planned together here. In MoveIt's, 26 of them could go straight.
The arms are checked against each other by capsules, not by their hulls,
which costs this crate some room where the arms pass close.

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
  <a href="urdf.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="urdf.png">
    <img src="urdf.gif" alt="The Your robot page: the SO-101's folder is chosen, its meshes are split into 40 convex pieces and it is loaded in 2.8 s, then planned to four random goals around a post in milliseconds; then the Unitree G1's folder: the arm finder takes the torso, the left arm's base and tip links are typed in, and the arm is planned to three goals in about a millisecond each" width="800">
  </picture></a>
</p>

<p align="center"><sub>Captured from the page (<a href="urdf.mp4">MP4</a>,
<a href="../tools/urdf">how</a>); the moves play at half speed.</sub></p>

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

![Median planning time against the share of queries answered with a collision-free path on the SO-101 and the AgiBot X2, for robot_manipulation and MoveIt 2](urdf_comparison.svg)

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

![One SO-101 shelf query in the "Your robot" page: MoveIt 2's own path, replayed and checked at every frame, takes the gripper up through the top board; this crate's path, planned in the page, draws it out from under the board first](shelves.gif)

One of them, replayed in the "Your robot" page and checked at every frame
(query 4; MoveIt's own mesh check finds 11 of the trajectory's 1185
states in collision), then this crate's path for the same query, planned in the
page ([MP4](shelves.mp4); `tools/shelves`). This crate's hardest SO-101 queries go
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

