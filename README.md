# robot-manipulation

![A classical sweep waits 1.8 s for a resting hand and arrives at 3.00 s; a learned via-point route swings under the hand's forecast, certifies, and arrives at 1.40 s](docs/hero.gif)

Arm motion and grasp planning around a world that keeps moving, with learned
and classical stages behind the same certifiers. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

A motion planner that treats the workspace as static has two options when a
person reaches into it: stop, or replan from scratch. `robot_manipulation`
plans against the person's forecast instead:

- `SerialChain`: a DH revolute arm with forward kinematics, link collision
  spheres and damped-least-squares position IK.
- `MotionProblem`: a static `ManipScene` plus a `robot_foresight::ForecastSet`
  of predicted agents (hands, people, other arms).
- `time_scale_path`: path-velocity decomposition. Any geometric joint path is
  retimed by a search over (path position, time), so the arm slows, waits and
  resumes around the predicted motion. Every motion proposer reuses it.
- Motion proposers `DirectJointProposer`, `RrtConnectProposer` and
  `LearnedViaPointProposer`, gated by `MotionCertifier`.
- Grasps: `AntipodalGraspSampler`, `AntipodalQualityCritic`,
  `LearnedGraspScorer` and `ReachabilityCertifier`.
- `default_motion_pipeline` and `default_grasp_pipeline` assemble the
  classical stages of a `robot_foresight::HybridPipeline`.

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

The GIF above is drawn from this example's planned trajectories:

```bash
cargo run --example arm_shared_workspace -- --trace > trace.jsonl
python3 docs/render_hero.py trace.jsonl docs/hero.gif   # matplotlib, numpy, pillow
```

## Use

```toml
[dependencies]
robot_manipulation = { git = "https://github.com/rsasaki0109/robot-manipulation" }
```

```bash
cargo test
```

Dependencies: `robot_foresight`, `glam`, `serde`.

## Limits

- Position-only IK; no self-collision checking.
- The collision-probability model assumes isotropic Gaussian error and
  independent agents.

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-manipulation`, ADR 037) with its history.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
