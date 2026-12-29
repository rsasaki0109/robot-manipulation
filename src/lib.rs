//! Arm motion and grasp planning around a world that keeps moving.
//!
//! A motion planner that treats the workspace as static has two options
//! when a person reaches into it: stop, or replan from scratch.
//! `robot_manipulation` plans against the person's *forecast* instead:
//!
//! - [`SerialChain`] is a serial arm of revolute and prismatic joints,
//!   given by DH parameters or read from URDF ([`SerialChain::from_urdf`]),
//!   with forward kinematics, link collision spheres and damped-least-squares
//!   position and full-pose IK.
//! - [`MotionProblem`] pairs a static [`ManipScene`] with a
//!   [`robot_foresight::ForecastSet`] of predicted agents (hands, people,
//!   other arms).
//! - [`time_scale_path`] is path-velocity decomposition: any geometric
//!   joint path is retimed by a search over `(path position, time)`, so the
//!   arm slows, waits and resumes around the predicted motion. Every motion
//!   proposer reuses it, classical or learned.
//! - Motion proposers ([`DirectJointProposer`], [`RrtConnectProposer`],
//!   [`LearnedViaPointProposer`]) and grasp stages
//!   ([`AntipodalGraspSampler`], [`AntipodalQualityCritic`],
//!   [`LearnedGraspScorer`], [`ReachabilityCertifier`]) plug into
//!   [`robot_foresight::HybridPipeline`], gated by the same certifiers
//!   whatever produced them.
//! - [`ObjectBelief`] is active grasping: a particle belief over an
//!   object's pose and centre of mass, sharpened by what failed grasps feel
//!   (a finger on the top face, the jaws squaring the object up, the wrist
//!   torque while lifting).
//! - [`Cloth`] is a towel simulated with XPBD for pinch-and-fold
//!   manipulation, and [`Cloth::choose_spread`] spreads it out again by
//!   trying candidate pulls in simulation first; with two grippers,
//!   [`Cloth::hang_and_lay`] hangs a crumpled one up by a corner and lays
//!   it like a tablecloth, as a [`TwoHandScript`] simulated before it is
//!   done ([`SerialChain::gap_to`] keeps two arms apart).
//! - [`run_episode`] picks an object off a conveyor with perception,
//!   estimation ([`MotionFilter`]), planning ([`TaskSpaceMpc`]) and control
//!   running asynchronously ([`Architecture::Streaming`]), or stopping to
//!   look and plan ([`Architecture::StopAndGo`]).

#![deny(missing_docs)]

mod active;
mod chain;
mod cloth;
mod diagnose;
mod dual;
mod grasp;
mod hull;
#[cfg(feature = "mcp")]
pub mod mcp;
mod mesh;
mod motion;
mod pipeline;
mod problem;
mod reactive;
mod scene;
mod timing;
mod trajectory;
mod tri;
pub mod tuning;
mod urdf;

pub use active::{
    action_reading, aligned_by_jaws, grasp_outcome, state_after, wrist_torque, ActionChoice,
    ActivePolicy, BarObject, GraspOutcome, ManipAction, ObjectBelief, ObjectState, ParallelGripper,
    Reading, TopDownGrasp, MAX_JAW_MISALIGNMENT_RAD,
};
pub use chain::{
    Capsule, DhParams, Joint, JointKind, JointPlacement, PoseIk, SerialChain, HULL_REFINE_M,
    ORIENTATION_LENGTH_M,
};
pub use cloth::{
    Cloth, ClothMove, HandEvent, SpreadChoice, TwoHandScript, AIR_DENSITY, AIR_DRAG_COEFFICIENT,
    CARRY_TIP_SPEED, JAWS_OPEN_M, PAD_HEIGHT_M, PAD_WIDTH_M, ROLLOUT_FPS,
};
pub use diagnose::{BlockedStretch, Contact, Diagnosis, LimitViolation};
pub use dual::{DualArmPath, DualArmPlanner, DualArmProblem, DualQ};
pub use grasp::{
    grasp_features, AntipodalGraspSampler, AntipodalQualityCritic, GraspCandidate,
    GraspConfigurations, GraspProblem, LearnedGraspScorer, PointCloud, ReachabilityCertifier,
    GRASP_FEATURES,
};
pub use hull::ConvexHull;
pub use motion::{
    DetourProposer, DirectJointProposer, ForecastDetourProposer, JointPathLengthCritic,
    LearnedViaPointProposer, MotionCertifier, MotionDurationCritic, MotionRiskCritic,
    RrtConnectProposer,
};
pub use pipeline::{default_grasp_pipeline, default_motion_pipeline};
pub use problem::MotionProblem;
pub use reactive::{
    run_episode, Architecture, ConveyorObject, Episode, EpisodeSample, FrameEvent, GraspFailure,
    MotionEstimate, MotionFilter, MpcState, Phase, ReactiveConfig, TaskSpaceMpc, WristCamera,
};
pub use scene::{Aabb, ManipScene, Sphere};
pub use timing::{
    joints_at, limit_use, retime_samples, sample_at, time_scale_path, JointRateLimits, TimeScaling,
};
pub use trajectory::{JointTrajectory, JointWaypoint};
pub use urdf::UrdfError;
