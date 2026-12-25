//! Default classical manipulation pipelines.

use robot_foresight::HybridPipeline;

use crate::{
    AntipodalGraspSampler, AntipodalQualityCritic, DetourProposer, DirectJointProposer,
    ForecastDetourProposer, GraspCandidate, GraspProblem, JointPathLengthCritic, JointTrajectory,
    MotionCertifier, MotionDurationCritic, MotionProblem, MotionRiskCritic, ReachabilityCertifier,
};

/// Direct and RRT-Connect proposers (both retimed around the forecast;
/// RRT-Connect only where the straight path is blocked, see
/// [`DetourProposer`]) and, with agents forecast, RRT-Connect around
/// where they will be ([`ForecastDetourProposer`]);
/// cost = duration + 0.1 x joint path length + 5 x integrated risk; gated by
/// [`MotionCertifier`].
#[must_use]
pub fn default_motion_pipeline(seed: u64) -> HybridPipeline<MotionProblem, JointTrajectory> {
    HybridPipeline::new(seed)
        .with_proposer(DirectJointProposer::default())
        .with_proposer(DetourProposer::default())
        .with_proposer(ForecastDetourProposer::default())
        .with_critic(1.0, MotionDurationCritic)
        .with_critic(0.1, JointPathLengthCritic)
        .with_critic(5.0, MotionRiskCritic::default())
        .with_certifier(MotionCertifier::default())
}

/// Antipodal sampling, priced by friction-cone usage, gated by
/// [`ReachabilityCertifier`]. Add a [`crate::LearnedGraspScorer`] with
/// [`HybridPipeline::with_critic`].
#[must_use]
pub fn default_grasp_pipeline(seed: u64) -> HybridPipeline<GraspProblem, GraspCandidate> {
    HybridPipeline::new(seed)
        .with_proposer(AntipodalGraspSampler::default())
        .with_critic(1.0, AntipodalQualityCritic)
        .with_certifier(ReachabilityCertifier::default())
}
