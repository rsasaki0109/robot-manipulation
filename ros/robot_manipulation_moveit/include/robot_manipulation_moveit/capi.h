/* C interface to robot_manipulation's planner (capi/src/lib.rs). */
#ifndef ROBOT_MANIPULATION_MOVEIT_CAPI_H
#define ROBOT_MANIPULATION_MOVEIT_CAPI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct RmPlanner RmPlanner;

/* n samples of dof joints: q row by row, at times t (s, the first 0). */
typedef struct {
  size_t n;
  size_t dof;
  double* t;
  double* q;
} RmTrajectory;

/* The arm from base to tip of the URDF text, meshes found through
   AMENT_PREFIX_PATH, self-collision pairs from the SRDF text (sampled if
   srdf is null). Null on failure, with a message in err. */
RmPlanner* rm_planner_new(const char* urdf, const char* srdf, const char* base, const char* tip,
                          char* err, size_t err_len);
size_t rm_planner_dof(const RmPlanner* p);
const char* rm_planner_joint_name(const RmPlanner* p, size_t i);
void rm_planner_free(RmPlanner* p);

/* Plans start -> goal among n_boxes axis-aligned boxes (min xyz, max xyz,
   in the base link's frame), time-parameterized on the checked path within
   the velocity and acceleration limits, rest to rest along each straight
   stretch, sampled every sample_dt_s and at each corner of the path, so
   straight joint motion between samples is the checked path. 0 on success;
   -1 bad input, -2 no plan (err says why). */
int rm_plan(const RmPlanner* p, const double* start, const double* goal, const double* boxes,
            size_t n_boxes, const double* velocity, const double* acceleration,
            double sample_dt_s, uint64_t seed, RmTrajectory* out, char* err, size_t err_len);
void rm_trajectory_free(RmTrajectory* t);

/* A goal configuration for a pose of the tip link in the base link's frame
   (rotation row by row, then translation: 12 numbers; only target[9..12]
   when position_only): IK from seed and from random configurations,
   attempts in all, within the tolerances and collision-free; of the first
   few, the nearest to seed, in out_q. 0 on success; -1 bad input, -2 none
   found (err says how close it came). */
int rm_pose_goal(const RmPlanner* p, const double* target, int position_only, const double* seed,
                 const double* boxes, size_t n_boxes, double position_tol_m, double orientation_tol_rad,
                 size_t attempts, uint64_t rng_seed, double* out_q, char* err, size_t err_len);

#ifdef __cplusplus
}
#endif

#endif
