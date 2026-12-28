// A MoveIt 2 planner plugin ("robot_manipulation/Planner") over
// robot_manipulation's planner, through its C interface (capi/).
//
// Requests are joint-space goals, or a pose (or position) of a link fixed to
// the tip, for a group that is one serial chain.
// The world's boxes (and the bounding box of any other shape) are the
// obstacles; the trajectory comes back time-parameterized on the path the
// planner checked continuously (rest to rest along each straight stretch,
// within the joints' limits), sampled every `sample_dt` s (parameter,
// default 0.1, as MoveIt's time parameterization) and at each corner of the
// path, so the straight joint motion between two samples is the checked
// path. A pipeline that uses this plugin should not add MoveIt's own time
// parameterization: it would round the path's corners off the checked path
// (config/robot_manipulation_planning.yaml).
#include <robot_manipulation_moveit/capi.h>

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <geometric_shapes/shape_operations.h>
#include <geometric_shapes/shapes.h>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <rclcpp/rclcpp.hpp>

namespace robot_manipulation_moveit
{
namespace
{
const rclcpp::Logger LOGGER = rclcpp::get_logger("robot_manipulation_moveit");

struct Arm
{
  RmPlanner* planner = nullptr;
  std::string base;
  std::string tip;
  std::vector<std::string> joints;  // the planner's order
  ~Arm()
  {
    rm_planner_free(planner);
  }
};
using ArmPtr = std::shared_ptr<Arm>;

// An SRDF holding only the disabled collision pairs, for the planner.
std::string disabledPairs(const srdf::ModelConstSharedPtr& srdf)
{
  std::string s = "<robot name=\"r\">";
  if (srdf)
    for (const auto& p : srdf->getDisabledCollisionPairs())
      s += "<disable_collisions link1=\"" + p.link1_ + "\" link2=\"" + p.link2_ + "\"/>";
  return s + "</robot>";
}

class Context : public planning_interface::PlanningContext
{
public:
  Context(const std::string& group, ArmPtr arm, uint64_t seed, double sample_dt)
    : planning_interface::PlanningContext("robot_manipulation", group)
    , arm_(std::move(arm))
    , seed_(seed)
    , sample_dt_(sample_dt)
  {
  }

  void solve(planning_interface::MotionPlanResponse& res) override
  {
    const auto t0 = std::chrono::steady_clock::now();
    res.planner_id = "robot_manipulation";
    const auto& scene = getPlanningScene();
    const auto& req = getMotionPlanRequest();
    const auto& model = scene->getRobotModel();
    const auto* jmg = model->getJointModelGroup(getGroupName());
    moveit::core::RobotState start = scene->getCurrentState();
    moveit::core::robotStateMsgToRobotState(scene->getTransforms(), req.start_state, start);
    start.update();

    const size_t dof = arm_->joints.size();
    std::vector<double> q0(dof), q1(dof), vel(dof), acc(dof);
    if (req.goal_constraints.empty())
    {
      res.error_code = moveit::core::MoveItErrorCode::INVALID_GOAL_CONSTRAINTS;
      return;
    }
    std::map<std::string, double> goal;
    for (const auto& c : req.goal_constraints[0].joint_constraints)
      goal[c.joint_name] = c.position;
    // the world's shapes, as boxes in the base link's frame
    const Eigen::Isometry3d to_base = start.getGlobalLinkTransform(arm_->base).inverse();
    const std::vector<double> boxes = sceneBoxes(*scene, to_base);
    if (goal.empty() && !poseGoal(req.goal_constraints[0], start, to_base, boxes, goal))
    {
      res.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      res.error_code = moveit::core::MoveItErrorCode::GOAL_IN_COLLISION;
      return;
    }
    const double vs = req.max_velocity_scaling_factor > 0.0 && req.max_velocity_scaling_factor <= 1.0 ?
                          req.max_velocity_scaling_factor :
                          1.0;
    const double as = req.max_acceleration_scaling_factor > 0.0 && req.max_acceleration_scaling_factor <= 1.0 ?
                          req.max_acceleration_scaling_factor :
                          1.0;
    for (size_t i = 0; i < dof; ++i)
    {
      const auto& name = arm_->joints[i];
      auto g = goal.find(name);
      if (g == goal.end())
      {
        RCLCPP_ERROR(LOGGER, "Only joint goals are supported: no goal for %s", name.c_str());
        res.error_code = moveit::core::MoveItErrorCode::INVALID_GOAL_CONSTRAINTS;
        return;
      }
      q0[i] = start.getVariablePosition(name);
      q1[i] = g->second;
      const auto& b = model->getVariableBounds(name);
      // as MoveIt's time parameterization: 1 rad/s, 1 rad/s² where unset
      vel[i] = vs * (b.velocity_bounded_ ? b.max_velocity_ : 1.0);
      acc[i] = as * (b.acceleration_bounded_ ? b.max_acceleration_ : 1.0);
    }

    RmTrajectory tr{};
    char err[2048] = { 0 };
    const int rc = rm_plan(arm_->planner, q0.data(), q1.data(), boxes.data(), boxes.size() / 6, vel.data(), acc.data(),
                           sample_dt_, seed_++, &tr, err, sizeof(err));
    res.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (rc != 0)
    {
      RCLCPP_WARN(LOGGER, "%s", err);
      res.error_code = rc == -2 ? moveit::core::MoveItErrorCode::PLANNING_FAILED :
                                  moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN;
      return;
    }
    auto traj = std::make_shared<robot_trajectory::RobotTrajectory>(model, jmg);
    moveit::core::RobotState s = start;
    for (size_t k = 0; k < tr.n; ++k)
    {
      for (size_t i = 0; i < dof; ++i)
        s.setVariablePosition(arm_->joints[i], tr.q[k * dof + i]);
      // velocities by differences across the neighbours (at rest at the ends)
      for (size_t i = 0; i < dof; ++i)
      {
        const double* q = tr.q;
        const size_t a = k > 0 ? k - 1 : k, b = k + 1 < tr.n ? k + 1 : k;
        const double v = (k == 0 || k + 1 == tr.n) ? 0.0 : (q[b * dof + i] - q[a * dof + i]) / (tr.t[b] - tr.t[a]);
        s.setVariableVelocity(arm_->joints[i], v);
      }
      s.update();
      traj->addSuffixWayPoint(s, k == 0 ? 0.0 : tr.t[k] - tr.t[k - 1]);
    }
    rm_trajectory_free(&tr);
    res.trajectory = traj;
    res.error_code = moveit::core::MoveItErrorCode::SUCCESS;
  }

  // The scene's shapes as axis-aligned boxes in the base link's frame.
  static std::vector<double> sceneBoxes(const planning_scene::PlanningScene& scene, const Eigen::Isometry3d& to_base)
  {
    std::vector<double> boxes;
    for (const auto& id : scene.getWorld()->getObjectIds())
    {
      const auto obj = scene.getWorld()->getObject(id);
      for (size_t k = 0; k < obj->shapes_.size(); ++k)
      {
        const auto& shape = obj->shapes_[k];
        const Eigen::Isometry3d pose = to_base * obj->global_shape_poses_[k];
        Eigen::Vector3d half;
        if (shape->type == shapes::BOX)
        {
          const auto* b = static_cast<const shapes::Box*>(shape.get());
          half = Eigen::Vector3d(b->size[0], b->size[1], b->size[2]) / 2.0;
        }
        else
        {
          half = shapes::computeShapeExtents(shape.get()) / 2.0;
          RCLCPP_WARN_ONCE(LOGGER, "Shapes other than boxes are checked as their bounding boxes");
        }
        // the axis-aligned box around the (possibly turned) box
        const Eigen::Vector3d r = pose.linear().cwiseAbs() * half;
        const Eigen::Vector3d c = pose.translation();
        for (int a = 0; a < 3; ++a)
          boxes.push_back(c[a] - r[a]);
        for (int a = 0; a < 3; ++a)
          boxes.push_back(c[a] + r[a]);
      }
    }
    return boxes;
  }

  // A joint goal for a pose goal (a position constraint, with or without an
  // orientation constraint, on a link fixed to the chain's tip): the
  // planner's IK, collision-free, nearest the start.
  bool poseGoal(const moveit_msgs::msg::Constraints& c, const moveit::core::RobotState& start,
                const Eigen::Isometry3d& to_base, const std::vector<double>& boxes, std::map<std::string, double>& goal)
  {
    if (c.position_constraints.empty())
    {
      RCLCPP_ERROR(LOGGER, "Goals are joint constraints, or a position constraint (and an orientation one)");
      return false;
    }
    const auto& pc = c.position_constraints[0];
    const auto& model = start.getRobotModel();
    const auto* link = model->getLinkModel(pc.link_name);
    const auto* tip = model->getLinkModel(arm_->tip);
    if (!link || moveit::core::RobotModel::getRigidlyConnectedParentLinkModel(link) !=
                     moveit::core::RobotModel::getRigidlyConnectedParentLinkModel(tip))
    {
      RCLCPP_ERROR(LOGGER, "%s is not fixed to the tip link %s", pc.link_name.c_str(), arm_->tip.c_str());
      return false;
    }
    if (pc.constraint_region.primitive_poses.empty())
      return false;
    // the region's centre and size, in the planning frame
    const Eigen::Isometry3d frame = getPlanningScene()->getFrameTransform(pc.header.frame_id);
    Eigen::Isometry3d centre;
    tf2::fromMsg(pc.constraint_region.primitive_poses[0], centre);
    const Eigen::Vector3d p = (frame * centre).translation();
    double tol = 1e-4;
    if (!pc.constraint_region.primitives.empty())
    {
      const auto& prim = pc.constraint_region.primitives[0];
      if (!prim.dimensions.empty())
      {
        tol = prim.type == shape_msgs::msg::SolidPrimitive::SPHERE ?
                  prim.dimensions[0] :
                  0.5 * *std::min_element(prim.dimensions.begin(), prim.dimensions.end());
      }
    }
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    double rot_tol = 1e9;
    const bool position_only = c.orientation_constraints.empty();
    if (!position_only)
    {
      const auto& oc = c.orientation_constraints[0];
      Eigen::Quaterniond o;
      tf2::fromMsg(oc.orientation, o);
      rot = Eigen::Quaterniond(getPlanningScene()->getFrameTransform(oc.header.frame_id).linear()) * o.normalized();
      rot_tol = std::min({ oc.absolute_x_axis_tolerance, oc.absolute_y_axis_tolerance, oc.absolute_z_axis_tolerance });
    }
    // the link's pose to the tip's (they are fixed to each other)
    const Eigen::Isometry3d link_to_tip =
        start.getGlobalLinkTransform(link).inverse() * start.getGlobalLinkTransform(tip);
    Eigen::Isometry3d link_goal = Eigen::Isometry3d::Identity();
    link_goal.linear() = rot.toRotationMatrix();
    // the constrained point is target_point_offset in the link's frame
    const Eigen::Vector3d offset(pc.target_point_offset.x, pc.target_point_offset.y, pc.target_point_offset.z);
    link_goal.translation() = p - link_goal.linear() * offset;
    if (position_only)
    {
      // the tip's position only: the link's origin, with the tip's offset
      // from it as at the start (exact where they share an origin)
      link_goal.linear() = start.getGlobalLinkTransform(link).linear();
      link_goal.translation() = p - link_goal.linear() * offset;
    }
    const Eigen::Isometry3d tip_goal = to_base * link_goal * link_to_tip;
    double target[12];
    for (int r = 0; r < 3; ++r)
      for (int k = 0; k < 3; ++k)
        target[r * 3 + k] = tip_goal.linear()(r, k);
    for (int k = 0; k < 3; ++k)
      target[9 + k] = tip_goal.translation()[k];
    const size_t dof = arm_->joints.size();
    std::vector<double> seed(dof), q(dof);
    for (size_t i = 0; i < dof; ++i)
      seed[i] = start.getVariablePosition(arm_->joints[i]);
    char err[512] = { 0 };
    const int rc = rm_pose_goal(arm_->planner, target, position_only ? 1 : 0, seed.data(), boxes.data(),
                                boxes.size() / 6, tol, rot_tol, 200, seed_, q.data(), err, sizeof(err));
    if (rc != 0)
    {
      RCLCPP_WARN(LOGGER, "%s", err);
      return false;
    }
    for (size_t i = 0; i < dof; ++i)
      goal[arm_->joints[i]] = q[i];
    return true;
  }

  void solve(planning_interface::MotionPlanDetailedResponse& res) override
  {
    planning_interface::MotionPlanResponse r;
    solve(r);
    res.error_code = r.error_code;
    res.planner_id = r.planner_id;
    if (r.trajectory)
    {
      res.trajectory.push_back(r.trajectory);
      res.description.push_back("plan");
      res.processing_time.push_back(r.planning_time);
    }
  }

  bool terminate() override
  {
    return false;
  }

  void clear() override
  {
  }

private:
  ArmPtr arm_;
  uint64_t seed_;
  double sample_dt_;
};

}  // namespace

class PlannerManager : public planning_interface::PlannerManager
{
public:
  bool initialize(const moveit::core::RobotModelConstPtr& model, const rclcpp::Node::SharedPtr& node,
                  const std::string& ns) override
  {
    model_ = model;
    node->get_parameter_or((ns.empty() ? "" : ns + ".") + "sample_dt", sample_dt_, 0.1);
    std::string urdf;
    if (!node->get_parameter("robot_description", urdf) || urdf.empty())
    {
      RCLCPP_ERROR(LOGGER, "No robot_description parameter");
      return false;
    }
    const auto& srdf = model->getSRDF();
    const std::string pairs = disabledPairs(srdf);
    for (const auto& g : srdf->getGroups())
    {
      if (g.chains_.size() != 1)
        continue;
      std::string base = g.chains_[0].first, tip = g.chains_[0].second;
      const std::string p = ns.empty() ? g.name_ : ns + "." + g.name_;
      node->get_parameter_or(p + ".base_link", base, base);
      node->get_parameter_or(p + ".tip_link", tip, tip);
      char err[1024] = { 0 };
      auto arm = std::make_shared<Arm>();
      arm->planner = rm_planner_new(urdf.c_str(), pairs.c_str(), base.c_str(), tip.c_str(), err, sizeof(err));
      if (!arm->planner)
      {
        RCLCPP_WARN(LOGGER, "Group %s (%s to %s) not loaded: %s", g.name_.c_str(), base.c_str(), tip.c_str(), err);
        continue;
      }
      arm->base = base;
      arm->tip = tip;
      for (size_t i = 0; i < rm_planner_dof(arm->planner); ++i)
        arm->joints.push_back(rm_planner_joint_name(arm->planner, i));
      RCLCPP_INFO(LOGGER, "Group %s: %s to %s, %zu joints", g.name_.c_str(), base.c_str(), tip.c_str(),
                  arm->joints.size());
      arms_[g.name_] = arm;
    }
    return !arms_.empty();
  }

  std::string getDescription() const override
  {
    return "robot_manipulation";
  }

  void getPlanningAlgorithms(std::vector<std::string>& algs) const override
  {
    algs = { "robot_manipulation" };
  }

  planning_interface::PlanningContextPtr
  getPlanningContext(const planning_scene::PlanningSceneConstPtr& scene,
                     const planning_interface::MotionPlanRequest& req,
                     moveit_msgs::msg::MoveItErrorCodes& error_code) const override
  {
    auto it = arms_.find(req.group_name);
    if (it == arms_.end())
    {
      error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_GROUP_NAME;
      return nullptr;
    }
    auto ctx = std::make_shared<Context>(req.group_name, it->second, seed_++, sample_dt_);
    ctx->setPlanningScene(scene);
    ctx->setMotionPlanRequest(req);
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
    return ctx;
  }

  bool canServiceRequest(const planning_interface::MotionPlanRequest& req) const override
  {
    return arms_.count(req.group_name) > 0 && !req.goal_constraints.empty() &&
           (!req.goal_constraints[0].joint_constraints.empty() ||
            !req.goal_constraints[0].position_constraints.empty());
  }

private:
  moveit::core::RobotModelConstPtr model_;
  std::map<std::string, ArmPtr> arms_;
  mutable uint64_t seed_ = 0;
  double sample_dt_ = 0.1;
};
}  // namespace robot_manipulation_moveit

CLASS_LOADER_REGISTER_CLASS(robot_manipulation_moveit::PlannerManager, planning_interface::PlannerManager)
