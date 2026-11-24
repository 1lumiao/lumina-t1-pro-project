#include <algorithm>
#include <cmath>

#include "dwb_core/exceptions.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "raster.hpp"

namespace lumina
{
namespace
{
// Use the message type declared by the installed DWB SDK.
template<class Critic, class Trajectory>
Trajectory trajectory_message(double (Critic::*)(const Trajectory &));
using Trajectory = decltype(trajectory_message(&dwb_core::TrajectoryCritic::scoreTrajectory));
}  // namespace

class SweptFootprintCritic final : public dwb_core::TrajectoryCritic
{
public:
  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D & plan) override
  {
    start_x_ = pose.x;
    start_y_ = pose.y;
    radius_ = 0.0;
    for (const auto & point : costmap_ros_->getRobotFootprint()) {
      radius_ = std::max(radius_, std::hypot(point.x, point.y));
    }
    const auto & map = *costmap_ros_->getCostmap();
    geometry_ = {static_cast<int>(map.getSizeInCellsX()), static_cast<int>(map.getSizeInCellsY()),
      map.getResolution(), map.getOriginX(), map.getOriginY()};
    cells_ = map.getCharMap();
    std::vector<ClearancePreference::Point> reference;
    reference.reserve(plan.poses.size());
    for (const auto & point : plan.poses) {
      reference.emplace_back(point.x, point.y);
    }
    clearance_.reset(cells_, geometry_, radius_, std::move(reference));
    return radius_ > 0.0;
  }

  double scoreTrajectory(const Trajectory & trajectory) override
  {
    if (radius_ <= 0.0 || trajectory.poses.empty()) {
      throw dwb_core::IllegalTrajectoryException(name_, "Missing footprint or trajectory");
    }
    double x = start_x_, y = start_y_;
    double dose = 0.0;
    for (const auto & point : trajectory.poses) {
      const double cost = swept_footprint_cost(cells_, geometry_, radius_, x, y, point.x, point.y);
      if (cost < 0.0) {
        throw dwb_core::IllegalTrajectoryException(
          name_, "Swept footprint intersects occupied or unobserved space");
      }
      dose += cost + clearance_.cost(point.x, point.y);
      x = point.x;
      y = point.y;
    }
    return dose / trajectory.poses.size();
  }

private:
  RasterGeometry geometry_{};
  const unsigned char * cells_{nullptr};
  double radius_{0.0};
  double start_x_{0.0}, start_y_{0.0};
  ClearancePreference clearance_;
};
}  // namespace lumina

PLUGINLIB_EXPORT_CLASS(lumina::SweptFootprintCritic, dwb_core::TrajectoryCritic)
