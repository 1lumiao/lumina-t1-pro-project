#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace lumina
{
class DynamicKeepout final : public nav2_costmap_2d::Layer
{
  using Grid = nav_msgs::msg::OccupancyGrid;

public:
  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    dirty_ = true;
  }

  bool isClearable() override { return false; }

  void updateBounds(double, double, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_ || !dirty_) {
      return;
    }
    for (const auto & grid : {active_, pending_}) {
      if (!grid) {
        continue;
      }
      const auto & info = grid->info;
      const auto & origin = info.origin.position;
      *min_x = std::min(*min_x, origin.x);
      *min_y = std::min(*min_y, origin.y);
      *max_x = std::max(*max_x, origin.x + info.width * info.resolution);
      *max_y = std::max(*max_y, origin.y + info.height * info.resolution);
    }
    active_ = pending_;
    dirty_ = false;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master,
    int min_i, int min_j, int max_i, int max_j) override
  {
    Grid::ConstSharedPtr grid;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      grid = active_;
    }
    if (!enabled_ || !grid) {
      return;
    }
    const auto & info = grid->info;
    const auto & start = info.origin.position;
    const double ratio = master.getResolution() / info.resolution;
    const double x_offset = (master.getOriginX() - start.x) / info.resolution + 0.5 * ratio;
    const double y_offset = (master.getOriginY() - start.y) / info.resolution + 0.5 * ratio;
    const auto width = static_cast<int>(info.width);
    const auto height = static_cast<int>(info.height);
    min_i = std::max(min_i, static_cast<int>(std::ceil(-x_offset / ratio)));
    min_j = std::max(min_j, static_cast<int>(std::ceil(-y_offset / ratio)));
    max_i = std::min(max_i, static_cast<int>(std::ceil((width - x_offset) / ratio)));
    max_j = std::min(max_j, static_cast<int>(std::ceil((height - y_offset) / ratio)));
    auto * costs = master.getCharMap();
    const auto stride = master.getSizeInCellsX();
    for (int j = min_j; j < max_j; ++j) {
      const auto row = static_cast<int>(std::floor(y_offset + j * ratio));
      if (row < 0 || row >= height) {
        continue;
      }
      for (int i = min_i; i < max_i; ++i) {
        const auto column = static_cast<int>(std::floor(x_offset + i * ratio));
        if (column >= 0 && column < width && grid->data[row * width + column] == 100) {
          costs[j * stride + i] = nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      }
    }
  }

protected:
  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node || layered_costmap_->getGlobalFrameID() != "map") {
      throw std::runtime_error("Lumina dynamic costmap requires a factory map frame");
    }
    declareParameter("enabled", rclcpp::ParameterValue(true));
    node->get_parameter(getFullName("enabled"), enabled_);
    current_ = true;
    const auto qos = rclcpp::QoS(1).transient_local().reliable();
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    base_sub_ = node->create_subscription<Grid>("/grid_map_origin", qos,
      [this](Grid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!base_ || base_->header.stamp != msg->header.stamp ||
          base_->info != msg->info || base_->data != msg->data)
        {
          if (base_) {
            pending_.reset();
          }
          base_ = std::move(msg);
          if (pending_ && !matches(*pending_)) {
            pending_.reset();
          }
          dirty_ = true;
        }
      }, options);
    mask_sub_ = node->create_subscription<Grid>("/lumina/dynamic_keepout/mask", qos,
      [this](Grid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (base_ && !matches(*msg)) {
          return;
        }
        pending_ = std::move(msg);
        dirty_ = static_cast<bool>(base_);
      }, options);
  }

private:
  bool matches(const Grid & grid) const
  {
    return grid.header.frame_id == "map" && grid.info == base_->info &&
           grid.header.stamp == base_->header.stamp && grid.data.size() == base_->data.size();
  }

  std::mutex mutex_;
  Grid::ConstSharedPtr base_, pending_, active_;
  bool dirty_{false};
  rclcpp::Subscription<Grid>::SharedPtr base_sub_, mask_sub_;
};
}  // namespace lumina

PLUGINLIB_EXPORT_CLASS(lumina::DynamicKeepout, nav2_costmap_2d::Layer)
