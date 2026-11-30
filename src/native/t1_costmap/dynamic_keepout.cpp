#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "keepout_input.hpp"
#include "raster.hpp"

namespace lumina
{
namespace
{
std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}
}

template<bool ClearStatic>
class MapMaskLayer final : public nav2_costmap_2d::Layer
{
  using Grid = nav_msgs::msg::OccupancyGrid;
  using GetCostmap = nav2_msgs::srv::GetCostmap;

public:
  std::int64_t applied_source()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return input_.base() && applied_ == input_.source() ? applied_ : 0;
  }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    dirty_ = true;
    applied_ = 0;
  }

  bool isClearable() override { return false; }

  void updateBounds(double, double, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cycle_source_ = input_.source();
    if (readback_ && enabled_ && input_.base() && applied_ != cycle_source_) {
      // Force the factory layers to rebuild the entire master for a new base,
      // even when its geometry and costs are identical to the old one.
      auto & master = *layered_costmap_->getCostmap();
      *min_x = std::min(*min_x, master.getOriginX());
      *min_y = std::min(*min_y, master.getOriginY());
      *max_x = std::max(*max_x, master.getOriginX() + master.getSizeInCellsX() * master.getResolution());
      *max_y = std::max(*max_y, master.getOriginY() + master.getSizeInCellsY() * master.getResolution());
    }
    if (!enabled_ || !dirty_) {
      return;
    }
    const auto & pending = input_.mask();
    for (const auto & grid : {active_, pending}) {
      if (!grid) {
        continue;
      }
      const auto & info = grid->info;
      const auto & origin = info.origin.position;
      unsigned left = 0, bottom = 0, right = info.width, top = info.height;
      if constexpr (ClearStatic) {
        left = info.width;
        bottom = info.height;
        right = top = 0;
        for (unsigned y = 0; y < info.height; ++y) {
          for (unsigned x = 0; x < info.width; ++x) {
            if (clears_static(grid->data[y * info.width + x])) {
              left = std::min(left, x);
              bottom = std::min(bottom, y);
              right = std::max(right, x + 1);
              top = std::max(top, y + 1);
            }
          }
        }
        if (!right) {
          continue;
        }
      }
      *min_x = std::min(*min_x, origin.x + left * info.resolution);
      *min_y = std::min(*min_y, origin.y + bottom * info.resolution);
      *max_x = std::max(*max_x, origin.x + right * info.resolution);
      *max_y = std::max(*max_y, origin.y + top * info.resolution);
    }
    active_ = pending;
    dirty_ = false;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master,
    int min_i, int min_j, int max_i, int max_j) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_ || !input_.base() || cycle_source_ != input_.source()) {
      return;
    }
    const auto & mask = active_;
    const auto & base = *input_.base();
    const auto & info = base.info;
    const auto & start = info.origin.position;
    RasterGeometry source{static_cast<int>(info.width), static_cast<int>(info.height),
      info.resolution, start.x, start.y};
    RasterGeometry target{static_cast<int>(master.getSizeInCellsX()),
      static_cast<int>(master.getSizeInCellsY()), master.getResolution(),
      master.getOriginX(), master.getOriginY()};
    const bool full = min_i == 0 && min_j == 0 && max_i == target.width && max_j == target.height;
    if constexpr (ClearStatic) {
      // This layer is only installed immediately after the factory static layer.
      // Require identical cells. Never reproject a clearance onto a rolling map.
      const bool aligned = source.width == target.width && source.height == target.height &&
        std::abs(source.resolution - target.resolution) < 1e-8 &&
        std::abs(source.x - target.x) < 1e-6 && std::abs(source.y - target.y) < 1e-6;
      if (!aligned) {
        applied_ = 0;
        return;
      }
      if (full || applied_ != cycle_source_) {
        const auto & plugins = *layered_costmap_->getPlugins();
        const auto & factory = plugins.front();
        if (!full || factory->getName() != "static_layer" || !factory->isEnabled() ||
          !factory->isCurrent() || !static_costs_match(master.getCharMap(), base.data.data(),
          base.data.size(), track_unknown_))
        {
          applied_ = 0;
          return;
        }
        applied_ = cycle_source_;
      }
      if (mask) {
        apply_static_clear(master.getCharMap(), target, mask->data.data(), min_i, min_j, max_i, max_j);
      }
    } else {
      if (!readback_) {
        // The global filter follows StaticClear. It cannot project a mask
        // onto a master rebuilt from a different base in the same cycle.
        bool aligned = false;
        for (const auto & plugin : *layered_costmap_->getPlugins()) {
          auto * clear = dynamic_cast<MapMaskLayer<true> *>(plugin.get());
          if (clear) {
            aligned = clear->applied_source() == cycle_source_;
            break;
          }
        }
        if (!aligned) {
          return;
        }
      }
      if (full && readback_) {
        applied_ = cycle_source_;
      }
      if (mask) {
        apply_keepout_mask(master.getCharMap(), target, mask->data.data(), source,
          min_i, min_j, max_i, max_j, nav2_costmap_2d::LETHAL_OBSTACLE,
          nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
      }
    }
    if (applied_ == cycle_source_) {
      updated_ns_ = clock_->now().nanoseconds();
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
    node->get_parameter("track_unknown_space", track_unknown_);
    current_ = true;
    const auto qos = rclcpp::QoS(1).transient_local().reliable();
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    // Keep both writers' retained grids until update_base compares their DDS stamps.
    base_sub_ = node->create_subscription<Grid>("/grid_map_origin", rclcpp::QoS(2).transient_local().reliable(),
      [this](Grid::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        std::lock_guard<std::mutex> lock(mutex_);
        dirty_ = input_.update_base(std::move(msg), info.get_rmw_message_info().source_timestamp) || dirty_;
      }, options);
    mask_sub_ = node->create_subscription<Grid>("/lumina/dynamic_keepout/mask_v4", qos,
      [this](Grid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto source = stamp_ns(msg->info.map_load_time);
        const auto issued = stamp_ns(msg->header.stamp);
        dirty_ = input_.update_mask(std::move(msg), source, issued) || dirty_;
      }, options);
    if (ClearStatic || std::string(node->get_name()) == "local_costmap") {
      readback_ = node->create_service<GetCostmap>("~/lumina_bound_costmap",
        [this](GetCostmap::Request::SharedPtr, GetCostmap::Response::SharedPtr response) {
          read_master(response->map);
        }, rmw_qos_profile_services_default, callback_group_);
    }
  }

private:
  void read_master(nav2_msgs::msg::Costmap & reply)
  {
    auto & master = *layered_costmap_->getCostmap();
    // Match updateMap's lock order. This waits for the full factory update,
    // including obstacles, inflation and filters after StaticClear.
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> master_lock(*master.getMutex());
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = clock_->now();
    const auto age = now.nanoseconds() - updated_ns_;
    if (!enabled_ || dirty_ || !input_.base() || applied_ <= 0 || applied_ != input_.source() ||
      age < 0 || age > 1000000000)
    {
      return;
    }
    reply.header.frame_id = "map";
    reply.header.stamp = now;
    auto & metadata = reply.metadata;
    metadata.map_load_time = rclcpp::Time(applied_);
    metadata.update_time = rclcpp::Time(updated_ns_);
    metadata.resolution = master.getResolution();
    metadata.size_x = master.getSizeInCellsX();
    metadata.size_y = master.getSizeInCellsY();
    metadata.origin.position.x = master.getOriginX();
    metadata.origin.position.y = master.getOriginY();
    metadata.origin.orientation.w = 1.0;
    const auto * data = master.getCharMap();
    reply.data.assign(data, data + static_cast<std::size_t>(metadata.size_x) * metadata.size_y);
  }

  std::mutex mutex_;
  KeepoutInput<Grid> input_;
  Grid::ConstSharedPtr active_;
  bool dirty_{false};
  bool track_unknown_{false};
  std::int64_t cycle_source_{0}, applied_{0}, updated_ns_{0};
  rclcpp::Subscription<Grid>::SharedPtr base_sub_, mask_sub_;
  rclcpp::Service<GetCostmap>::SharedPtr readback_;
};
using StaticClear = MapMaskLayer<true>;
using DynamicKeepout = MapMaskLayer<false>;
}  // namespace lumina

PLUGINLIB_EXPORT_CLASS(lumina::DynamicKeepout, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(lumina::StaticClear, nav2_costmap_2d::Layer)
