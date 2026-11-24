#include <exception>
#include <iostream>

#include "pluginlib/class_loader.hpp"

#ifdef LUMINA_CHECK_DWB
#include "dwb_core/trajectory_critic.hpp"
#else
#include "nav2_costmap_2d/layer.hpp"
#endif

int main()
{
  try {
#ifdef LUMINA_CHECK_DWB
    pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader(
      "nav2_dwb_controller", "dwb_core::TrajectoryCritic");
    const auto critic = loader.createSharedInstance("lumina::SweptFootprintCritic");
    std::cout << loader.getClassLibraryPath("lumina::SweptFootprintCritic") << '\n';
    return critic ? 0 : 1;
#else
    pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
    const auto layer = loader.createSharedInstance("lumina::DynamicKeepout");
    const auto static_clear = loader.createSharedInstance("lumina::StaticClear");
    return (layer->isClearable() || static_clear->isClearable()) ? 1 : 0;
#endif
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
