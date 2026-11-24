#include <cassert>
#include <cmath>
#include <vector>

#include "../../src/native/t1_costmap/raster.hpp"

int main()
{
  using lumina::RasterGeometry;
  using lumina::swept_footprint_cost;
  const RasterGeometry raster{20, 20, 0.05, 0.0, 0.0};
  std::vector<unsigned char> cells(raster.width * raster.height);
  auto at = [&](int x, int y) -> unsigned char & {return cells[y * raster.width + x];};

  // The centerline crosses inflation. A 25 cm circle still fits between real cells.
  at(10, 10) = 253;
  at(10, 16) = 254;
  const auto soft = swept_footprint_cost(cells.data(), raster, .25, .35, .52, .65, .52);
  assert(soft >= 0 && soft <= 1);
  assert(soft > swept_footprint_cost(cells.data(), raster, .25, .35, .42, .65, .42));

  // The obstacle is inside the footprint, rather than on its perimeter or at its center.
  at(10, 13) = 254;
  assert(swept_footprint_cost(cells.data(), raster, .25, .35, .52, .65, .52) < 0);
  at(10, 13) = 255;
  assert(swept_footprint_cost(cells.data(), raster, .25, .35, .52, .65, .52) < 0);
  at(10, 13) = 0;

  // Both endpoint circles are clear, but the swept circle touches the isolated cell.
  at(10, 15) = 254;
  assert(swept_footprint_cost(cells.data(), raster, .25, .31, .52, .31, .52) >= 0);
  assert(swept_footprint_cost(cells.data(), raster, .25, .74, .52, .74, .52) >= 0);
  assert(swept_footprint_cost(cells.data(), raster, .25, .31, .52, .74, .52) < 0);

  const RasterGeometry room{40, 40, 0.05, 0.0, 0.0};
  std::vector<unsigned char> obstacles(room.width * room.height);
  for (int x = 0; x < room.width; ++x) {
    obstacles[20 * room.width + x] = 254;
  }
  lumina::ClearancePreference preference;
  preference.reset(obstacles.data(), room, .25, {{.4, .575}, {1.6, .575}});
  // Equal hard clearance checks, but the outer edge on the second route is
  // much closer to a wall in an otherwise uninflated raster.
  assert(swept_footprint_cost(obstacles.data(), room, .25, .6, .575, 1.4, .575) == 0);
  assert(swept_footprint_cost(obstacles.data(), room, .25, .6, .725, 1.4, .725) == 0);
  assert(preference.cost(.9, .575) < 1e-9);
  assert(preference.cost(.9, .725) > .5);
  assert(preference.cost(.9, .475) < 1e-9);

  // A narrow passage stays open at the original footprint. Following its
  // center incurs no additional cost simply for entering the constriction.
  for (int x = 0; x < room.width; ++x) {
    obstacles[8 * room.width + x] = 254;
  }
  preference.reset(obstacles.data(), room, .25, {{.4, .725}, {1.6, .725}});
  assert(swept_footprint_cost(obstacles.data(), room, .25, .6, .725, 1.4, .725) == 0);
  assert(preference.cost(.9, .725) < 1e-9);
  assert(swept_footprint_cost(obstacles.data(), room, .25, .6, .775, 1.4, .775) < 0);

  preference.reset(obstacles.data(), room, .25, {});
  assert(preference.cost(.9, .725) == 0);
}
