#include <array>
#include <cassert>
#include <chrono>
#include <iostream>
#include <string>
#include <vector>

#include "keepout_input.hpp"
#include "raster.hpp"

namespace
{
struct Grid
{
  struct Header {std::string frame_id{"map"}; int stamp{1};} header;
  struct Info
  {
    int width{1}, height{1};
    double resolution{0.05}, origin{0.0};
    int load_time{1};
    bool operator==(const Info & rhs) const
    {
      return width == rhs.width && height == rhs.height && resolution == rhs.resolution &&
             origin == rhs.origin && load_time == rhs.load_time;
    }
  } info;
  std::vector<std::int8_t> data{0};
};

void test_input_order_and_base_refresh()
{
  lumina::KeepoutInput<Grid> input;
  const auto base = std::make_shared<Grid>();
  const auto occupied = std::make_shared<Grid>(*base);
  occupied->data[0] = 100;
  // Identical headers, metadata and bytes still describe different DDS samples.
  assert(!input.update_mask(occupied, 10, 101) && !input.mask());
  assert(input.update_base(base, 10) && input.mask() == occupied);
  auto identical = std::make_shared<Grid>(*base);
  assert(input.update_base(identical, 20) && !input.mask());
  assert(!input.update_mask(occupied, 10, 104) && !input.mask());
  assert(!input.update_base(base, 10) && !input.mask());
  assert(input.update_mask(occupied, 20, 106) && input.mask() == occupied);
  assert(input.update_mask(base, 20, 109) && input.mask() == base);
  assert(!input.update_mask(occupied, 20, 108) && input.mask() == base);
  assert(input.update_base(base, 30) && !input.mask());
  assert(input.update_mask(occupied, 30, 112));
  auto malformed = std::make_shared<Grid>(*base);
  malformed->data.clear();
  assert(input.update_base(malformed, 40) && !input.base() && !input.mask());
  assert(!input.update_mask(occupied, 30, 115));
}

void test_confirmed_raster_survives_preview_until_cutover()
{
  for (const bool retire_first : {false, true}) {
    lumina::KeepoutInput<Grid> input;
    auto base = std::make_shared<Grid>();
    base->info.width = 3;
    base->data = {0, 100, 0};
    auto confirmed = std::make_shared<Grid>(*base);
    confirmed->data = {100, 1, 99};
    auto retirement = std::make_shared<Grid>();
    retirement->info.width = retirement->info.height = 0;
    retirement->data.clear();

    using Cells = std::array<unsigned char, 3>;
    const auto read_cells = [&]() {
      Cells cells{0, 254, 0};
      const lumina::RasterGeometry geometry{3, 1, 0.05, 0.0, 0.0};
      if (input.mask()) {
        const auto * mask = input.mask()->data.data();
        lumina::apply_static_clear(cells.data(), geometry, mask, 0, 0, 3, 1);
        lumina::apply_keepout_mask(cells.data(), geometry, mask, geometry, 0, 0, 3, 1, 254, 253);
      }
      return cells;
    };

    assert(input.update_base(base, 10));
    assert(input.update_mask(confirmed, 10, 100));
    assert((read_cells() == Cells{254, 0, 253}));
    // DDS redelivery on the same map and an unchanged mask after reconnect.
    assert(!input.update_base(base, 10));
    constexpr std::int64_t after_gap = 30'000'000'100;
    assert(!input.update_mask(confirmed, 10, after_gap));
    assert((read_cells() == Cells{254, 0, 253}));

    if (retire_first) {
      assert(input.update_mask(retirement, 10, after_gap + 1));
      assert(!input.base() && read_cells() == (Cells{0, 254, 0}));
      assert(!input.update_mask(confirmed, 10, after_gap + 2));
    }
    assert(input.update_base(base, 20));
    assert((read_cells() == Cells{0, 254, 0}));
    assert(!input.update_mask(retirement, 10, after_gap + 3));
    assert(!input.update_mask(confirmed, 10, after_gap + 4));

    // The restored map uses a new DDS source. Genuine free evidence still
    // updates the occupancy independently of the confirmed static clearance.
    assert(input.update_base(base, 30));
    assert(input.update_mask(confirmed, 30, after_gap + 5));
    auto observed_free = std::make_shared<Grid>(*confirmed);
    observed_free->data = {0, 1, 0};
    assert(input.update_mask(observed_free, 30, after_gap + 6));
    assert((read_cells() == Cells{0, 0, 0}));
  }
}
}  // namespace

int main()
{
  test_input_order_and_base_refresh();
  test_confirmed_raster_survives_preview_until_cutover();
  const std::array<std::int8_t, 3> base{100, 0, -1};
  const std::array<unsigned char, 3> previous_static{0, 0, 255};
  const std::array<unsigned char, 3> applied_static{254, 0, 255};
  assert(!lumina::static_costs_match(previous_static.data(), base.data(), base.size(), true));
  assert(lumina::static_costs_match(applied_static.data(), base.data(), base.size(), true));
  assert(!lumina::static_costs_match(applied_static.data(), base.data(), base.size(), false));
  const lumina::RasterGeometry source{4, 3, 0.05, -0.20, -0.15};
  const lumina::RasterGeometry local{3, 2, 0.05, -0.10, -0.10};
  std::array<std::int8_t, 12> mask{};
  mask[6] = 100;
  mask[11] = 100;
  const std::array<unsigned char, 6> factory{0, 25, 255, 0, 254, 0};
  auto costs = factory;
  lumina::apply_keepout_mask(costs.data(), local, mask.data(), source, -1, -1, 7, 8, 254, 253);
  assert((costs == std::array<unsigned char, 6>{254, 25, 255, 0, 254, 0}));

  // Native obstacle decay and a rolling window moving away must not erase
  // the saved map-space restriction or change where it appears on return.
  std::array<unsigned char, 12> cleared_global{};
  lumina::apply_keepout_mask(cleared_global.data(), source, mask.data(), source, 0, 0, 4, 3, 254, 253);
  assert(cleared_global[6] == 254 && cleared_global[11] == 254);
  auto away = local;
  away.x += 4.0;
  costs = factory;
  lumina::apply_keepout_mask(costs.data(), away, mask.data(), source, 0, 0, 3, 2, 254, 253);
  assert(costs == factory);
  lumina::apply_keepout_mask(costs.data(), local, mask.data(), source, 0, 0, 3, 2, 254, 253);
  assert(costs[0] == 254);

  mask[10] = lumina::keepout_margin_marker;
  costs = factory;
  lumina::apply_keepout_mask(costs.data(), local, mask.data(), source, 0, 0, 3, 2, 254, 253);
  assert((costs == std::array<unsigned char, 6>{254, 25, 255, 253, 254, 0}));
  mask[10] = 0;
  mask[6] = 0;
  costs = factory;  // Nav2 refreshes the changed bounds from its original layers.
  lumina::apply_keepout_mask(costs.data(), local, mask.data(), source, 0, 0, 3, 2, 254, 253);
  assert(costs == factory);

  std::array<std::int8_t, 12> corrections{};
  corrections[6] = 1;
  corrections[7] = 1;
  corrections[8] = lumina::clear_and_margin_marker;
  corrections[10] = 100;
  std::array<unsigned char, 12> layered{};
  layered[6] = 254;
  layered[7] = 255;
  layered[8] = 254;
  layered[10] = 254;
  lumina::apply_static_clear(layered.data(), source, corrections.data(), 0, 0, 4, 3);
  assert(layered[6] == 0 && layered[7] == 255 && layered[8] == 0 && layered[10] == 254);
  // The factory obstacle layer runs afterwards and can block the same cell again.
  layered[6] = 254;
  lumina::apply_keepout_mask(layered.data(), source, corrections.data(), source, 0, 0, 4, 3, 254, 253);
  assert(layered[6] == 254 && layered[7] == 255 && layered[8] == 253);

  const lumina::RasterGeometry global{305, 349, 0.05, -9.4, -9.7};
  std::vector<unsigned char> global_costs(global.width * global.height, 0);
  std::vector<std::int8_t> dense_mask(global_costs.size(), 0);
  std::fill_n(dense_mask.begin(), 22852, 100);
  const auto start = std::chrono::steady_clock::now();
  for (int repeat = 0; repeat < 100; ++repeat) {
    lumina::apply_keepout_mask(global_costs.data(), global, dense_mask.data(), global,
      0, 0, global.width, global.height, 254, 253);
  }
  const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start);
  assert(std::count(global_costs.begin(), global_costs.end(), 254) == 22852);
  std::cout << "Same-map retention, cutover, projection and clearing passed. 100 full raster updates: "
            << elapsed.count() << " ms\n";
}
