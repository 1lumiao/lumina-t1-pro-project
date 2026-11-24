#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>

namespace lumina
{
template<class Grid>
class KeepoutInput
{
  using Sample = std::shared_ptr<const Grid>;

public:
  bool update_base(Sample base, std::int64_t source)
  {
    if (source <= source_) {
      return false;
    }
    source_ = source;
    issued_ = 0;
    mask_.reset();
    const bool valid = source > retired_through_ && base->header.frame_id == "map" &&
      base->info.resolution > 0.0 &&
      base->info.width > 0 && base->info.height > 0 &&
      base->data.size() == static_cast<std::size_t>(base->info.width) * base->info.height;
    base_ = valid ? std::move(base) : nullptr;
    if (base_ && waiting_source_ == source) {
      update_mask(std::move(waiting_), source, waiting_issued_);
    }
    if (waiting_source_ <= source) {
      waiting_.reset();
      waiting_source_ = 0;
    }
    return true;
  }

  bool update_mask(Sample mask, std::int64_t source, std::int64_t issued)
  {
    if (!mask || source <= retired_through_ || source < source_ || issued <= 0 ||
      mask->header.frame_id != "map")
    {
      return false;
    }
    // A zero-size frame retires a load. A full raster of zeroes remains a
    // valid observation update for the current load.
    if (mask->info.width == 0 && mask->info.height == 0 && mask->data.empty()) {
      retired_through_ = source;
      if (waiting_source_ <= source) {
        waiting_.reset();
        waiting_source_ = 0;
      }
      base_.reset();
      mask_.reset();
      return true;
    }
    if (source > source_) {
      if (source > waiting_source_ || (source == waiting_source_ && issued > waiting_issued_)) {
        waiting_ = std::move(mask);
        waiting_source_ = source;
        waiting_issued_ = issued;
      }
      return false;
    }
    if (!base_ || issued <= issued_ || mask->info.width != base_->info.width ||
      mask->info.height != base_->info.height || mask->info.resolution != base_->info.resolution ||
      !(mask->info.origin == base_->info.origin) || mask->data.size() != base_->data.size())
    {
      return false;
    }
    issued_ = issued;
    if (mask_ && mask->data == mask_->data) {
      return false;
    }
    mask_ = std::move(mask);
    return true;
  }

  const Sample & base() const { return base_; }
  const Sample & mask() const { return mask_; }
  std::int64_t source() const { return source_; }

private:
  Sample base_, mask_, waiting_;
  std::int64_t source_{0}, issued_{0}, retired_through_{0};
  std::int64_t waiting_source_{0}, waiting_issued_{0};
};
}  // namespace lumina
