#include "rover_localization/localization_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rover_localization
{

namespace
{
constexpr float kNever = -1e9f;
constexpr int8_t kLearned = 100;
constexpr int8_t kGone = 0;
}  // namespace

LocalizationMap::LocalizationMap(const GridInfo & info, const std::vector<int8_t> & base,
                                 const KeeperConfig & cfg)
: info_(info), cfg_(cfg), base_(base)
{
  base_.resize(info.size(), -1);
  kind_.assign(info.size(), kFree);
  for (std::size_t i = 0; i < base_.size(); ++i) {
    if (base_[i] >= kOccupied) {
      kind_[i] = kWall;
    }
  }
  const int r = cfg_.near_wall_cells;
  for (int y = 0; y < info.height; ++y) {
    for (int x = 0; x < info.width; ++x) {
      if (kind_[info.index(x, y)] != kWall) {
        continue;
      }
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx >= 0 && ny >= 0 && nx < info.width && ny < info.height &&
            kind_[info.index(nx, ny)] == kFree)
          {
            kind_[info.index(nx, ny)] = kNearWall;
          }
        }
      }
    }
  }
  reset();
  published_ = out_;
}

void LocalizationMap::reset()
{
  out_ = base_;
  ev_.assign(base_.size(), 0);
  for (std::size_t i = 0; i < base_.size(); ++i) {
    if (kind_[i] == kWall) {
      ev_[i] = static_cast<std::int16_t>(cfg_.remove_after);
    }
  }
  last_.assign(base_.size(), kNever);
  last_hit_.assign(base_.size(), kNever);
}

bool LocalizationMap::restore(const std::vector<int8_t> & saved)
{
  if (saved.size() != base_.size()) {
    return false;
  }
  reset();
  for (std::size_t i = 0; i < base_.size(); ++i) {
    if (kind_[i] == kFree && saved[i] >= kOccupied) {
      ev_[i] = static_cast<std::int16_t>(cfg_.add_after);
    } else if (kind_[i] == kWall && saved[i] >= 0 && saved[i] < kOccupied) {
      ev_[i] = 0;
    }
    update_out(i);
  }
  return true;
}

bool LocalizationMap::fresh(std::size_t i, double now)
{
  const float t = static_cast<float>(now);
  if (t - last_[i] < cfg_.epoch) {
    return false;
  }
  last_[i] = t;
  return true;
}

void LocalizationMap::update_out(std::size_t i)
{
  const int ev = ev_[i];
  if (kind_[i] == kWall) {
    if (ev == 0) {
      out_[i] = kGone;
    } else if (out_[i] == kGone && ev >= cfg_.remove_after / 2) {
      out_[i] = base_[i];
    } else if (out_[i] != kGone) {
      out_[i] = base_[i];
    }
    return;
  }
  if (ev >= cfg_.add_after) {
    out_[i] = kLearned;
  } else if (ev == 0 || out_[i] != kLearned) {
    out_[i] = base_[i];
  }
}

void LocalizationMap::hit(std::size_t i, double now)
{
  const int cx = static_cast<int>(i % static_cast<std::size_t>(info_.width));
  const int cy = static_cast<int>(i / static_cast<std::size_t>(info_.width));
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int nx = cx + dx;
      const int ny = cy + dy;
      if (nx >= 0 && ny >= 0 && nx < info_.width && ny < info_.height) {
        last_hit_[info_.index(nx, ny)] = static_cast<float>(now);
      }
    }
  }
  if (kind_[i] == kNearWall || !fresh(i, now)) {
    return;
  }
  if (kind_[i] == kWall) {
    ev_[i] = static_cast<std::int16_t>(std::min(ev_[i] + cfg_.wall_hit_weight, cfg_.remove_after));
  } else {
    ev_[i] = static_cast<std::int16_t>(std::min(ev_[i] + cfg_.hit_weight, 2 * cfg_.add_after));
  }
  update_out(i);
}

void LocalizationMap::through(std::size_t i, double now)
{
  if (kind_[i] == kNearWall) {
    return;
  }
  if (kind_[i] == kWall && now - last_hit_[i] < cfg_.hit_guard) {
    return;  // a beam ends on it or right next to it: the wall is there
  }
  if (kind_[i] == kFree && ev_[i] == 0) {
    return;  // nothing to forget (and the look is not used up)
  }
  if (!fresh(i, now)) {
    return;
  }
  const int w = kind_[i] == kWall ? cfg_.wall_through_weight : cfg_.through_weight;
  ev_[i] = static_cast<std::int16_t>(std::max(ev_[i] - w, 0));
  update_out(i);
}

void LocalizationMap::integrate(const Pose2 & laser, const std::vector<float> & ranges,
                                double angle_min, double angle_increment, double range_min,
                                double range_max, double now)
{
  if (t0_ < 0.0) {
    t0_ = now;
  }
  const double t = now - t0_;
  int lx = 0;
  int ly = 0;
  if (!info_.to_cell(laser.x, laser.y, lx, ly)) {
    return;
  }
  const double step = info_.resolution * 0.5;
  struct Beam
  {
    double c, s, through;
  };
  std::vector<Beam> beams;
  beams.reserve(ranges.size());
  // Ends first: a wall a beam ends on is not seen through by its neighbour.
  for (std::size_t k = 0; k < ranges.size(); ++k) {
    const double r = ranges[k];
    if (!std::isfinite(r) || r < range_min || r < 0.05) {
      continue;
    }
    const double a = laser.yaw + angle_min + static_cast<double>(k) * angle_increment;
    const double c = std::cos(a);
    const double s = std::sin(a);
    const bool ends = r <= std::min(cfg_.max_range, range_max - 0.01);
    if (ends) {
      int ex = 0;
      int ey = 0;
      if (info_.to_cell(laser.x + c * r, laser.y + s * r, ex, ey)) {
        hit(info_.index(ex, ey), t);
      }
    }
    const double reach = std::min(r, cfg_.max_range) - (ends ? cfg_.free_margin : 0.0);
    if (reach > 0.0) {
      beams.push_back({c, s, reach});
    }
  }
  for (const auto & b : beams) {
    std::size_t last = std::numeric_limits<std::size_t>::max();
    for (double d = 0.0; d < b.through; d += step) {
      int cx = 0;
      int cy = 0;
      if (!info_.to_cell(laser.x + b.c * d, laser.y + b.s * d, cx, cy)) {
        break;
      }
      const std::size_t i = info_.index(cx, cy);
      if (i != last) {
        through(i, t);
        last = i;
      }
    }
  }
}

std::size_t LocalizationMap::added() const
{
  std::size_t n = 0;
  for (std::size_t i = 0; i < out_.size(); ++i) {
    n += base_[i] < kOccupied && out_[i] >= kOccupied;
  }
  return n;
}

std::size_t LocalizationMap::removed() const
{
  std::size_t n = 0;
  for (std::size_t i = 0; i < out_.size(); ++i) {
    n += base_[i] >= kOccupied && out_[i] < kOccupied;
  }
  return n;
}

std::size_t LocalizationMap::changed_since_publish() const
{
  std::size_t n = 0;
  for (std::size_t i = 0; i < out_.size(); ++i) {
    n += out_[i] != published_[i];
  }
  return n;
}

}  // namespace rover_localization
