#include "rover_tracks/point_book.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace rover_tracks
{

using nlohmann::json;

namespace
{

constexpr std::size_t NAME_MAX_BYTES = 120;

bool being_drawn(const std::string & map) {return !map.empty() && map.front() == '@';}

double turned(double a, double b) {return std::abs(std::remainder(a - b, 2.0 * M_PI));}

double apart(const Pose & a, const Pose & b) {return std::hypot(a.x - b.x, a.y - b.y);}

double rounded(double v, double per_unit) {return std::round(v * per_unit) / per_unit;}

json spot_json(const Spot & s)
{
  return {{"id", s.id}, {"name", s.name}, {"x", rounded(s.at.x, 1000.0)},
    {"y", rounded(s.at.y, 1000.0)}, {"yaw", rounded(s.at.yaw, 1000.0)}};
}

std::string count(std::size_t n) {return std::to_string(n) + " nöqtə";}

}  // namespace

void PointBook::event(const std::string & level, const std::string & text)
{
  events_.push_back({level, text});
}

const std::vector<Spot> & PointBook::spots() const
{
  static const std::vector<Spot> none;
  const auto it = maps_.find(map_);
  return it == maps_.end() ? none : it->second;
}

Spot * PointBook::find(int64_t id)
{
  const auto it = maps_.find(map_);
  if (it != maps_.end()) {
    for (Spot & s : it->second) {
      if (s.id == id) {
        return &s;
      }
    }
  }
  return nullptr;
}

void PointBook::set_map(const std::string & map)
{
  if (map == map_) {
    return;
  }
  if (on_) {
    end();
    event("warn", "Nöqtə yığılması dayandı: xəritə dəyişdi");
  }
  map_ = map;
  ties_.clear();
  on_map_.reset();
  for (auto it = maps_.begin(); it != maps_.end(); ) {
    if (being_drawn(it->first) && it->first != map_) {
      it = maps_.erase(it);        // its map is gone, and with it what they stood for
      changed_ = true;
    } else {
      ++it;
    }
  }
}

// ---------------- putting down ----------------

std::string PointBook::start()
{
  if (on_) {
    return "nöqtələr artıq yığılır";
  }
  if (map_.empty()) {
    return "xəritə yoxdur: əvvəl naviqasiyanı və ya xəritəsiz rejimi açın";
  }
  if (!on_map_ || !by_wheels_) {
    return "robotun yeri məlum deyil";
  }
  on_ = true;
  placed_.clear();
  used_ = by_wheels_;              // where it stands now was not driven to
  return "";
}

void PointBook::end()
{
  on_ = false;
  left_ = -1.0;
}

std::string PointBook::finish()
{
  if (!on_) {
    return "nöqtələr yığılmır";
  }
  end();
  event("info", "Nöqtə yığılması bitdi: " + count(placed_.size()) + " qoyuldu, cəmi " +
        count(spots().size()));
  return "";
}

std::string PointBook::here()
{
  if (!on_) {
    return "əvvəl nöqtə yığmağa başlayın";
  }
  if (!on_map_ || !by_wheels_) {
    return "robotun yeri məlum deyil";
  }
  put_down();
  return "";
}

void PointBook::put_down()
{
  used_ = by_wheels_;
  left_ = -1.0;
  std::vector<Spot> & all = maps_[map_];
  const auto near = std::min_element(all.begin(), all.end(), [this](const Spot & a, const Spot & b) {
        return apart(a.at, *on_map_) < apart(b.at, *on_map_);
      });
  if (near != all.end() && apart(near->at, *on_map_) < limits_.apart) {
    if (!placed_.empty() && near->id == placed_.back()) {
      near->at = *on_map_;         // the operator moved up to it once more
      ties_.erase(near->id);
      changed_ = true;
      event("info", near->name + " düzəldildi");
    } else {
      event("info", "Burada artıq nöqtə var: " + near->name);
    }
    return;
  }
  if (all.size() >= limits_.max_points) {
    event("warn", "Nöqtələrin sayı həddə çatdı (" + std::to_string(limits_.max_points) + ")");
    return;
  }
  Spot s;
  for (const Spot & other : all) {
    s.id = std::max(s.id, other.id);
  }
  ++s.id;
  s.name = "Nöqtə " + std::to_string(s.id);
  s.at = *on_map_;
  all.push_back(s);
  placed_.push_back(s.id);
  changed_ = true;
  event("info", s.name + " qoyuldu");
}

void PointBook::on_pose(const std::optional<Pose> & on_map, const std::optional<Pose> & by_wheels,
                        bool told_to_drive, double now)
{
  on_map_ = on_map;
  by_wheels_ = by_wheels;
  left_ = -1.0;
  if (!by_wheels) {
    rest_.reset();
    return;
  }
  if (told_to_drive || !rest_ || apart(*rest_, *by_wheels) > limits_.still_m ||
    turned(rest_->yaw, by_wheels->yaw) > limits_.still_rad)
  {
    rest_ = by_wheels;
    rest_since_ = now;
  }
  if (!on_ || !on_map) {
    return;
  }
  if (used_) {
    if (apart(*used_, *by_wheels) <= limits_.driven_m &&
      turned(used_->yaw, by_wheels->yaw) <= limits_.driven_rad)
    {
      return;
    }
    used_.reset();
  }
  const double stood = now - rest_since_;
  if (stood >= limits_.still_s) {
    put_down();
  } else if (stood > 0.3) {
    left_ = limits_.still_s - stood;
  }
}

std::string PointBook::undo()
{
  if (placed_.empty()) {
    return "silinəsi yeni nöqtə yoxdur";
  }
  return remove(placed_.back());
}

std::string PointBook::remove(int64_t id)
{
  const Spot * s = find(id);
  if (!s) {
    return "belə nöqtə yoxdur";
  }
  event("info", s->name + " silindi");
  if (on_map_ && apart(s->at, *on_map_) < limits_.apart) {
    used_ = by_wheels_;            // not put down again where the robot stands
  }
  std::vector<Spot> & all = maps_[map_];
  all.erase(all.begin() + (s - all.data()));
  placed_.erase(std::remove(placed_.begin(), placed_.end(), id), placed_.end());
  ties_.erase(id);
  changed_ = true;
  return "";
}

std::string PointBook::rename(int64_t id, const std::string & name)
{
  Spot * s = find(id);
  if (!s) {
    return "belə nöqtə yoxdur";
  }
  if (name.empty() || name.size() > NAME_MAX_BYTES) {
    return "nöqtəyə ad verin";
  }
  for (const Spot & other : spots()) {
    if (other.id != id && other.name == name) {
      return "\"" + name + "\" adlı nöqtə artıq var";
    }
  }
  s->name = name;
  changed_ = true;
  return "";
}

std::string PointBook::clear()
{
  if (spots().empty()) {
    return "nöqtə yoxdur";
  }
  event("info", count(spots().size()) + " silindi");
  maps_.erase(map_);
  ties_.clear();
  placed_.clear();
  used_ = by_wheels_;
  changed_ = true;
  return "";
}

std::string PointBook::adopt(const std::string & map)
{
  if (map.empty() || being_drawn(map)) {
    return "xəritənin adı yoxdur";
  }
  if (map == map_ || spots().empty()) {
    return "";
  }
  maps_[map] = spots();
  changed_ = true;
  event("info", count(spots().size()) + " \"" + map + "\" xəritəsi ilə saxlanıldı");
  return "";
}

// ---------------- moving with the map SLAM corrects ----------------

void PointBook::on_graph(const std::map<int, Point> & nodes)
{
  const auto it = maps_.find(map_);
  if (!being_drawn(map_) || it == maps_.end()) {
    return;
  }
  for (Spot & s : it->second) {
    const auto tied = ties_.find(s.id);
    if (tied == ties_.end()) {
      Tie t{s.at, {}};
      for (const auto & [id, at] : nodes) {
        if (std::hypot(at.x - s.at.x, at.y - s.at.y) <= limits_.tie_m) {
          t.nodes[id] = at;
        }
      }
      if (!t.nodes.empty()) {
        ties_[s.id] = std::move(t);
      }
      continue;
    }
    // The rigid move that takes its nodes from where they were to where they
    // are, the near ones counting most; always from the first place, so that
    // small errors don't add up.
    const Tie & t = tied->second;
    double sum = 0.0, ox = 0.0, oy = 0.0, nx = 0.0, ny = 0.0;
    std::vector<std::pair<double, std::pair<Point, Point>>> pairs;
    for (const auto & [id, was] : t.nodes) {
      const auto now = nodes.find(id);
      if (now == nodes.end()) {
        continue;
      }
      const double dx = was.x - t.at.x, dy = was.y - t.at.y;
      const double w = 1.0 / (0.1 + dx * dx + dy * dy);
      pairs.push_back({w, {was, now->second}});
      sum += w;
      ox += w * was.x;
      oy += w * was.y;
      nx += w * now->second.x;
      ny += w * now->second.y;
    }
    if (pairs.empty()) {
      continue;
    }
    ox /= sum;
    oy /= sum;
    nx /= sum;
    ny /= sum;
    double along = 0.0, across = 0.0, spread = 0.0;
    for (const auto & [w, p] : pairs) {
      const double ax = p.first.x - ox, ay = p.first.y - oy;
      const double bx = p.second.x - nx, by = p.second.y - ny;
      along += w * (ax * bx + ay * by);
      across += w * (ax * by - ay * bx);
      spread += w * (ax * ax + ay * ay);
    }
    // Nodes all in one place tell nothing about a turn.
    const double turn = spread / sum > 0.04 ? std::atan2(across, along) : 0.0;
    const double dx = t.at.x - ox, dy = t.at.y - oy;
    const Pose moved{nx + std::cos(turn) * dx - std::sin(turn) * dy,
      ny + std::sin(turn) * dx + std::cos(turn) * dy,
      std::remainder(t.at.yaw + turn, 2.0 * M_PI)};
    if (apart(moved, s.at) > 0.005 || turned(moved.yaw, s.at.yaw) > 0.005) {
      s.at = moved;
      changed_ = true;
    }
  }
}

// ---------------- state and file ----------------

json PointBook::state() const
{
  json list = json::array();
  for (const Spot & s : spots()) {
    list.push_back(spot_json(s));
  }
  json named = json::array();
  for (const auto & [map, all] : maps_) {
    if (!being_drawn(map) && !all.empty()) {
      named.push_back(map);
    }
  }
  return {{"map", map_}, {"maps", named}, {"on", on_}, {"placed", placed_.size()}, {"list", list},
    {"wait", left_ > 0.0 ? json(static_cast<int>(std::ceil(left_))) : json(nullptr)}};
}

json PointBook::dump() const
{
  json maps = json::object();
  for (const auto & [map, all] : maps_) {
    for (const Spot & s : all) {
      maps[map].push_back(spot_json(s));
    }
  }
  return {{"maps", maps}};
}

void PointBook::restore(const json & data)
{
  std::map<std::string, std::vector<Spot>> maps;
  for (const auto & [map, all] : data.at("maps").items()) {
    for (const json & j : all) {
      const Spot s{j.at("id").get<int64_t>(), j.at("name").get<std::string>(),
        {j.at("x").get<double>(), j.at("y").get<double>(), j.at("yaw").get<double>()}};
      if (!std::isfinite(s.at.x) || !std::isfinite(s.at.y) || !std::isfinite(s.at.yaw)) {
        throw std::runtime_error("a point that is nowhere");
      }
      maps[map].push_back(s);
    }
  }
  maps_ = std::move(maps);
  ties_.clear();
}

bool PointBook::take_changed() {return std::exchange(changed_, false);}

std::vector<Event> PointBook::take_events() {return std::exchange(events_, {});}

}  // namespace rover_tracks
