#include "rover_tracks/track_book.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <utility>

namespace rover_tracks
{

namespace
{

using json = nlohmann::json;

constexpr double POSE_FRESH_S = 1.0;
constexpr double LINE_TOLERANCE = 0.03;   // m: lines shown and corridors, not the kept points
constexpr std::size_t KEEP_EVERY = 25;    // points of a recording between two writes to the file

/// To 1/`per`: written out short.
double rounded(double v, double per) {return std::round(v * per) / per;}

json line_json(const Line & line)
{
  json out = json::array();
  for (const Point & p : line) {
    out.push_back({rounded(p.x, 1000.0), rounded(p.y, 1000.0)});
  }
  return out;
}

Line line_from(const json & j)
{
  Line out;
  for (const json & p : j) {
    const Point q{p.at(0).get<double>(), p.at(1).get<double>()};
    if (!std::isfinite(q.x) || !std::isfinite(q.y)) {
      throw std::runtime_error("a point that is no place");
    }
    out.push_back(q);
  }
  return out;
}

std::string metres(double m)
{
  char text[32];
  std::snprintf(text, sizeof text, "%.1f m", m);
  return text;
}

std::string centimetres(double m)
{
  return std::to_string(static_cast<int>(std::lround(m * 100.0))) + " sm";
}

}  // namespace

const char * stage_name(Stage s)
{
  switch (s) {
    case Stage::Approach: return "approach";
    case Stage::Opening: return "opening";
    case Stage::Follow: return "follow";
    case Stage::Waiting: return "waiting";
    case Stage::Stopped: return "stopped";
  }
  return "";
}

TrackBook::TrackBook(Limits limits, int64_t first_seq)
: limits_(limits), seq_(first_seq), corridor_id_(first_seq)
{
}

void TrackBook::event(const std::string & level, const std::string & text)
{
  events_.push_back({level, text});
}

std::string TrackBook::title() const
{
  return "Yol \"" + run_->name + "\"" + (run_->reverse ? " (geri)" : "");
}

// ---------------- recording ----------------

std::string TrackBook::record(const std::string & map, double now)
{
  if (recording_) {
    return recording_->on ? "yol artıq yazılır" : "əvvəl yazılmış yolu saxlayın və ya silin";
  }
  if (run_ && run_->stage != Stage::Stopped) {
    return "robot indi başqa yolu gedir";
  }
  if (!pose_ || now - pose_at_ > POSE_FRESH_S) {
    return "robotun xəritədəki yeri məlum deyil";
  }
  recording_ = Recording{};
  recording_->map = map;
  recording_->points.push_back({pose_->x, pose_->y});
  recording_->end_yaw = pose_->yaw;
  changed_ = true;
  return "";
}

std::string TrackBook::finish()
{
  if (!recording_ || !recording_->on) {
    return "yol yazılmır";
  }
  // The way ends where the robot stands, not at the last whole step before it.
  if (pose_ && distance(recording_->points.back(), {pose_->x, pose_->y}) > 0.05) {
    recording_->points.push_back({pose_->x, pose_->y});
  }
  recording_->on = false;
  changed_ = true;
  return "";
}

std::string TrackBook::discard()
{
  if (!recording_) {
    return "yazılmış yol yoxdur";
  }
  recording_.reset();
  changed_ = true;
  return "";
}

std::string TrackBook::bad_sides(double left, double right) const
{
  for (const double side : {left, right}) {
    if (!(side >= limits_.side_min - 1e-6 && side <= limits_.side_max + 1e-6)) {
      return "sərhəd xəttdən " + metres(limits_.side_min) + " ilə " + metres(limits_.side_max) +
             " arasında olmalıdır";
    }
  }
  return "";
}

Track * TrackBook::find(const std::string & map, const std::string & name)
{
  for (Track & t : tracks_) {
    if (t.map == map && t.name == name) {
      return &t;
    }
  }
  return nullptr;
}

std::string TrackBook::save(const std::string & name, double left, double right, double wall)
{
  if (!recording_) {
    return "yazılmış yol yoxdur";
  }
  if (name.empty()) {
    return "yola ad verin";
  }
  if (find(recording_->map, name)) {
    return "\"" + name + "\" adlı yol artıq var";
  }
  const double long_m = length(recording_->points);
  if (recording_->points.size() < 2 || long_m < limits_.min_length) {
    return "yol çox qısadır (" + metres(long_m) + ")";
  }
  const std::string why = bad_sides(left, right);
  if (!why.empty()) {
    return why;
  }
  tracks_.push_back({recording_->map, name, recording_->points, recording_->end_yaw, left, right,
      wall});
  event("info", "Yol yadda saxlanıldı: " + name + " (" +
        std::to_string(recording_->points.size()) + " nöqtə, " + metres(long_m) + ")");
  recording_.reset();
  changed_ = true;
  return "";
}

std::string TrackBook::remove(const std::string & map, const std::string & name)
{
  Track * t = find(map, name);
  if (!t) {
    return "\"" + name + "\" adlı yol yoxdur";
  }
  if (run_ && run_->map == map && run_->name == name) {
    if (run_->stage != Stage::Stopped) {
      return "robot indi bu yolu gedir";
    }
    forget();
  }
  tracks_.erase(tracks_.begin() + (t - tracks_.data()));
  changed_ = true;
  return "";
}

std::string TrackBook::set_sides(const std::string & map, const std::string & name, double left,
                                 double right)
{
  Track * t = find(map, name);
  if (!t) {
    return "\"" + name + "\" adlı yol yoxdur";
  }
  if (run_ && run_->map == map && run_->name == name && run_->stage != Stage::Stopped) {
    return "robot indi bu yolu gedir";
  }
  const std::string why = bad_sides(left, right);
  if (!why.empty()) {
    return why;
  }
  t->left = left;
  t->right = right;
  if (run_ && run_->map == map && run_->name == name) {   // stopped: gone on with the new ones
    run_->left = run_->reverse ? right : left;
    run_->right = run_->reverse ? left : right;
  }
  changed_ = true;
  return "";
}

void TrackBook::on_pose(const std::optional<Pose> & pose, double now)
{
  if (!pose) {
    return;
  }
  pose_ = pose;
  pose_at_ = now;
  if (!recording_ || !recording_->on) {
    return;
  }
  Recording & r = *recording_;
  const Point here{pose->x, pose->y};
  const double moved = distance(r.points.back(), here);
  // Points are `spacing` apart, so a place this far from the last one is not
  // where the robot drove to since the last look.
  if (moved > limits_.spacing + limits_.jump) {
    r.on = false;
    r.ended = "robotun xəritədəki yeri sıçradı";
    event("warn", "Yolun yazılması dayandı: " + r.ended + " (" + centimetres(moved) +
          "). Yazılan hissəni saxlaya və ya silə bilərsiniz");
    changed_ = true;
    return;
  }
  // Backing up along the line: its last points were an overshoot.
  while (r.points.size() >= 2) {
    const Point & last = r.points.back();
    const Point & before = r.points[r.points.size() - 2];
    const double toward = std::cos(pose->yaw) * (last.x - before.x) +
      std::sin(pose->yaw) * (last.y - before.y);
    if (toward <= 0.0 || distance(here, before) >= distance(last, before) ||
      nearest({before, last}, here).distance > limits_.spacing / 2.0 ||
      distance(here, last) < limits_.spacing / 2.0)
    {
      break;
    }
    r.points.pop_back();
  }
  r.end_yaw = pose->yaw;
  if (distance(r.points.back(), here) < limits_.spacing) {
    return;
  }
  r.points.push_back(here);
  if (r.points.size() >= limits_.max_points) {
    r.on = false;
    r.ended = "nöqtələrin sayı həddə çatdı";
    event("warn", "Yolun yazılması dayandı: " + r.ended);
    changed_ = true;
  } else if (r.points.size() >= r.kept + KEEP_EVERY) {
    r.kept = r.points.size();
    changed_ = true;
  }
}

// ---------------- driving ----------------

std::string TrackBook::go(const std::string & map, const std::string & name, bool reverse,
                          double now)
{
  if (recording_ && recording_->on) {
    return "əvvəl yolun yazılmasını bitirin";
  }
  if (run_ && run_->stage != Stage::Stopped) {
    return "robot artıq yol gedir";
  }
  const Track * t = find(map, name);
  if (!t) {
    return "\"" + name + "\" adlı yol yoxdur";
  }
  if (!pose_ || now - pose_at_ > POSE_FRESH_S) {
    return "robotun xəritədəki yeri məlum deyil";
  }
  run_ = Run{};
  run_->map = map;
  run_->name = name;
  run_->reverse = reverse;
  run_->line = t->points;
  run_->left = t->left;
  run_->right = t->right;
  if (reverse) {
    std::reverse(run_->line.begin(), run_->line.end());
    std::swap(run_->left, run_->right);
  } else {
    run_->end_yaw = t->end_yaw;
  }
  run_->length = length(run_->line);
  begin(0.0, now);
  return "";
}

std::string TrackBook::resume(double now)
{
  if (!run_ || run_->stage != Stage::Stopped) {
    return "davam ediləsi yol yoxdur";
  }
  if (recording_ && recording_->on) {
    return "əvvəl yolun yazılmasını bitirin";
  }
  if (!pose_ || now - pose_at_ > POSE_FRESH_S) {
    return "robotun xəritədəki yeri məlum deyil";
  }
  begin(run_->done, now);
  return "";
}

/// Go the line from `from` on: to it first, unless the robot stands there already.
void TrackBook::begin(double from, double now)
{
  Run & r = *run_;
  const Line left = rest(r.line, from);
  r.parts = sections(left, 2.0 * std::max(r.left, r.right) + 0.1, limits_.skip);
  r.from = r.part_from = r.length - length(left);
  r.part = 0;
  r.why.clear();
  r.failed = 0;
  r.failed_at = r.done;
  r.outside_since = -1.0;
  const Point here{pose_->x, pose_->y};
  r.approached = distance(here, left.front()) <= limits_.at_start;
  if (!r.approached && from > 0.0) {
    // Stopped along the line and still on it: from right there.
    const Nearest n = nearest(r.parts[0], here);
    r.approached = n.along < 1.0 && n.distance < limits_.at_start;
  }
  if (r.approached) {
    open_part(now);
  } else {
    r.stage = Stage::Approach;
    set_off(now);
  }
}

void TrackBook::open_part(double now)
{
  Run & r = *run_;
  closing_ = false;
  corridor_ = Corridor{simplified(r.parts[r.part], LINE_TOLERANCE), r.left, r.right};
  ++corridor_id_;
  r.stage = Stage::Opening;
  r.since = now;
  r.shown = -1.0;
  r.outside_since = -1.0;
  trip_.reset();
}

void TrackBook::close_corridor()
{
  if (corridor_) {
    corridor_.reset();
    ++corridor_id_;
    closing_ = true;
    closing_since_ = gone_ = -1.0;
  }
}

void TrackBook::set_off(double now)
{
  Run & r = *run_;
  r.since = now;
  Trip t;
  t.seq = ++seq_;
  const Line & part = r.parts[r.part];
  if (r.stage == Stage::Approach) {
    t.goal = {part.front().x, part.front().y, start_heading(part)};
    t.text = title() + (r.from > 0.0 ? ": qaldığı yerə gedir" : ": başına gedir");
  } else {
    const bool last = r.part + 1 == r.parts.size();
    t.goal = {part.back().x, part.back().y,
      last && r.end_yaw ? *r.end_yaw : end_heading(part)};
    t.text = title();
  }
  trip_ = t;
}

void TrackBook::on_shown(int64_t id, double now)
{
  if (run_ && run_->stage == Stage::Opening && id == corridor_id_ && run_->shown < 0.0) {
    run_->shown = now;
  }
  if (closing_ && !corridor_ && id == corridor_id_ && gone_ < 0.0) {
    gone_ = now;
  }
}

void TrackBook::halt(const std::string & why)
{
  trip_.reset();
  close_corridor();
  run_->stage = Stage::Stopped;
  run_->why = why;
}

void TrackBook::stop(const std::string & why)
{
  if (run_ && run_->stage != Stage::Stopped) {
    halt(why);
    event("warn", title() + " dayandırıldı: " + why);
  }
}

void TrackBook::forget()
{
  if (run_) {
    halt("");
    run_.reset();
  }
}

void TrackBook::trip_result(int64_t seq, const std::string & result, const std::string & why,
                            double now)
{
  if (!run_ || !trip_ || trip_->seq != seq) {
    return;
  }
  Run & r = *run_;
  if (result == "arrived") {
    trip_.reset();
    if (r.stage == Stage::Approach) {
      r.approached = true;
      open_part(now);
      return;
    }
    r.part_from += length(r.parts[r.part]);
    r.done = std::max(r.done, r.part_from);
    if (++r.part < r.parts.size()) {
      open_part(now);
      return;
    }
    const double mean = r.off_n ? r.off_sum / static_cast<double>(r.off_n) : 0.0;
    event("info", title() + " keçildi: " + metres(r.length) + ", xəttdən orta hesabla " +
          centimetres(mean) + ", ən çox " + centimetres(r.off_max));
    close_corridor();
    run_.reset();
    return;
  }
  if (result != "failed" && result != "impossible") {
    stop(why.empty() ? "səfər ləğv edildi" : why);
    return;
  }
  if (r.done > r.failed_at + 1.0) {
    r.failed = 0;      // it got on since the last time
  }
  r.failed_at = r.done;
  if (++r.failed >= limits_.tries) {
    stop("yol bağlıdır" + (why.empty() ? "" : " (" + why + ")"));
    return;
  }
  trip_.reset();
  r.stage = Stage::Waiting;
  r.why = "yol bağlıdır";
  r.since = now;
  r.retry_at = now + limits_.retry_s;
  event("warn", title() + ": yol bağlıdır, " +
        std::to_string(static_cast<int>(std::lround(limits_.retry_s))) +
        " saniyədən sonra yenə cəhd ediləcək");
}

void TrackBook::tick(double now)
{
  if (closing_) {
    closing_since_ = closing_since_ < 0.0 ? now : closing_since_;
    closing_ = gone_ < 0.0 ? now - closing_since_ < limits_.close_timeout_s :
      now - gone_ < limits_.settle_s;
  }
  if (!run_) {
    return;
  }
  Run & r = *run_;
  if (r.stage == Stage::Opening) {
    if (r.shown >= 0.0 && now >= r.shown + limits_.settle_s) {
      r.stage = Stage::Follow;
      set_off(now);
    } else if (r.shown < 0.0 && now - r.since > limits_.open_timeout_s) {
      stop("virtual sərhədlər xəritədə qurulmadı (naviqasiya işləyirmi?)");
    }
    return;
  }
  if (r.stage == Stage::Waiting) {
    if (now >= r.retry_at) {
      r.stage = r.approached ? Stage::Follow : Stage::Approach;
      r.why.clear();
      set_off(now);
    }
    return;
  }
  if (r.stage != Stage::Follow || !pose_ || now - pose_at_ > POSE_FRESH_S) {
    return;
  }
  const Point here{pose_->x, pose_->y};
  const Nearest n = nearest(r.parts[r.part], here);
  r.done = std::max(r.done, r.part_from + n.along);
  r.off_max = std::max(r.off_max, n.distance);
  r.off_sum += n.distance;
  ++r.off_n;
  // The robot's middle may go this far: then its side is `outside_slack` over the border.
  const double in = limits_.half_width - limits_.outside_slack;
  if (holds({corridor_->line, corridor_->left - in, corridor_->right - in}, here)) {
    r.outside_since = -1.0;
  } else if (r.outside_since < 0.0) {
    r.outside_since = now;
  } else if (now - r.outside_since > limits_.outside_s) {
    stop("robot virtual sərhəddən kənara çıxdı (xəttdən " + centimetres(n.distance) + ")");
  }
}

// ---------------- state and file ----------------

json TrackBook::state() const
{
  json s = {{"recording", nullptr}, {"tracks", json::array()}, {"run", nullptr},
    {"trip", nullptr}, {"borders", corridor_ ? "up" : closing_ ? "going" : ""},
    {"sides", {{"min", limits_.side_min}, {"max", limits_.side_max}, {"usual", limits_.side}}}};
  if (recording_) {
    s["recording"] = {{"map", recording_->map}, {"on", recording_->on},
      {"ended", recording_->ended}, {"points", recording_->points.size()},
      {"length", rounded(length(recording_->points), 100.0)},
      {"line", line_json(simplified(recording_->points, LINE_TOLERANCE))}};
  }
  for (const Track & t : tracks_) {
    s["tracks"].push_back({{"map", t.map}, {"name", t.name}, {"points", t.points.size()},
        {"length", rounded(length(t.points), 100.0)}, {"left", t.left}, {"right", t.right},
        {"created", t.created}, {"line", line_json(simplified(t.points, LINE_TOLERANCE))}});
  }
  if (run_) {
    const Run & r = *run_;
    s["run"] = {{"map", r.map}, {"name", r.name}, {"reverse", r.reverse},
      {"stage", stage_name(r.stage)}, {"why", r.why}, {"length", rounded(r.length, 100.0)},
      {"done", rounded(std::min(r.done, r.length), 100.0)}, {"part", r.part + 1},
      {"parts", r.parts.size()}, {"off_max", rounded(r.off_max, 1000.0)}, {"corridor", nullptr}};
    if (corridor_) {
      s["run"]["corridor"] = {{"line", line_json(corridor_->line)}, {"left", corridor_->left},
        {"right", corridor_->right}};
    }
  }
  if (trip_) {
    s["trip"] = {{"seq", trip_->seq}, {"x", trip_->goal.x}, {"y", trip_->goal.y},
      {"yaw", trip_->goal.yaw}, {"text", trip_->text}, {"map", run_->map}};
  }
  return s;
}

json TrackBook::dump() const
{
  json d = {{"tracks", json::array()}, {"recording", nullptr}};
  for (const Track & t : tracks_) {
    d["tracks"].push_back({{"map", t.map}, {"name", t.name}, {"points", line_json(t.points)},
        {"end_yaw", t.end_yaw}, {"left", t.left}, {"right", t.right}, {"created", t.created}});
  }
  if (recording_) {
    d["recording"] = {{"map", recording_->map}, {"points", line_json(recording_->points)},
      {"end_yaw", recording_->end_yaw}, {"on", recording_->on}, {"ended", recording_->ended}};
  }
  return d;
}

void TrackBook::restore(const json & data)
{
  std::vector<Track> tracks;
  for (const json & j : data.at("tracks")) {
    Track t{j.at("map").get<std::string>(), j.at("name").get<std::string>(),
      line_from(j.at("points")), j.value("end_yaw", 0.0), j.at("left").get<double>(),
      j.at("right").get<double>(), j.value("created", 0.0)};
    if (t.points.size() < 2) {
      throw std::runtime_error("a way without points");
    }
    // Borders kept by a program with other limits.
    t.left = std::clamp(t.left, limits_.side_min, limits_.side_max);
    t.right = std::clamp(t.right, limits_.side_min, limits_.side_max);
    tracks.push_back(std::move(t));
  }
  std::optional<Recording> recording;
  if (const auto j = data.find("recording"); j != data.end() && j->is_object()) {
    Recording r;
    r.map = j->at("map").get<std::string>();
    r.points = line_from(j->at("points"));
    r.end_yaw = j->value("end_yaw", 0.0);
    r.ended = j->value("on", false) ? "proqram yenidən başladı" : j->value("ended", "");
    r.on = false;
    if (r.points.size() >= 2) {
      recording = std::move(r);
    }
  }
  tracks_ = std::move(tracks);
  recording_ = std::move(recording);
  if (recording_ && !recording_->ended.empty()) {
    event("warn", "Yarımçıq yazılmış yol qalıb (" + metres(length(recording_->points)) +
          "): saxlaya və ya silə bilərsiniz");
  }
}

bool TrackBook::take_changed() {return std::exchange(changed_, false);}

std::vector<Event> TrackBook::take_events() {return std::exchange(events_, {});}

}  // namespace rover_tracks
