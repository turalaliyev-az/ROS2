#include "rover_orders/order_book.hpp"

#include <algorithm>
#include <random>
#include <stdexcept>
#include <utility>

namespace rover_orders
{

namespace
{

constexpr std::size_t kMaxText = 240;   // bytes: a name or a note is a line, not a letter

struct StageName
{
  Stage stage;
  const char * name;
};
constexpr StageName kStages[] = {
  {Stage::Queued, "queued"}, {Stage::ToPickup, "to_pickup"}, {Stage::Loading, "loading"},
  {Stage::ToDropoff, "to_dropoff"}, {Stage::Handover, "handover"}, {Stage::Taking, "taking"},
  {Stage::Returning, "returning"}, {Stage::Unloading, "unloading"}, {Stage::Done, "done"},
  {Stage::Canceled, "canceled"}, {Stage::Failed, "failed"}};

std::string number(const Order & o) {return "Sifariş #" + std::to_string(o.id);}

bool over(Stage s) {return s == Stage::Done || s == Stage::Canceled || s == Stage::Failed;}

// The goods are on the robot (or may be).
bool aboard(Stage s)
{
  return s == Stage::ToDropoff || s == Stage::Handover || s == Stage::Taking ||
         s == Stage::Returning || s == Stage::Unloading;
}

std::string minutes(double s) {return std::to_string(static_cast<int>(s / 60.0 + 0.5));}

nlohmann::json to_json(const Order & o)
{
  return {{"id", o.id}, {"map", o.map}, {"from", o.from}, {"to", o.to},
    {"recipient", o.recipient}, {"note", o.note}, {"code", o.code},
    {"stage", stage_name(o.stage)}, {"message", o.message},
    {"outcome", stage_name(o.outcome)}, {"created", o.created}, {"finished", o.finished}};
}

Order from_json(const nlohmann::json & j)
{
  Order o;
  o.id = j.at("id").get<uint32_t>();
  o.map = j.at("map").get<std::string>();
  o.from = j.at("from").get<std::string>();
  o.to = j.at("to").get<std::string>();
  o.recipient = j.at("recipient").get<std::string>();
  o.note = j.at("note").get<std::string>();
  o.code = j.at("code").get<std::string>();
  o.message = j.at("message").get<std::string>();
  o.created = j.at("created").get<double>();
  o.finished = j.at("finished").get<double>();
  const auto stage = stage_from(j.at("stage").get<std::string>());
  const auto outcome = stage_from(j.at("outcome").get<std::string>());
  if (!stage || !outcome || o.id == 0) {
    throw std::runtime_error("an order with an unknown stage or no number");
  }
  o.stage = *stage;
  o.outcome = *outcome;
  return o;
}

}  // namespace

const char * stage_name(Stage s)
{
  for (const auto & k : kStages) {
    if (k.stage == s) {
      return k.name;
    }
  }
  return "?";
}

std::optional<Stage> stage_from(const std::string & name)
{
  for (const auto & k : kStages) {
    if (name == k.name) {
      return k.stage;
    }
  }
  return std::nullopt;
}

const char * purpose_name(Purpose p)
{
  switch (p) {
    case Purpose::Pickup: return "pickup";
    case Purpose::Dropoff: return "dropoff";
    case Purpose::Return: return "return";
    case Purpose::Home: return "home";
  }
  return "?";
}

std::string random_code()
{
  std::random_device source;
  std::uniform_int_distribution<int> digit(0, 9);
  std::string code;
  for (int i = 0; i < 4; ++i) {
    code += static_cast<char>('0' + digit(source));
  }
  return code;
}

OrderBook::OrderBook(
  Limits limits, std::function<std::string()> code, std::function<double()> wall,
  int64_t first_seq)
: lim_(limits), new_code_(std::move(code)), wall_(std::move(wall)), next_seq_(first_seq)
{
}

// ---------------- requests ----------------

std::string OrderBook::submit(
  const std::string & map, const std::string & from, const std::string & to,
  const std::string & recipient, const std::string & note, double)
{
  if (from.empty() || to.empty()) {
    return "götürmə və təhvil yerini seçin";
  }
  if (from == to) {
    return "götürmə və təhvil yeri eyni ola bilməz";
  }
  for (const std::string * s : {&map, &from, &to, &recipient, &note}) {
    if (s->size() > kMaxText) {
      return "mətn çox uzundur";
    }
  }
  if (open_.size() >= lim_.max_open) {
    return "növbə doludur (" + std::to_string(lim_.max_open) + " sifariş)";
  }
  Order o;
  o.id = next_id_++;
  o.map = map;
  o.from = from;
  o.to = to;
  o.recipient = recipient;
  o.note = note;
  o.code = new_code_();
  o.created = wall_();
  open_.push_back(o);
  changed_ = true;
  say("info", number(o) + " qəbul edildi: " + from + " → " + to);
  return "";
}

std::string OrderBook::cancel(uint32_t id, double now)
{
  const auto it = std::find_if(
    open_.begin(), open_.end(), [id](const Order & o) {return o.id == id;});
  if (it == open_.end()) {
    return "belə açıq sifariş yoxdur";
  }
  switch (it->stage) {
    case Stage::Queued: {
        Order o = *it;
        open_.erase(it);
        o.stage = Stage::Canceled;
        o.message = "ləğv edildi";
        o.code.clear();
        o.finished = wall_();
        past_.push_front(o);
        changed_ = true;
        say("info", number(o) + " ləğv edildi");
        return "";
      }
    case Stage::ToPickup:
    case Stage::Loading:
      finish(Stage::Canceled, "ləğv edildi", now);
      return "";
    case Stage::ToDropoff:
    case Stage::Handover:
      send_back("ləğv edildi", Stage::Canceled, now);
      return "";
    case Stage::Taking:
      return "kod artıq təsdiqlənib, yük götürülür";
    default:
      return "yük artıq geri qaytarılır";
  }
}

std::string OrderBook::loaded(uint32_t id, double now)
{
  Order * o = find_running(id);
  if (o == nullptr || o->stage != Stage::Loading) {
    return "robot bu sifariş üçün yük gözləmir";
  }
  set_stage(*o, Stage::ToDropoff, now);
  hold_until_ = now + lim_.depart_s;
  say("info", number(*o) + ": yük qoyuldu, robot " +
    std::to_string(static_cast<int>(lim_.depart_s)) + " saniyəyə yola düşür → " + o->to);
  return "";
}

std::string OrderBook::enter_code(uint32_t id, const std::string & code, double now)
{
  Order * o = find_running(id);
  if (o == nullptr || o->stage != Stage::Handover) {
    return "robot bu sifariş üçün kod gözləmir";
  }
  if (now < locked_until_) {
    return "çox səhv kod yazılıb: " + std::to_string(static_cast<int>(locked_until_ - now) + 1) +
           " saniyə gözləyin";
  }
  if (code != o->code) {
    ++wrong_codes_;
    if (wrong_codes_ >= lim_.wrong_codes) {
      wrong_codes_ = 0;
      locked_until_ = now + lim_.lock_s;
      say("warn", number(*o) + ": " + std::to_string(lim_.wrong_codes) + " dəfə səhv kod yazıldı");
      return "çox səhv kod yazılıb: " + std::to_string(static_cast<int>(lim_.lock_s)) +
             " saniyə gözləyin";
    }
    return "kod səhvdir (" + std::to_string(lim_.wrong_codes - wrong_codes_) + " cəhd qalır)";
  }
  set_stage(*o, Stage::Taking, now);
  say("info", number(*o) + ": kod düzgündür, yük götürülür");
  return "";
}

std::string OrderBook::taken(uint32_t id, double now)
{
  Order * o = find_running(id);
  if (o != nullptr && o->stage == Stage::Taking) {
    finish(Stage::Done, "təhvil verildi", now);
    return "";
  }
  if (o != nullptr && o->stage == Stage::Unloading) {
    finish(o->outcome, o->message, now);
    return "";
  }
  if (o != nullptr && paused_ && aboard(o->stage)) {
    finish(Stage::Canceled, "yük yolda robotdan götürüldü", now);
    return "";
  }
  return "robotda bu sifarişin götürüləcək yükü yoxdur";
}

void OrderBook::pause(const std::string & why)
{
  trip_.reset();
  refused_since_ = -1.0;
  if (!paused_ || paused_why_ != why) {
    paused_ = true;
    paused_why_ = why;
    changed_ = true;
    say("warn", "Sifarişlər dayandırıldı: " + why);
  }
}

void OrderBook::resume(double now)
{
  if (!paused_) {
    return;
  }
  paused_ = false;
  paused_why_.clear();
  failed_tries_ = 0;
  refused_since_ = -1.0;
  waiting_since_ = now;   // a person at the place gets the whole time again
  hold_until_ = now;
  changed_ = true;
  say("info", "Sifarişlər davam edir");
}

// ---------------- trips ----------------

void OrderBook::trip_result(
  int64_t seq, const std::string & result, const std::string & why, double now)
{
  if (!trip_ || trip_->seq != seq) {
    return;   // about a trip that is no longer wanted
  }
  const Purpose purpose = trip_->purpose;
  trip_.reset();
  if (purpose == Purpose::Home || open_.empty()) {
    return;   // for no order: wherever it stands is fine
  }
  if (result != "refused") {
    refused_since_ = -1.0;
  }
  Order & o = open_.front();
  if (result == "arrived") {
    set_stage(o, purpose == Purpose::Pickup ? Stage::Loading :
      purpose == Purpose::Dropoff ? Stage::Handover : Stage::Unloading, now);
    say("info", number(o) + (
        purpose == Purpose::Pickup ? ": robot " + o.from + " yanındadır, yükü qoyub təsdiqləyin" :
        purpose == Purpose::Dropoff ? ": robot " + o.to + " yanındadır, alan şəxs kodu yazsın" :
        ": yük geri gətirildi, " + o.from + " yanında götürün"));
  } else if (result == "refused") {
    if (refused_since_ < 0.0) {
      refused_since_ = now;
    }
    if (now - refused_since_ >= lim_.refused_s) {
      pause("robot yola çıxa bilmir: " + why);
    } else {
      hold_until_ = now + lim_.refused_wait_s;
    }
  } else if (result == "failed" && ++failed_tries_ < lim_.tries) {
    hold_until_ = now + lim_.retry_s;
    say("warn", number(o) + ": yol tapılmadı, " +
      std::to_string(static_cast<int>(lim_.retry_s)) + " saniyədən sonra yenidən cəhd ediləcək");
  } else if (result == "failed" || result == "impossible") {
    no_way(why, now);
  } else {
    pause(why.empty() ? "robotun yolu kəsildi" : why);
  }
}

void OrderBook::tick(double now)
{
  if (paused_) {
    return;
  }
  if (trip_) {
    if (trip_->purpose != Purpose::Home || open_.empty()) {
      return;
    }
    trip_.reset();   // on its way home, and there is work again
  }
  if (open_.empty()) {
    if (home_due_ && now >= hold_until_) {
      home_due_ = false;
      start_trip(Purpose::Home, nullptr);
    }
    return;
  }
  Order & o = open_.front();
  const double waited = now - waiting_since_;
  switch (o.stage) {
    case Stage::Loading:
      if (waited >= lim_.loading_s) {
        finish(Stage::Failed, minutes(lim_.loading_s) + " dəqiqə ərzində yük qoyulmadı", now);
      }
      return;
    case Stage::Handover:
      if (waited >= lim_.handover_s) {
        send_back(minutes(lim_.handover_s) + " dəqiqə ərzində alan şəxs gəlmədi", Stage::Failed,
          now);
      }
      return;
    case Stage::Taking:
      if (waited >= lim_.taking_s) {
        pause(number(o) + ": kod düzgün yazılıb, amma yükün götürüldüyü təsdiqlənmədi. Robotu "
          "yoxlayın");
      }
      return;
    case Stage::Unloading:
      return;
    default:
      break;
  }
  if (now < hold_until_) {
    return;
  }
  if (o.stage == Stage::Queued) {
    failed_tries_ = 0;
    set_stage(o, Stage::ToPickup, now);
  }
  start_trip(o.stage == Stage::ToPickup ? Purpose::Pickup :
    o.stage == Stage::ToDropoff ? Purpose::Dropoff : Purpose::Return, &o);
}

void OrderBook::start_trip(Purpose p, const Order * o)
{
  Trip t;
  t.seq = next_seq_++;
  t.purpose = p;
  if (o != nullptr) {
    t.order = o->id;
    t.map = o->map;
    t.place = p == Purpose::Dropoff ? o->to : o->from;
  }
  trip_ = t;
}

void OrderBook::set_stage(Order & o, Stage s, double now)
{
  o.stage = s;
  waiting_since_ = now;
  failed_tries_ = 0;
  if (s == Stage::Handover) {
    wrong_codes_ = 0;
    locked_until_ = -1e18;
  }
  changed_ = true;
}

// By value: the message may be the finished order's own.
void OrderBook::finish(Stage as, std::string message, double now)
{
  Order o = open_.front();
  open_.pop_front();
  o.stage = as;
  o.message = message;
  o.code.clear();
  o.finished = wall_();
  past_.push_front(o);
  while (past_.size() > lim_.max_past) {
    past_.pop_back();
  }
  trip_.reset();
  failed_tries_ = 0;
  refused_since_ = -1.0;
  hold_until_ = now + lim_.depart_s;
  home_due_ = lim_.go_home;
  changed_ = true;
  say(as == Stage::Failed ? "error" : "info",
    number(o) + (as == Stage::Done ? " tamamlandı: " : " bağlandı: ") + message);
}

void OrderBook::send_back(const std::string & why, Stage outcome, double now)
{
  Order & o = open_.front();
  o.message = why;
  o.outcome = outcome;
  trip_.reset();
  refused_since_ = -1.0;
  hold_until_ = now + lim_.depart_s;
  set_stage(o, Stage::Returning, now);
  say("warn", number(o) + ": " + why + ", yük " + o.from + " yanına qaytarılır");
}

void OrderBook::no_way(const std::string & why, double now)
{
  Order & o = open_.front();
  const std::string tail = why.empty() ? "" : " (" + why + ")";
  if (o.stage == Stage::ToPickup) {
    finish(Stage::Failed, "götürmə yerinə çatmaq olmadı" + tail, now);
  } else if (o.stage == Stage::ToDropoff) {
    send_back("təhvil yerinə çatmaq olmadı" + tail, Stage::Failed, now);
  } else {
    pause(number(o) + ": yük robotdadır, geri aparmaq olmur" + tail);
  }
}

// ---------------- looking ----------------

const Order * OrderBook::running() const
{
  return !open_.empty() && open_.front().stage != Stage::Queued ? &open_.front() : nullptr;
}

Order * OrderBook::find_running(uint32_t id)
{
  return !open_.empty() && open_.front().id == id ? &open_.front() : nullptr;
}

double OrderBook::wait_left(double now) const
{
  const Order * o = running();
  if (o == nullptr || paused_) {
    return -1.0;
  }
  const double limit = o->stage == Stage::Loading ? lim_.loading_s :
    o->stage == Stage::Handover ? lim_.handover_s :
    o->stage == Stage::Taking ? lim_.taking_s : -1.0;
  return limit < 0.0 ? -1.0 : std::max(0.0, limit - (now - waiting_since_));
}

double OrderBook::locked_for(double now) const
{
  const Order * o = running();
  return o != nullptr && o->stage == Stage::Handover ? std::max(0.0, locked_until_ - now) : 0.0;
}

void OrderBook::say(const std::string & level, const std::string & text)
{
  events_.push_back({level, text});
}

std::vector<Event> OrderBook::take_events()
{
  return std::exchange(events_, {});
}

bool OrderBook::take_changed()
{
  return std::exchange(changed_, false);
}

nlohmann::json OrderBook::state(double now) const
{
  nlohmann::json j;
  j["paused"] = paused_;
  j["paused_why"] = paused_why_;
  j["trip"] = nullptr;
  if (trip_) {
    j["trip"] = {{"seq", trip_->seq}, {"purpose", purpose_name(trip_->purpose)},
      {"order", trip_->order}, {"map", trip_->map}, {"place", trip_->place}};
  }
  const double left = wait_left(now);
  j["wait_left"] = left < 0.0 ? nlohmann::json(nullptr) : nlohmann::json(static_cast<int>(left));
  j["locked_for"] = static_cast<int>(locked_for(now) + 0.999);
  j["open"] = nlohmann::json::array();
  for (const Order & o : open_) {
    j["open"].push_back(to_json(o));
  }
  j["past"] = nlohmann::json::array();
  for (const Order & o : past_) {
    if (j["past"].size() >= 10) {
      break;
    }
    j["past"].push_back(to_json(o));
  }
  return j;
}

// ---------------- over a restart ----------------

nlohmann::json OrderBook::dump() const
{
  nlohmann::json j;
  j["next_id"] = next_id_;
  j["open"] = nlohmann::json::array();
  for (const Order & o : open_) {
    j["open"].push_back(to_json(o));
  }
  j["past"] = nlohmann::json::array();
  for (const Order & o : past_) {
    j["past"].push_back(to_json(o));
  }
  return j;
}

void OrderBook::restore(const nlohmann::json & saved)
{
  std::deque<Order> open, past;
  uint32_t next_id = saved.at("next_id").get<uint32_t>();
  for (const auto & j : saved.at("open")) {
    Order o = from_json(j);
    if (over(o.stage) || (!open.empty() && o.stage != Stage::Queued)) {
      throw std::runtime_error("an open order in an impossible stage");
    }
    // Nobody knows where the robot stands now: a place is driven to again.
    if (o.stage == Stage::Loading) {
      o.stage = Stage::ToPickup;
    } else if (o.stage == Stage::Handover) {
      o.stage = Stage::ToDropoff;
    } else if (o.stage == Stage::Unloading) {
      o.stage = Stage::Returning;
    }
    next_id = std::max(next_id, o.id + 1);
    open.push_back(o);
  }
  for (const auto & j : saved.at("past")) {
    past.push_back(from_json(j));
    next_id = std::max(next_id, past.back().id + 1);
  }
  open_ = std::move(open);
  past_ = std::move(past);
  next_id_ = next_id;
  if (!open_.empty()) {
    pause("proqram yenidən başladı, robotun ətrafını yoxlayıb davam etdirin");
  }
}

}  // namespace rover_orders
