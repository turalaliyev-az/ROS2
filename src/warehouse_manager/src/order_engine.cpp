#include "warehouse_manager/order_engine.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <utility>

namespace warehouse_manager
{

namespace
{
constexpr size_t kHistory = 50;
}

Engine::Engine(
  const warehouse_sim::RackGeometry & geometry, const warehouse_sim::TravelModel & model,
  double io_x, double io_z, Inventory & inventory, Ports ports)
: rack_(geometry), io_x_(io_x), io_z_(io_z), inv_(inventory), ports_(std::move(ports))
{
  index_ = std::make_unique<warehouse_sim::RackIndex>(rack_, model);
  next_id_ = inv_.max_order_id() + 1;
  next_item_ = inv_.max_item_number() + 1;
  for (const Order & o : inv_.orders(static_cast<int>(kHistory))) {
    if (o.state != OrderState::Queued && o.state != OrderState::Running) {
      history_.push_back(o);
    }
  }
}

const char * Engine::step_text() const
{
  switch (step_) {
    case Step::Idle: return "boş";
    case Step::ToReceiving: return "rover qəbul nöqtəsinə gedir";
    case Step::Loading:
      return awaiting_operator_ ? "operator qutunu rover-ə qoymalıdır (təsdiq gözlənilir)" :
             "qutu rover-ə qoyulur";
    case Step::ToIo: return "rover I/O yuvasına gedir";
    case Step::Transferring: return "rəf robotu qutunu daşıyır";
    case Step::ToDispatch: return "rover göndəriş nöqtəsinə gedir";
    case Step::Unloading:
      return awaiting_operator_ ? "operator qutunu rover-dən götürməlidir (təsdiq gözlənilir)" :
             "qutu rover-dən götürülür";
    case Step::ToPark: return "rover park yerinə gedir";
  }
  return "?";
}

bool Engine::reserved(int column, int level) const
{
  return reserved_.count(index_->index(column, level)) > 0;
}

void Engine::apply_cell(int column, int level)
{
  const warehouse_sim::Cell & c = rack_.at(column, level);
  index_->set(column, level, c.occupied || reserved(column, level), c.item);
}

bool Engine::queued_item(const std::string & item) const
{
  if (running_ && running_->item == item) {
    return true;
  }
  return std::any_of(queue_.begin(), queue_.end(),
           [&item](const Order & o) {return o.item == item;});
}

void Engine::on_rack(const std::vector<CellRecord> & cells)
{
  for (const CellRecord & c : cells) {
    if (!rack_.valid(c.column, c.level)) {
      continue;
    }
    warehouse_sim::Cell & cell = rack_.at(c.column, c.level);
    cell.occupied = c.occupied;
    cell.item = c.occupied ? c.item : std::string();
    if (c.occupied) {
      // A promised cell whose box has arrived holds it for real now.
      reserved_.erase(index_->index(c.column, c.level));
      if (c.item.rfind("KLT-", 0) == 0) {
        next_item_ = std::max(next_item_, std::atoi(c.item.c_str() + 4) + 1);
      }
    }
    apply_cell(c.column, c.level);
  }
  // The records follow the rack while nothing is moving (mid-order a box is
  // on the forks or on the rover, neither in the rack nor gone).
  if (!running_) {
    const int changed = inv_.sync_rack(cells, ports_.now());
    if (changed > 0 && has_rack_) {
      inv_.event("inventar rəflə tutuşduruldu: " + std::to_string(changed) + " qeyd", ports_.now());
    }
  }
  has_rack_ = true;
}

bool Engine::submit(OrderType type, std::string item, uint32_t & id, std::string & why)
{
  if (!has_rack_) {
    why = "rəfin vəziyyəti hələ məlum deyil";
    return false;
  }
  int c = -1, l = -1;
  if (type == OrderType::Inbound) {
    if (item.empty()) {
      do {
        char name[16];
        std::snprintf(name, sizeof(name), "KLT-%04d", next_item_++);
        item = name;
      } while (index_->find_item(item, c, l) || queued_item(item));
    } else if (index_->find_item(item, c, l)) {
      why = item + " artıq rəfdədir";
      return false;
    }
    if (queued_item(item)) {
      why = item + " üçün sifariş artıq var";
      return false;
    }
    // Room for it: free cells (reserved ones count as taken) minus inbound
    // orders not given a cell yet.
    int pending = 0;
    for (const Order & o : queue_) {
      pending += o.type == OrderType::Inbound ? 1 : 0;
    }
    if (running_ && running_->type == OrderType::Inbound && running_->column < 0) {
      ++pending;
    }
    if (index_->count(false) - pending <= 0) {
      why = "rəf doludur";
      return false;
    }
  } else {
    if (!index_->find_item(item, c, l)) {
      why = item + " rəfdə yoxdur";
      return false;
    }
    if (queued_item(item)) {
      why = item + " üçün sifariş artıq var";
      return false;
    }
  }
  Order o;
  o.id = next_id_++;
  o.type = type;
  o.item = item;
  o.state = OrderState::Queued;
  o.step = "növbədə";
  o.created = ports_.now();
  queue_.push_back(o);
  inv_.save_order(o);
  inv_.event(std::string(type == OrderType::Inbound ? "giriş" : "çıxış") + " sifarişi #" +
    std::to_string(o.id) + ": " + item, o.created);
  id = o.id;
  return true;
}

bool Engine::cancel(uint32_t id, std::string & why)
{
  for (auto it = queue_.begin(); it != queue_.end(); ++it) {
    if (it->id == id) {
      Order o = *it;
      queue_.erase(it);
      o.state = OrderState::Canceled;
      o.finished = ports_.now();
      o.step.clear();
      o.message = "ləğv edildi";
      inv_.save_order(o);
      history_.push_front(o);
      return true;
    }
  }
  why = running_ && running_->id == id ? "icra olunan sifariş ləğv edilə bilməz" :
    "belə sifariş növbədə yoxdur";
  return false;
}

void Engine::tick()
{
  if (waiting_ || !has_rack_) {
    return;
  }
  if (hold_until_ > 0.0) {
    if (ports_.now() < hold_until_) {
      return;
    }
    hold_until_ = 0.0;
  }
  if (!running_) {
    if (!queue_.empty()) {
      start_next();
    } else if (!parked_) {
      begin(Step::ToPark);
    }
  }
}

void Engine::start_next()
{
  const bool again = attempts_ > 0 && running_id_ == queue_.front().id;
  running_ = std::make_unique<Order>(queue_.front());
  queue_.pop_front();
  running_->state = OrderState::Running;
  if (!again) {
    attempts_ = 0;
    running_->started = ports_.now();
  }
  running_id_ = running_->id;
  if (running_->type == OrderType::Outbound) {
    int c = -1, l = -1;
    if (!index_->find_item(running_->item, c, l)) {
      finish(OrderState::Failed, running_->item + " rəfdə yoxdur");
      return;
    }
    running_->column = c;
    running_->level = l;
    begin(Step::ToIo);
  } else {
    begin(Step::ToReceiving);
  }
}

void Engine::begin(Step s)
{
  step_ = s;
  waiting_ = s != Step::Idle;
  parked_ = false;
  awaiting_operator_ = false;
  if (s == Step::Transferring && running_->type == OrderType::Inbound) {
    // The cell reached soonest from the bay, promised to this box.
    const auto hit = index_->nearest(io_x_, io_z_, false);
    if (!hit.found) {
      waiting_ = false;
      finish(OrderState::Failed, "rəfdə boş yuva yoxdur");
      return;
    }
    reserved_.insert(index_->index(hit.column, hit.level));
    apply_cell(hit.column, hit.level);
    running_->column = hit.column;
    running_->level = hit.level;
  }
  if (running_) {
    running_->step = step_text();
    inv_.save_order(*running_);
  }
  // State first, then the request: a machine may answer at once.
  const std::string item = running_ ? running_->item : std::string();
  const Loc io{true, 0, 0};
  const Loc cell{false, running_ ? running_->column : 0, running_ ? running_->level : 0};
  switch (s) {
    case Step::Idle: break;
    case Step::ToReceiving: ports_.amr_go("receiving"); break;
    case Step::Loading:
      if (operator_confirm_) {
        awaiting_operator_ = true;   // confirm() puts it on the deck
        running_->step = step_text();
        inv_.save_order(*running_);
      } else {
        ports_.set_deck(true, item);
      }
      break;
    case Step::ToIo: ports_.amr_go("io"); break;
    case Step::Transferring:
      if (running_->type == OrderType::Inbound) {
        ports_.transfer(io, cell, item);
      } else {
        ports_.transfer(cell, io, item);
      }
      break;
    case Step::ToDispatch: ports_.amr_go("dispatch"); break;
    case Step::Unloading:
      if (operator_confirm_) {
        awaiting_operator_ = true;
        running_->step = step_text();
        inv_.save_order(*running_);
      } else {
        ports_.set_deck(false, "");
      }
      break;
    case Step::ToPark: ports_.amr_go("park"); break;
  }
}

void Engine::finish(OrderState state, const std::string & message)
{
  running_->state = state;
  running_->message = message;
  running_->finished = ports_.now();
  running_->step.clear();
  inv_.save_order(*running_);
  inv_.event("sifariş #" + std::to_string(running_->id) + " " + state_name(state) + ": " +
    message, running_->finished);
  history_.push_front(*running_);
  while (history_.size() > kHistory) {
    history_.pop_back();
  }
  running_.reset();
  step_ = Step::Idle;
  waiting_ = false;
}

void Engine::on_amr(bool ok, const std::string & why)
{
  if (!waiting_) {
    return;
  }
  waiting_ = false;
  if (!ok) {
    hold_until_ = ports_.now() + kRetryAfter;
  }
  if (step_ == Step::ToPark) {
    parked_ = ok;
    step_ = Step::Idle;
    return;
  }
  if (!running_) {
    step_ = Step::Idle;
    return;
  }
  if (!ok) {
    // The first trip: nothing has moved yet (the box at receiving, or in its
    // cell): back to the queue's head, try again shortly.
    const bool first = (step_ == Step::ToReceiving && running_->type == OrderType::Inbound) ||
      (step_ == Step::ToIo && running_->type == OrderType::Outbound);
    if (first && ++attempts_ < kAttempts) {
      running_->state = OrderState::Queued;
      running_->step.clear();
      running_->message = "rover: " + why + " (yenidən cəhd " + std::to_string(attempts_ + 1) +
        "/" + std::to_string(kAttempts) + ")";
      inv_.save_order(*running_);
      queue_.push_front(*running_);
      running_.reset();
      step_ = Step::Idle;
      return;
    }
    attempts_ = 0;
    finish(OrderState::Failed, "rover: " + why);
    return;
  }
  switch (step_) {
    case Step::ToReceiving: begin(Step::Loading); break;
    case Step::ToIo: begin(Step::Transferring); break;
    case Step::ToDispatch: begin(Step::Unloading); break;
    default: break;
  }
}

bool Engine::confirm(std::string & why)
{
  if (!awaiting_operator_ || !running_) {
    why = "təsdiq gözləyən addım yoxdur";
    return false;
  }
  awaiting_operator_ = false;
  running_->step = step_text();
  inv_.save_order(*running_);
  if (step_ == Step::Loading) {
    ports_.set_deck(true, running_->item);
  } else {
    ports_.set_deck(false, "");
  }
  return true;
}

void Engine::on_deck(bool ok, const std::string & why)
{
  if (!waiting_ || !running_) {
    return;
  }
  waiting_ = false;
  if (!ok) {
    finish(OrderState::Failed, "rover-in üstü: " + why);
    return;
  }
  if (step_ == Step::Loading) {
    begin(Step::ToIo);
  } else if (step_ == Step::Unloading) {
    inv_.box_state(running_->item, "dispatched", ports_.now());
    finish(OrderState::Done, "göndərildi");
  }
}

void Engine::on_transfer(bool ok, const std::string & why)
{
  if (!waiting_ || !running_ || step_ != Step::Transferring) {
    return;
  }
  waiting_ = false;
  const int c = running_->column, l = running_->level;
  if (!ok) {
    if (running_->type == OrderType::Inbound && rack_.valid(c, l)) {
      reserved_.erase(index_->index(c, l));
      apply_cell(c, l);
    }
    finish(OrderState::Failed, "rəf robotu: " + why);
    return;
  }
  if (running_->type == OrderType::Inbound) {
    inv_.box_stored(running_->item, c, l, ports_.now());
    finish(OrderState::Done, "yerləşdirildi");
  } else {
    inv_.box_state(running_->item, "outbound", ports_.now());
    begin(Step::ToDispatch);
  }
}

}  // namespace warehouse_manager
