#include "warehouse_manager/inventory.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace warehouse_manager
{

namespace
{

// One prepared statement, finalised when it goes out of scope.
class Stmt
{
public:
  Stmt(sqlite3 * db, const char * sql)
  {
    if (sqlite3_prepare_v2(db, sql, -1, &s_, nullptr) != SQLITE_OK) {
      throw std::runtime_error(std::string("sqlite: ") + sqlite3_errmsg(db) + " in " + sql);
    }
  }
  ~Stmt() {sqlite3_finalize(s_);}
  Stmt(const Stmt &) = delete;
  Stmt & operator=(const Stmt &) = delete;

  Stmt & bind(int i, const std::string & v)
  {
    sqlite3_bind_text(s_, i, v.c_str(), -1, SQLITE_TRANSIENT);
    return *this;
  }
  Stmt & bind(int i, int v)
  {
    sqlite3_bind_int(s_, i, v);
    return *this;
  }
  Stmt & bind(int i, double v)
  {
    sqlite3_bind_double(s_, i, v);
    return *this;
  }
  bool row() {return sqlite3_step(s_) == SQLITE_ROW;}
  void run()
  {
    const int rc = sqlite3_step(s_);
    if (rc != SQLITE_DONE && rc != SQLITE_ROW) {
      throw std::runtime_error(std::string("sqlite: ") + sqlite3_errmsg(sqlite3_db_handle(s_)));
    }
  }
  std::string text(int c) const
  {
    const unsigned char * t = sqlite3_column_text(s_, c);
    return t ? reinterpret_cast<const char *>(t) : "";
  }
  int integer(int c) const {return sqlite3_column_int(s_, c);}
  double real(int c) const {return sqlite3_column_double(s_, c);}

private:
  sqlite3_stmt * s_ = nullptr;
};

}  // namespace

Inventory::Inventory(const std::string & path)
{
  if (sqlite3_open(path.c_str(), &db_) != SQLITE_OK) {
    const std::string why = db_ ? sqlite3_errmsg(db_) : "out of memory";
    sqlite3_close(db_);
    throw std::runtime_error("sqlite: cannot open " + path + ": " + why);
  }
  exec("PRAGMA journal_mode=WAL");
  exec("PRAGMA synchronous=NORMAL");
  exec("CREATE TABLE IF NOT EXISTS boxes (item TEXT PRIMARY KEY, col INTEGER, lvl INTEGER, "
    "state TEXT NOT NULL, updated REAL NOT NULL)");
  exec("CREATE TABLE IF NOT EXISTS orders (id INTEGER PRIMARY KEY, type INTEGER, item TEXT, "
    "state TEXT, step TEXT, col INTEGER, lvl INTEGER, message TEXT, created REAL, "
    "started REAL, finished REAL)");
  exec("CREATE TABLE IF NOT EXISTS events (t REAL, text TEXT)");
}

Inventory::~Inventory()
{
  sqlite3_close(db_);
}

void Inventory::exec(const char * sql) const
{
  char * err = nullptr;
  if (sqlite3_exec(db_, sql, nullptr, nullptr, &err) != SQLITE_OK) {
    const std::string why = err ? err : "?";
    sqlite3_free(err);
    throw std::runtime_error("sqlite: " + why + " in " + sql);
  }
}

int Inventory::sync_rack(const std::vector<CellRecord> & cells, double now)
{
  exec("BEGIN");
  int changed = 0;
  std::unordered_map<std::string, bool> in_rack;
  for (const CellRecord & c : cells) {
    if (!c.occupied || c.item.empty()) {
      continue;
    }
    in_rack[c.item] = true;
    BoxRecord b;
    if (!box(c.item, b) || b.state != "stored" || b.column != c.column || b.level != c.level) {
      Stmt(db_, "INSERT OR REPLACE INTO boxes VALUES (?1, ?2, ?3, 'stored', ?4)")
      .bind(1, c.item).bind(2, c.column).bind(3, c.level).bind(4, now).run();
      ++changed;
    }
  }
  // Recorded as stored, not in the rack: missing.
  std::vector<std::string> gone;
  {
    Stmt q(db_, "SELECT item FROM boxes WHERE state = 'stored'");
    while (q.row()) {
      if (!in_rack.count(q.text(0))) {
        gone.push_back(q.text(0));
      }
    }
  }
  for (const std::string & item : gone) {
    box_state(item, "missing", now);
    ++changed;
  }
  exec("COMMIT");
  return changed;
}

void Inventory::box_stored(const std::string & item, int column, int level, double now)
{
  Stmt(db_, "INSERT OR REPLACE INTO boxes VALUES (?1, ?2, ?3, 'stored', ?4)")
  .bind(1, item).bind(2, column).bind(3, level).bind(4, now).run();
}

void Inventory::box_state(const std::string & item, const std::string & state, double now)
{
  Stmt(db_, "INSERT INTO boxes VALUES (?1, -1, -1, ?2, ?3) ON CONFLICT(item) DO UPDATE SET "
    "state = ?2, updated = ?3, col = CASE WHEN ?2 = 'stored' THEN col ELSE -1 END, "
    "lvl = CASE WHEN ?2 = 'stored' THEN lvl ELSE -1 END")
  .bind(1, item).bind(2, state).bind(3, now).run();
}

bool Inventory::box(const std::string & item, BoxRecord & out) const
{
  Stmt q(db_, "SELECT item, col, lvl, state FROM boxes WHERE item = ?1");
  q.bind(1, item);
  if (!q.row()) {
    return false;
  }
  out = BoxRecord{q.text(0), q.integer(1), q.integer(2), q.text(3)};
  return true;
}

int Inventory::count_boxes(const std::string & state) const
{
  Stmt q(db_, "SELECT COUNT(*) FROM boxes WHERE state = ?1");
  q.bind(1, state);
  return q.row() ? q.integer(0) : 0;
}

void Inventory::save_order(const Order & o)
{
  Stmt(db_, "INSERT OR REPLACE INTO orders VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11)")
  .bind(1, static_cast<int>(o.id)).bind(2, static_cast<int>(o.type)).bind(3, o.item)
  .bind(4, std::string(state_name(o.state))).bind(5, o.step).bind(6, o.column).bind(7, o.level)
  .bind(8, o.message).bind(9, o.created).bind(10, o.started).bind(11, o.finished).run();
}

std::vector<Order> Inventory::orders(int limit) const
{
  std::vector<Order> out;
  Stmt q(db_, "SELECT id, type, item, state, step, col, lvl, message, created, started, finished "
    "FROM orders ORDER BY id DESC LIMIT ?1");
  q.bind(1, limit);
  while (q.row()) {
    Order o;
    o.id = static_cast<uint32_t>(q.integer(0));
    o.type = static_cast<OrderType>(q.integer(1));
    o.item = q.text(2);
    o.state = state_from(q.text(3));
    o.step = q.text(4);
    o.column = q.integer(5);
    o.level = q.integer(6);
    o.message = q.text(7);
    o.created = q.real(8);
    o.started = q.real(9);
    o.finished = q.real(10);
    out.push_back(o);
  }
  return out;
}

int Inventory::close_interrupted(double now)
{
  Stmt(db_, "UPDATE orders SET state = 'failed', message = 'interrupted (the manager restarted)', "
    "finished = ?1 WHERE state IN ('queued', 'running')").bind(1, now).run();
  return sqlite3_changes(db_);
}

uint32_t Inventory::max_order_id() const
{
  Stmt q(db_, "SELECT COALESCE(MAX(id), 0) FROM orders");
  return q.row() ? static_cast<uint32_t>(q.integer(0)) : 0;
}

int Inventory::max_item_number() const
{
  Stmt q(db_, "SELECT item FROM boxes WHERE item LIKE 'KLT-%'");
  int best = 0;
  while (q.row()) {
    const std::string s = q.text(0);
    best = std::max(best, std::atoi(s.c_str() + 4));
  }
  return best;
}

void Inventory::event(const std::string & text, double now)
{
  Stmt(db_, "INSERT INTO events VALUES (?1, ?2)").bind(1, now).bind(2, text).run();
}

std::vector<std::pair<double, std::string>> Inventory::events(int limit) const
{
  std::vector<std::pair<double, std::string>> out;
  Stmt q(db_, "SELECT t, text FROM events ORDER BY rowid DESC LIMIT ?1");
  q.bind(1, limit);
  while (q.row()) {
    out.emplace_back(q.real(0), q.text(1));
  }
  return out;
}

const char * state_name(OrderState s)
{
  switch (s) {
    case OrderState::Queued: return "queued";
    case OrderState::Running: return "running";
    case OrderState::Done: return "done";
    case OrderState::Failed: return "failed";
    case OrderState::Canceled: return "canceled";
  }
  return "?";
}

const char * type_name(OrderType t)
{
  return t == OrderType::Inbound ? "inbound" : "outbound";
}

OrderState state_from(const std::string & s)
{
  if (s == "running") {return OrderState::Running;}
  if (s == "done") {return OrderState::Done;}
  if (s == "failed") {return OrderState::Failed;}
  if (s == "canceled") {return OrderState::Canceled;}
  return OrderState::Queued;
}

}  // namespace warehouse_manager
