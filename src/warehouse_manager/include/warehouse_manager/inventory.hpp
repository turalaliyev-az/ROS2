// The warehouse's records in SQLite: boxes (where, in what state), orders
// and an event log. The rack itself is the truth about what is stored: on
// start and after any trouble the records are brought in line with it.
#pragma once

#include <sqlite3.h>

#include <string>
#include <utility>
#include <vector>

#include "warehouse_manager/types.hpp"

namespace warehouse_manager
{

struct CellRecord
{
  int column = 0;
  int level = 0;
  bool occupied = false;
  std::string item;
};

struct BoxRecord
{
  std::string item;
  int column = -1;
  int level = -1;
  std::string state;     // stored, outbound, dispatched, missing
};

class Inventory
{
public:
  // ":memory:" for a database that lives only as long as this object.
  explicit Inventory(const std::string & path);
  ~Inventory();
  Inventory(const Inventory &) = delete;
  Inventory & operator=(const Inventory &) = delete;

  // Make the records say what the rack holds; returns how many records changed.
  int sync_rack(const std::vector<CellRecord> & cells, double now);
  void box_stored(const std::string & item, int column, int level, double now);
  void box_state(const std::string & item, const std::string & state, double now);
  bool box(const std::string & item, BoxRecord & out) const;
  int count_boxes(const std::string & state) const;

  void save_order(const Order & o);
  std::vector<Order> orders(int limit) const;        // newest first
  // Orders a previous run left queued or running: failed now ("interrupted").
  int close_interrupted(double now);
  uint32_t max_order_id() const;
  int max_item_number() const;                       // the highest KLT-#### seen

  void event(const std::string & text, double now);
  std::vector<std::pair<double, std::string>> events(int limit) const;

private:
  void exec(const char * sql) const;
  sqlite3 * db_ = nullptr;
};

}  // namespace warehouse_manager
