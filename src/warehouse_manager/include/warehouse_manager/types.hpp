// Orders and locations of the warehouse manager. No ROS here.
#pragma once

#include <cstdint>
#include <string>

namespace warehouse_manager
{

enum class OrderType : uint8_t {Inbound = 0, Outbound = 1};
enum class OrderState : uint8_t {Queued = 0, Running = 1, Done = 2, Failed = 3, Canceled = 4};

struct Order
{
  uint32_t id = 0;
  OrderType type = OrderType::Inbound;
  std::string item;
  OrderState state = OrderState::Queued;
  std::string step;          // what it waits for now
  int column = -1;           // its cell, once known
  int level = -1;
  std::string message;
  double created = 0.0;      // unix seconds
  double started = 0.0;
  double finished = 0.0;
};

struct Loc
{
  bool io = false;
  int column = 0;
  int level = 0;
};

const char * state_name(OrderState s);
const char * type_name(OrderType t);
OrderState state_from(const std::string & s);

}  // namespace warehouse_manager
