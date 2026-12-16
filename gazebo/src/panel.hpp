// The picture RViz shows beside the robot: which test runs, what the wheels do, the results so far.
#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace hover
{
struct Sample {double t, set, left, right;};          // m/s
struct Event {double t; std::string label;};
struct Result {std::string name, value; int state;};  // state: 0 not yet, 1 runs, 2 passed, 3 failed

struct PanelData
{
  int number = 0, count = 0;
  std::string title, action, outcome, status;
  int lamp = 0;                                        // 0 not ready, 1 drives, 2 stopped by a fault
  double now = 0, battery = 0;
  std::deque<Sample> samples;
  std::deque<Event> events;
  std::vector<Result> results;
};

std::string fault_text(int fault, int wheel);         // why the ESP32 stopped the drive
void panel_init(int & argc, char ** argv);
std::vector<uint8_t> panel_draw(const PanelData & d, int width, int height);  // RGB8
}  // namespace hover
