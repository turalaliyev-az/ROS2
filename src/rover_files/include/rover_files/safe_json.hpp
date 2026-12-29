// A program's own JSON file: a power cut must neither lose nor damage it (the robot's
// PC has lost its supply in the middle of a write before: files full of zeros).
#pragma once

#include <string>

#include "nlohmann/json.hpp"

namespace rover_files
{

enum class Loaded {None, Ok, FromCopy, Lost};

// Written whole next to the file, synced, then put in its place; the last good
// one stays as <path>.bak. Throws std::runtime_error.
void save_file(const std::string & path, const nlohmann::json & data);

// None: no file yet. FromCopy: the file was damaged and its copy is used. Lost:
// both damaged; the damaged file is kept as <path>.damaged.
Loaded load_file(const std::string & path, nlohmann::json & data);

}  // namespace rover_files
