#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "rover_files/safe_json.hpp"

using nlohmann::json;
using rover_files::Loaded;
using rover_files::load_file;
using rover_files::save_file;

class SafeJson : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char name[] = "/tmp/rover_files_XXXXXX";
    ASSERT_NE(::mkdtemp(name), nullptr);
    dir = name;
    path = dir + "/data.json";
  }
  void TearDown() override {std::filesystem::remove_all(dir);}
  void zeros(const std::string & p) {std::ofstream(p, std::ios::binary) << std::string(300, '\0');}

  std::string dir, path;
  json got;
};

TEST_F(SafeJson, no_file_yet)
{
  EXPECT_EQ(load_file(path, got), Loaded::None);
}

TEST_F(SafeJson, what_is_saved_is_read_and_only_the_robots_user_can)
{
  save_file(path, {{"n", 1}});
  save_file(path, {{"n", 2}});
  EXPECT_EQ(load_file(path, got), Loaded::Ok);
  EXPECT_EQ(got["n"], 2);
  struct stat s;
  ASSERT_EQ(::stat(path.c_str(), &s), 0);
  EXPECT_EQ(s.st_mode & 0077, 0U);
}

TEST_F(SafeJson, zeroed_by_a_power_cut_its_copy_is_used)
{
  save_file(path, {{"n", 1}});
  save_file(path, {{"n", 2}});
  zeros(path);
  EXPECT_EQ(load_file(path, got), Loaded::FromCopy);
  EXPECT_EQ(got["n"], 1);
  EXPECT_TRUE(std::filesystem::exists(path + ".damaged"));
  // The next save must not make the damaged one the copy.
  zeros(path);
  save_file(path, {{"n", 3}});
  zeros(path);
  EXPECT_EQ(load_file(path, got), Loaded::FromCopy);
  EXPECT_EQ(got["n"], 1);
}

TEST_F(SafeJson, both_damaged_is_told_from_no_file)
{
  zeros(path);
  zeros(path + ".bak");
  EXPECT_EQ(load_file(path, got), Loaded::Lost);
}

TEST_F(SafeJson, broken_text_from_a_phone_does_not_stop_the_saving)
{
  save_file(path, {{"note", std::string("ab\xff\xfe")}});
  EXPECT_EQ(load_file(path, got), Loaded::Ok);
}

TEST_F(SafeJson, a_place_it_cannot_write_to_is_an_error)
{
  EXPECT_THROW(save_file(dir + "/none/data.json", {{"n", 1}}), std::runtime_error);
}
