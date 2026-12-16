#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rover_wifi/wifi.hpp"

using rover_wifi::Action;
using rover_wifi::Keeper;
using rover_wifi::Link;
using rover_wifi::Mode;

// This laptop's own output (2026-12-11), on the lab's 5 GHz network.
const char * const DEVICES =
  "wlp0s20f3:wifi:connected:NAA-TECHNO\n"
  "lo:loopback:connected (externally):lo\n"
  "tun0:tun:connected (externally):tun0\n"
  "tun1:tun:connected (externally):tun1\n"
  "p2p-dev-wlp0s20f3:wifi-p2p:disconnected:\n"
  "enp8s0:ethernet:unavailable:\n";

TEST(Nmcli, SplitsTerseLinesAndUnescapesColons)
{
  EXPECT_EQ(rover_wifi::split_terse("a:b\\:c:d\\\\e:"),
    (std::vector<std::string>{"a", "b:c", "d\\e", ""}));
}

TEST(Nmcli, FindsTheWifiCardNotThePeerToPeerDevice)
{
  const auto dev = rover_wifi::wifi_device(rover_wifi::parse_devices(DEVICES));
  ASSERT_TRUE(dev);
  EXPECT_EQ(dev->name, "wlp0s20f3");
  EXPECT_EQ(dev->state, "connected");
  EXPECT_EQ(dev->connection, "NAA-TECHNO");
  EXPECT_FALSE(rover_wifi::wifi_device(rover_wifi::parse_devices("lo:loopback:connected:lo\n")));
}

TEST(Nmcli, TellsWhatTheCardIsDoing)
{
  using rover_wifi::classify;
  const auto dev = [](const std::string & state, const std::string & con = "") {
      return std::optional<rover_wifi::Device>({"wlp0s20f3", "wifi", state, con});
    };
  EXPECT_EQ(classify(dev("connected", "NAA-TECHNO"), true, "rover-wifi"), Link::Site);
  EXPECT_EQ(classify(dev("connected", "rover-wifi"), true, "rover-wifi"), Link::Ours);
  EXPECT_EQ(classify(dev("connected (externally)", "x"), true, "rover-wifi"), Link::Site);
  EXPECT_EQ(classify(dev("disconnected"), true, "rover-wifi"), Link::Idle);
  EXPECT_EQ(classify(dev("connecting (getting IP configuration)", "a"), true, "rover-wifi"),
    Link::Busy);
  EXPECT_EQ(classify(dev("connecting (configuring)", "rover-wifi"), true, "rover-wifi"),
    Link::Busy);
  EXPECT_EQ(classify(dev("deactivating", "a"), true, "rover-wifi"), Link::Busy);
  EXPECT_EQ(classify(dev("unavailable"), true, "rover-wifi"), Link::Off);
  EXPECT_EQ(classify(dev("disconnected"), false, "rover-wifi"), Link::Off);
  EXPECT_EQ(classify(std::nullopt, true, "rover-wifi"), Link::Off);
}

TEST(Nmcli, PicksTheQuietestOfOneSixAndEleven)
{
  // The lab: two strong networks on 6, one on 11, the 5 GHz ones don't count.
  const auto seen = rover_wifi::parse_scan(
    "NAA-TECHNO:6:87\nNAA-TECHNO:6:80\nSEIT-UV-100121466:11:70\n"
    "NAA-TECHNO:40:69\nweird\\:name:1:5\n:bad:x\n");
  ASSERT_EQ(seen.size(), 5u);
  EXPECT_EQ(seen[4].ssid, "weird:name");
  EXPECT_EQ(rover_wifi::choose_channel(seen), 1);
  EXPECT_EQ(rover_wifi::choose_channel({}), 6);
  EXPECT_EQ(rover_wifi::choose_channel({{"a", 1, 90}, {"b", 6, 40}, {"c", 13, 80}}), 6);
  // Channel 3 overlaps both 1 and 6.
  EXPECT_EQ(rover_wifi::choose_channel({{"a", 3, 50}}), 11);
}

TEST(Nmcli, CountsPhonesOnTheAccessPoint)
{
  EXPECT_EQ(rover_wifi::count_stations(""), 0);
  EXPECT_EQ(rover_wifi::count_stations(
      "Station ac:8b:a9:36:50:0f (on wlp0s20f3)\n\tinactive time:\t2 ms\n"
      "Station 11:22:33:44:55:66 (on wlp0s20f3)\n\trx bytes:\t5\n"), 2);
}

TEST(Names, NetworkNameFromTheMacAndARandomPassword)
{
  EXPECT_EQ(rover_wifi::ssid_for("4c:b0:4a:b6:e9:b4\n"), "Rover-E9B4");
  EXPECT_EQ(rover_wifi::ssid_for(""), "Rover");
  std::vector<unsigned char> bytes;
  for (int i = 0; i < 64; ++i) {
    bytes.push_back(static_cast<unsigned char>(i * 37 + 11));
  }
  const auto pw = rover_wifi::password_from(bytes);
  EXPECT_EQ(pw.size(), 12u);
  EXPECT_EQ(pw.find_first_of("01ilo"), std::string::npos);
  EXPECT_THROW(rover_wifi::password_from({1, 2, 3}), std::runtime_error);
  // Bytes past the last whole round of the alphabet are skipped (no bias).
  EXPECT_THROW(rover_wifi::password_from(std::vector<unsigned char>(64, 250)), std::runtime_error);
}

// ---------------- switching ----------------

TEST(Auto, AKnownNetworkIsLeftAlone)
{
  Keeper k(Mode::Auto, 0.0);
  for (double t = 0; t < 600; t += 2) {
    EXPECT_EQ(k.step(Link::Site, t), Action::None);
  }
  EXPECT_FALSE(k.starts_in(600));
}

TEST(Auto, NoNetworkForTheGraceTimeOpensTheRobotsWifi)
{
  Keeper k(Mode::Auto, 0.0);   // at boot NetworkManager takes a while
  EXPECT_EQ(k.step(Link::Idle, 2), Action::None);
  EXPECT_EQ(k.step(Link::Busy, 20), Action::None);
  EXPECT_NEAR(*k.starts_in(20), 25.0, 1e-9);
  EXPECT_EQ(k.step(Link::Idle, 44), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 45), Action::StartAp);
  k.started(true);
  EXPECT_EQ(k.step(Link::Ours, 47), Action::None);
  // It stays: the card can't look for networks while it is an access point.
  for (double t = 49; t < 5000; t += 2) {
    ASSERT_EQ(k.step(Link::Ours, t), Action::None);
  }
}

TEST(Auto, ANetworkThatConnectsInTimeKeepsTheRobotsWifiClosed)
{
  Keeper k(Mode::Auto, 0.0);
  EXPECT_EQ(k.step(Link::Busy, 30), Action::None);
  EXPECT_EQ(k.step(Link::Site, 40), Action::None);
  // It drops later: the grace time counts from the drop.
  EXPECT_EQ(k.step(Link::Idle, 100), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 144), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 146), Action::StartAp);
}

TEST(Auto, AFailedStartIsRetriedNotHammered)
{
  Keeper k(Mode::Auto, 0.0);
  EXPECT_EQ(k.step(Link::Idle, 46), Action::StartAp);
  k.started(false);
  EXPECT_EQ(k.step(Link::Idle, 48), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 74), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 76), Action::StartAp);
}

TEST(Auto, LookingAgainClosesTheAccessPointOnce)
{
  Keeper k(Mode::Auto, 0.0);
  k.probe();   // nothing to close yet: forgotten
  EXPECT_EQ(k.step(Link::Site, 2), Action::None);
  EXPECT_EQ(k.step(Link::Ours, 4), Action::None);
  k.probe();
  EXPECT_EQ(k.step(Link::Ours, 6), Action::StopAp);
  EXPECT_EQ(k.step(Link::Idle, 8), Action::None);
  // No known network answered: the grace time from the close, then back.
  EXPECT_EQ(k.step(Link::Busy, 50), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 52), Action::StartAp);
}

TEST(Auto, ACardThatIsOffIsNotTouched)
{
  Keeper k(Mode::Auto, 0.0);
  for (double t = 0; t < 300; t += 2) {
    ASSERT_EQ(k.step(Link::Off, t), Action::None);
  }
  EXPECT_FALSE(k.starts_in(300));
  // Switched back on: the grace time starts then.
  EXPECT_EQ(k.step(Link::Idle, 302), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 346), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 348), Action::StartAp);
}

TEST(Robot, ChoosingItReplacesTheSiteNetworkAtOnce)
{
  Keeper k(Mode::Auto, 0.0);
  EXPECT_EQ(k.step(Link::Site, 2), Action::None);
  k.set_mode(Mode::Robot);
  EXPECT_EQ(k.step(Link::Site, 4), Action::StartAp);
  k.started(true);
  EXPECT_EQ(k.step(Link::Ours, 6), Action::None);
  EXPECT_FALSE(k.kept_off_by_hand());
}

TEST(Robot, AFailedStartIsTriedAgainEvenOnTheSiteNetwork)
{
  Keeper k(Mode::Robot, 0.0);
  k.set_mode(Mode::Robot);
  EXPECT_EQ(k.step(Link::Site, 2), Action::StartAp);
  k.started(false);
  EXPECT_EQ(k.step(Link::Site, 20), Action::None);
  EXPECT_EQ(k.step(Link::Site, 32), Action::StartAp);
}

TEST(Robot, ANetworkPickedByHandIsLeftAlone)
{
  // At boot NetworkManager itself starts the access point (autoconnect); a
  // network chosen on the laptop afterwards is the person's decision.
  Keeper k(Mode::Robot, 0.0);
  EXPECT_EQ(k.step(Link::Ours, 2), Action::None);
  EXPECT_EQ(k.step(Link::Busy, 100), Action::None);
  for (double t = 104; t < 1000; t += 2) {
    ASSERT_EQ(k.step(Link::Site, t), Action::None);
  }
  EXPECT_TRUE(k.kept_off_by_hand());
  // Disconnected again: the robot's Wi-Fi comes back.
  EXPECT_EQ(k.step(Link::Idle, 1000), Action::None);
  EXPECT_FALSE(k.kept_off_by_hand());
  EXPECT_EQ(k.step(Link::Idle, 1020), Action::StartAp);
}

TEST(Robot, DownForLongerThanNetworkManagerNeedsIsStartedAgain)
{
  Keeper k(Mode::Robot, 0.0);
  EXPECT_EQ(k.step(Link::Ours, 2), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 10), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 28), Action::None);
  EXPECT_EQ(k.step(Link::Idle, 30), Action::StartAp);
  EXPECT_FALSE(k.starts_in(30));   // only reported in auto mode
}

TEST(Robot, BackToAutoClosesItSoThatAKnownNetworkCanConnect)
{
  Keeper k(Mode::Robot, 0.0);
  EXPECT_EQ(k.step(Link::Ours, 2), Action::None);
  k.set_mode(Mode::Auto);
  EXPECT_EQ(k.step(Link::Ours, 4), Action::StopAp);
  EXPECT_EQ(k.step(Link::Busy, 6), Action::None);
  EXPECT_EQ(k.step(Link::Site, 12), Action::None);
  EXPECT_EQ(k.mode(), Mode::Auto);
}

TEST(Modes, ReadsOnlyTheTwoNames)
{
  EXPECT_EQ(rover_wifi::parse_mode("auto"), Mode::Auto);
  EXPECT_EQ(rover_wifi::parse_mode("robot"), Mode::Robot);
  EXPECT_FALSE(rover_wifi::parse_mode("client"));
  EXPECT_STREQ(rover_wifi::mode_name(Mode::Robot), "robot");
}
