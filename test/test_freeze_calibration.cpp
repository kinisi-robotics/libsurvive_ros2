// Copyright 2026 Kinisi Robotics
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


// freeze_calibration's checks and the config write it triggers (patches/0021),
// against a libsurvive context with no hardware (dummy driver) whose base
// stations the test marks solved or not.

#define SURVIVE_ENABLE_FULL_API

#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "libsurvive_ros2/component.hpp"

namespace
{

namespace fs = std::filesystem;

class FreezeCalibration : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * tmp = std::getenv("TEST_TMPDIR");
    dir_ = fs::path(tmp ? tmp : fs::temp_directory_path().c_str()) / "freeze_calibration" /
      ::testing::UnitTest::GetInstance()->current_test_info()->name();
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    config_ = (dir_ / "lighthouses.json").string();
  }

  void TearDown() override
  {
    if (actx_ != nullptr) {
      survive_get_ctx_lock(ctx_);
      // The dummy driver's object has no Kalman tracker, which survive_close's
      // survive_destroy_device does not expect: take it out of the context first.
      if (SurviveObject * dummy = survive_get_so_by_name(ctx_, "DM0")) {
        survive_remove_object(ctx_, dummy);
      }
      survive_simple_close(actx_);
    }
  }

  void start(const std::string & config)
  {
    std::vector<std::string> args{"test", "--dummy", "1", "--configfile", config};
    std::vector<char *> argv;
    for (auto & a : args) {
      argv.push_back(a.data());
    }
    actx_ = survive_simple_init(static_cast<int>(argv.size()), argv.data());
    ASSERT_NE(actx_, nullptr);
    ctx_ = survive_simple_get_ctx(actx_);
    // libsurvive's context lock starts out held by the thread that polls it;
    // with no poll thread, release it as that thread does between polls.
    survive_release_ctx_lock(ctx_);
  }

  // Base stations as libsurvive holds them mid-solve: OOTX decoded for each,
  // the first `solved` of them with a solved pose.
  void stations(int seen, int solved)
  {
    for (int i = 0; i < seen; ++i) {
      ctx_->bsd[i].OOTXSet = 1;
      ctx_->bsd[i].BaseStationID = 0x1000 + i;
      ctx_->bsd[i].mode = i;
      ctx_->bsd[i].PositionSet = i < solved;
    }
    ctx_->activeLighthouses = seen;
  }

  static std::string read(const std::string & path)
  {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
  }

  static ino_t inode(const std::string & path)
  {
    struct stat st{};
    return ::stat(path.c_str(), &st) == 0 ? st.st_ino : 0;
  }

  fs::path dir_;
  std::string config_;
  SurviveSimpleContext * actx_ = nullptr;
  SurviveContext * ctx_ = nullptr;
};

TEST_F(FreezeCalibration, RefusesWithNoSolvedBaseStation)
{
  start(config_);
  stations(2, 0);
  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 0);
  EXPECT_FALSE(out.success);
  EXPECT_FALSE(out.froze);
  EXPECT_NE(out.message.find("no base station is solved"), std::string::npos) << out.message;
  EXPECT_FALSE(survive_calibration_frozen(ctx_));
}

TEST_F(FreezeCalibration, RefusesWithFewerThanTheExpectedBaseStations)
{
  start(config_);
  stations(3, 2);
  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 3);
  EXPECT_FALSE(out.success);
  EXPECT_EQ(out.solved, 2);
  EXPECT_NE(out.message.find("only 2 of the 3"), std::string::npos) << out.message;
  EXPECT_NE(out.message.find("LHB-1002"), std::string::npos) << "names the unsolved station";
  EXPECT_FALSE(survive_calibration_frozen(ctx_));
}

TEST_F(FreezeCalibration, FreezesAndReplacesTheFileAtomically)
{
  {
    std::ofstream old(config_);  // libsurvive's own format
    old << "\"v\":\"0\",\n\"poser\":\"MPFIT\"\n";
  }
  start(config_);
  stations(2, 2);
  const ino_t before = inode(config_);
  ASSERT_NE(before, 0u);

  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 2);
  EXPECT_TRUE(out.success) << out.message;
  EXPECT_TRUE(out.froze);
  EXPECT_EQ(out.solved, 2);
  EXPECT_TRUE(survive_calibration_frozen(ctx_));

  // A new file renamed into place (another inode), not the old one truncated
  // and rewritten, and no temporary file left behind.
  EXPECT_NE(inode(config_), before) << "the config file was rewritten in place";
  EXPECT_NE(read(config_).find("\"lighthouse1\""), std::string::npos);
  EXPECT_FALSE(fs::exists(config_ + ".tmp"));
}

TEST_F(FreezeCalibration, AlreadyFrozenSaysSo)
{
  start(config_);
  stations(1, 1);
  ASSERT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0).froze);
  const auto again = libsurvive_ros2::freeze_calibration_now(ctx_, 0);
  EXPECT_TRUE(again.success);
  EXPECT_FALSE(again.froze);
  EXPECT_EQ(again.message.rfind("already frozen", 0), 0u) << again.message;
}

TEST_F(FreezeCalibration, AFileThatCannotBeWrittenFreezesNothing)
{
  // libsurvive creates a missing parent directory; a regular file in the way
  // it cannot replace.
  std::ofstream(dir_ / "not-a-dir") << "x";
  start((dir_ / "not-a-dir" / "lighthouses.json").string());
  stations(1, 1);
  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 0);
  EXPECT_FALSE(out.success);
  EXPECT_NE(out.message.find("could not be written"), std::string::npos) << out.message;
  EXPECT_FALSE(survive_calibration_frozen(ctx_)) << "frozen on a file that was never written";
}

TEST_F(FreezeCalibration, WritesTheMarkerWhenItFreezes)
{
  start(config_);
  stations(1, 1);
  const std::string marker = (dir_ / "frozen").string();
  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 0, marker);
  EXPECT_TRUE(out.success) << out.message;
  EXPECT_TRUE(out.froze);
  EXPECT_EQ(read(marker).rfind("frozen ", 0), 0u);
}

TEST_F(FreezeCalibration, AMarkerThatCannotBeWrittenFailsTheFreeze)
{
  // A regular file where the marker's directory should be.
  std::ofstream(dir_ / "not-a-dir") << "x";
  const std::string marker = (dir_ / "not-a-dir" / "frozen").string();
  start(config_);
  stations(1, 1);
  const auto out = libsurvive_ros2::freeze_calibration_now(ctx_, 0, marker);
  // The calibration is frozen, but without the marker a respawn would solve
  // it again from scratch: the caller must hear that it did not work.
  EXPECT_TRUE(out.froze);
  EXPECT_TRUE(survive_calibration_frozen(ctx_));
  EXPECT_FALSE(out.success) << out.message;
  EXPECT_NE(out.message.find("could not be written"), std::string::npos) << out.message;
}

TEST_F(FreezeCalibration, AlreadyFrozenWritesAMissingMarker)
{
  start(config_);
  stations(1, 1);
  ASSERT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0).froze);
  const std::string marker = (dir_ / "frozen").string();
  ASSERT_FALSE(fs::exists(marker));

  const auto again = libsurvive_ros2::freeze_calibration_now(ctx_, 0, marker);
  EXPECT_TRUE(again.success) << again.message;
  EXPECT_FALSE(again.froze);
  EXPECT_TRUE(fs::exists(marker)) << "already frozen, marker still missing";

  // A marker that is already there is left alone.
  const ino_t before = inode(marker);
  EXPECT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0, marker).success);
  EXPECT_EQ(inode(marker), before);
}

TEST_F(FreezeCalibration, AMarkerThatCannotBeCheckedFailsWithoutThrowing)
{
  if (::geteuid() == 0) {
    GTEST_SKIP() << "root can search a mode 0000 directory";
  }
  start(config_);
  stations(1, 1);
  ASSERT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0).froze);

  // Already frozen, and the marker's directory cannot be searched: checking
  // for the marker fails (EACCES), which must not throw out of the service.
  const fs::path locked = dir_ / "locked";
  fs::create_directories(locked);
  fs::permissions(locked, fs::perms::none);
  libsurvive_ros2::FreezeOutcome again;
  EXPECT_NO_THROW(
    again = libsurvive_ros2::freeze_calibration_now(ctx_, 0, (locked / "frozen").string()));
  fs::permissions(locked, fs::perms::owner_all);

  EXPECT_FALSE(again.success) << again.message;
  EXPECT_NE(again.message.find("could not be written"), std::string::npos) << again.message;
  EXPECT_NE(again.message.find("cannot check the marker"), std::string::npos) << again.message;
}

TEST_F(FreezeCalibration, AMarkerInAnUnreadableDirectoryIsWrittenQuietly)
{
  if (::geteuid() == 0) {
    GTEST_SKIP() << "root can read a mode 0300 directory";
  }
  start(config_);
  stations(1, 1);
  ASSERT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0).froze);

  // Writable and searchable, not listable: the marker can be checked and written.
  const fs::path dir = dir_ / "unreadable";
  fs::create_directories(dir);
  fs::permissions(dir, fs::perms::owner_write | fs::perms::owner_exec);
  const auto again = libsurvive_ros2::freeze_calibration_now(ctx_, 0, (dir / "frozen").string());
  const bool written = fs::exists(dir / "frozen");
  fs::permissions(dir, fs::perms::owner_all);

  EXPECT_TRUE(again.success) << again.message;
  EXPECT_TRUE(written);
  EXPECT_EQ(again.message.find("(cannot check the marker"), std::string::npos) << again.message;
}

TEST_F(FreezeCalibration, AFailedMarkerCheckIsNotReportedWhenTheMarkerIsWritten)
{
  start(config_);
  stations(1, 1);
  ASSERT_TRUE(libsurvive_ros2::freeze_calibration_now(ctx_, 0).froze);

  // A symlink to itself: checking for the marker fails (ELOOP), and writing
  // it (a temporary file renamed over the link) works. The call succeeds, so
  // its message must not report the failed check.
  const fs::path marker = dir_ / "frozen";
  fs::create_symlink("frozen", marker);
  std::error_code check;
  fs::exists(marker, check);
  ASSERT_TRUE(check) << "expected the check itself to fail";

  const auto again = libsurvive_ros2::freeze_calibration_now(ctx_, 0, marker.string());
  EXPECT_TRUE(again.success) << again.message;
  EXPECT_EQ(again.message.find("(cannot check the marker"), std::string::npos) << again.message;
  EXPECT_EQ(read(marker.string()).rfind("frozen ", 0), 0u);
}

}  // namespace
