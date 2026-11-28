// Tests motorconf_read's data handling with made-up boards. No hardware.
#include <gtest/gtest.h>
#include <stdlib.h>

#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

#include "../src/tools/motorconf_data.h"

using namespace motorconf;
using HeatingConfig = ethercat_hardware::MotorHeatingModelParametersEepromConfig;

class MotorconfData : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string error;
    ASSERT_TRUE(loadConfig(ACTUATORS_CONF, config_, error)) << error;
    char directory[] = "/tmp/motorconf_data_test_XXXXXX";
    ASSERT_NE(mkdtemp(directory), nullptr);
    directory_ = directory;
  }

  void TearDown() override
  {
    if (!directory_.empty())
    {
      std::filesystem::remove_all(directory_);
    }
  }

  // A board as motorconf should program it (with the heating config's CRC and enforce flag).
  Board makeBoard(const std::string &name, unsigned position = 3)
  {
    const Actuator &actuator = config_.actuators.at(name);
    const Motor &motor = config_.motors.at(actuator.motor);
    Board board;
    board.position = position;
    board.product_code = actuator.board == "wg005" ? 6805005 : actuator.board == "wg006" ? 6805006 : 6805021;
    board.revision = 0x02010115;
    board.serial = 1000 + position;

    WG0XActuatorInfo info = motor.actuator_info;
    std::memcpy(info.name_, name.c_str(), name.size() + 1);
    HeatingConfig heating = motor.heating_config;
    heating.enforce_ = actuator.enforce_heating_model;
    for (unsigned page : PAGES)
    {
      board.pages[page].fill(0xFF);
    }
    setInfo(board, info);
    setHeating(board, heating);
    return board;
  }

  static WG0XActuatorInfo getInfo(const Board &board)
  {
    WG0XActuatorInfo info;
    std::memcpy(&info, board.pages.at(ACTUATOR_PAGE).data(), sizeof(info));
    return info;
  }

  static void setInfo(Board &board, WG0XActuatorInfo info)
  {
    info.generateCRC();
    std::memcpy(board.pages[ACTUATOR_PAGE].data(), &info, sizeof(info));
  }

  static void setHeating(Board &board, HeatingConfig heating)
  {
    heating.generateCRC();
    std::memcpy(board.pages[HEATING_PAGE].data(), &heating, sizeof(heating));
  }

  Config config_;
  std::string directory_;
};

TEST_F(MotorconfData, parsesActuatorsConf)
{
  EXPECT_EQ(config_.actuators.size(), 46u);
  EXPECT_TRUE(config_.actuators.at("fl_caster_rotation_motor").enforce_heating_model);
  EXPECT_FALSE(config_.actuators.at("fl_caster_l_wheel_motor").enforce_heating_model);
  EXPECT_EQ(config_.actuators.at("l_gripper_motor").board, "wg006");

  const Motor &motor = config_.motors.at("148877");
  EXPECT_STREQ(motor.actuator_info.motor_make_, "Maxon");
  EXPECT_EQ(motor.actuator_info.max_current_, 3.12);
  EXPECT_EQ(motor.actuator_info.encoder_reduction_, -1.0);
  EXPECT_EQ(motor.actuator_info.pulses_per_revolution_, 1200u);
  const double max_temperature = motor.heating_config.params_.max_winding_temperature_;
  EXPECT_EQ(max_temperature, 155.0);
}

TEST_F(MotorconfData, rejectsBadConfig)
{
  const std::string path = directory_ + "/bad.conf";
  Config config;
  std::string error;
  EXPECT_FALSE(loadConfig(path, config, error));  // missing
  std::ofstream(path) << "<configuration/>";
  EXPECT_FALSE(loadConfig(path, config, error));
  std::ofstream(path) << "<configuration><motors><motor name='m'><params make='x' model='y' max_current='3A'/>"
                         "<encoder/></motor></motors><actuators/></configuration>";
  EXPECT_FALSE(loadConfig(path, config, error));
  EXPECT_NE(error.find("max_current"), std::string::npos) << error;
}

TEST_F(MotorconfData, everyActuatorMatchesItself)
{
  for (const auto &entry : config_.actuators)
  {
    const Board board = makeBoard(entry.first);
    EXPECT_EQ(actuatorName(board), entry.first);
    const auto lines = compareBoard(board, config_);
    EXPECT_TRUE(lines.empty()) << entry.first << ": " << lines.front();
  }
}

TEST_F(MotorconfData, pagesWith256BytesMatch)
{
  // The last 8 bytes of the page, with the second CRC, are not stored and read as zeros.
  Board board = makeBoard("torso_lift_motor");
  for (auto &entry : board.pages)
  {
    std::fill(entry.second.begin() + 256, entry.second.end(), 0);
  }
  EXPECT_TRUE(compareBoard(board, config_).empty());
}

TEST_F(MotorconfData, findsDifferentValues)
{
  Board board = makeBoard("torso_lift_motor");
  WG0XActuatorInfo info = getInfo(board);
  info.encoder_reduction_ = 1.0;
  setInfo(board, info);
  auto lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0], "encoder reduction: board has 1, actuators.conf has -1");

  board = makeBoard("torso_lift_motor");
  board.product_code = 6805006;
  lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("board type"), std::string::npos);

  board = makeBoard("torso_lift_motor");
  info = getInfo(board);
  std::strcpy(info.name_, "unknown_motor");
  setInfo(board, info);
  lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("not in actuators.conf"), std::string::npos);
}

TEST_F(MotorconfData, findsDifferentHeatingConfig)
{
  Board board = makeBoard("fl_caster_rotation_motor");
  HeatingConfig heating = config_.motors.at(config_.actuators.at("fl_caster_rotation_motor").motor).heating_config;
  heating.enforce_ = false;
  heating.params_.max_winding_temperature_ = 1.0;
  setHeating(board, heating);
  const auto lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 2u);
  EXPECT_EQ(lines[0], "enforce_heating_model: board has 0, actuators.conf has 1");
  EXPECT_NE(lines[1].find("max_winding_temperature"), std::string::npos);
}

TEST_F(MotorconfData, findsHeatingConfigWithoutCrc)
{
  // What motorconf -p writes: the config from actuators.conf, without CRC and enforce flag.
  Board board = makeBoard("fl_caster_rotation_motor");
  const HeatingConfig &heating =
    config_.motors.at(config_.actuators.at("fl_caster_rotation_motor").motor).heating_config;
  std::memcpy(board.pages[HEATING_PAGE].data(), &heating, sizeof(heating));
  const auto lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("heating config: invalid CRC"), std::string::npos);
}

TEST_F(MotorconfData, findsInvalidActuatorInfo)
{
  Board board = makeBoard("torso_lift_motor");
  board.pages[ACTUATOR_PAGE].fill(0xFF);  // erased
  EXPECT_EQ(actuatorName(board), "");
  const auto lines = compareBoard(board, config_);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find("actuator info: invalid CRC"), std::string::npos);
}

TEST_F(MotorconfData, handlesNameWithoutTerminator)
{
  Board board = makeBoard("torso_lift_motor");
  WG0XActuatorInfo info = getInfo(board);
  std::memset(info.name_, 'x', sizeof(info.name_));
  setInfo(board, info);
  EXPECT_EQ(actuatorName(board), std::string(sizeof(info.name_), 'x'));
}

TEST_F(MotorconfData, findsDuplicateNames)
{
  Dump dump;
  dump.boards = {makeBoard("torso_lift_motor", 1), makeBoard("head_pan_motor", 2)};
  EXPECT_TRUE(duplicateNames(dump).empty());
  dump.boards.push_back(makeBoard("torso_lift_motor", 3));
  EXPECT_EQ(duplicateNames(dump), std::vector<std::string>{"torso_lift_motor"});
}

TEST_F(MotorconfData, savesAndLoadsDump)
{
  Dump dump;
  dump.complete = true;
  dump.boards = {makeBoard("torso_lift_motor", 1), makeBoard("l_gripper_motor", 2)};
  dump.boards[0].pages[MCB_CONFIG_PAGE][17] = 0x42;
  std::string error;
  ASSERT_TRUE(saveDump(directory_, dump, error)) << error;

  Dump loaded;
  ASSERT_TRUE(loadDump(directory_, loaded, error)) << error;
  EXPECT_TRUE(loaded.complete);
  ASSERT_EQ(loaded.boards.size(), 2u);
  for (size_t i = 0; i < 2; ++i)
  {
    EXPECT_EQ(loaded.boards[i].position, dump.boards[i].position);
    EXPECT_EQ(loaded.boards[i].product_code, dump.boards[i].product_code);
    EXPECT_EQ(loaded.boards[i].revision, dump.boards[i].revision);
    EXPECT_EQ(loaded.boards[i].serial, dump.boards[i].serial);
    EXPECT_EQ(loaded.boards[i].pages, dump.boards[i].pages);
  }

  // Does not overwrite an earlier dump.
  EXPECT_FALSE(saveDump(directory_, dump, error));
  EXPECT_TRUE(loadDump(directory_, loaded, error)) << error;
}

TEST_F(MotorconfData, keepsIncomplete)
{
  Dump dump, loaded;
  dump.boards = {makeBoard("torso_lift_motor")};
  std::string error;
  ASSERT_TRUE(saveDump(directory_, dump, error)) << error;
  ASSERT_TRUE(loadDump(directory_, loaded, error)) << error;
  EXPECT_FALSE(loaded.complete);
}

TEST_F(MotorconfData, rejectsDamagedDump)
{
  Dump dump, loaded;
  dump.complete = true;
  dump.boards = {makeBoard("torso_lift_motor", 1)};
  std::string error;
  ASSERT_TRUE(saveDump(directory_, dump, error)) << error;

  // One changed byte in a page.
  const std::string page = directory_ + "/dev01_6805005_1001_page4094.bin";
  {
    std::fstream file(page, std::ios::in | std::ios::out | std::ios::binary);
    ASSERT_TRUE(file.good());
    file.seekp(5);
    file.put(0x00);
  }
  EXPECT_FALSE(loadDump(directory_, loaded, error));
  EXPECT_NE(error.find("page4094"), std::string::npos) << error;

  // A manifest without its last line.
  const std::string manifest = directory_ + "/manifest.txt";
  std::ofstream(manifest) << "motorconf_read dump, version 1\n";
  EXPECT_FALSE(loadDump(directory_, loaded, error));
  EXPECT_NE(error.find("cut off"), std::string::npos) << error;
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
