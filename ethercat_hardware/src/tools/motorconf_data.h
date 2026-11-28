/*
 * Data handling for motorconf_read, without any hardware access: parses actuators.conf (from
 * ROS 1's motorconf), saves and loads EEPROM dumps, and compares a dump with actuators.conf.
 */
#ifndef ETHERCAT_HARDWARE__TOOLS__MOTORCONF_DATA_H
#define ETHERCAT_HARDWARE__TOOLS__MOTORCONF_DATA_H

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "ethercat_hardware/motor_heating_model.h"
#include "ethercat_hardware/wg0x.h"

namespace motorconf
{

constexpr unsigned HEATING_PAGE = 4093;     // MotorHeatingModelParametersEepromConfig
constexpr unsigned MCB_CONFIG_PAGE = 4094;  // the board's own configuration, only saved
constexpr unsigned ACTUATOR_PAGE = 4095;    // WG0XActuatorInfo
constexpr std::array<unsigned, 3> PAGES = {HEATING_PAGE, MCB_CONFIG_PAGE, ACTUATOR_PAGE};

/// A whole EEPROM page. On EEPROMs with 256 byte pages the last 8 bytes are not valid.
using Page = std::array<uint8_t, 264>;

struct Board
{
  unsigned position = 0;  // ring position, motorconf's device number
  uint32_t product_code = 0;
  uint32_t revision = 0;
  uint32_t serial = 0;
  std::map<unsigned, Page> pages;  // by page number
};

struct Dump
{
  bool complete = false;  // every board in the chain was read without a problem
  std::vector<Board> boards;
};

struct Actuator
{
  std::string motor;
  std::string board;
  bool enforce_heating_model = false;
};

struct Motor
{
  WG0XActuatorInfo actuator_info;
  ethercat_hardware::MotorHeatingModelParametersEepromConfig heating_config;
};

struct Config
{
  std::map<std::string, Actuator> actuators;
  std::map<std::string, Motor> motors;
};

/// "wg005", "wg006" or "wg021" as in actuators.conf; empty for devices without motor configuration.
std::string boardName(uint32_t product_code);

bool loadConfig(const std::string &filename, Config &config, std::string &error);

/// Writes into an existing, empty directory. Never overwrites a file.
bool saveDump(const std::string &directory, const Dump &dump, std::string &error);
/// Checks every page against the checksum in the manifest.
bool loadDump(const std::string &directory, Dump &dump, std::string &error);

/// The actuator name if the actuator info has a valid CRC, else empty.
std::string actuatorName(const Board &board);

/// What differs between the board and actuators.conf, one line each; empty if nothing does.
std::vector<std::string> compareBoard(const Board &board, const Config &config);

/// Actuator names that more than one board has (the driver refuses to start with them).
std::vector<std::string> duplicateNames(const Dump &dump);

}  // namespace motorconf

#endif  // ETHERCAT_HARDWARE__TOOLS__MOTORCONF_DATA_H
