#include "motorconf_data.h"

#include <fcntl.h>
#include <tinyxml.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <set>
#include <sstream>

#include <boost/crc.hpp>

namespace motorconf
{

using HeatingConfig = ethercat_hardware::MotorHeatingModelParametersEepromConfig;

namespace
{

// The page numbers the driver uses.
struct DriverPages : WG0X
{
  static constexpr unsigned ACTUATOR = ACTUATOR_INFO_PAGE;
};
static_assert(ACTUATOR_PAGE == DriverPages::ACTUATOR, "actuator info page differs from the driver's");
static_assert(HEATING_PAGE == HeatingConfig::EEPROM_PAGE, "heating page differs from the driver's");
static_assert(sizeof(WG0XActuatorInfo) == sizeof(Page), "actuator info must fill the page");
static_assert(sizeof(HeatingConfig) <= sizeof(Page), "heating config must fit into the page");

const char *const MANIFEST = "manifest.txt";
const char *const MANIFEST_HEADER = "motorconf_read dump, version 1";

uint32_t checksum(const Page &page)
{
  boost::crc_32_type crc;
  crc.process_bytes(page.data(), page.size());
  return crc.checksum();
}

std::string pageFilename(const Board &board, unsigned page)
{
  char name[96];
  std::snprintf(name, sizeof(name), "dev%02u_%u_%u_page%u.bin", board.position, board.product_code,
                board.serial, page);
  return name;
}

bool writeNewFile(const std::string &path, const void *data, size_t size, std::string &error)
{
  const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (fd < 0)
  {
    error = "cannot create " + path + ": " + std::strerror(errno);
    return false;
  }
  const ssize_t written = write(fd, data, size);
  const bool synced = written == static_cast<ssize_t>(size) && fsync(fd) == 0;
  const bool closed = close(fd) == 0;
  if (!synced || !closed)
  {
    error = "cannot write " + path;
    return false;
  }
  return true;
}

// Strings in the EEPROM do not have to be terminated.
template <size_t N>
std::string fixedString(const char (&data)[N])
{
  return std::string(data, strnlen(data, N));
}

bool getString(TiXmlElement *elt, const std::string &motor, const char *attribute, char *out, size_t size,
               std::string &error)
{
  const char *value = elt->Attribute(attribute);
  if (value == nullptr || std::strlen(value) >= size)
  {
    error = "motor '" + motor + "': attribute '" + attribute + "' is missing or too long";
    return false;
  }
  std::memset(out, 0, size);
  std::memcpy(out, value, std::strlen(value));
  return true;
}

bool getDouble(TiXmlElement *elt, const std::string &motor, const char *attribute, double &out, std::string &error)
{
  const char *value = elt->Attribute(attribute);
  char *end = nullptr;
  if (value != nullptr)
  {
    out = std::strtod(value, &end);
  }
  if (value == nullptr || end == value || *end != '\0')
  {
    error = "motor '" + motor + "': attribute '" + attribute + "' is missing or not a number";
    return false;
  }
  return true;
}

bool parseActuator(TiXmlElement *elt, Config &config, std::string &error)
{
  const char *name = elt->Attribute("name");
  const char *motor = elt->Attribute("motor");
  const char *board = elt->Attribute("board");
  if (name == nullptr || motor == nullptr || board == nullptr)
  {
    error = std::string("actuator '") + (name ? name : "?") + "': needs the attributes name, motor and board";
    return false;
  }
  Actuator actuator;
  actuator.motor = motor;
  actuator.board = board;
  if (const char *enforce = elt->Attribute("enforce_heating_model"))
  {
    if (std::strcmp(enforce, "true") != 0 && std::strcmp(enforce, "false") != 0)
    {
      error = std::string("actuator '") + name + "': enforce_heating_model must be 'true' or 'false'";
      return false;
    }
    actuator.enforce_heating_model = std::strcmp(enforce, "true") == 0;
  }
  if (std::strlen(name) >= sizeof(WG0XActuatorInfo::name_))
  {
    error = std::string("actuator name '") + name + "' is too long";
    return false;
  }
  if (!config.actuators.emplace(name, actuator).second)
  {
    error = std::string("actuator '") + name + "' is defined more than once";
    return false;
  }
  return true;
}

bool parseMotor(TiXmlElement *elt, Config &config, std::string &error)
{
  const char *name_attribute = elt->Attribute("name");
  TiXmlElement *params = elt->FirstChildElement("params");
  TiXmlElement *encoder = elt->FirstChildElement("encoder");
  const std::string name = name_attribute ? name_attribute : "?";
  if (name_attribute == nullptr || params == nullptr || encoder == nullptr)
  {
    error = "motor '" + name + "': needs a name, params and encoder";
    return false;
  }

  Motor motor;
  // Versions and robot name as motorconf writes them.
  WG0XActuatorInfo &info = motor.actuator_info;
  std::memset(&info, 0, sizeof(info));
  info.major_ = 0;
  info.minor_ = 2;
  std::strcpy(info.robot_name_, "PR2");
  HeatingConfig &heating = motor.heating_config;
  std::memset(&heating, 0, sizeof(heating));
  heating.major_ = 0;
  heating.minor_ = 1;

  // The heating parameters are in a packed struct, so they cannot be bound to a reference.
  ethercat_hardware::MotorHeatingModelParameters &hmp = heating.params_;
  double housing_to_ambient = 0, winding_to_housing = 0, winding_time = 0, housing_time = 0, max_temperature = 0;
  if (!getString(params, name, "make", info.motor_make_, sizeof(info.motor_make_), error) ||
      !getString(params, name, "model", info.motor_model_, sizeof(info.motor_model_), error) ||
      !getDouble(params, name, "max_current", info.max_current_, error) ||
      !getDouble(params, name, "speed_constant", info.speed_constant_, error) ||
      !getDouble(params, name, "resistance", info.resistance_, error) ||
      !getDouble(params, name, "motor_torque_constant", info.motor_torque_constant_, error) ||
      !getDouble(encoder, name, "reduction", info.encoder_reduction_, error) ||
      !getDouble(params, name, "housing_to_ambient_thermal_resistance", housing_to_ambient, error) ||
      !getDouble(params, name, "winding_to_housing_thermal_resistance", winding_to_housing, error) ||
      !getDouble(params, name, "winding_thermal_time_constant", winding_time, error) ||
      !getDouble(params, name, "housing_thermal_time_constant", housing_time, error) ||
      !getDouble(params, name, "max_winding_temperature", max_temperature, error))
  {
    return false;
  }
  hmp.housing_to_ambient_thermal_resistance_ = housing_to_ambient;
  hmp.winding_to_housing_thermal_resistance_ = winding_to_housing;
  hmp.winding_thermal_time_constant_ = winding_time;
  hmp.housing_thermal_time_constant_ = housing_time;
  hmp.max_winding_temperature_ = max_temperature;

  const char *pulses = encoder->Attribute("pulses_per_revolution");
  char *end = nullptr;
  const long pulses_value = pulses ? std::strtol(pulses, &end, 0) : 0;
  if (pulses == nullptr || end == pulses || *end != '\0')
  {
    error = "motor '" + name + "': attribute 'pulses_per_revolution' is missing or not an integer";
    return false;
  }
  info.pulses_per_revolution_ = pulses_value;

  if (!config.motors.emplace(name, motor).second)
  {
    error = "motor '" + name + "' is defined more than once";
    return false;
  }
  return true;
}

class Differences
{
public:
  template <typename T>
  void check(const char *field, const T &stored, const T &expected)
  {
    if (!(stored == expected))
    {
      std::ostringstream line;
      line.precision(17);
      line << field << ": board has " << stored << ", actuators.conf has " << expected;
      lines.push_back(line.str());
    }
  }

  std::vector<std::string> lines;
};

}  // namespace

std::string boardName(uint32_t product_code)
{
  switch (product_code)
  {
    case 6805005: return "wg005";
    case 6805006: return "wg006";
    case 6805021: return "wg021";
    default: return "";
  }
}

bool loadConfig(const std::string &filename, Config &config, std::string &error)
{
  config = Config();
  TiXmlDocument xml(filename);
  if (!xml.LoadFile())
  {
    error = "cannot load " + filename + ": " + xml.ErrorDesc();
    return false;
  }
  TiXmlElement *root = xml.RootElement();
  TiXmlElement *actuators = root ? root->FirstChildElement("actuators") : nullptr;
  TiXmlElement *motors = root ? root->FirstChildElement("motors") : nullptr;
  if (actuators == nullptr || motors == nullptr)
  {
    error = filename + " needs the elements 'actuators' and 'motors'";
    return false;
  }
  for (TiXmlElement *elt = motors->FirstChildElement("motor"); elt; elt = elt->NextSiblingElement("motor"))
  {
    if (!parseMotor(elt, config, error))
    {
      return false;
    }
  }
  for (TiXmlElement *elt = actuators->FirstChildElement("actuator"); elt; elt = elt->NextSiblingElement("actuator"))
  {
    if (!parseActuator(elt, config, error))
    {
      return false;
    }
  }
  return true;
}

bool saveDump(const std::string &directory, const Dump &dump, std::string &error)
{
  std::ostringstream manifest;
  manifest << MANIFEST_HEADER << "\n";
  for (const Board &board : dump.boards)
  {
    manifest << "board " << board.position << " " << board.product_code << " " << board.revision << " "
             << board.serial;
    for (unsigned page : PAGES)
    {
      const auto it = board.pages.find(page);
      if (it == board.pages.end())
      {
        error = "page " + std::to_string(page) + " of device " + std::to_string(board.position) + " is missing";
        return false;
      }
      if (!writeNewFile(directory + "/" + pageFilename(board, page), it->second.data(), it->second.size(), error))
      {
        return false;
      }
      manifest << " " << checksum(it->second);
    }
    manifest << "\n";
  }
  // Last line of the last file: a dump that was cut off has neither.
  manifest << (dump.complete ? "complete " : "incomplete ") << dump.boards.size() << "\n";
  const std::string text = manifest.str();
  return writeNewFile(directory + "/" + MANIFEST, text.data(), text.size(), error);
}

bool loadDump(const std::string &directory, Dump &dump, std::string &error)
{
  dump = Dump();
  const std::string manifest_path = directory + "/" + MANIFEST;
  std::ifstream manifest(manifest_path);
  std::string line;
  if (!manifest || !std::getline(manifest, line) || line != MANIFEST_HEADER)
  {
    error = manifest_path + " is missing or not a motorconf_read manifest";
    return false;
  }

  bool ended = false;
  while (std::getline(manifest, line))
  {
    std::istringstream fields(line);
    std::string type;
    fields >> type;
    if (ended)
    {
      error = manifest_path + ": unexpected line after the end: " + line;
      return false;
    }
    if (type == "complete" || type == "incomplete")
    {
      size_t count = 0;
      if (!(fields >> count) || count != dump.boards.size())
      {
        error = manifest_path + ": wrong number of boards";
        return false;
      }
      dump.complete = type == "complete";
      ended = true;
      continue;
    }

    Board board;
    if (type != "board" || !(fields >> board.position >> board.product_code >> board.revision >> board.serial))
    {
      error = manifest_path + ": cannot read line: " + line;
      return false;
    }
    for (unsigned number : PAGES)
    {
      uint32_t expected = 0;
      const std::string path = directory + "/" + pageFilename(board, number);
      std::ifstream file(path, std::ios::binary);
      Page page{};
      if (!(fields >> expected) || !file.read(reinterpret_cast<char *>(page.data()), page.size()) ||
          file.peek() != std::ifstream::traits_type::eof() || checksum(page) != expected)
      {
        error = path + " is missing, has the wrong size or does not match its checksum in the manifest";
        return false;
      }
      board.pages[number] = page;
    }
    dump.boards.push_back(board);
  }
  if (!ended)
  {
    error = manifest_path + " is cut off";
    return false;
  }
  return true;
}

std::string actuatorName(const Board &board)
{
  WG0XActuatorInfo info;
  std::memcpy(&info, board.pages.at(ACTUATOR_PAGE).data(), sizeof(info));
  return info.verifyCRC() ? fixedString(info.name_) : "";
}

std::vector<std::string> compareBoard(const Board &board, const Config &config)
{
  Differences diff;
  const Page &actuator_page = board.pages.at(ACTUATOR_PAGE);
  const Page &heating_page = board.pages.at(HEATING_PAGE);

  WG0XActuatorInfo info;
  std::memcpy(&info, actuator_page.data(), sizeof(info));
  HeatingConfig heating;
  std::memcpy(&heating, heating_page.data(), sizeof(heating));
  const bool heating_valid = heating.verifyCRC();
  if (!heating_valid)
  {
    diff.lines.push_back("heating config: invalid CRC, the driver runs this motor without the heating model");
  }
  if (!info.verifyCRC())
  {
    diff.lines.push_back("actuator info: invalid CRC, the driver treats the board as not programmed");
    return diff.lines;
  }

  const std::string name = fixedString(info.name_);
  const auto actuator = config.actuators.find(name);
  if (actuator == config.actuators.end())
  {
    diff.lines.push_back("actuator '" + name + "' is not in actuators.conf");
    return diff.lines;
  }
  diff.check("board type", boardName(board.product_code), actuator->second.board);

  const auto motor = config.motors.find(actuator->second.motor);
  if (motor == config.motors.end())
  {
    diff.lines.push_back("motor '" + actuator->second.motor + "' is not in actuators.conf");
    return diff.lines;
  }

  const WG0XActuatorInfo &expected = motor->second.actuator_info;
  diff.check("actuator info major version", info.major_, expected.major_);
  diff.check("actuator info minor version", info.minor_, expected.minor_);
  diff.check("id", info.id_, expected.id_);
  diff.check("robot_name", fixedString(info.robot_name_), fixedString(expected.robot_name_));
  diff.check("make", fixedString(info.motor_make_), fixedString(expected.motor_make_));
  diff.check("model", fixedString(info.motor_model_), fixedString(expected.motor_model_));
  diff.check("max_current", info.max_current_, expected.max_current_);
  diff.check("speed_constant", info.speed_constant_, expected.speed_constant_);
  diff.check("resistance", info.resistance_, expected.resistance_);
  diff.check("motor_torque_constant", info.motor_torque_constant_, expected.motor_torque_constant_);
  diff.check("encoder reduction", info.encoder_reduction_, expected.encoder_reduction_);
  diff.check("pulses_per_revolution", info.pulses_per_revolution_, expected.pulses_per_revolution_);

  if (heating_valid)
  {
    // Copies, because the structs are packed. enforce_ is read as a byte: a stored value other
    // than 0 or 1 is not a valid bool.
    const HeatingConfig &expected_heating = motor->second.heating_config;
    const ethercat_hardware::MotorHeatingModelParameters stored = heating.params_;
    const ethercat_hardware::MotorHeatingModelParameters wanted = expected_heating.params_;
    const auto check = [&diff](const char *field, double a, double b) { diff.check(field, a, b); };
    diff.check("heating config major version", unsigned(heating.major_), unsigned(expected_heating.major_));
    diff.check("heating config minor version", unsigned(heating.minor_), unsigned(expected_heating.minor_));
    diff.check("enforce_heating_model", unsigned(heating_page[offsetof(HeatingConfig, enforce_)]),
               unsigned(actuator->second.enforce_heating_model));
    check("housing_to_ambient_thermal_resistance", stored.housing_to_ambient_thermal_resistance_,
          wanted.housing_to_ambient_thermal_resistance_);
    check("winding_to_housing_thermal_resistance", stored.winding_to_housing_thermal_resistance_,
          wanted.winding_to_housing_thermal_resistance_);
    check("winding_thermal_time_constant", stored.winding_thermal_time_constant_,
          wanted.winding_thermal_time_constant_);
    check("housing_thermal_time_constant", stored.housing_thermal_time_constant_,
          wanted.housing_thermal_time_constant_);
    check("max_winding_temperature", stored.max_winding_temperature_, wanted.max_winding_temperature_);
  }
  return diff.lines;
}

std::vector<std::string> duplicateNames(const Dump &dump)
{
  std::set<std::string> seen, duplicates;
  for (const Board &board : dump.boards)
  {
    const std::string name = actuatorName(board);
    if (!name.empty() && !seen.insert(name).second)
    {
      duplicates.insert(name);
    }
  }
  return {duplicates.begin(), duplicates.end()};
}

}  // namespace motorconf
