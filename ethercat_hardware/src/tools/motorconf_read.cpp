/*
 * Read-only part of ROS 1's motorconf: saves the motor configuration in the motor control
 * boards' EEPROMs, and compares a saved dump with actuators.conf.
 *
 *   --dump DIR     reads pages 4093 (heating model), 4094 (the board's own configuration) and 4095
 *                  (actuator info) of every WG005, WG006 and WG021 into the new directory DIR.
 *   --compare DIR  compares a dump with actuators.conf. Does not use the hardware.
 *
 * This program has no code that writes to an EEPROM; the test motorconf_read_no_write checks that
 * it does not call the functions for it. What --dump does on the bus:
 *   - it takes the interface lock (D5) before anything else. eml's scan resets the communication
 *     setup of all devices, as at every driver start, so no driver may run at the same time;
 *   - it brings the boards to SAFEOP, which is enough for the mailbox. It never goes to OP and never
 *     sends process data, so no commands reach the motors. At the end the boards go to PREOP;
 *   - a page read writes the read request and zeros to the board's volatile SPI buffer, as the
 *     driver does at every start. Unlike the driver, it does not call the boards' initialize().
 * Every page is read in two passes over all pages, and both must be the same: the mailbox can
 * return data left over from an earlier read (see readMailbox_ in wg_mailbox.cpp).
 */

#include <getopt.h>
#include <net/if.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <ethercat/ethercat_xenomai_drv.h>
#include <dll/ethercat_dll.h>
#include <al/ethercat_AL.h>
#include <al/ethercat_master.h>
#include <al/ethercat_slave_handler.h>

#include "ethercat_hardware/ek1122.h"
#include "ethercat_hardware/ethercat_com.h"
#include "ethercat_hardware/interface_lock.h"
#include "ethercat_hardware/wg014.h"
#include "ethercat_hardware/wg021.h"
#include "ethercat_hardware/wg05.h"
#include "ethercat_hardware/wg06.h"
#include "ethercat_hardware/wg_eeprom.h"
#include "ethercat_hardware/wg_mailbox.h"
#include "motorconf_data.h"

namespace
{

enum ExitCode { OK = 0, FAILED = 1, DIFFERENT = 2 };

constexpr uint32_t READ_FAILED = 0xbaddbadd;  // eml's value for IDs it could not read

std::atomic<bool> g_quit{false};
void onSignal(int) { g_quit = true; }

void usage(const char *prog)
{
  std::fprintf(stderr,
    "Usage: %s --dump DIR [-i <interface>]\n"
    "       %s --compare DIR [-a <actuators.conf>]\n"
    "  -D, --dump DIR          Read the boards' EEPROM pages into the new directory DIR\n"
    "  -C, --compare DIR       Compare a dump with actuators.conf (without hardware)\n"
    "  -i, --interface <if>    EtherCAT interface for --dump (default: ecat0)\n"
    "  -a, --actuators <file>  actuators.conf for --compare (default: the installed one)\n"
    "  -h, --help\n"
    "Before --dump: stop the robot driver (ROS 1 and ROS 2) and press the e-stop. It needs a raw\n"
    "socket: ros2 run --prefix pr2-rt ethercat_hardware motorconf_read --dump DIR\n"
    "Exit code: 0 if everything was read or matches, 1 on errors or an incomplete dump,\n"
    "2 if --compare found differences.\n", prog, prog);
}

bool interfaceReady(const std::string &interface)
{
  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  if (interface.empty() || interface.size() >= sizeof(ifr.ifr_name))
  {
    std::fprintf(stderr, "Invalid interface name '%s'\n", interface.c_str());
    return false;
  }
  std::memcpy(ifr.ifr_name, interface.c_str(), interface.size());
  const int sock = socket(PF_INET, SOCK_DGRAM, 0);
  const bool ok = sock >= 0 && ioctl(sock, SIOCGIFFLAGS, &ifr) >= 0;
  const int error = errno;
  if (sock >= 0)
  {
    close(sock);
  }
  if (!ok)
  {
    std::fprintf(stderr, "Cannot get the flags of interface %s: %s\n", interface.c_str(), std::strerror(error));
    return false;
  }
  if (!(ifr.ifr_flags & IFF_UP) || !(ifr.ifr_flags & IFF_RUNNING))
  {
    std::fprintf(stderr, "Interface %s is not up and running. Is the cable plugged in and the robot powered?\n",
                 interface.c_str());
    return false;
  }
  return true;
}

std::unique_ptr<EthercatDevice> createDevice(uint32_t product_code)
{
  switch (product_code)
  {
    case WG05::PRODUCT_CODE: return std::make_unique<WG05>();
    case WG06::PRODUCT_CODE: return std::make_unique<WG06>();
    case WG021::PRODUCT_CODE: return std::make_unique<WG021>();
    default: return nullptr;
  }
}

/// Reads the pages of all boards twice. Boards with a problem are left out.
bool readBoards(const std::vector<EtherCAT_SlaveHandler *> &handlers, std::vector<motorconf::Board> &boards)
{
  bool all_ok = true;
  EthercatDirectCom com(EtherCAT_DataLinkLayer::instance());
  for (EtherCAT_SlaveHandler *sh : handlers)
  {
    if (g_quit)
    {
      std::fprintf(stderr, "Interrupted\n");
      return false;
    }
    motorconf::Board board;
    board.position = sh->get_ring_position();
    board.product_code = sh->get_product_code();
    board.revision = sh->get_revision();
    board.serial = sh->get_serial();

    ethercat_hardware::WGMailbox mailbox;
    mailbox.initialize(sh);
    ethercat_hardware::WGEeprom eeprom;
    bool ok = true;
    for (int pass = 0; pass < 2 && ok; ++pass)
    {
      for (unsigned number : motorconf::PAGES)
      {
        motorconf::Page page{};
        if (!eeprom.readEepromPage(&com, &mailbox, number, page.data(), page.size()))
        {
          std::fprintf(stderr, "Device #%02u: cannot read page %u\n", board.position, number);
          ok = false;
          break;
        }
        if (pass == 0)
        {
          board.pages[number] = page;
        }
        else if (board.pages[number] != page)
        {
          std::fprintf(stderr, "Device #%02u: page %u was different when read again\n", board.position, number);
          ok = false;
          break;
        }
      }
    }
    // readEepromPage zeroes the buffer before it reads; an erased page is 0xFF.
    for (const auto &entry : board.pages)
    {
      if (ok && std::all_of(entry.second.begin(), entry.second.end(), [](uint8_t b) { return b == 0; }))
      {
        std::fprintf(stderr, "Device #%02u: page %u is all zeros, it was probably not read\n", board.position,
                     entry.first);
        ok = false;
      }
    }

    if (ok)
    {
      const std::string name = motorconf::actuatorName(board);
      std::printf("  #%02u %s serial %u: %s\n", board.position, motorconf::boardName(board.product_code).c_str(),
                  board.serial, name.empty() ? "(actuator info has an invalid CRC)" : name.c_str());
      boards.push_back(board);
    }
    all_ok = all_ok && ok;
  }
  return all_ok;
}

/// Returns false if nothing could be read; a partly read chain gives an incomplete dump.
bool readChain(const std::string &interface, motorconf::Dump &dump)
{
  struct netif *ni = init_ec(interface.c_str());
  if (ni == nullptr)
  {
    std::fprintf(stderr, "Cannot open %s. Start it with: ros2 run --prefix pr2-rt ...\n", interface.c_str());
    return false;
  }
  EtherCAT_DataLinkLayer::instance()->attach(ni);

  dump.complete = true;
  // The devices own the sync manager and FMMU configurations that the slave handlers use.
  std::vector<std::unique_ptr<EthercatDevice>> devices;
  std::vector<EtherCAT_SlaveHandler *> handlers;
  const unsigned num_slaves = EtherCAT_AL::instance()->get_num_slaves();
  EtherCAT_Master *em = EtherCAT_Master::instance();
  std::printf("%u devices on %s\n", num_slaves, interface.c_str());
  if (num_slaves == 0)
  {
    dump.complete = false;
  }

  int start_address = 0x00010000;
  for (unsigned slave = 0; slave < num_slaves; ++slave)
  {
    EtherCAT_SlaveHandler *sh = em->get_slave_handler(EC_FixedStationAddress(slave + 1));
    if (sh == nullptr || sh->get_product_code() == READ_FAILED || sh->get_revision() == READ_FAILED ||
        sh->get_serial() == READ_FAILED)
    {
      std::fprintf(stderr, "Device #%02u: cannot identify it\n", slave);
      dump.complete = false;
      continue;
    }
    const uint32_t product_code = sh->get_product_code();
    std::unique_ptr<EthercatDevice> device = createDevice(product_code);
    if (!device)
    {
      const bool known = product_code == uint32_t(EK1122::PRODUCT_CODE) || product_code == uint32_t(WG014::PRODUCT_CODE);
      std::printf("  #%02u product %u: %s\n", slave, product_code,
                  known ? "no motor configuration, skipped" : "UNKNOWN device, skipped");
      dump.complete = dump.complete && known;
      continue;
    }
    device->construct(sh, start_address);
    devices.push_back(std::move(device));
    if (!sh->to_state(EC_PREOP_STATE) || !sh->to_state(EC_SAFEOP_STATE))
    {
      std::fprintf(stderr, "Device #%02u: cannot go to SAFEOP\n", slave);
      dump.complete = false;
      continue;
    }
    handlers.push_back(sh);
  }

  if (!readBoards(handlers, dump.boards))
  {
    dump.complete = false;
  }

  for (EtherCAT_SlaveHandler *sh : handlers)
  {
    if (!sh->to_state(EC_PREOP_STATE))
    {
      std::fprintf(stderr, "WARNING: device #%02u did not go back to PREOP\n", unsigned(sh->get_ring_position()));
    }
  }
  close_socket(ni);
  return !dump.boards.empty();
}

int dumpBoards(const std::string &interface, const std::string &directory)
{
  // Before anything else: the scan would disturb a running driver.
  ethercat_hardware::InterfaceLock lock;
  if (lock.acquire(interface) != ethercat_hardware::InterfaceLock::Result::ACQUIRED)
  {
    std::fprintf(stderr, "%s\n", lock.error().c_str());
    return FAILED;
  }
  if (!interfaceReady(interface))
  {
    return FAILED;
  }
  // Only into a new directory, so an earlier backup cannot be overwritten.
  if (mkdir(directory.c_str(), 0755) != 0)
  {
    std::fprintf(stderr, "Cannot create the directory %s: %s\n", directory.c_str(), std::strerror(errno));
    return FAILED;
  }

  motorconf::Dump dump;
  if (!readChain(interface, dump))
  {
    std::fprintf(stderr, "No boards were read, nothing was saved\n");
    rmdir(directory.c_str());
    return FAILED;
  }
  std::string error;
  motorconf::Dump saved;
  if (!motorconf::saveDump(directory, dump, error) || !motorconf::loadDump(directory, saved, error))
  {
    std::fprintf(stderr, "The dump was not saved correctly: %s\n", error.c_str());
    return FAILED;
  }
  std::printf("Saved %zu boards to %s\n", dump.boards.size(), directory.c_str());
  if (!dump.complete)
  {
    std::fprintf(stderr, "The dump is INCOMPLETE, see the messages above. Do not rely on it as a backup.\n");
    return FAILED;
  }
  return OK;
}

int compareDump(const std::string &directory, const std::string &actuators_file)
{
  motorconf::Config config;
  motorconf::Dump dump;
  std::string error;
  if (!motorconf::loadConfig(actuators_file, config, error) || !motorconf::loadDump(directory, dump, error))
  {
    std::fprintf(stderr, "%s\n", error.c_str());
    return FAILED;
  }
  std::printf("Comparing %s with %s\n", directory.c_str(), actuators_file.c_str());

  size_t different = 0;
  for (const motorconf::Board &board : dump.boards)
  {
    const std::string name = motorconf::actuatorName(board);
    const std::vector<std::string> lines = motorconf::compareBoard(board, config);
    std::printf("#%02u %s serial %u %s: %s\n", board.position, motorconf::boardName(board.product_code).c_str(),
                board.serial, name.empty() ? "(no valid name)" : name.c_str(), lines.empty() ? "same" : "DIFFERENT");
    for (const std::string &line : lines)
    {
      std::printf("    %s\n", line.c_str());
    }
    different += lines.empty() ? 0 : 1;
  }
  const std::vector<std::string> duplicates = motorconf::duplicateNames(dump);
  for (const std::string &name : duplicates)
  {
    std::printf("DUPLICATE name on more than one board: %s\n", name.c_str());
  }
  std::printf("%zu of %zu boards are different from actuators.conf\n", different, dump.boards.size());
  if (!dump.complete || dump.boards.empty())
  {
    std::fprintf(stderr, "The dump is INCOMPLETE: not every board was read\n");
    return FAILED;
  }
  return different == 0 && duplicates.empty() ? OK : DIFFERENT;
}

}  // namespace

int main(int argc, char **argv)
{
  std::string interface = "ecat0";
  std::string dump_directory, compare_directory, actuators_file;

  static struct option long_options[] = {
    {"dump", required_argument, nullptr, 'D'},
    {"compare", required_argument, nullptr, 'C'},
    {"interface", required_argument, nullptr, 'i'},
    {"actuators", required_argument, nullptr, 'a'},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0}};
  int c;
  while ((c = getopt_long(argc, argv, "D:C:i:a:h", long_options, nullptr)) != -1)
  {
    switch (c)
    {
      case 'D': dump_directory = optarg; break;
      case 'C': compare_directory = optarg; break;
      case 'i': interface = optarg; break;
      case 'a': actuators_file = optarg; break;
      default: usage(argv[0]); return c == 'h' ? OK : FAILED;
    }
  }
  if (optind < argc || dump_directory.empty() == compare_directory.empty())
  {
    usage(argv[0]);
    return FAILED;
  }

  signal(SIGINT, onSignal);
  signal(SIGTERM, onSignal);

  if (!dump_directory.empty())
  {
    return dumpBoards(interface, dump_directory);
  }
  if (actuators_file.empty())
  {
    try
    {
      actuators_file = ament_index_cpp::get_package_share_directory("ethercat_hardware") + "/actuators.conf";
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "Cannot find the installed actuators.conf, use -a: %s\n", e.what());
      return FAILED;
    }
  }
  return compareDump(compare_directory, actuators_file);
}
