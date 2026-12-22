#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "rm_hw/hardware_interface/gpio_sysfs.hpp"

namespace fs = std::filesystem;

namespace
{
std::string readAll(const fs::path & p)
{
  std::ifstream ifs(p);
  return std::string(
    (std::istreambuf_iterator<char>(ifs)),
    std::istreambuf_iterator<char>());
}
}  // namespace

int main()
{
  const fs::path tmp_root = fs::temp_directory_path() / "rm_control_fix_gpio_test";
  fs::remove_all(tmp_root);
  const fs::path pin_dir = tmp_root / "gpio245";
  fs::create_directories(pin_dir);
  {
    std::ofstream(pin_dir / "direction") << "";
    std::ofstream(pin_dir / "value") << "0";
  }

  // Direction write
  assert(rm_hw::setSysfsGpioDirection(245, rm_hw::GpioType::OUTPUT, tmp_root.string()));
  assert(readAll(pin_dir / "direction") == "out");
  assert(rm_hw::setSysfsGpioDirection(245, rm_hw::GpioType::INPUT, tmp_root.string()));
  assert(readAll(pin_dir / "direction") == "in");

  // Value write (regression test for *gpio.value vs gpio.value pointer bug)
  assert(rm_hw::writeSysfsGpioValue(245, true, tmp_root.string()));
  assert(readAll(pin_dir / "value") == "1");
  bool val = false;
  assert(rm_hw::readSysfsGpioValue(245, val, tmp_root.string()));
  assert(val == true);

  assert(rm_hw::writeSysfsGpioValue(245, false, tmp_root.string()));
  assert(readAll(pin_dir / "value") == "0");
  assert(rm_hw::readSysfsGpioValue(245, val, tmp_root.string()));
  assert(val == false);

  // Non-existent pin fails cleanly without crashing or closing fd=-1
  assert(!rm_hw::setSysfsGpioDirection(999, rm_hw::GpioType::INPUT, tmp_root.string()));
  assert(!rm_hw::readSysfsGpioValue(999, val, tmp_root.string()));
  assert(!rm_hw::writeSysfsGpioValue(999, true, tmp_root.string()));

  fs::remove_all(tmp_root);
  std::cout << "test_gpio_sysfs PASSED\n";
  return 0;
}
