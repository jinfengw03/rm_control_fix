#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include <unordered_map>

#include "rm_hardware_interface/config_parser.hpp"

int main()
{
  using namespace rm_hardware_interface;

  int id = 0;
  assert(parseCanId("0x201", id) && id == 0x201);
  assert(parseCanId("514", id) && id == 514);
  assert(!parseCanId("", id));
  assert(!parseCanId("not_a_number", id));
  assert(!parseCanId("-5", id));

  const auto buses = splitCsv("can0, can1 ,can2");
  assert(buses.size() == 3 && buses[0] == "can0" && buses[1] == "can1" && buses[2] == "can2");

  // Actuator spec
  ActuatorSpec act{};
  std::string err;
  std::unordered_map<std::string, std::string> act_params = {
    {"bus", "can0"},
    {"can_id", "0x205"},
    {"actuator_type", "rm_6020"},
    {"lp_cutoff_frequency", "120.5"},
    {"offset", "-0.25"},
    {"need_calibration", "true"},
  };
  assert(parseActuatorSpec("yaw_joint", act_params, act, err));
  assert(act.bus == "can0" && act.can_id == 0x205 && act.type == "rm_6020");
  assert(std::fabs(act.lp_cutoff_frequency - 120.5) < 1e-6);
  assert(std::fabs(act.offset + 0.25) < 1e-6);
  assert(act.need_calibration);

  act_params.erase("bus");
  assert(!parseActuatorSpec("bad_joint", act_params, act, err));

  // IMU spec
  ImuSpec imu{};
  std::unordered_map<std::string, std::string> imu_params = {
    {"bus", "can1"}, {"id", "0x300"}, {"do_bias_estimation", "true"}};
  assert(parseImuSpec("gimbal_imu", imu_params, imu, err));
  assert(imu.frame_id == "gimbal_imu" && imu.can_id == 0x300 && imu.do_bias_estimation);

  // ToF spec
  TofSpec tof{};
  std::unordered_map<std::string, std::string> tof_params = {{"bus", "can1"}, {"can_id", "0x280"}};
  assert(parseTofSpec("front_tof", tof_params, tof, err));
  assert(tof.can_id == 0x280);

  // GPIO spec
  GpioSpec gpio{};
  std::unordered_map<std::string, std::string> gpio_params = {{"pin", "245"}, {"direction", "out"}};
  assert(parseGpioSpec("front_lamp", gpio_params, gpio, err));
  assert(gpio.pin == 245 && gpio.is_output);
  gpio_params["direction"] = "sideways";
  assert(!parseGpioSpec("bad_gpio", gpio_params, gpio, err));

  // Halt logic
  assert(!isActuatorHalted(0.05, 50));
  assert(isActuatorHalted(0.15, 50));
  assert(isActuatorHalted(0.01, 100));

  std::cout << "test_config_parser PASSED\n";
  return 0;
}
