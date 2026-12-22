/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2024, Jinfeng Wang
 * All rights reserved.
 *******************************************************************************/

#pragma once

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace rm_hardware_interface
{
inline bool parseCanId(const std::string & text, int & out_id)
{
  if (text.empty()) {
    return false;
  }
  errno = 0;
  char * end = nullptr;
  const long val = std::strtol(text.c_str(), &end, 0);
  if (errno != 0 || end == text.c_str() || *end != '\0' || val < 0 || val > 0x1FFFFFFF) {
    return false;
  }
  out_id = static_cast<int>(val);
  return true;
}

inline bool parseDoubleParam(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & key,
  double default_val,
  double & out_val)
{
  auto it = params.find(key);
  if (it == params.end()) {
    out_val = default_val;
    return true;
  }
  errno = 0;
  char * end = nullptr;
  const double val = std::strtod(it->second.c_str(), &end);
  if (errno != 0 || end == it->second.c_str() || *end != '\0' || !std::isfinite(val)) {
    return false;
  }
  out_val = val;
  return true;
}

inline bool parseIntParam(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & key,
  int default_val,
  int & out_val)
{
  auto it = params.find(key);
  if (it == params.end()) {
    out_val = default_val;
    return true;
  }
  errno = 0;
  char * end = nullptr;
  const long val = std::strtol(it->second.c_str(), &end, 0);
  if (errno != 0 || end == it->second.c_str() || *end != '\0') {
    return false;
  }
  out_val = static_cast<int>(val);
  return true;
}

inline bool parseBoolParam(
  const std::unordered_map<std::string, std::string> & params,
  const std::string & key,
  bool default_val)
{
  auto it = params.find(key);
  if (it == params.end()) {
    return default_val;
  }
  const std::string & v = it->second;
  return (v == "true" || v == "True" || v == "1" || v == "yes");
}

inline std::vector<std::string> splitCsv(const std::string & text)
{
  std::vector<std::string> tokens;
  std::stringstream ss(text);
  std::string item;
  while (std::getline(ss, item, ',')) {
    const size_t start = item.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) {
      continue;
    }
    const size_t end = item.find_last_not_of(" \t\r\n");
    tokens.push_back(item.substr(start, end - start + 1));
  }
  return tokens;
}

struct ActuatorSpec
{
  std::string name;
  std::string bus;
  int can_id{0};
  std::string type;
  double lp_cutoff_frequency{-1.0};
  double offset{0.0};
  bool need_calibration{false};
};

struct ImuSpec
{
  std::string name;
  std::string frame_id;
  std::string bus;
  int can_id{0};
  double angular_vel_coeff{0.0010652644};
  double accel_coeff{0.0017944335};
  double temp_coeff{0.125};
  double temp_offset{23.0};
  double gain_acc{0.0003};
  double bias_alpha{0.01};
  bool do_bias_estimation{false};
  bool do_adaptive_gain{true};
};

struct TofSpec
{
  std::string name;
  std::string bus;
  int can_id{0};
};

struct GpioSpec
{
  std::string name;
  int pin{0};
  bool is_output{false};
};

inline bool parseActuatorSpec(
  const std::string & name,
  const std::unordered_map<std::string, std::string> & params,
  ActuatorSpec & out,
  std::string & err)
{
  out = ActuatorSpec{};
  out.name = name;

  auto bus_it = params.find("bus");
  if (bus_it == params.end() || bus_it->second.empty()) {
    err = "Joint '" + name + "' missing required parameter 'bus'";
    return false;
  }
  out.bus = bus_it->second;

  auto id_it = params.find("can_id");
  if (id_it == params.end()) {
    id_it = params.find("id");
  }
  if (id_it == params.end() || !parseCanId(id_it->second, out.can_id)) {
    err = "Joint '" + name + "' missing or invalid 'can_id'/'id' parameter";
    return false;
  }

  auto type_it = params.find("actuator_type");
  if (type_it == params.end()) {
    type_it = params.find("type");
  }
  if (type_it == params.end() || type_it->second.empty()) {
    err = "Joint '" + name + "' missing required parameter 'actuator_type'/'type'";
    return false;
  }
  out.type = type_it->second;

  if (!parseDoubleParam(params, "lp_cutoff_frequency", -1.0, out.lp_cutoff_frequency)) {
    err = "Joint '" + name + "' has invalid 'lp_cutoff_frequency'";
    return false;
  }
  if (!parseDoubleParam(params, "offset", 0.0, out.offset)) {
    err = "Joint '" + name + "' has invalid 'offset'";
    return false;
  }
  out.need_calibration = parseBoolParam(params, "need_calibration", false);
  return true;
}

inline bool parseImuSpec(
  const std::string & name,
  const std::unordered_map<std::string, std::string> & params,
  ImuSpec & out,
  std::string & err)
{
  out = ImuSpec{};
  out.name = name;

  auto frame_it = params.find("frame_id");
  out.frame_id = (frame_it != params.end() && !frame_it->second.empty()) ? frame_it->second : name;

  auto bus_it = params.find("bus");
  if (bus_it == params.end() || bus_it->second.empty()) {
    err = "IMU '" + name + "' missing required parameter 'bus'";
    return false;
  }
  out.bus = bus_it->second;

  auto id_it = params.find("can_id");
  if (id_it == params.end()) {
    id_it = params.find("id");
  }
  if (id_it == params.end() || !parseCanId(id_it->second, out.can_id)) {
    err = "IMU '" + name + "' missing or invalid 'can_id'/'id'";
    return false;
  }

  if (!parseDoubleParam(params, "angular_vel_coeff", 0.0010652644, out.angular_vel_coeff) ||
    !parseDoubleParam(params, "accel_coeff", 0.0017944335, out.accel_coeff) ||
    !parseDoubleParam(params, "temp_coeff", 0.125, out.temp_coeff) ||
    !parseDoubleParam(params, "temp_offset", 23.0, out.temp_offset) ||
    !parseDoubleParam(params, "gain_acc", 0.0003, out.gain_acc) ||
    !parseDoubleParam(params, "bias_alpha", 0.01, out.bias_alpha))
  {
    err = "IMU '" + name + "' has invalid numeric parameter";
    return false;
  }
  out.do_bias_estimation = parseBoolParam(params, "do_bias_estimation", false);
  out.do_adaptive_gain = parseBoolParam(params, "do_adaptive_gain", true);
  return true;
}

inline bool parseTofSpec(
  const std::string & name,
  const std::unordered_map<std::string, std::string> & params,
  TofSpec & out,
  std::string & err)
{
  out = TofSpec{};
  out.name = name;

  auto bus_it = params.find("bus");
  if (bus_it == params.end() || bus_it->second.empty()) {
    err = "ToF '" + name + "' missing required parameter 'bus'";
    return false;
  }
  out.bus = bus_it->second;

  auto id_it = params.find("can_id");
  if (id_it == params.end()) {
    id_it = params.find("id");
  }
  if (id_it == params.end() || !parseCanId(id_it->second, out.can_id)) {
    err = "ToF '" + name + "' missing or invalid 'can_id'/'id'";
    return false;
  }
  return true;
}

inline bool parseGpioSpec(
  const std::string & name,
  const std::unordered_map<std::string, std::string> & params,
  GpioSpec & out,
  std::string & err)
{
  out = GpioSpec{};
  out.name = name;

  auto pin_it = params.find("pin");
  if (pin_it == params.end() || !parseIntParam(params, "pin", -1, out.pin) || out.pin < 0) {
    err = "GPIO '" + name + "' missing or invalid 'pin' parameter";
    return false;
  }

  auto dir_it = params.find("direction");
  if (dir_it == params.end() || (dir_it->second != "in" && dir_it->second != "out")) {
    err = "GPIO '" + name + "' missing or invalid 'direction' (expected 'in' or 'out')";
    return false;
  }
  out.is_output = (dir_it->second == "out");
  return true;
}

inline bool isActuatorHalted(
  double age_sec,
  uint8_t temp_c,
  double timeout_sec = 0.1,
  uint8_t max_temp_c = 99)
{
  return (age_sec > timeout_sec) || (temp_c > max_temp_c);
}

}  // namespace rm_hardware_interface
