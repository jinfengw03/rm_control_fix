// Copyright (c) 2024, Jinfeng Wang
// Copyright (c) 2024, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>

#include <string>

#include "hardware_interface/resource_manager.hpp"
#include "ros2_control_test_assets/components_urdfs.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

class TestRMHardwareInterface : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rm_hardware_interface_mock_ =
      R"(
        <ros2_control name="RMHardwareInterfaceMock" type="system">
          <hardware>
            <plugin>rm_hardware_interface/RMHardwareInterface</plugin>
            <param name="mock_mode">true</param>
          </hardware>
          <joint name="joint1">
            <command_interface name="effort"/>
            <state_interface name="position"/>
            <state_interface name="velocity"/>
            <state_interface name="effort"/>
            <param name="bus">can0</param>
            <param name="can_id">0x201</param>
            <param name="actuator_type">rm_3508</param>
          </joint>
          <joint name="joint2">
            <command_interface name="effort"/>
            <state_interface name="position"/>
            <state_interface name="velocity"/>
            <state_interface name="effort"/>
            <param name="bus">can0</param>
            <param name="can_id">0x202</param>
            <param name="actuator_type">rm_6020</param>
          </joint>
          <sensor name="gimbal_imu">
            <state_interface name="orientation.x"/>
            <state_interface name="orientation.y"/>
            <state_interface name="orientation.z"/>
            <state_interface name="orientation.w"/>
            <state_interface name="angular_velocity.x"/>
            <state_interface name="angular_velocity.y"/>
            <state_interface name="angular_velocity.z"/>
            <state_interface name="linear_acceleration.x"/>
            <state_interface name="linear_acceleration.y"/>
            <state_interface name="linear_acceleration.z"/>
            <state_interface name="temperature"/>
            <param name="sensor_type">imu</param>
            <param name="bus">can1</param>
            <param name="can_id">0x300</param>
          </sensor>
          <sensor name="front_tof">
            <state_interface name="distance"/>
            <state_interface name="strength"/>
            <param name="sensor_type">tof</param>
            <param name="bus">can1</param>
            <param name="can_id">0x280</param>
          </sensor>
          <gpio name="front_lamp">
            <command_interface name="command"/>
            <state_interface name="state"/>
            <param name="pin">245</param>
            <param name="direction">out</param>
          </gpio>
        </ros2_control>
    )";
  }

  std::string rm_hardware_interface_mock_;
};

TEST_F(TestRMHardwareInterface, load_rm_hardware_interface_mock)
{
  auto urdf = ros2_control_test_assets::urdf_head + rm_hardware_interface_mock_ +
    ros2_control_test_assets::urdf_tail;
  ASSERT_NO_THROW(hardware_interface::ResourceManager rm(urdf));
}
