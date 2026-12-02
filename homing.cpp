#include <array>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <functional>
#include <yaml-cpp/yaml.h>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/robot.h>

#include "examples_common.h"


void homeArmAndGripper(
    const std::string& ip,
    const std::string& role,
    bool& success) {

  try {
    franka::Robot robot(ip);
    franka::Gripper gripper(ip);

    setDefaultBehavior(robot);

    std::array<double, 7> q_home = {{
        0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4
    }};

    MotionGenerator motion_generator(0.1, q_home);

    std::cout << "[" << role
              << "] Moving arm to home pose..."
              << std::endl;

    robot.control(motion_generator);

    // 2. Home the gripper
    std::cout << "[" << role
              << "] Homing gripper..."
              << std::endl;

    if (!gripper.homing()) {
      std::cerr << "[" << role
                << "] Gripper homing failed!"
                << std::endl;

      success = false;
      return;
    }

    if (role == "Leader") {
      franka::GripperState g_state = gripper.readOnce();
      gripper.move(g_state.max_width, 0.05);
    }

    std::cout << "[" << role
              << "] Homing complete."
              << std::endl;

    success = true;

  } catch (const franka::Exception& e) {

    std::cerr << "[" << role
              << "] Franka exception: "
              << e.what()
              << std::endl;

    success = false;

  } catch (const std::exception& e) {

    std::cerr << "[" << role
              << "] Exception: "
              << e.what()
              << std::endl;

    success = false;
  }
}


int main(int argc, char** argv) {

  try {
    YAML::Node config = YAML::LoadFile("teleop_config.yml");

    std::string leader_ip = config["leader"]["robot"].as<std::string>();

    std::string follower_ip = config["follower"]["robot"].as<std::string>();

    bool leader_ok = false;
    bool follower_ok = false;

    std::thread leader_thread(
        homeArmAndGripper,
        leader_ip,
        "Leader",
        std::ref(leader_ok)
    );

    std::thread follower_thread(
        homeArmAndGripper,
        follower_ip,
        "Follower",
        std::ref(follower_ok)
    );

    leader_thread.join();
    follower_thread.join();


    if (!leader_ok || !follower_ok) {

      std::cerr
          << "Homing failed on one or both robots. "
          << "Aborting teleop."
          << std::endl;

      return -1;
    }

    std::cout << "Both robots successfully homed."
              << std::endl;

    return 0;

  } catch (const YAML::Exception& e) {

    std::cerr << "Configuration error: "
              << e.what()
              << std::endl;

    return -1;
  }
}