#include <array>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/robot.h>
#include "examples_common.h" // Provides MotionGenerator & setDefaultBehavior
 
void homeArmAndGripper(const std::string& ip, const std::string& role, bool& success) {
  try {
    franka::Robot robot(ip);
    franka::Gripper gripper(ip);
 
    setDefaultBehavior(robot);
 
    // 1. Move arm to the standard neutral home pose
    std::array<double, 7> q_home = {{0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}};
    MotionGenerator motion_generator(0.2, q_home);
    std::cout << "[" << role << "] Moving arm to home pose..." << std::endl;
    robot.control(motion_generator);
 
    // 2. Home the gripper (calibrates max_width)
    std::cout << "[" << role << "] Homing gripper..." << std::endl;
    if (!gripper.homing()) {
      std::cerr << "[" << role << "] Gripper homing failed!" << std::endl;
      success = false;
      return;
    }
 
    if (role == "Leader") {
      franka::GripperState g_state = gripper.readOnce();
      gripper.move(g_state.max_width, 0.05);
    }
 
    std::cout << "[" << role << "] Homing complete." << std::endl;
    success = true;
 
  } catch (const franka::Exception& e) {
    std::cerr << "[" << role << "] Franka exception: " << e.what() << std::endl;
    success = false;
  }
}
 
int main(int argc, char** argv) {
  if (argc != 1) {
    std::cerr << "Usage: " << argv[0] << " <leader-ip> <follower-ip>" << std::endl;
    return -1;
  }
 
  bool leader_ok = false;
  bool follower_ok = false;
 
  // Run both homing sequences concurrently
  std::thread leader_thread(homeArmAndGripper, "172.22.2.29", "Leader", std::ref(leader_ok));
  std::thread follower_thread(homeArmAndGripper, "172.22.2.30", "Follower", std::ref(follower_ok));
 
  leader_thread.join();
  follower_thread.join();
 
  if (!leader_ok || !follower_ok) {
    std::cerr << "Homing failed on one or both robots. Aborting teleop." << std::endl;
    return -1;
  }
 
  return 0;
}