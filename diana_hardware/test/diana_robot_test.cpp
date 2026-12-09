#include "diana_robot_test.hpp"

#include <array>
#include <limits>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

TEST_F(DianaRobotTests, whenInitializeTorqueInterfaceCalled_thenStartTorqueControlCalled) {
  EXPECT_CALL(*mock_libfranka_robot, startTorqueControl()).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeTorqueInterface();
}

TEST_F(DianaRobotTests, whenInitializeJointVelocityInterfaceCalled_thenStartJointVelocityControl) {
  EXPECT_CALL(*mock_libfranka_robot, startJointVelocityControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeJointVelocityInterface();
}

TEST_F(DianaRobotTests,
       whenInitializeJointtPositionInterfaceCalled_thenStartJointPositionControl) {
  EXPECT_CALL(*mock_libfranka_robot, startJointPositionControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeJointPositionInterface();
}

TEST_F(DianaRobotTests,
       whenInitializeCartesianVelocityInterfaceCalled_thenStartCartesianVelocityControl) {
  EXPECT_CALL(*mock_libfranka_robot, startCartesianVelocityControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeCartesianVelocityInterface();
}

TEST_F(DianaRobotTests, whenInitializeCartesianPoseInterfaceCalled_thenStartCartesianPoseControl) {
  EXPECT_CALL(*mock_libfranka_robot, startCartesianPoseControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeCartesianPoseInterface();
}

TEST_F(DianaRobotTests,
       givenCartesianVelocityControlIsStarted_whenReadOnceIsCalled_expectCorrectRobotState) {
  franka::RobotState robot_state;
  franka::Duration duration;
  robot_state.q_d = std::array<double, 7>{1, 2, 3, 1, 2, 3, 1};
  auto active_control_read_return_tuple = std::make_pair(robot_state, duration);

  EXPECT_CALL(*mock_active_control, readOnce())
      .WillOnce(testing::Return(active_control_read_return_tuple));
  EXPECT_CALL(*mock_libfranka_robot, startCartesianVelocityControl(testing::_))
      .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeCartesianVelocityInterface();
  auto actual_state = robot.readOnce();
  ASSERT_EQ(robot_state.q_d, actual_state.q_d);
}

TEST_F(DianaRobotTests,
       givenCartesianPoseControlIsStarted_whenReadOnceIsCalled_expectCorrectRobotState) {
  franka::RobotState robot_state;
  franka::Duration duration;
  robot_state.q_d = std::array<double, 7>{1, 2, 3, 1, 2, 3, 1};
  auto active_control_read_return_tuple = std::make_pair(robot_state, duration);

  EXPECT_CALL(*mock_active_control, readOnce())
      .WillOnce(testing::Return(active_control_read_return_tuple));
  EXPECT_CALL(*mock_libfranka_robot, startCartesianPoseControl(testing::_))
      .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  robot.initializeCartesianPoseInterface();
  auto actual_state = robot.readOnce();
  ASSERT_EQ(robot_state.q_d, actual_state.q_d);
}

TEST_F(DianaRobotTests,
       givenJointControlIsNotStarted_whenReadOnceIsCalled_expectCorrectRobotState) {
  franka::RobotState robot_state;
  robot_state.q_d = std::array<double, 7>{1, 2, 3, 1, 2, 3, 1};

  EXPECT_CALL(*mock_libfranka_robot, readOnce()).WillOnce(testing::Return(robot_state));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);
  auto actual_state = robot.readOnce();

  ASSERT_EQ(robot_state.q_d, actual_state.q_d);
}

TEST_F(
    DianaRobotTests,
    givenCartesianVelocityControlIsStarted_whenWriteOnceIsCalled_expectActiveControlWriteOnceCalled) {
  const std::vector<double>& cartesian_velocities{1, 2, 3, 1, 2, 3};
  std::array<double, 6> cartesian_velocities_array;
  std::copy(cartesian_velocities.begin(), cartesian_velocities.end(),
            cartesian_velocities_array.begin());
  const franka::CartesianVelocities expected_cartesian_velocities(cartesian_velocities_array);

  auto expectCallFunction = [this]() {
    EXPECT_CALL(*mock_libfranka_robot, startCartesianVelocityControl(testing::_))
        .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));
  };

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::CartesianVelocities,
                    std::vector<double>>(
      &diana_hardware::Robot::initializeCartesianVelocityInterface, expectCallFunction,
      cartesian_velocities, expected_cartesian_velocities);
}

TEST_F(DianaRobotTests,
       givenCartesianPoseControlIsStart_whenWriteOnceIsCalled_expectActiveControlWriteOnceCalled) {
  const std::vector<double> cartesian_pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 2, 3, 4, 1};
  std::array<double, 16> cartesian_pose_array{};
  std::copy(cartesian_pose.begin(), cartesian_pose.end(), cartesian_pose_array.begin());
  const franka::CartesianPose expected_cartesian_pose(cartesian_pose_array);

  auto expectCallFunction = [this]() {
    EXPECT_CALL(*mock_libfranka_robot, startCartesianPoseControl(testing::_))
        .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));
  };

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::CartesianPose, std::vector<double>>(
      &diana_hardware::Robot::initializeCartesianPoseInterface, expectCallFunction, cartesian_pose,
      expected_cartesian_pose);
}

TEST_F(
    DianaRobotTests,
    givenJointPositionControlIsControlIsStarted_whenWriteOnceIsCalled_expectActiveControlWriteOnceCalled) {
  const std::vector<double> joint_positions{1, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> joint_positions_array{};
  std::copy(joint_positions.begin(), joint_positions.end(), joint_positions_array.begin());
  const franka::JointPositions expected_joint_positions(joint_positions_array);

  auto expectCallFunction = [this]() {
    EXPECT_CALL(*mock_libfranka_robot, startJointPositionControl(testing::_))
        .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));
  };

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::JointPositions,
                    std::vector<double>>(&diana_hardware::Robot::initializeJointPositionInterface,
                                         expectCallFunction, joint_positions,
                                         expected_joint_positions);
}

TEST_F(
    DianaRobotTests,
    givenJointVelocityControlIsStarted_whenWriteOnceIsCalled_expectActiveControlWriteOnceCalled) {
  const std::vector<double> joint_velocities{1, 0, 0, 0, 0, 0, 0};
  std::array<double, 7> joint_velocities_array{};
  std::copy(joint_velocities.begin(), joint_velocities.end(), joint_velocities_array.begin());
  const franka::JointVelocities expected_joint_velocities(joint_velocities_array);

  const auto expectCallFunction = [this]() {
    EXPECT_CALL(*mock_libfranka_robot, startJointVelocityControl(testing::_))
        .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));
  };

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::JointVelocities,
                    std::vector<double>>(&diana_hardware::Robot::initializeJointVelocityInterface,
                                         expectCallFunction, joint_velocities,
                                         expected_joint_velocities);
}

TEST_F(DianaRobotTests,
       givenEffortControlIsStarted_whenWriteOnceIsCalled_expectActiveControlWriteOnceCalled) {
  const std::vector<double>& joint_torques{1, 0, 0, 0, 0, 0, 0};
  // Torque rate limiter defaulted to active
  const franka::Torques expected_joint_torques{0.999999, 0, 0, 0, 0, 0, 0};

  auto expectCallFunction = [this]() {
    EXPECT_CALL(*mock_libfranka_robot, startTorqueControl())
        .WillOnce(testing::Return(testing::ByMove((std::move(mock_active_control)))));
  };

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::Torques, std::vector<double>>(
      &diana_hardware::Robot::initializeTorqueInterface, expectCallFunction, joint_torques,
      expected_joint_torques);
}

TEST_F(DianaRobotTests,
       givenControlIsNotStarted_whenWriteOnceIsCalled_expectRuntimeExceptionToBeThrown) {
  const std::array<double, 7> joint_torques{1, 0, 0, 0, 0, 0, 0};
  const std::vector<double> joint_torques_vector{joint_torques.cbegin(), joint_torques.cend()};
  const franka::Torques joint_torques_diana(joint_torques);

  const std::array<double, 6> cartesian_velocities{1, 0, 0, 0, 0, 0};
  const std::vector<double> cartesian_velocities_vector{cartesian_velocities.cbegin(),
                                                        cartesian_velocities.cend()};
  const franka::CartesianVelocities cartesian_diana_velocities(cartesian_velocities);

  const std::array<double, 16> cartesian_pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  const std::vector<double> cartesian_pose_vector{cartesian_pose.cbegin(), cartesian_pose.cend()};
  const franka::CartesianPose expected_cartesian_pose(cartesian_pose);

  const std::array<double, 2> elbow{0.0, 0.0};
  const std::vector<double> elbow_vector{elbow.cbegin(), elbow.cend()};
  const franka::CartesianPose expected_cartesian_pose_with_elbow(cartesian_pose, elbow);
  const franka::CartesianVelocities expected_cartesian_velocities_with_elbow(cartesian_velocities,
                                                                             elbow);

  EXPECT_CALL(*mock_active_control, writeOnce(joint_torques_diana)).Times(0);
  EXPECT_CALL(*mock_active_control, writeOnce(cartesian_diana_velocities)).Times(0);
  EXPECT_CALL(*mock_active_control, writeOnce(expected_cartesian_pose)).Times(0);
  EXPECT_CALL(*mock_active_control, writeOnce(expected_cartesian_velocities_with_elbow)).Times(0);
  EXPECT_CALL(*mock_active_control, writeOnce(expected_cartesian_pose_with_elbow)).Times(0);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);

  EXPECT_THROW(robot.writeOnce(joint_torques_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_velocities_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_velocities_vector, elbow_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_pose_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_pose_vector, elbow_vector), std::runtime_error);
}

// Joint 1 to 7 of every Diana arm: 5000, 3000, 3000, 2000, 2000, 2000, 2000 Nm/s, i.e. the torque
// may change by this much per 1 ms control cycle (minus the libdiana safety margin kLimitEps).
const std::array<double, 7> kMaxTorqueStepPerCycle{5.0, 3.0, 3.0, 2.0, 2.0, 2.0, 2.0};

TEST_F(DianaRobotTests,
       givenEffortControlIsStarted_whenTorqueStepExceedsTheRateLimit_expectTorqueIsRateLimited) {
  franka::RobotState robot_state;
  robot_state.tau_J_d = std::array<double, 7>{1, 1, 1, 1, 1, -1, -1};
  // Large positive and negative steps away from tau_J_d.
  const std::vector<double> joint_torques{100, 100, 100, 100, 100, -100, -100};
  std::array<double, 7> expected_torques{};
  for (size_t i = 0; i < expected_torques.size(); i++) {
    const double direction = joint_torques[i] > robot_state.tau_J_d[i] ? 1.0 : -1.0;
    expected_torques[i] = robot_state.tau_J_d[i] + direction * kMaxTorqueStepPerCycle[i];
  }

  EXPECT_CALL(*mock_active_control, readOnce())
      .WillOnce(testing::Return(std::make_pair(robot_state, franka::Duration())));
  EXPECT_CALL(*mock_active_control, writeOnce(franka::Torques(expected_torques))).Times(1);
  EXPECT_CALL(*mock_libfranka_robot, startTorqueControl())
      .WillOnce(testing::Return(testing::ByMove(std::move(mock_active_control))));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);
  robot.initializeTorqueInterface();
  robot.readOnce();
  robot.writeOnce(joint_torques);
}

TEST_F(DianaRobotTests,
       givenEffortControlIsStarted_whenTorqueStepIsWithinTheRateLimit_expectTorqueUnchanged) {
  franka::RobotState robot_state;
  robot_state.tau_J_d = std::array<double, 7>{1, 1, 1, 1, 1, 1, 1};
  const std::array<double, 7> joint_torques{5.5, -1.5, 3.5, 2.5, -0.5, 2.0, 1.0};

  EXPECT_CALL(*mock_active_control, readOnce())
      .WillOnce(testing::Return(std::make_pair(robot_state, franka::Duration())));
  EXPECT_CALL(*mock_active_control, writeOnce(franka::Torques(joint_torques))).Times(1);
  EXPECT_CALL(*mock_libfranka_robot, startTorqueControl())
      .WillOnce(testing::Return(testing::ByMove(std::move(mock_active_control))));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);
  robot.initializeTorqueInterface();
  robot.readOnce();
  robot.writeOnce(std::vector<double>(joint_torques.cbegin(), joint_torques.cend()));
}

TEST_F(DianaRobotTests,
       givenEffortControlIsStarted_whenTorqueCommandIsNaN_expectInvalidArgumentAndNothingSent) {
  std::vector<double> joint_torques{0, 0, 0, 0, 0, 0, 0};
  joint_torques[2] = std::numeric_limits<double>::quiet_NaN();

  EXPECT_CALL(*mock_active_control, writeOnce(testing::An<const franka::Torques&>())).Times(0);
  EXPECT_CALL(*mock_libfranka_robot, startTorqueControl())
      .WillOnce(testing::Return(testing::ByMove(std::move(mock_active_control))));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model), k_robot_type);
  robot.initializeTorqueInterface();

  EXPECT_THROW(robot.writeOnce(joint_torques), std::invalid_argument);
}

TEST(DianaRobotRateLimitsTest,
     givenUnsupportedRobotType_whenRobotConstructed_expectInvalidArgument) {
  EXPECT_THROW(diana_hardware::Robot(std::make_unique<MockDianaRobot>(),
                                     std::make_unique<MockModel>(), "fr3"),
               std::invalid_argument);
}

struct RateLimitsParam {
  std::string robot_type;
  franka::ArmType arm_type;
  // Nominal values from the libdiana tables, before the safety margin kLimitEps is subtracted.
  double translational_jerk;
  double joint1_jerk;
  double rotational_velocity;
};

// Prints the robot type instead of the raw bytes when a parameterized test fails.
void PrintTo(const RateLimitsParam& param, std::ostream* os) {
  *os << param.robot_type;
}

class DianaRobotRateLimitsParamTest : public ::testing::TestWithParam<RateLimitsParam> {};

TEST_P(DianaRobotRateLimitsParamTest,
       givenRobotType_whenRobotConstructed_expectRateLimitsOfThatArmType) {
  const auto& param = GetParam();
  diana_hardware::Robot robot(std::make_unique<MockDianaRobot>(), std::make_unique<MockModel>(),
                              param.robot_type);

  const franka::RateLimits& actual = robot.getRateLimits();
  const franka::RateLimits& expected = franka::rateLimitsFor(param.arm_type);

  // Every field matches the libdiana table of the arm type.
  EXPECT_EQ(actual.max_torque_rate, expected.max_torque_rate);
  EXPECT_EQ(actual.max_joint_jerk, expected.max_joint_jerk);
  EXPECT_EQ(actual.max_joint_acceleration, expected.max_joint_acceleration);
  EXPECT_EQ(actual.joint_velocity_limits_tolerance, expected.joint_velocity_limits_tolerance);
  EXPECT_DOUBLE_EQ(actual.max_translational_jerk, expected.max_translational_jerk);
  EXPECT_DOUBLE_EQ(actual.max_translational_acceleration, expected.max_translational_acceleration);
  EXPECT_DOUBLE_EQ(actual.max_translational_velocity, expected.max_translational_velocity);
  EXPECT_DOUBLE_EQ(actual.max_rotational_jerk, expected.max_rotational_jerk);
  EXPECT_DOUBLE_EQ(actual.max_rotational_acceleration, expected.max_rotational_acceleration);
  EXPECT_DOUBLE_EQ(actual.max_rotational_velocity, expected.max_rotational_velocity);
  EXPECT_DOUBLE_EQ(actual.max_elbow_jerk, expected.max_elbow_jerk);
  EXPECT_DOUBLE_EQ(actual.max_elbow_acceleration, expected.max_elbow_acceleration);
  EXPECT_DOUBLE_EQ(actual.max_elbow_velocity, expected.max_elbow_velocity);
  EXPECT_DOUBLE_EQ(actual.min_elbow_velocity, expected.min_elbow_velocity);

  // Spot checks of values that differ between the arm types, so that a wrong table is detected
  // even if rateLimitsFor() itself returned the wrong one.
  EXPECT_NEAR(actual.max_translational_jerk, param.translational_jerk - franka::kLimitEps, 1e-9);
  EXPECT_NEAR(actual.max_joint_jerk[0], param.joint1_jerk - franka::kLimitEps, 1e-9);
  EXPECT_NEAR(actual.max_rotational_velocity, param.rotational_velocity - franka::kLimitEps, 1e-9);
}

INSTANTIATE_TEST_SUITE_P(
    DianaArmTypes,
    DianaRobotRateLimitsParamTest,
    ::testing::Values(
        RateLimitsParam{"diana3", franka::ArmType::kDiana3, 2500.0, 4000.0, 3.14159265359},
        RateLimitsParam{"diana7", franka::ArmType::kDiana7, 3000.0, 5000.0, 3.14159265359},
        RateLimitsParam{"diana7g2", franka::ArmType::kDiana7G2, 5000.0, 5000.0, 4.188790205}),
    [](const ::testing::TestParamInfo<RateLimitsParam>& info) { return info.param.robot_type; });
