#include "diana_robot_test.hpp"

TEST_F(DianaRobotTests, whenInitializeTorqueInterfaceCalled_thenStartTorqueControlCalled) {
  EXPECT_CALL(*mock_libfranka_robot, startTorqueControl()).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  robot.initializeTorqueInterface();
}

TEST_F(DianaRobotTests, whenInitializeJointVelocityInterfaceCalled_thenStartJointVelocityControl) {
  EXPECT_CALL(*mock_libfranka_robot, startJointVelocityControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  robot.initializeJointVelocityInterface();
}

TEST_F(DianaRobotTests, whenInitializeJointtPositionInterfaceCalled_thenStartJointPositionControl) {
  EXPECT_CALL(*mock_libfranka_robot, startJointPositionControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  robot.initializeJointPositionInterface();
}

TEST_F(DianaRobotTests,
       whenInitializeCartesianVelocityInterfaceCalled_thenStartCartesianVelocityControl) {
  EXPECT_CALL(*mock_libfranka_robot, startCartesianVelocityControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  robot.initializeCartesianVelocityInterface();
}

TEST_F(DianaRobotTests, whenInitializeCartesianPoseInterfaceCalled_thenStartCartesianPoseControl) {
  EXPECT_CALL(*mock_libfranka_robot, startCartesianPoseControl(testing::_)).Times(1);

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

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

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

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

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  robot.initializeCartesianPoseInterface();
  auto actual_state = robot.readOnce();
  ASSERT_EQ(robot_state.q_d, actual_state.q_d);
}

TEST_F(DianaRobotTests,
       givenJointControlIsNotStarted_whenReadOnceIsCalled_expectCorrectRobotState) {
  franka::RobotState robot_state;
  robot_state.q_d = std::array<double, 7>{1, 2, 3, 1, 2, 3, 1};

  EXPECT_CALL(*mock_libfranka_robot, readOnce()).WillOnce(testing::Return(robot_state));

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));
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

  testReadWriteOnce<void (diana_hardware::Robot::*)(), franka::JointPositions, std::vector<double>>(
      &diana_hardware::Robot::initializeJointPositionInterface, expectCallFunction, joint_positions,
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

  diana_hardware::Robot robot(std::move(mock_libfranka_robot), std::move(mock_model));

  EXPECT_THROW(robot.writeOnce(joint_torques_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_velocities_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_velocities_vector, elbow_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_pose_vector), std::runtime_error);
  EXPECT_THROW(robot.writeOnce(cartesian_pose_vector, elbow_vector), std::runtime_error);
}

TEST(DianaArmTypeTest, rejectsUnsupportedModels) {
  for (const char* name :
       {"", "fr3", "diana", "diana7g", "Diana3", "DIANA7G2", " diana3", "diana3 "}) {
    SCOPED_TRACE(name);
    EXPECT_THROW(diana_hardware::toArmType(name), std::invalid_argument);
  }
}

TEST(DianaArmTypeTest, selectsExpectedLimitsForEachModel) {
  struct Case {
    const char* name;
    franka::ArmType arm_type;
    double translational_jerk;
    double joint1_jerk;
    double rotational_velocity;
  };

  const Case cases[] = {
      {"diana3", franka::ArmType::kDiana3, 2500.0, 4000.0, 3.14159265359},
      {"diana7", franka::ArmType::kDiana7, 3000.0, 5000.0, 3.14159265359},
      {"diana7g2", franka::ArmType::kDiana7G2, 5000.0, 5000.0, 4.188790205},
  };

  for (const auto& entry : cases) {
    SCOPED_TRACE(entry.name);
    const auto arm_type = diana_hardware::toArmType(entry.name);
    EXPECT_EQ(arm_type, entry.arm_type);

    diana_hardware::Robot robot(std::make_unique<MockDianaRobot>(), std::make_unique<MockModel>(),
                                arm_type);
    const auto& actual = robot.getRateLimits();
    const auto& expected = franka::rateLimitsFor(entry.arm_type);

    EXPECT_EQ(actual.max_torque_rate, expected.max_torque_rate);
    EXPECT_EQ(actual.max_joint_jerk, expected.max_joint_jerk);
    EXPECT_EQ(actual.max_joint_acceleration, expected.max_joint_acceleration);
    EXPECT_EQ(actual.joint_velocity_limits_tolerance, expected.joint_velocity_limits_tolerance);
    EXPECT_DOUBLE_EQ(actual.max_translational_jerk, expected.max_translational_jerk);
    EXPECT_DOUBLE_EQ(actual.max_translational_acceleration,
                     expected.max_translational_acceleration);
    EXPECT_DOUBLE_EQ(actual.max_translational_velocity, expected.max_translational_velocity);
    EXPECT_DOUBLE_EQ(actual.max_rotational_jerk, expected.max_rotational_jerk);
    EXPECT_DOUBLE_EQ(actual.max_rotational_acceleration, expected.max_rotational_acceleration);
    EXPECT_DOUBLE_EQ(actual.max_rotational_velocity, expected.max_rotational_velocity);
    EXPECT_DOUBLE_EQ(actual.max_elbow_jerk, expected.max_elbow_jerk);
    EXPECT_DOUBLE_EQ(actual.max_elbow_acceleration, expected.max_elbow_acceleration);
    EXPECT_DOUBLE_EQ(actual.max_elbow_velocity, expected.max_elbow_velocity);
    EXPECT_DOUBLE_EQ(actual.min_elbow_velocity, expected.min_elbow_velocity);

    // Independent values catch selection of the wrong model's table.
    EXPECT_NEAR(actual.max_translational_jerk, entry.translational_jerk - franka::kLimitEps, 1e-9);
    EXPECT_NEAR(actual.max_joint_jerk[0], entry.joint1_jerk - franka::kLimitEps, 1e-9);
    EXPECT_NEAR(actual.max_rotational_velocity, entry.rotational_velocity - franka::kLimitEps,
                1e-9);
  }
}