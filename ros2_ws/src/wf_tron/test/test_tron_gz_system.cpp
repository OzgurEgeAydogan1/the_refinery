#include <gtest/gtest.h>
#include "wf_tron/tron_gz_system.hpp"

using wf_tron::TronHWSim;

TEST(TronHWSimTest, ParseJointIndexBasic) {
    int motor_number = 8;

    // Call the function with test input and motor_number
    EXPECT_EQ(TronHWSim::parseJointIndex("abad_L_joint", motor_number), 0);
    EXPECT_EQ(TronHWSim::parseJointIndex("hip_R_joint", motor_number), 5);
    EXPECT_EQ(TronHWSim::parseJointIndex("knee_L_joint", motor_number), 2);
    EXPECT_EQ(TronHWSim::parseJointIndex("wheel_R_joint", motor_number), 7);
    EXPECT_EQ(TronHWSim::parseJointIndex("invalid_joint", motor_number), -1);
}
