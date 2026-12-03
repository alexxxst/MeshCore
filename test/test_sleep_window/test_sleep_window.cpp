#include <gtest/gtest.h>
#include <helpers/SleepWindow.h>

TEST(SleepWindow, InactiveUntilSet) {
  EXPECT_FALSE(sleepInhibitActive(1000, 0));
}

TEST(SleepWindow, ActiveUntilDeadline) {
  EXPECT_TRUE(sleepInhibitActive(1000, 2000));
  EXPECT_FALSE(sleepInhibitActive(2000, 2000)); // deadline reached
  EXPECT_FALSE(sleepInhibitActive(2001, 2000)); // deadline passed
}

TEST(SleepWindow, HandlesMillisWrap) {
  EXPECT_TRUE(sleepInhibitActive(0xFFFFFF00u, 0x00000100u));
  EXPECT_FALSE(sleepInhibitActive(0x00000100u, 0xFFFFFF00u));
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
