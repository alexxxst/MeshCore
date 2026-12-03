#include <gtest/gtest.h>
#include <helpers/BleLinkParams.h>

TEST(BleLinkParams, ConvertsAdvertisingAndConnectionMilliseconds) {
  EXPECT_EQ(320, bleIntervalUnits(200, BLE_ADV_UNIT_MS)); // 200 ms advertising
  EXPECT_EQ(80, bleIntervalUnits(100, BLE_CONN_UNIT_MS)); // 100 ms idle connection
  EXPECT_EQ(24, bleIntervalUnits(30, BLE_CONN_UNIT_MS));  // 30 ms active connection
  EXPECT_EQ(12, bleIntervalUnits(15, BLE_CONN_UNIT_MS));  // iOS max-min window
}

TEST(BleLinkParams, ClampsToBleMinimumAndKeepsZero) {
  EXPECT_EQ(BLE_MIN_INTERVAL_UNITS, bleIntervalUnits(1, BLE_CONN_UNIT_MS));
  EXPECT_EQ(0, bleIntervalUnits(0, BLE_CONN_UNIT_MS));
}

TEST(BleLinkParams, ConnectionTimeoutStaysInsideAppleWindow) {
  EXPECT_EQ(400, bleConnTimeoutUnits(12, 0));  // 4 s floor
  EXPECT_EQ(400, bleConnTimeoutUnits(92, 2));  // idle profile, still 4 s
  EXPECT_EQ(468, bleConnTimeoutUnits(300, 4)); // scaled value inside the window
  EXPECT_EQ(600, bleConnTimeoutUnits(800, 4)); // 6 s ceiling
}

TEST(BleLinkProfile, StartsIdleAndPromotesOnAppBurst) {
  BleLinkProfile profile;

  profile.reset(1000, false);
  EXPECT_FALSE(profile.fast());

  profile.onWrite(1000);
  profile.onWrite(1100);
  EXPECT_FALSE(profile.fast());

  profile.onWrite(1200);
  EXPECT_TRUE(profile.fast());
}

TEST(BleLinkProfile, DropsToIdleAfterQuietPeriod) {
  BleLinkProfile profile;
  profile.reset(1000, true);
  ASSERT_TRUE(profile.fast());

  EXPECT_FALSE(profile.poll(6000, 5000)); // exactly 5 s is still active
  EXPECT_TRUE(profile.fast());

  EXPECT_TRUE(profile.poll(6001, 5000)); // more than 5 s of silence
  EXPECT_FALSE(profile.fast());
}

TEST(BleLinkProfile, IgnoresFramesSpreadBeyondBurstWindow) {
  BleLinkProfile profile;
  profile.reset(0, false);

  profile.onWrite(0);
  profile.poll(2001, 5000); // first frame expired
  EXPECT_FALSE(profile.fast());

  profile.onWrite(2100);
  profile.poll(4102, 5000); // second frame expired
  EXPECT_FALSE(profile.fast());

  profile.onWrite(4200);
  profile.poll(6203, 5000); // third frame expired
  EXPECT_FALSE(profile.fast());
}

TEST(BleLinkProfile, RequiresThreeFreshFramesAfterIdle) {
  BleLinkProfile profile;
  profile.reset(0, true);
  ASSERT_TRUE(profile.fast());

  profile.onWrite(100);
  EXPECT_FALSE(profile.poll(5000, 5000)); // still within 5 s of the write
  EXPECT_TRUE(profile.fast());

  EXPECT_TRUE(profile.poll(5101, 5000)); // quiet period passed
  ASSERT_FALSE(profile.fast());

  profile.onWrite(6000);
  profile.onWrite(6100);
  EXPECT_FALSE(profile.fast());

  profile.onWrite(6200);
  EXPECT_TRUE(profile.fast());
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
