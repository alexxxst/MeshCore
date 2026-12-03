#include <gtest/gtest.h>
#include <helpers/BleLinkParams.h>

TEST(BleLinkParams, ConvertsAdvertisingAndConnectionMilliseconds) {
  EXPECT_EQ(320, bleAdvIntervalUnits(200));               // 200 ms advertising
  EXPECT_EQ(80, bleIntervalUnits(100, BLE_CONN_UNIT_MS)); // 100 ms idle connection
  EXPECT_EQ(24, bleIntervalUnits(30, BLE_CONN_UNIT_MS));  // 30 ms active connection
  EXPECT_EQ(12, bleIntervalUnits(15, BLE_CONN_UNIT_MS));  // iOS max-min window
}

TEST(BleLinkParams, ClampsToBleMinimumAndKeepsZero) {
  EXPECT_EQ(BLE_MIN_INTERVAL_UNITS, bleIntervalUnits(1, BLE_CONN_UNIT_MS));
  EXPECT_EQ(0, bleIntervalUnits(0, BLE_CONN_UNIT_MS));

  // Advertising has a higher legal floor (20 ms) than connections.
  EXPECT_EQ(BLE_MIN_ADV_INTERVAL_UNITS, bleAdvIntervalUnits(1));
  EXPECT_EQ(0, bleAdvIntervalUnits(0));
}

TEST(BleLinkParams, RoundsHalfUnitUp) {
  EXPECT_EQ(13, bleIntervalUnits(50, 4.0f)); // 12.5 units, rounded up
}

TEST(BleLinkParams, ConnectionTimeoutStaysInsideAppleWindow) {
  EXPECT_EQ(400, bleConnTimeoutUnits(12, 0));  // 4 s floor
  EXPECT_EQ(400, bleConnTimeoutUnits(92, 2));  // idle profile, still 4 s
  EXPECT_EQ(468, bleConnTimeoutUnits(300, 4)); // scaled value inside the window
  EXPECT_EQ(600, bleConnTimeoutUnits(800, 4)); // 6 s ceiling
}

TEST(BleLinkProfile, StartsIdleAndPromotesOnBurst) {
  BleLinkProfile profile;

  profile.reset(1000, false);
  EXPECT_FALSE(profile.fast());

  profile.noteActivity(1000);
  profile.noteActivity(1100);
  EXPECT_FALSE(profile.fast());

  profile.noteActivity(1200);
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

TEST(BleLinkProfile, ReportsProfileChangeOnlyOnce) {
  BleLinkProfile profile;
  profile.reset(0, true);

  EXPECT_TRUE(profile.poll(6000, 5000));
  EXPECT_FALSE(profile.fast());
  EXPECT_FALSE(profile.poll(7000, 5000));
}

TEST(BleLinkProfile, IgnoresFramesSpreadBeyondBurstWindow) {
  BleLinkProfile profile;
  profile.reset(0, false);

  profile.noteActivity(0);
  profile.noteActivity(2100); // more than 2 s after the first frame
  profile.noteActivity(4200); // more than 2 s after the restart
  EXPECT_FALSE(profile.fast());
}

TEST(BleLinkProfile, MeasuresBurstWindowFromFirstFrame) {
  BleLinkProfile profile;
  profile.reset(0, false);

  profile.noteActivity(0);
  profile.noteActivity(1900); // each gap is under 2 s...
  EXPECT_FALSE(profile.fast());

  profile.noteActivity(3800); // ...but the burst spans 3.8 s
  EXPECT_FALSE(profile.fast());
}

TEST(BleLinkProfile, RequiresThreeFreshFramesAfterIdle) {
  BleLinkProfile profile;
  profile.reset(0, true);
  ASSERT_TRUE(profile.fast());

  profile.noteActivity(100);
  EXPECT_FALSE(profile.poll(5000, 5000)); // still within 5 s of the write
  EXPECT_TRUE(profile.fast());

  EXPECT_TRUE(profile.poll(5101, 5000)); // quiet period passed
  ASSERT_FALSE(profile.fast());

  profile.noteActivity(6000);
  profile.noteActivity(6100);
  EXPECT_FALSE(profile.fast());

  profile.noteActivity(6200);
  EXPECT_TRUE(profile.fast());
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
