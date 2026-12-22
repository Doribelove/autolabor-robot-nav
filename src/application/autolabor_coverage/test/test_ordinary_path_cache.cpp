#include <autolabor_coverage/ordinary_path_cache.h>
#include <gtest/gtest.h>
using namespace autolabor_coverage;
namespace {
geometry_msgs::PoseStamped pose(double x,double y=0.,double yaw=0.) {
  geometry_msgs::PoseStamped p;p.pose.position.x=x;p.pose.position.y=y;
  p.pose.orientation.z=std::sin(yaw/2);p.pose.orientation.w=std::cos(yaw/2);return p;
}
struct Fixture {
  costmap_2d::Costmap2D map{300,200,.1,-10.,-10.,0};
  std::vector<geometry_msgs::Point> footprint;
  std::vector<geometry_msgs::PoseStamped> path;
  OrdinaryPathProgress progress;
  Fixture() {
    for(auto xy:std::vector<std::pair<double,double>>{{1.32,.5},{1.32,-.5},{-.62,-.5},{-.62,.5}}) {
      geometry_msgs::Point p;p.x=xy.first;p.y=xy.second;footprint.push_back(p);
    }
    for(int i=0;i<=80;++i)path.push_back(pose(.1*i));
  }
  void obstacle(double x,double y,unsigned char value=254) {
    unsigned mx,my;ASSERT_TRUE(map.worldToMap(x,y,mx,my));map.setCost(mx,my,value);
  }
  OrdinaryCacheCheck check(const geometry_msgs::PoseStamped& p) {
    return checkRemainingOrdinaryPath(map,footprint,path,p,progress);
  }
};
TEST(OrdinaryPathCache, RetainsClearRouteAcrossTrackingNoise) {
  Fixture f;
  for(double lateral:{.15,-.2,.35,-.4,.45}) EXPECT_TRUE(f.check(pose(2.,lateral,.1)).valid);
}
TEST(OrdinaryPathCache, PassedObstacleDoesNotChangeFutureSide) {
  Fixture f;ASSERT_TRUE(f.check(pose(4.)).valid);f.obstacle(1.,0.);
  auto r=f.check(pose(4.2));EXPECT_TRUE(r.valid);EXPECT_GT(r.nearest,35u);
}
TEST(OrdinaryPathCache, RemainingObstacleInvalidatesImmediately) {
  Fixture f;ASSERT_TRUE(f.check(pose(2.)).valid);f.obstacle(6.,0.);
  auto r=f.check(pose(2.));EXPECT_FALSE(r.valid);EXPECT_EQ(r.reason,"remaining_collision");
}
TEST(OrdinaryPathCache, UnknownFutureAndBrushInteriorAreRejected) {
  Fixture f;f.obstacle(6.,0.,255);EXPECT_FALSE(f.check(pose(2.)).valid);
  Fixture g;g.obstacle(2.9,.15);EXPECT_EQ(g.check(pose(2.)).reason,"current_collision");
}
TEST(OrdinaryPathCache, SoftInflationDoesNotForceSideChange) {
  Fixture f;
  for(int i=0;i<60;++i)f.obstacle(.1*i,0.,253);
  EXPECT_TRUE(f.check(pose(2.)).valid);
}
TEST(OrdinaryPathCache, FullSweepChecksSparseConnection) {
  Fixture f;f.path={pose(0),pose(8)};f.obstacle(4.,0.);
  EXPECT_FALSE(f.check(pose(0)).valid);
}
TEST(OrdinaryPathCache, NearOppositeHeadingSegmentIsNotMatched) {
  Fixture f;f.path.clear();
  for(int i=0;i<=80;++i) f.path.push_back(pose(.1*i));
  // A reverse segment begins at x=8; heading turns elsewhere after this cusp.
  for(int i=1;i<=60;++i)f.path.push_back(pose(8.-.1*i,0.,0.));
  for(int i=1;i<=60;++i)f.path.push_back(pose(2.+.1*i,.1,3.141592653589793));
  auto r=f.check(pose(3.,.15,.1));ASSERT_TRUE(r.valid);
  EXPECT_EQ(f.progress.phase,0u);EXPECT_LT(r.nearest,80u);
}
TEST(OrdinaryPathCache, AdvancesAtCuspAndRetainsReversePhase) {
  Fixture f;f.path.resize(41);
  for(int i=1;i<=30;++i)f.path.push_back(pose(4.-.1*i));
  ASSERT_TRUE(f.check(pose(3.)).valid);EXPECT_EQ(f.progress.phase,0u);
  ASSERT_TRUE(f.check(pose(3.85)).valid);EXPECT_EQ(f.progress.phase,1u);
  ASSERT_TRUE(f.check(pose(2.8)).valid);EXPECT_GT(f.progress.cursor,40u);
}
TEST(OrdinaryPathCache, LargeDeviationTriggersFreshSearch) {
  Fixture f;EXPECT_EQ(f.check(pose(2.,1.)).reason,"pose_deviation");
}
TEST(OrdinaryPathCache, PreciseTerminalMissRequiresNewAckermannConnection) {
  Fixture f;
  auto r=checkRemainingOrdinaryPath(f.map,f.footprint,f.path,pose(8.,.30),f.progress,
                                  .60,.60,.08,.15,.08,.30);
  EXPECT_FALSE(r.valid);EXPECT_EQ(r.reason,"terminal_pose_missed");
  EXPECT_TRUE(checkRemainingOrdinaryPath(f.map,f.footprint,f.path,pose(8.,.06),f.progress,
                                       .60,.60,.08,.15,.08,.30).valid);
  // Ordinary 0.5 m goals still accept their existing tolerance.
  EXPECT_TRUE(f.check(pose(8.,.30)).valid);
}
TEST(OrdinaryPathCache, TerminalYawMissDoesNotInvalidateYawFreeGoal) {
  Fixture f;
  auto exact=checkRemainingOrdinaryPath(f.map,f.footprint,f.path,pose(8.,0.,.4),f.progress,
                                      .60,.60,.2,.15,.08,.30);
  EXPECT_EQ(exact.reason,"terminal_pose_missed");
  EXPECT_TRUE(checkRemainingOrdinaryPath(f.map,f.footprint,f.path,pose(8.,0.,.4),f.progress,
                                       .60,.60,.2,.15,.08,3.141592653589793).valid);
}
TEST(OrdinaryPathCache, ShortReverseIsNotSkippedAtItsStart) {
  Fixture f;f.path={pose(0),pose(-.1),pose(-.2),pose(-.3),pose(0),pose(1)};
  ASSERT_TRUE(f.check(pose(0)).valid);EXPECT_EQ(f.progress.phase,0u);
  ASSERT_TRUE(f.check(pose(-.24)).valid);EXPECT_EQ(f.progress.phase,1u);
}
}
int main(int argc,char** argv) {
  testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();
}
