#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <coal/traversal_stats.h>
#include <gtest/gtest.h>
#include <cstdint>
#include <limits>
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/collision/narrowphase_stats.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using namespace tesseract::collision::tesseract_collision_coal;
using tesseract::common::VectorVector3d;

namespace
{
#ifdef COAL_ENABLE_TRAVERSAL_STATS
constexpr bool COUNTS_TRAVERSAL = true;
#else
constexpr bool COUNTS_TRAVERSAL = false;
#endif

// Two triangles per face, centred at the origin with side length 2 m.
CollisionShapePtr cubeMesh()
{
  auto vertices = std::make_shared<VectorVector3d>(VectorVector3d{ { -1, -1, -1 },
                                                                   { 1, -1, -1 },
                                                                   { 1, 1, -1 },
                                                                   { -1, 1, -1 },
                                                                   { -1, -1, 1 },
                                                                   { 1, -1, 1 },
                                                                   { 1, 1, 1 },
                                                                   { -1, 1, 1 } });
  auto faces = std::make_shared<Eigen::VectorXi>(12 * 4);
  *faces << 3, 0, 2, 1, 3, 0, 3, 2,  // -z
      3, 4, 5, 6, 3, 4, 6, 7,        // +z
      3, 0, 1, 5, 3, 0, 5, 4,        // -y
      3, 1, 2, 6, 3, 1, 6, 5,        // +x
      3, 2, 3, 7, 3, 2, 7, 6,        // +y
      3, 3, 0, 4, 3, 3, 4, 7;        // -x
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

template <typename Manager>
void addMeshAndBoxes(Manager& manager)
{
  const auto identity = Eigen::Isometry3d::Identity();
  const auto box = std::make_shared<tesseract::geometry::Box>(0.1, 0.1, 0.1);
  Eigen::Isometry3d offset = identity;
  offset.translation().x() = 0.25;
  ASSERT_TRUE(manager.addCollisionObject("mesh", 0, { cubeMesh() }, { identity }));
  ASSERT_TRUE(manager.addCollisionObject("boxes", 0, { box, box }, { identity, offset }));
  manager.setActiveCollisionObjects({ "boxes" });
  // Both boxes stay inside the cube. Its diagonal is less than 4 m, so every triangle is in range.
  constexpr double MARGIN_M = 4;
  manager.setDefaultCollisionMargin(MARGIN_M);
}

template <typename Manager>
void checkMeshCounts(Manager& manager)
{
  ASSERT_EQ(coal::traversalStatsEnabled(), COUNTS_TRAVERSAL);
  resetNarrowphaseStats();
  coal::resetTraversalStats();
  // Each box walks all 12 leaves and the 11 internal nodes of the binary tree.
  // Repeat on the same thread to distinguish per-call increments from cumulative backend totals.
  for (std::uint64_t query = 1; query <= 2; ++query)
  {
    ContactResultMap results;
    manager.contactTest(results, ContactRequest(ContactTestType::ALL));
    EXPECT_EQ(results.count(), 24);
    const auto stats = narrowphaseStats();
    EXPECT_EQ(stats.primitive_tests, 0U);
    EXPECT_EQ(stats.leaf_tests, COUNTS_TRAVERSAL ? query * 24 : 0U);
    EXPECT_EQ(stats.box_tests, COUNTS_TRAVERSAL ? query * 22 : 0U);
    EXPECT_EQ(stats.leaf_tests, coal::traversalStats().leaf_tests);
    EXPECT_EQ(stats.box_tests, coal::traversalStats().bv_tests);
  }
}
}  // namespace

TEST(CoalNarrowphaseStatsUnit, OneTriangleCountsEvenOnAMissAndDoesNotTestItsBox)  // NOLINT
{
  auto vertices = std::make_shared<VectorVector3d>(VectorVector3d{ { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } });
  auto faces = std::make_shared<Eigen::VectorXi>(4);
  *faces << 3, 0, 1, 2;
  const auto mesh = std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
  const auto sphere = std::make_shared<tesseract::geometry::Sphere>(0.1);
  const auto identity = Eigen::Isometry3d::Identity();
  CoalDiscreteBVHManager manager;
  ASSERT_TRUE(manager.addCollisionObject("mesh", 0, { mesh }, { identity }));
  ASSERT_TRUE(manager.addCollisionObject("probe", 0, { sphere }, { identity }));
  manager.setActiveCollisionObjects({ "probe" });
  manager.setDefaultCollisionMargin(0);

  // Both projections are inside the triangle's AABB. Only the second is inside the triangle.
  Eigen::Isometry3d pose = identity;
  pose.translation() = Eigen::Vector3d(0.8, 0.8, 0.05);
  manager.setCollisionObjectsTransform("probe", pose);
  resetNarrowphaseStats();
  coal::resetTraversalStats();
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(results.empty());
  EXPECT_EQ(narrowphaseStats().leaf_tests, COUNTS_TRAVERSAL ? 1U : 0U);

  pose.translation() = Eigen::Vector3d(0.2, 0.2, 0.05);
  manager.setCollisionObjectsTransform("probe", pose);
  resetNarrowphaseStats();
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(results.count(), 1);
  const auto stats = narrowphaseStats();
  EXPECT_EQ(stats.leaf_tests, COUNTS_TRAVERSAL ? 1U : 0U);
  EXPECT_EQ(stats.box_tests, 0U);
  EXPECT_EQ(stats.primitive_tests, 0U);
  EXPECT_EQ(coal::traversalStats().leaf_tests, COUNTS_TRAVERSAL ? 2U : 0U);
}

TEST(CoalNarrowphaseStatsUnit, DiscreteMeshCountsAccumulateAcrossPairsAndQueries)  // NOLINT
{
  CoalDiscreteBVHManager manager;
  addMeshAndBoxes(manager);
  checkMeshCounts(manager);
}

TEST(CoalNarrowphaseStatsUnit, CastMeshCountsAccumulateAcrossPairsAndQueries)  // NOLINT
{
  CoalCastBVHManager manager;
  addMeshAndBoxes(manager);
  Eigen::Isometry3d end = Eigen::Isometry3d::Identity();
  end.translation().x() = 0.25;
  manager.setCollisionObjectsTransform("boxes", Eigen::Isometry3d::Identity(), end);
  checkMeshCounts(manager);
}

TEST(CoalNarrowphaseStatsUnit, PrimitiveTestsCountMissesButNotBroadphaseRejections)  // NOLINT
{
  CoalDiscreteBVHManager manager;
  const auto sphere = std::make_shared<tesseract::geometry::Sphere>(0.5);
  const auto identity = Eigen::Isometry3d::Identity();
  ASSERT_TRUE(manager.addCollisionObject("fixed", 0, { sphere }, { identity }));
  ASSERT_TRUE(manager.addCollisionObject("moving", 0, { sphere }, { identity }));
  manager.setActiveCollisionObjects({ "moving" });
  manager.setDefaultCollisionMargin(0);
  // The AABBs overlap along every axis, but the centres are more than one diameter apart.
  Eigen::Isometry3d pose = identity;
  pose.translation() = Eigen::Vector3d(0.8, 0.8, 0);
  manager.setCollisionObjectsTransform("moving", pose);
  resetNarrowphaseStats();
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(results.empty());
  EXPECT_EQ(narrowphaseStats().primitive_tests, 1U);

  pose.translation().x() = 2;
  manager.setCollisionObjectsTransform("moving", pose);
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(results.empty());
  EXPECT_EQ(narrowphaseStats().primitive_tests, 1U);

  pose.translation() = Eigen::Vector3d(0.8, 0, 0);
  manager.setCollisionObjectsTransform("moving", pose);
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(results.count(), 1);
  const auto stats = narrowphaseStats();
  EXPECT_EQ(stats.primitive_tests, 2U);
  EXPECT_EQ(stats.leaf_tests, 0U);
  EXPECT_EQ(stats.box_tests, 0U);
}

TEST(CoalNarrowphaseStatsUnit, DisabledPairDoesNotRunAPrimitiveTest)  // NOLINT
{
  CoalDiscreteBVHManager manager;
  const auto sphere = std::make_shared<tesseract::geometry::Sphere>(0.5);
  const auto identity = Eigen::Isometry3d::Identity();
  ASSERT_TRUE(manager.addCollisionObject("fixed", 0, { sphere }, { identity }));
  ASSERT_TRUE(manager.addCollisionObject("moving", 0, { sphere }, { identity }));
  manager.setActiveCollisionObjects({ "moving" });
  manager.setDefaultCollisionMargin(0);
  Eigen::Isometry3d pose = identity;
  pose.translation().x() = 0.75;
  manager.setCollisionObjectsTransform("moving", pose);

  ContactResultMap results;
  resetNarrowphaseStats();
  manager.setCollisionMarginPair("fixed", "moving", -std::numeric_limits<double>::infinity());
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(results.empty());
  EXPECT_EQ(narrowphaseStats().primitive_tests, 0U);

  // The overlap is 0.25 m. A finite negative margin still tests the same pair.
  manager.setCollisionMarginPair("fixed", "moving", -0.125);
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(results.count(), 1);
  EXPECT_EQ(narrowphaseStats().primitive_tests, 1U);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
