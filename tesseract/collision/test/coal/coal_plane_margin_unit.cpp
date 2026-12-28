/**
 * @brief A plane is seen up to the full contact margin, and a static plane is collided against a swept shape.
 *
 * Coal's broadphase tests a plane's partner against the plane itself rather than against the plane's AABB, so the
 * half of the margin the plane's AABB carries was lost and a sphere was reported only within half the margin.
 * And Coal pairs a plane with a swept hull through GJK, which cannot take a plane. A 0.1 m sphere and the plane
 * z = 0: the distance is the sphere's height above the plane less its radius, and a sweep that ends or starts
 * nearest the plane is pinned to that end.
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using tesseract::collision::tesseract_collision_coal::CoalCastBVHManager;
using tesseract::collision::tesseract_collision_coal::CoalDiscreteBVHManager;
using tesseract::common::LinkId;

namespace
{
constexpr double RADIUS = 0.1;
/// Coal's plane distance is closed form, so a distance is exact to rounding.
constexpr double TOLERANCE = 1e-9;

Eigen::Isometry3d at(double x, double z)
{
  Eigen::Isometry3d tf{ Eigen::Isometry3d::Identity() };
  tf.translation() = Eigen::Vector3d(x, 0.0, z);
  return tf;
}

/// The sphere's centre height for a gap of @p gap above the plane.
double above(double gap) { return RADIUS + gap; }

template <typename Manager>
void addPlaneAndSphere(Manager& checker, double margin)
{
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  const CollisionShapesConst plane{ std::make_shared<tesseract::geometry::Plane>(0.0, 0.0, 1.0, 0.0) };
  const CollisionShapesConst sphere{ std::make_shared<tesseract::geometry::Sphere>(RADIUS) };
  checker.addCollisionObject(LinkId("plane"), 0, plane, poses, true);
  checker.addCollisionObject(LinkId("sphere"), 0, sphere, poses, true);
  checker.setDefaultCollisionMargin(margin);
}

template <typename Manager>
ContactResultVector contacts(Manager& checker)
{
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector flat;
  result.flattenMoveResults(flat);
  return flat;
}

std::size_t slotOf(const ContactResult& contact, const std::string& link)
{
  return (contact.link_ids[0].name() == link) ? 0U : 1U;
}

// Both test shapes extend 0.1 m below their origins. The deepest end of a
// vertical sweep must provide the world witness and the time in either direction.
void checkPinnedSweep(const std::string& name,
                      const CollisionShapeConstPtr& shape,
                      double high_z,
                      double low_z,
                      double margin)
{
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  CoalCastBVHManager checker;
  checker.setActiveCollisionObjects({ LinkId(name) });
  checker.addCollisionObject(
      LinkId("plane"), 0, { std::make_shared<tesseract::geometry::Plane>(0.0, 0.0, 1.0, 0.0) }, poses, true);
  checker.addCollisionObject(LinkId(name), 0, { shape }, poses, true);
  checker.setDefaultCollisionMargin(margin);
  for (const bool reverse : { false, true })
  {
    SCOPED_TRACE(reverse ? "parting" : "closing");
    const auto start = at(0.0, reverse ? low_z : high_z);
    const auto end = at(0.0, reverse ? high_z : low_z);
    checker.setCollisionObjectsTransform(name, start, end);
    const auto found = contacts(checker);
    ASSERT_EQ(found.size(), 1U);
    const auto& contact = found.front();
    const auto slot = slotOf(contact, name);
    EXPECT_NEAR(contact.distance, low_z - RADIUS, TOLERANCE);
    EXPECT_EQ(contact.cc_type[slot],
              reverse ? ContinuousCollisionType::CCType_Time0 : ContinuousCollisionType::CCType_Time1);
    EXPECT_EQ(contact.cc_time[slot], reverse ? 0.0 : 1.0);
    EXPECT_TRUE(contact.cc_transform[slot].isApprox(end, TOLERANCE));
    EXPECT_NEAR(contact.nearest_points[slot].z(), low_z - RADIUS, TOLERANCE);
    EXPECT_NEAR(contact.nearest_points[1U - slot].z(), 0.0, TOLERANCE);
    EXPECT_LT(
        (contact.nearest_points[slot] - contact.nearest_points[1U - slot] - contact.distance * Eigen::Vector3d::UnitZ())
            .norm(),
        TOLERANCE);
    for (const auto i : { 0U, 1U })
      EXPECT_LT((contact.transform[i] * contact.nearest_points_local[i] - contact.nearest_points[i]).norm(), TOLERANCE);
  }
}
}  // namespace

TEST(CoalPlaneMarginUnit, ConvexFaceUsesTheSameLocalAndWorldWitness)  // NOLINT
{
  // A 200 mm cube has four equally low corners. A face average is a different
  // point from the corner returned by the hull's support query.
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (const double z : { -RADIUS, RADIUS })
    for (const double y : { -RADIUS, RADIUS })
      for (const double x : { -RADIUS, RADIUS })
        vertices->emplace_back(x, y, z);
  auto faces = std::make_shared<Eigen::VectorXi>(30);
  *faces << 4, 0, 2, 3, 1, 4, 4, 5, 7, 6, 4, 0, 1, 5, 4, 4, 2, 6, 7, 3, 4, 0, 4, 6, 2, 4, 1, 3, 7, 5;
  checkPinnedSweep("cube", std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces, 6), 0.4, 0.14, 0.05);
}

TEST(CoalPlaneMarginUnit, ShortSweepUsesThePenetratingEndpoint)  // NOLINT
{
  // A 0.4 mm sweep goes from 0.2 mm clear to 0.2 mm penetration. The midpoint
  // touches the plane, so it cannot be the witness of the reported penetration.
  checkPinnedSweep("sphere", std::make_shared<tesseract::geometry::Sphere>(RADIUS), 0.1002, 0.0998, 0.0);
}

TEST(CoalPlaneMarginUnit, ObliqueSweepKeepsItsWitnessOnReversal)  // NOLINT
{
  CoalCastBVHManager checker;
  checker.setActiveCollisionObjects({ LinkId("sphere") });
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  ASSERT_TRUE(checker.addCollisionObject(
      LinkId("plane"), 0, { std::make_shared<tesseract::geometry::Plane>(1.0, 1.0, 0.0, 0.0) }, poses));
  ASSERT_TRUE(checker.addCollisionObject(
      LinkId("sphere"), 0, { std::make_shared<tesseract::geometry::Sphere>(RADIUS) }, poses));

  // The displacement (4, -4, 0) m is exactly parallel to x + y = 0.
  // Eight ulps at x = 4.0625 m give a real slope of either sign above projection roundoff.
  constexpr double step_m = 0x1p-47;
  const Eigen::Vector3d normal = Eigen::Vector3d(1, 1, 0).normalized();
  const auto a = at(0.0625, 0.0);
  for (const double dx : { 0.0, -step_m, step_m })
  {
    auto b = at(4.0625 + dx, 0.0);
    b.translation().y() = -4.0;
    for (const bool reverse : { false, true })
    {
      SCOPED_TRACE(testing::Message() << "dx (m) " << dx << ", reverse " << reverse);
      const auto& start = reverse ? b : a;
      const auto& end = reverse ? a : b;
      checker.setCollisionObjectsTransform("sphere", start, end);
      const auto found = contacts(checker);
      ASSERT_EQ(found.size(), 1U);
      const auto& contact = found.front();
      const auto sphere = slotOf(contact, "sphere");
      const bool at_end = reverse ? dx > 0.0 : dx < 0.0;
      const double time = dx == 0.0 ? 0.5 : (at_end ? 1.0 : 0.0);
      EXPECT_EQ(contact.cc_time[sphere], time);
      EXPECT_EQ(contact.cc_type[sphere],
                dx == 0.0 ? ContinuousCollisionType::CCType_Between :
                            (at_end ? ContinuousCollisionType::CCType_Time1 : ContinuousCollisionType::CCType_Time0));
      const Eigen::Vector3d centre = (1.0 - time) * start.translation() + time * end.translation();
      const Eigen::Vector3d on_sphere = centre - RADIUS * normal;
      const Eigen::Vector3d on_plane = centre - centre.dot(normal) * normal;
      EXPECT_LT((contact.nearest_points[sphere] - on_sphere).norm(), TOLERANCE);
      EXPECT_LT((contact.nearest_points[1U - sphere] - on_plane).norm(), TOLERANCE);
    }
  }
}

TEST(CoalPlaneMarginUnit, OffsetSphereRotatesTowardThePlaneAtFixedLinkHeight)  // NOLINT
{
  // The link stays at the same height while its sphere moves down by the offset.
  constexpr double offset = 0.2;
  constexpr double gap = 0.04;
  const auto start = at(0.0, above(gap) + offset);
  auto end = start;
  end.rotate(Eigen::AngleAxisd(std::acos(0.0), Eigen::Vector3d::UnitY()));
  for (const bool compensate : { false, true })
  {
    CoalCastBVHManager checker("test", compensate);
    checker.setActiveCollisionObjects({ LinkId("sphere") });
    checker.addCollisionObject(LinkId("plane"),
                               0,
                               { std::make_shared<tesseract::geometry::Plane>(0.0, 0.0, 1.0, 0.0) },
                               { Eigen::Isometry3d::Identity() },
                               true);
    checker.addCollisionObject(
        LinkId("sphere"), 0, { std::make_shared<tesseract::geometry::Sphere>(RADIUS) }, { at(offset, 0.0) }, true);
    checker.setDefaultCollisionMargin(0.05);
    checker.setCollisionObjectsTransform("sphere", start, end);
    const auto found = contacts(checker);
    ASSERT_EQ(found.size(), 1U);
    const auto& contact = found.front();
    const auto slot = slotOf(contact, "sphere");
    // The outermost point of the sphere traces a quarter circle of radius offset + RADIUS.
    const double padding = compensate ? (offset + RADIUS) * (1.0 - std::sqrt(0.5)) : 0.0;
    EXPECT_NEAR(contact.distance, gap - padding, TOLERANCE);
    EXPECT_EQ(contact.cc_type[slot], ContinuousCollisionType::CCType_Time1);
    EXPECT_EQ(contact.cc_time[slot], 1.0);
    const Eigen::Vector3d witness(0, 0, gap - padding);
    EXPECT_LT((contact.nearest_points[slot] - witness).norm(), TOLERANCE);
    EXPECT_LT((start * contact.nearest_points_local[slot] - witness).norm(), TOLERANCE);
  }
}

TEST(CoalPlaneMarginUnit, DiscretePlaneIsSeenUpToTheMargin)  // NOLINT
{
  for (const double margin : { 0.05, 0.1 })
  {
    // Either side of half the margin, where the plane used to be lost, and either side of the margin itself.
    for (const double gap : { 0.024, 0.026, 0.9 * margin, 1.1 * margin })
    {
      // The plane static and the sphere active, then both active: a static and a dynamic tree pair them, then the
      // dynamic tree alone.
      for (const bool plane_active : { false, true })
      {
        SCOPED_TRACE("margin " + std::to_string(margin) + ", gap " + std::to_string(gap) +
                     (plane_active ? ", plane active" : ", plane static"));
        CoalDiscreteBVHManager checker;
        addPlaneAndSphere(checker, margin);
        if (plane_active)
          checker.setActiveCollisionObjects({ LinkId("plane"), LinkId("sphere") });
        else
          checker.setActiveCollisionObjects({ LinkId("sphere") });
        checker.setCollisionObjectsTransform("sphere", at(0.0, above(gap)));

        const ContactResultVector found = contacts(checker);
        if (gap > margin)
        {
          EXPECT_TRUE(found.empty());
          continue;
        }
        ASSERT_EQ(found.size(), 1U);
        EXPECT_NEAR(found[0].distance, gap, TOLERANCE);
      }
    }
  }
}

TEST(CoalPlaneMarginUnit, SphereSweptPastAStaticPlane)  // NOLINT
{
  constexpr double margin = 0.05;
  // Beyond half the margin, so the broadphase must carry the plane's half too.
  constexpr double near_gap = 0.04;
  constexpr double far_gap = 0.08;
  constexpr double high = 0.4;

  struct Sweep
  {
    std::string what;
    Eigen::Isometry3d start;
    Eigen::Isometry3d end;
    ContinuousCollisionType type;
    double cc_time;
  };
  // The sphere's lowest point is nearest the plane at the end it is lowest: the contact is pinned there.
  const Sweep closing{
    "closing", at(-0.5, high), at(0.5, above(near_gap)), ContinuousCollisionType::CCType_Time1, 1.0
  };
  const Sweep parting{
    "parting", at(-0.5, above(near_gap)), at(0.5, high), ContinuousCollisionType::CCType_Time0, 0.0
  };

  for (const Sweep& sweep : { closing, parting })
  {
    SCOPED_TRACE(sweep.what);
    CoalCastBVHManager checker;
    addPlaneAndSphere(checker, margin);
    checker.setActiveCollisionObjects({ LinkId("sphere") });
    checker.setCollisionObjectsTransform("sphere", sweep.start, sweep.end);

    const ContactResultVector found = contacts(checker);
    ASSERT_EQ(found.size(), 1U);
    const ContactResult& contact = found[0];
    const std::size_t sphere = slotOf(contact, "sphere");
    EXPECT_NEAR(contact.distance, near_gap, TOLERANCE);
    EXPECT_EQ(contact.cc_type[sphere], sweep.type);
    EXPECT_EQ(contact.cc_time[sphere], sweep.cc_time);
    EXPECT_EQ(contact.cc_type[1U - sphere], ContinuousCollisionType::CCType_None);

    // The sphere's lowest point at the pinned end, and the plane's point below it.
    const Eigen::Isometry3d& pinned = (sweep.type == ContinuousCollisionType::CCType_Time1) ? sweep.end : sweep.start;
    const Eigen::Vector3d lowest = pinned.translation() - Eigen::Vector3d(0.0, 0.0, RADIUS);
    EXPECT_LT((contact.nearest_points[sphere] - lowest).norm(), TOLERANCE);
    EXPECT_LT((contact.nearest_points[1U - sphere] - Eigen::Vector3d(lowest.x(), 0.0, 0.0)).norm(), TOLERANCE);
    // The normal points from slot 0 to slot 1, so up from the plane when the plane is in slot 0.
    const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    EXPECT_LT((contact.normal - ((sphere == 1U) ? up : Eigen::Vector3d(-up))).norm(), TOLERANCE);
    // The contact point through the sphere's start pose.
    EXPECT_LT((contact.nearest_points_local[sphere] - sweep.start.inverse() * lowest).norm(), TOLERANCE);
  }

  // Sweeping level with the plane, the sphere is as near all through: the contact lies between the ends.
  {
    CoalCastBVHManager checker;
    addPlaneAndSphere(checker, margin);
    checker.setActiveCollisionObjects({ LinkId("sphere") });
    checker.setCollisionObjectsTransform("sphere", at(-0.5, above(near_gap)), at(0.5, above(near_gap)));
    const ContactResultVector found = contacts(checker);
    ASSERT_EQ(found.size(), 1U);
    EXPECT_NEAR(found[0].distance, near_gap, TOLERANCE);
    const auto sphere = slotOf(found[0], "sphere");
    EXPECT_EQ(found[0].cc_type[sphere], ContinuousCollisionType::CCType_Between);
    EXPECT_EQ(found[0].cc_time[sphere], 0.5);
    EXPECT_LT((found[0].nearest_points[sphere] - Eigen::Vector3d(0, 0, near_gap)).norm(), TOLERANCE);
    EXPECT_LT((found[0].nearest_points_local[sphere] - Eigen::Vector3d(0, 0, -RADIUS)).norm(), TOLERANCE);
  }

  // Ending beyond the margin, the sweep is never near enough.
  {
    CoalCastBVHManager checker;
    addPlaneAndSphere(checker, margin);
    checker.setActiveCollisionObjects({ LinkId("sphere") });
    checker.setCollisionObjectsTransform("sphere", at(-0.5, high), at(0.5, above(far_gap)));
    EXPECT_TRUE(contacts(checker).empty());
  }
}

TEST(CoalPlaneMarginUnit, SweepAcrossAStaticPlaneReportsTheShallowerSide)  // NOLINT
{
  // The sweep reaches 0.4 above the plane and 0.3 below it, so the plane's upper side is the nearer to clear.
  constexpr double top = 0.4;
  constexpr double depth = 0.3;
  const Eigen::Isometry3d start = at(0.0, top - RADIUS);
  const Eigen::Isometry3d end = at(0.0, RADIUS - depth);
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();

  // A pair is collided in the order of its link ids, so one of the two namings collides the plane as the first
  // object and the other as the second.
  const std::array<std::pair<std::string, std::string>, 2> namings{ { { "link_a", "link_b" },
                                                                      { "link_b", "link_a" } } };
  for (const auto& [plane_name, sphere_name] : namings)
  {
    SCOPED_TRACE("plane is " + plane_name);
    const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
    CoalCastBVHManager checker;
    checker.addCollisionObject(
        LinkId(plane_name), 0, { std::make_shared<tesseract::geometry::Plane>(0.0, 0.0, 1.0, 0.0) }, poses, true);
    checker.addCollisionObject(
        LinkId(sphere_name), 0, { std::make_shared<tesseract::geometry::Sphere>(RADIUS) }, poses, true);
    checker.setActiveCollisionObjects({ LinkId(sphere_name) });
    checker.setCollisionObjectsTransform(sphere_name, start, end);

    const ContactResultVector found = contacts(checker);
    ASSERT_EQ(found.size(), 1U);
    const ContactResult& contact = found[0];
    const std::size_t sphere = slotOf(contact, sphere_name);
    EXPECT_NEAR(contact.distance, -depth, TOLERANCE);
    EXPECT_EQ(contact.cc_type[sphere], ContinuousCollisionType::CCType_Time1);
    EXPECT_LT((contact.nearest_points[sphere] - Eigen::Vector3d(0.0, 0.0, -depth)).norm(), TOLERANCE);
    EXPECT_LT(contact.nearest_points[1U - sphere].norm(), TOLERANCE);
    EXPECT_LT((contact.normal - ((sphere == 1U) ? up : Eigen::Vector3d(-up))).norm(), TOLERANCE);
  }
}

TEST(CoalPlaneMarginUnit, MarginChangesReachThePlaneOfAManagerAndOfItsClone)  // NOLINT
{
  constexpr double wide = 0.1;
  constexpr double narrow = 0.05;
  constexpr double gap = 0.08;
  CoalDiscreteBVHManager checker;
  addPlaneAndSphere(checker, wide);
  checker.setActiveCollisionObjects({ LinkId("sphere") });
  checker.setCollisionObjectsTransform("sphere", at(0.0, above(gap)));
  ASSERT_EQ(contacts(checker).size(), 1U);

  // The clone shares the plane's geometry, so a margin set on one must not reach the other.
  const auto clone = checker.clone();
  checker.setDefaultCollisionMargin(narrow);
  EXPECT_TRUE(contacts(checker).empty());
  const ContactResultVector cloned = contacts(*clone);
  ASSERT_EQ(cloned.size(), 1U);
  EXPECT_NEAR(cloned[0].distance, gap, TOLERANCE);

  // Widened again, the plane is seen as before: the half margin is not accumulated and no distance moves.
  checker.setDefaultCollisionMargin(wide);
  const ContactResultVector widened = contacts(checker);
  ASSERT_EQ(widened.size(), 1U);
  EXPECT_NEAR(widened[0].distance, gap, TOLERANCE);
}

TEST(CoalPlaneMarginUnit, ReversingASweepBelowATransformedPlanePreservesBothWitnesses)  // NOLINT
{
  // Translate and tilt the local z = 0 plane. Approach its negative side, so a
  // normal in the wrong frame or a one-sided halfspace gives a different answer.
  Eigen::Isometry3d plane = Eigen::Isometry3d::Identity();
  plane.translation() = Eigen::Vector3d(1.0, -2.0, 3.0);
  plane.rotate(Eigen::AngleAxisd(std::atan2(3.0, 4.0), Eigen::Vector3d::UnitY()));
  const Eigen::Vector3d toward_sphere = -plane.linear().col(2);
  constexpr double margin = 0.05;
  CoalCastBVHManager checker;
  checker.setActiveCollisionObjects({ LinkId("sphere") });
  addPlaneAndSphere(checker, margin);
  checker.setCollisionObjectsTransform("plane", plane);

  // Penetrating, near but separated, and beyond the margin, in metres.
  for (const double gap : { -0.02, 0.04, 0.08 })
  {
    const Eigen::Isometry3d far_pose = plane * at(-0.5, -0.4);
    const Eigen::Isometry3d near_pose = plane * at(0.5, -above(gap));
    const Eigen::Vector3d on_plane = plane * Eigen::Vector3d(0.5, 0.0, 0.0);
    const Eigen::Vector3d on_sphere = on_plane + gap * toward_sphere;
    for (const bool reverse : { false, true })
    {
      SCOPED_TRACE("gap " + std::to_string(gap) + (reverse ? " parting" : " closing"));
      const auto& start = reverse ? near_pose : far_pose;
      checker.setCollisionObjectsTransform("sphere", start, reverse ? far_pose : near_pose);
      const auto found = contacts(checker);
      if (gap > margin)
      {
        EXPECT_TRUE(found.empty());
        continue;
      }
      ASSERT_EQ(found.size(), 1U);
      const auto& contact = found.front();
      const auto sphere = slotOf(contact, "sphere");
      EXPECT_NEAR(contact.distance, gap, TOLERANCE);
      EXPECT_EQ(contact.cc_type[sphere],
                reverse ? ContinuousCollisionType::CCType_Time0 : ContinuousCollisionType::CCType_Time1);
      EXPECT_EQ(contact.cc_time[sphere], reverse ? 0.0 : 1.0);
      EXPECT_LT((contact.nearest_points[sphere] - on_sphere).norm(), TOLERANCE);
      EXPECT_LT((contact.nearest_points[1U - sphere] - on_plane).norm(), TOLERANCE);
      EXPECT_LT((start * contact.nearest_points_local[sphere] - on_sphere).norm(), TOLERANCE);
      EXPECT_LT((contact.normal - ((sphere == 1U) ? toward_sphere : Eigen::Vector3d(-toward_sphere))).norm(),
                TOLERANCE);
    }
  }
}

TEST(CoalPlaneMarginUnit, DisabledPlanePairCanBeRestoredDuringASweep)  // NOLINT
{
  CoalCastBVHManager checker;
  checker.setActiveCollisionObjects({ LinkId("sphere") });
  addPlaneAndSphere(checker, 0.0);
  checker.setCollisionObjectsTransform("sphere", at(0.0, 0.4), at(0.0, 0.05));
  ASSERT_EQ(contacts(checker).size(), 1U);
  checker.setCollisionMarginPair("sphere", "plane", -std::numeric_limits<double>::infinity());
  EXPECT_TRUE(contacts(checker).empty());
  checker.setCollisionMarginPair("sphere", "plane", 0.0);
  EXPECT_EQ(contacts(checker).size(), 1U);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
