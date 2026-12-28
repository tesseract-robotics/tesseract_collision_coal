#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <octomap/OcTree.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/common/types.h>
#include <tesseract/geometry/geometries.h>
#include <memory>
#include <type_traits>

namespace tesseract::collision::tesseract_collision_coal
{
namespace
{
using tesseract::geometry::OctreeSubType;

template <class Manager>
void checkLeaf(OctreeSubType kind)
{
  constexpr double probe_radius = 0.1;  // Metres, less than the corner deficit of the face-diagonal radius.
  constexpr double gap = 0.001;         // Probe positions 1 mm either side of tangency.
  const bool outside = kind == OctreeSubType::SPHERE_OUTSIDE;

  // As in box_2m.bt, a 1 m leaf at 0.5 m resolution. Isolate it so no neighbour can hide a miss.
  const Eigen::Vector3d center(1.5, -0.5, 0.5);
  auto tree = std::make_shared<octomap::OcTree>(0.5);
  tesseract::common::VectorVector3d corners;
  for (double x : { -0.5, 0.5 })
    for (double y : { -0.5, 0.5 })
      for (double z : { -0.5, 0.5 })
      {
        corners.emplace_back(x, y, z);
        const Eigen::Vector3d child = center + 0.5 * corners.back();
        tree->updateNode(child.x(), child.y(), child.z(), true);
      }
  tree->prune();
  ASSERT_EQ(tree->getNumLeafNodes(), 1U);
  ASSERT_EQ(tree->begin_leafs().getSize(), 1.0);

  auto voxel = std::make_shared<tesseract::geometry::Octree>(tree, kind);
  auto probe = std::make_shared<tesseract::geometry::Sphere>(probe_radius);
  const Eigen::Isometry3d shape = Eigen::Translation3d(1, 2, 3) * Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ());
  const Eigen::Isometry3d link = Eigen::Translation3d(-2, 1, 0) * Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX());
  const Eigen::Isometry3d world = link * shape;

  Manager manager;
  ASSERT_TRUE(manager.addCollisionObject("voxel", 0, { voxel }, { shape }));
  ASSERT_TRUE(manager.addCollisionObject("probe", 0, { probe }, { Eigen::Isometry3d::Identity() }));
  manager.setActiveCollisionObjects({ "voxel" });
  manager.setDefaultCollisionMargin(0.0);

  auto check = [&](const Eigen::Vector3d& offset, bool hit) {
    SCOPED_TRACE(testing::Message() << "outside=" << outside << " offset=" << offset.transpose());
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = world * (center + offset);
    manager.setCollisionObjectsTransform("probe", pose);
    if constexpr (std::is_same_v<Manager, CoalCastBVHManager>)
    {
      // Sweep the leaf perpendicular to the radius. Both endpoints clear the probe.
      const Eigen::Vector3d tangent = (world.linear() * offset).unitOrthogonal();
      Eigen::Isometry3d start = link, end = link;
      start.translation() -= tangent;
      end.translation() += tangent;
      manager.setCollisionObjectsTransform("voxel", start, end);
    }
    else
      manager.setCollisionObjectsTransform("voxel", link);

    ContactResultMap result;
    manager.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    ContactResultVector contacts;
    result.flattenMoveResults(contacts);
    ASSERT_EQ(contacts.size(), hit ? 1U : 0U);
    if (hit)
    {
      EXPECT_LT(contacts.front().distance, 0.0);
    }
  };

  check(Eigen::Vector3d(0.5, 0, 0), true);
  check(Eigen::Vector3d(0.5 + probe_radius + gap, 0, 0), outside);
  for (const auto& corner : corners)
  {
    check(corner, outside);
    const double radius = outside ? corner.norm() : 0.5;
    check((radius + probe_radius - gap) * corner.normalized(), true);
    check((radius + probe_radius + gap) * corner.normalized(), false);
  }
}
}  // namespace

TEST(CoalSphereOctreeUnit, DiscreteCorners)  // NOLINT
{
  checkLeaf<CoalDiscreteBVHManager>(OctreeSubType::SPHERE_OUTSIDE);
  checkLeaf<CoalDiscreteBVHManager>(OctreeSubType::SPHERE_INSIDE);
}

TEST(CoalSphereOctreeUnit, CastCorners)  // NOLINT
{
  checkLeaf<CoalCastBVHManager>(OctreeSubType::SPHERE_OUTSIDE);
  checkLeaf<CoalCastBVHManager>(OctreeSubType::SPHERE_INSIDE);
}
}  // namespace tesseract::collision::tesseract_collision_coal
