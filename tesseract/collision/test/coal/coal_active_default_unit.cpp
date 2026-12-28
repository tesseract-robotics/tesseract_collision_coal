#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/geometry/impl/plane.h>
#include <tesseract/geometry/impl/sphere.h>

using namespace tesseract::collision;
using tesseract::collision::tesseract_collision_coal::CoalCastBVHManager;
using tesseract::collision::tesseract_collision_coal::CoalDiscreteBVHManager;
using tesseract::common::LinkId;
using tesseract::common::LinkIdPair;

namespace
{
// Three spheres, each overlapping both others. The contacts reveal exactly which links were filtered.
CollisionObjectSpec sphere(const char* name, double x)
{
  CollisionObjectSpec spec;
  spec.id = tesseract::common::LinkId(name);
  spec.shapes = { std::make_shared<tesseract::geometry::Sphere>(0.5) };
  spec.shape_poses = { Eigen::Isometry3d::Identity() };
  spec.shape_poses.front().translation().x() = x;
  return spec;
}

CollisionObjectSpec plane(const char* name)
{
  CollisionObjectSpec spec;
  spec.id = LinkId(name);
  spec.shapes = { std::make_shared<tesseract::geometry::Plane>(0, 0, 1, 0) };
  spec.shape_poses = { Eigen::Isometry3d::Identity() };
  return spec;
}

template <typename Manager>
void expectPairs(Manager& manager, const std::vector<LinkIdPair>& pairs)
{
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  ASSERT_EQ(results.count(), pairs.size());
  for (const auto& pair : pairs)
  {
    const auto it = results.find(pair);
    ASSERT_NE(it, results.end());
    ASSERT_EQ(it->second.size(), 1U);
    EXPECT_LT(it->second.front().distance, 0.0);
  }
}

template <typename Manager>
void checkActiveList()
{
  const auto a = sphere("a", -0.25);
  const auto b = sphere("b", 0.25);
  const auto c = sphere("c", 0);
  const LinkIdPair ab("a", "b");
  const LinkIdPair ac("a", "c");
  const LinkIdPair bc("b", "c");
  for (const bool batch : { false, true })
  {
    SCOPED_TRACE(batch ? "bulk" : "single");
    const auto addPair = [&](Manager& manager) {
      if (batch)
        return manager.addCollisionObjects({ a, b });
      return manager.addCollisionObject(a.id, a.mask_id, a.shapes, a.shape_poses) &&
             manager.addCollisionObject(b.id, b.mask_id, b.shapes, b.shape_poses);
    };
    for (const bool explicit_empty : { false, true })
    {
      SCOPED_TRACE(explicit_empty ? "empty before add" : "no call");
      Manager manager;
      if (explicit_empty)
        manager.setActiveCollisionObjects({});
      ASSERT_TRUE(addPair(manager));
      EXPECT_TRUE(manager.getActiveCollisionObjects().empty());
      expectPairs(manager, { ab });
      auto clone = manager.clone();
      expectPairs(*clone, { ab });
      ASSERT_TRUE(clone->addCollisionObject(c.id, c.mask_id, c.shapes, c.shape_poses));
      expectPairs(*clone, { ab, ac, bc });
      manager.setActiveCollisionObjects({ "elsewhere" });
      expectPairs(manager, {});
      manager.setActiveCollisionObjects({});
      expectPairs(manager, { ab });
    }

    // Only the late addition is active. The original pair stays static even in a clone.
    Manager manager;
    manager.setActiveCollisionObjects({ "c" });
    ASSERT_TRUE(addPair(manager));
    expectPairs(manager, {});
    ASSERT_TRUE(manager.addCollisionObject(c.id, c.mask_id, c.shapes, c.shape_poses));
    expectPairs(manager, { ac, bc });
    expectPairs(*manager.clone(), { ac, bc });

    // Removing the final name restores the empty-set rule for the surviving pair.
    const bool removed = batch ? manager.removeCollisionObjects({ c.id }) : manager.removeCollisionObject(c.id);
    ASSERT_TRUE(removed);
    EXPECT_TRUE(manager.getActiveCollisionObjects().empty());
    expectPairs(manager, { ab });
    expectPairs(*manager.clone(), { ab });
  }
}
}  // namespace

TEST(CoalActiveDefaultUnit, Discrete)  // NOLINT
{
  checkActiveList<CoalDiscreteBVHManager>();
}

TEST(CoalActiveDefaultUnit, Cast)  // NOLINT
{
  checkActiveList<CoalCastBVHManager>();
}

TEST(CoalActiveDefaultUnit, DefaultPlaneIsCheckedAtOnePose)  // NOLINT
{
  CoalCastBVHManager manager;
  const LinkIdPair pair("floor", "ball");
  ASSERT_TRUE(manager.addCollisionObjects({ plane("floor"), sphere("ball", 0) }));
  Eigen::Isometry3d floor = Eigen::Isometry3d::Identity();
  floor.translation().z() = 1.0;
  manager.setCollisionObjectsTransform("floor", floor, floor);
  // The sphere of radius 0.5 m penetrates the plane by 0.25 m throughout its sweep.
  auto start = floor;
  start.translation() += Eigen::Vector3d(-1.0, 0.0, 0.25);
  auto end = start;
  end.translation().x() = 1.0;
  manager.setCollisionObjectsTransform("ball", start, end);
  expectPairs(manager, { pair });
  expectPairs(*manager.clone(), { pair });

  // Even the smallest distinct end pose must fail before changing any link in the batch.
  auto moved = floor;
  moved.translation().z() = std::nextafter(1.0, 2.0);
  EXPECT_THROW(manager.setCollisionObjectsTransform(std::vector<LinkId>{ "ball", "floor" },
                                                    tesseract::common::VectorIsometry3d{ end, floor },
                                                    tesseract::common::VectorIsometry3d{ end, moved }),
               std::runtime_error);
  EXPECT_EQ(manager.getCollisionObjectsTransform("ball").matrix(), start.matrix());
  expectPairs(manager, { pair });

  manager.setActiveCollisionObjects({ "elsewhere" });
  expectPairs(manager, {});
  const auto previous = manager.getActiveCollisionObjects();
  EXPECT_THROW(manager.setActiveCollisionObjects({ "ball", "floor" }), std::runtime_error);
  EXPECT_EQ(manager.getActiveCollisionObjects(), previous);
  expectPairs(manager, {});
  manager.setActiveCollisionObjects({});
  expectPairs(manager, { pair });

  // Both ends clear the plane by 0.25 m. Only the interior of the sweep intersects it.
  start.translation().z() = floor.translation().z() + 0.75;
  end.translation().z() = floor.translation().z() - 0.75;
  manager.setCollisionObjectsTransform("ball", start);
  expectPairs(manager, {});
  manager.setCollisionObjectsTransform("ball", end);
  expectPairs(manager, {});
  manager.setCollisionObjectsTransform("ball", start, end);
  expectPairs(manager, { pair });
}

TEST(CoalActiveDefaultUnit, NamedPlaneRejectedBeforeDisplacingAnyLink)  // NOLINT
{
  CoalCastBVHManager manager;
  manager.setActiveCollisionObjects({ "tool" });
  const auto original = sphere("tool", 0.25);
  ASSERT_TRUE(manager.addCollisionObjects({ original, sphere("fixture", -0.25) }));
  auto mixed = original;
  mixed.shapes.push_back(plane("tool").shapes.front());
  mixed.shape_poses.push_back(Eigen::Isometry3d::Identity());
  const auto ids = manager.getCollisionObjects();
  const auto active = manager.getActiveCollisionObjects();
  for (const bool batch : { false, true })
  {
    if (batch)
      EXPECT_THROW(manager.addCollisionObjects({ sphere("new", 0), mixed }), std::runtime_error);
    else
      EXPECT_THROW(manager.addCollisionObject(mixed.id, mixed.mask_id, mixed.shapes, mixed.shape_poses),
                   std::runtime_error);
    EXPECT_EQ(manager.getCollisionObjects(), ids);
    EXPECT_EQ(manager.getActiveCollisionObjects(), active);
    EXPECT_EQ(manager.getCollisionObjectGeometries(original.id), original.shapes);
    expectPairs(manager, { LinkIdPair("fixture", "tool") });
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
