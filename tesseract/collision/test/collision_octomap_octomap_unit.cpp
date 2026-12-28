#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cmath>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_octomap_octomap_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/collision/coal/coal_cast_managers.h>

using namespace tesseract::collision;

// The closest centres are 1.2 m apart. One sphere touches its leaf's corner, the other a face.
namespace
{
const double SPHERE_PAIR_DISTANCE = 1.2 - std::hypot(0.5, 0.5, 0.5) - 0.5;
}  // namespace

// ---- Bullet: SPHERE_OUTSIDE vs SPHERE_INSIDE ----

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract::collision::BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker,
                      -0.0071,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract::collision::BulletDiscreteBVHManager checker;
  test_suite::runTest(checker,
                      -0.0071,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract::collision::BulletCastSimpleManager checker;
  test_suite::runTest(checker,
                      -0.0071,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract::collision::BulletCastBVHManager checker;
  test_suite::runTest(checker,
                      -0.0071,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

// ---- Coal: BOX vs BOX ----

TEST(TesseractCollisionUnit, CoalDiscreteBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract_collision_coal::CoalDiscreteBVHManager checker;
  test_suite::runTest(checker, 0.2, tesseract::geometry::OctreeSubType::BOX, tesseract::geometry::OctreeSubType::BOX);
}

TEST(TesseractCollisionUnit, CoalContinuousBVHCollisionOctomapOctomapUnit)  // NOLINT
{
  tesseract_collision_coal::CoalCastBVHManager checker;
  test_suite::runTest(checker, 0.2, tesseract::geometry::OctreeSubType::BOX, tesseract::geometry::OctreeSubType::BOX);
}

// ---- Coal: SPHERE_OUTSIDE vs SPHERE_INSIDE ----

TEST(TesseractCollisionUnit, CoalDiscreteBVHCollisionOctomapSphereOctomapUnit)  // NOLINT
{
  tesseract_collision_coal::CoalDiscreteBVHManager checker;
  test_suite::runTest(checker,
                      SPHERE_PAIR_DISTANCE,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

TEST(TesseractCollisionUnit, CoalContinuousBVHCollisionOctomapSphereOctomapUnit)  // NOLINT
{
  tesseract_collision_coal::CoalCastBVHManager checker;
  test_suite::runTest(checker,
                      SPHERE_PAIR_DISTANCE,
                      tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE,
                      tesseract::geometry::OctreeSubType::SPHERE_INSIDE);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
