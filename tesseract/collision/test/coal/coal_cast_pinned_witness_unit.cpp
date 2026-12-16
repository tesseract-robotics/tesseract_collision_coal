/**
 * @brief A contact pinned to one end of a sweep reports its witness as the local point.
 *
 * A cube moves straight off or onto a sphere that sits beside the centre of the cube's bottom face. The
 * contact is pinned to the start (CCType_Time0) or to the end (CCType_Time1) of the sweep, and the nearest
 * point of the cube is the point of its face straight above the sphere's centre, not the face's centre.
 * nearest_points_local is that point through the link's start pose, as Bullet's calculateContinuousData
 * reports it: the start pose times the local point is the world contact point. Once with the sphere static,
 * through a single sweep, and once with both links moving, through the pair's relative sweep.
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <memory>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using tesseract::collision::tesseract_collision_coal::CoalCastBVHManager;
using tesseract::common::LinkId;

namespace
{
constexpr double BOX = 0.2;
constexpr double HALF = 0.5 * BOX;
constexpr double RADIUS = 0.1;
/// Height of the cube's centre above the sphere's when they are nearest.
constexpr double HEIGHT = 0.4;
/// How far the sphere sits beside the centre of the cube's bottom face.
constexpr double OFFSET = 0.05;
/// How far the cube lifts, and the sphere drops when it moves too.
constexpr double LIFT = 0.3;
constexpr double DROP = 0.2;
/// The narrowphase fixes a witness to its convergence tolerance, in a scene whose lengths are 0.1 to 1.
constexpr double TOLERANCE = 1e-6;

Eigen::Isometry3d at(double x, double y, double z)
{
  Eigen::Isometry3d tf{ Eigen::Isometry3d::Identity() };
  tf.translation() = Eigen::Vector3d(x, y, z);
  return tf;
}

void addShape(CoalCastBVHManager& checker, const std::string& link, const CollisionShapeConstPtr& shape)
{
  const CollisionShapesConst shapes{ shape };
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject(LinkId(link), 0, shapes, poses, true);
}

/// A cube "cube" and a sphere "ball", with @p ball_active saying whether the sphere moves too.
void addCubeAndBall(CoalCastBVHManager& checker, bool ball_active)
{
  addShape(checker, "cube", std::make_shared<tesseract::geometry::Box>(BOX, BOX, BOX));
  addShape(checker, "ball", std::make_shared<tesseract::geometry::Sphere>(RADIUS));
  if (ball_active)
    checker.setActiveCollisionObjects({ LinkId("cube"), LinkId("ball") });
  else
    checker.setActiveCollisionObjects({ LinkId("cube") });
  checker.setDefaultCollisionMargin(0.5);
}

ContactResult onlyContact(CoalCastBVHManager& checker)
{
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector flat;
  result.flattenMoveResults(flat);
  EXPECT_EQ(flat.size(), 1U);
  return (flat.size() == 1U) ? flat[0] : ContactResult();
}

std::size_t slotOf(const ContactResult& contact, const std::string& link)
{
  return (contact.link_ids[0].name() == link) ? 0U : 1U;
}

/// The cube's and the ball's poses where they are nearest.
Eigen::Isometry3d cubeNear() { return at(OFFSET, 0.0, HEIGHT); }
Eigen::Isometry3d cubeFar() { return at(OFFSET, 0.0, HEIGHT + LIFT); }
Eigen::Isometry3d ballNear() { return at(0.0, 0.0, 0.0); }
Eigen::Isometry3d ballFar() { return at(0.0, 0.0, -DROP); }

/// Check one link's fields: the contact's type and time, and the local point @p witness_world taken back
/// through the link's start pose @p start.
void expectPinned(const ContactResult& contact,
                  std::size_t slot,
                  ContinuousCollisionType type,
                  const Eigen::Isometry3d& start,
                  const Eigen::Vector3d& witness_world)
{
  EXPECT_EQ(contact.cc_type[slot], type);
  EXPECT_EQ(contact.cc_time[slot], (type == ContinuousCollisionType::CCType_Time0) ? 0.0 : 1.0);
  EXPECT_LT((contact.nearest_points[slot] - witness_world).norm(), TOLERANCE);
  EXPECT_LT((contact.nearest_points_local[slot] - start.inverse() * witness_world).norm(), TOLERANCE);
  EXPECT_LT((contact.transform[slot] * contact.nearest_points_local[slot] - contact.nearest_points[slot]).norm(),
            TOLERANCE);
}

/// The cube's witness, straight above the ball's centre on its bottom face where the two are nearest.
const Eigen::Vector3d CUBE_WITNESS(0.0, 0.0, HEIGHT - HALF);
/// The ball's witness, its top where the two are nearest.
const Eigen::Vector3d BALL_WITNESS(0.0, 0.0, RADIUS);
}  // namespace

TEST(CoalCastPinnedWitnessUnit, SingleSweepReportsTheWitness)  // NOLINT
{
  for (const bool receding : { true, false })
  {
    SCOPED_TRACE(receding ? "receding" : "approaching");
    CoalCastBVHManager checker;
    addCubeAndBall(checker, false);
    checker.setCollisionObjectsTransform("ball", ballNear());
    const Eigen::Isometry3d start = receding ? cubeNear() : cubeFar();
    checker.setCollisionObjectsTransform("cube", start, receding ? cubeFar() : cubeNear());
    const ContactResult contact = onlyContact(checker);

    EXPECT_NEAR(contact.distance, HEIGHT - HALF - RADIUS, TOLERANCE);
    const auto type = receding ? ContinuousCollisionType::CCType_Time0 : ContinuousCollisionType::CCType_Time1;
    expectPinned(contact, slotOf(contact, "cube"), type, start, CUBE_WITNESS);
    // Not the centre of the face: the two are OFFSET apart.
    const Eigen::Vector3d face_centre = start.inverse() * Eigen::Vector3d(OFFSET, 0.0, HEIGHT - HALF);
    EXPECT_NEAR((contact.nearest_points_local[slotOf(contact, "cube")] - face_centre).norm(), OFFSET, TOLERANCE);
  }
}

TEST(CoalCastPinnedWitnessUnit, PairOfMovingLinksReportsEachWitness)  // NOLINT
{
  // Both links move, so the pair is collided through its relative sweep, in a frame where the held link stays
  // at its start pose. Each link's local point is its own witness through its own start pose.
  for (const bool parting : { true, false })
  {
    SCOPED_TRACE(parting ? "parting" : "closing");
    CoalCastBVHManager checker;
    addCubeAndBall(checker, true);
    const Eigen::Isometry3d cube_start = parting ? cubeNear() : cubeFar();
    const Eigen::Isometry3d ball_start = parting ? ballNear() : ballFar();
    checker.setCollisionObjectsTransform("cube", cube_start, parting ? cubeFar() : cubeNear());
    checker.setCollisionObjectsTransform("ball", ball_start, parting ? ballFar() : ballNear());
    const ContactResult contact = onlyContact(checker);

    EXPECT_NEAR(contact.distance, HEIGHT - HALF - RADIUS, TOLERANCE);
    const auto type = parting ? ContinuousCollisionType::CCType_Time0 : ContinuousCollisionType::CCType_Time1;
    expectPinned(contact, slotOf(contact, "cube"), type, cube_start, CUBE_WITNESS);
    expectPinned(contact, slotOf(contact, "ball"), type, ball_start, BALL_WITNESS);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
