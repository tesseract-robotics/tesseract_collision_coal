#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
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
// A cube "hub" centred on a vertical axis, and a stick "arm" lying along x from STICK_INNER to STICK_OUTER,
// which turns about that axis by TURN while both links rise together by LIFT. Relative to the hub the arm only
// turns, so its inner end face stays STICK_INNER from the axis throughout, and the hub's corner nearest it
// lies HUB_HALF * sqrt(2) from the axis at 45 degrees, inside the arm's turn. Every other point of the arm is
// farther from the axis and every other point of the hub nearer to it, so the motion is clear by CLEARANCE.
constexpr double HUB_HALF = 0.1;
constexpr double STICK_INNER = 0.2;
constexpr double STICK_OUTER = 0.4;
constexpr double STICK_THICKNESS = 0.02;
constexpr double TURN = 0.9 * M_PI;
constexpr double LIFT = 0.1;
const double CLEARANCE = STICK_INNER - HUB_HALF * std::sqrt(2.0);

// The narrowphase's distance tolerance: GJK converges on a relative duality gap of 1e-6 of the shapes' size,
// which is below a millimetre's thousandth here.
constexpr double DISTANCE_TOLERANCE = 1e-6;

Eigen::Isometry3d lifted(double z)
{
  Eigen::Isometry3d tf{ Eigen::Isometry3d::Identity() };
  tf.translation().z() = z;
  return tf;
}

void addLink(ContinuousContactManager& checker,
             const std::string& link,
             const std::shared_ptr<tesseract::geometry::Geometry>& shape,
             const Eigen::Isometry3d& shape_pose)
{
  const CollisionShapesConst shapes{ shape };
  const tesseract::common::VectorIsometry3d poses{ shape_pose };
  checker.addCollisionObject(LinkId(link), 0, shapes, poses, true);
}

/// The hub and the arm, both active, the arm's origin on the hub's axis, swept through the turn.
void addTurningArm(CoalCastBVHManager& checker, double margin)
{
  const double size = 2.0 * HUB_HALF;
  addLink(checker, "hub", std::make_shared<tesseract::geometry::Box>(size, size, size), Eigen::Isometry3d::Identity());
  Eigen::Isometry3d stick_pose{ Eigen::Isometry3d::Identity() };
  stick_pose.translation().x() = 0.5 * (STICK_INNER + STICK_OUTER);
  addLink(checker,
          "arm",
          std::make_shared<tesseract::geometry::Box>(STICK_OUTER - STICK_INNER, STICK_THICKNESS, STICK_THICKNESS),
          stick_pose);
  checker.setActiveCollisionObjects({ LinkId("hub"), LinkId("arm") });
  checker.setDefaultCollisionMargin(margin);

  Eigen::Isometry3d arm_end = lifted(LIFT);
  arm_end.linear() = Eigen::AngleAxisd(TURN, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  checker.setCollisionObjectsTransform("hub", lifted(0.0), lifted(LIFT));
  checker.setCollisionObjectsTransform("arm", lifted(0.0), arm_end);
}

ContactResultVector contacts(ContinuousContactManager& checker)
{
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector flat;
  result.flattenMoveResults(flat);
  return flat;
}
}  // namespace

// The hull of the arm's two end poses holds the chord across the turn, which passes through the hub: one cast
// of the whole turn reads a contact the motion does not have.
TEST(CoalCastRelativeTurnUnit, ClearTurnReportsNoContact)  // NOLINT
{
  ASSERT_GT(CLEARANCE, 0.0);
  CoalCastBVHManager checker;
  addTurningArm(checker, 0.0);
  EXPECT_TRUE(contacts(checker).empty());
}

// Within reach the turn is reported no nearer than its clearance less the bound on a part's hull, and no
// farther than the clearance itself: each part's hull holds the arm at the part's two ends.
TEST(CoalCastRelativeTurnUnit, ClearTurnReadsItsClearanceWithinThePartBound)  // NOLINT
{
  CoalCastBVHManager checker;
  addTurningArm(checker, 2.0 * CLEARANCE);
  const ContactResultVector found = contacts(checker);
  ASSERT_EQ(found.size(), 1U);

  // A part bends from its arc by at most the sagitta of a point at the arm's bound radius over an eighth of a
  // turn; see kPairSweepMaxPartTurn.
  const double half_diagonal =
      0.5 * std::sqrt(std::pow(STICK_OUTER - STICK_INNER, 2) + 2.0 * std::pow(STICK_THICKNESS, 2));
  const double part_bound = half_diagonal * (1.0 - std::cos(M_PI / 8.0));
  EXPECT_LE(found[0].distance, CLEARANCE + DISTANCE_TOLERANCE);
  EXPECT_GE(found[0].distance, CLEARANCE - part_bound);

  // The nearest part lies inside the turn, so the contact is between its ends.
  for (std::size_t i = 0; i < 2; ++i)
  {
    EXPECT_EQ(found[0].cc_type[i], ContinuousCollisionType::CCType_Between);
    EXPECT_GT(found[0].cc_time[i], 0.0);
    EXPECT_LT(found[0].cc_time[i], 1.0);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
