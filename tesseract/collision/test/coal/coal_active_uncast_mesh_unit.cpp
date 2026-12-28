#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <stdexcept>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_utils.h>
#include <tesseract/collision/common.h>
#include <tesseract/common/contact_allowed_validator.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using namespace tesseract::collision::tesseract_collision_coal;
using tesseract::common::LinkId;
using tesseract::common::LinkIdPair;

namespace
{
/// Edge of the static box link, in metres.
constexpr double BOX_EDGE_M = 0.2;

/// Half the side of the square plate mesh, in metres. Far wider than the box, so the box's nearest
/// feature is always its bottom face over the plate's interior.
constexpr double PLATE_HALF_SIDE_M = 0.5;

/// Gap between the box's bottom face and the plate, in metres: inside MARGIN_M, clear of zero.
constexpr double GAP_M = 0.03;

/// Contact margin used by every test that expects a contact, in metres. Above GAP_M by 0.02.
constexpr double MARGIN_M = 0.05;

/// Accepted error on a reported distance, in metres: well above Coal's GJK tolerance (1e-6) on a
/// face-to-face separation, and three orders below GAP_M.
constexpr double DISTANCE_TOL_M = 1e-5;

/// A flat square plate in the z = 0 plane, two triangles, normal +z. The distance from any convex shape
/// above its interior is that shape's height above z = 0, which makes the expected distance exact.
CollisionShapePtr makePlateMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(-PLATE_HALF_SIDE_M, -PLATE_HALF_SIDE_M, 0.0);
  vertices->emplace_back(PLATE_HALF_SIDE_M, -PLATE_HALF_SIDE_M, 0.0);
  vertices->emplace_back(PLATE_HALF_SIDE_M, PLATE_HALF_SIDE_M, 0.0);
  vertices->emplace_back(-PLATE_HALF_SIDE_M, PLATE_HALF_SIDE_M, 0.0);

  auto faces = std::make_shared<Eigen::VectorXi>(8);
  *faces << 3, 0, 1, 2, 3, 0, 2, 3;
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/// Pose of the box link whose bottom face sits GAP_M above the plate at its identity pose.
Eigen::Isometry3d boxPoseAboveThePlate()
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(0.0, 0.0, (BOX_EDGE_M / 2.0) + GAP_M);
  return pose;
}

/// A plate pose far enough from the box that no margin used here reaches it.
Eigen::Isometry3d platePoseClearOfTheBox()
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(0.0, 0.0, -1.0);
  return pose;
}

/// Allows exactly one pair to be in contact.
class AllowOnePair : public tesseract::common::ContactAllowedValidator
{
public:
  explicit AllowOnePair(LinkIdPair pair) : pair_(std::move(pair)) {}
  bool operator()(const LinkIdPair& pair) const override { return pair == pair_; }

private:
  LinkIdPair pair_;
};

const LinkIdPair BOX_PLATE{ "box_link", "plate_link" };

ContactResultMap contactAll(ContinuousContactManager& manager)
{
  ContactResultMap result;
  manager.contactTest(result, ContactRequest(ContactTestType::ALL));
  return result;
}

/// The box-plate pair, every contact of it GAP_M apart. The box's bottom face lies over both plate triangles
/// (it straddles their shared diagonal), so an ALL request reports one contact per triangle: two.
void expectBoxPlateContactAtTheGap(const ContactResultMap& result)
{
  const auto it = result.find(BOX_PLATE);
  ASSERT_NE(it, result.end());
  ASSERT_EQ(it->second.size(), 2U);
  for (const auto& contact : it->second)
    EXPECT_NEAR(contact.distance, GAP_M, DISTANCE_TOL_M);
}

/// Whether @p fn throws a std::runtime_error whose message names @p link.
template <typename Fn>
bool throwsNaming(const Fn& fn, const std::string& link)
{
  try
  {
    fn();
  }
  catch (const std::runtime_error& e)
  {
    return std::string(e.what()).find("'" + link + "'") != std::string::npos;
  }
  return false;
}
}  // namespace

/**
 * @brief A link whose geometry Coal cannot sweep (a mesh) may be active in the cast manager as long as it is
 * never given a cast transform. It is collided at its one pose, unswept, as an active object: against static
 * links and against other active links, under the allowed-pair filter. A cast transform on it is refused by
 * name, and no mesh is ever swept.
 */
class ActiveUncastMeshUnit : public ::testing::Test
{
protected:
  void SetUp() override
  {
    checker_.addCollisionObject(
        "plate_link", 0, CollisionShapesConst{ makePlateMesh() }, { Eigen::Isometry3d::Identity() });
    checker_.addCollisionObject(
        "box_link",
        0,
        CollisionShapesConst{ std::make_shared<tesseract::geometry::Box>(BOX_EDGE_M, BOX_EDGE_M, BOX_EDGE_M) },
        { Eigen::Isometry3d::Identity() });
    checker_.setCollisionObjectsTransform("box_link", boxPoseAboveThePlate());

    // An empty active set means every link is active, so a test that wants the plate static names this
    // link instead. It sits far from both others.
    Eigen::Isometry3d far = Eigen::Isometry3d::Identity();
    far.translation() = Eigen::Vector3d(10.0, 10.0, 10.0);
    checker_.addCollisionObject(
        "far_link", 0, CollisionShapesConst{ std::make_shared<tesseract::geometry::Sphere>(0.1) }, { far });
    checker_.setDefaultCollisionMargin(MARGIN_M);
  }

  CoalCastBVHManager checker_;
};

TEST_F(ActiveUncastMeshUnit, DefaultActiveMeshCollidesAtItsSinglePose)  // NOLINT
{
  ASSERT_TRUE(checker_.getActiveCollisionObjects().empty());
  expectBoxPlateContactAtTheGap(contactAll(checker_));
  EXPECT_TRUE(throwsNaming(
      [&]() {
        checker_.setCollisionObjectsTransform("plate_link", Eigen::Isometry3d::Identity(), platePoseClearOfTheBox());
      },
      "plate_link"));
  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, ActiveMeshCollidesUnsweptAgainstAStaticLink)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });

  const auto* cast_cow = checker_.getCastCollisionObject("plate_link");
  ASSERT_NE(cast_cow, nullptr);
  EXPECT_TRUE(castCowNeedsSweptBuild(*cast_cow));

  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, InactiveMeshAgainstAStaticLinkIsNoPair)  // NOLINT
{
  // Plate and box both static: static links are never checked against each other, so the pair above exists
  // only because the mesh is active.
  checker_.setActiveCollisionObjects({ "far_link" });
  EXPECT_TRUE(contactAll(checker_).empty());
}

TEST_F(ActiveUncastMeshUnit, AllowedPairIsFiltered)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });
  checker_.setContactAllowedValidator(std::make_shared<AllowOnePair>(BOX_PLATE));
  EXPECT_TRUE(contactAll(checker_).empty());
}

TEST_F(ActiveUncastMeshUnit, ActiveMeshCollidesWithASweptActiveLink)  // NOLINT
{
  // Both links active: the box is swept, the mesh is collided at its one pose. The sweep starts clear of the
  // plate and ends GAP_M above it.
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });

  Eigen::Isometry3d start = boxPoseAboveThePlate();
  start.translation().x() += 2.0;
  checker_.setCollisionObjectsTransform("box_link", start, boxPoseAboveThePlate());

  const ContactResultMap result = contactAll(checker_);
  const auto it = result.find(BOX_PLATE);
  ASSERT_NE(it, result.end());
  ASSERT_FALSE(it->second.empty());
  EXPECT_NEAR(it->second.front().distance, GAP_M, DISTANCE_TOL_M);
}

TEST_F(ActiveUncastMeshUnit, CastTransformOnTheMeshIsANamedError)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });

  const Eigen::Isometry3d pose1 = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d pose2 = platePoseClearOfTheBox();

  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform("plate_link", pose1, pose2); }, "plate_link"));

  tesseract::common::LinkIdTransformMap map1{ { "box_link", boxPoseAboveThePlate() }, { "plate_link", pose1 } };
  tesseract::common::LinkIdTransformMap map2{ { "box_link", boxPoseAboveThePlate() }, { "plate_link", pose2 } };
  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform(map1, map2); }, "plate_link"));

  const std::vector<LinkId> ids{ "box_link", "plate_link" };
  const tesseract::common::VectorIsometry3d poses1{ boxPoseAboveThePlate(), pose1 };
  const tesseract::common::VectorIsometry3d poses2{ boxPoseAboveThePlate(), pose2 };
  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform(ids, poses1, poses2); }, "plate_link"));
}

TEST_F(ActiveUncastMeshUnit, RefusedCastTransformLeavesTheManagerUntouched)  // NOLINT
{
  // A batch naming the mesh is refused before any link in it is written: the box, listed first, keeps its
  // pose and no sweep, and the mesh keeps its pose.
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });

  Eigen::Isometry3d box_far = boxPoseAboveThePlate();
  box_far.translation().x() += 2.0;
  const std::vector<LinkId> ids{ "box_link", "plate_link" };
  const tesseract::common::VectorIsometry3d poses1{ box_far, platePoseClearOfTheBox() };
  const tesseract::common::VectorIsometry3d poses2{ box_far, Eigen::Isometry3d::Identity() };
  EXPECT_THROW(checker_.setCollisionObjectsTransform(ids, poses1, poses2), std::runtime_error);  // NOLINT

  EXPECT_TRUE(checker_.getCollisionObjectsTransform("box_link").isApprox(boxPoseAboveThePlate()));
  EXPECT_TRUE(checker_.getCollisionObjectsTransform("plate_link").isApprox(Eigen::Isometry3d::Identity()));
  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, CastTransformOnADisabledActiveMeshIsANamedError)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });
  checker_.disableCollisionObject("plate_link");
  EXPECT_TRUE(throwsNaming(
      [&] {
        checker_.setCollisionObjectsTransform("plate_link", Eigen::Isometry3d::Identity(), platePoseClearOfTheBox());
      },
      "plate_link"));
}

TEST_F(ActiveUncastMeshUnit, CloneKeepsTheMeshUncast)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });

  auto clone = checker_.clone();
  auto* cast_clone = dynamic_cast<CoalCastBVHManager*>(clone.get());
  ASSERT_NE(cast_clone, nullptr);

  const auto* cast_cow = cast_clone->getCastCollisionObject("plate_link");
  ASSERT_NE(cast_cow, nullptr);
  EXPECT_TRUE(castCowNeedsSweptBuild(*cast_cow));

  expectBoxPlateContactAtTheGap(contactAll(*cast_clone));

  EXPECT_TRUE(throwsNaming(
      [&] {
        cast_clone->setCollisionObjectsTransform("plate_link", Eigen::Isometry3d::Identity(), platePoseClearOfTheBox());
      },
      "plate_link"));
}

TEST_F(ActiveUncastMeshUnit, ActiveStaticActiveRoundTrip)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });
  expectBoxPlateContactAtTheGap(contactAll(checker_));

  checker_.setActiveCollisionObjects({ "far_link" });
  EXPECT_TRUE(contactAll(checker_).empty());
  EXPECT_TRUE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("plate_link")));

  // Moved while static, so the re-promotion has to carry the new pose into the dynamic tree.
  checker_.setCollisionObjectsTransform("plate_link", platePoseClearOfTheBox());
  checker_.setActiveCollisionObjects({ "plate_link" });
  EXPECT_TRUE(contactAll(checker_).empty());

  checker_.setCollisionObjectsTransform("plate_link", Eigen::Isometry3d::Identity());
  expectBoxPlateContactAtTheGap(contactAll(checker_));
  EXPECT_TRUE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("plate_link")));
}

TEST_F(ActiveUncastMeshUnit, SinglePoseTransformMovesTheMesh)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });

  checker_.setCollisionObjectsTransform("plate_link", platePoseClearOfTheBox());
  EXPECT_TRUE(contactAll(checker_).empty());

  checker_.setCollisionObjectsTransform(
      tesseract::common::LinkIdTransformMap{ { "plate_link", Eigen::Isometry3d::Identity() } });
  expectBoxPlateContactAtTheGap(contactAll(checker_));

  checker_.setCollisionObjectsTransform(std::vector<LinkId>{ "plate_link" },
                                        tesseract::common::VectorIsometry3d{ platePoseClearOfTheBox() });
  EXPECT_TRUE(contactAll(checker_).empty());
}

TEST_F(ActiveUncastMeshUnit, MarginChangeReachesTheActiveMesh)  // NOLINT
{
  // The box is static and keeps its own AABB; the margin has to grow the mesh's AABB in the dynamic tree too,
  // or the broadphase drops the pair.
  checker_.setDefaultCollisionMargin(0.0);
  checker_.setActiveCollisionObjects({ "plate_link" });
  EXPECT_TRUE(contactAll(checker_).empty());

  checker_.setDefaultCollisionMargin(MARGIN_M);
  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, DisableAndEnableTheActiveMesh)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link" });

  checker_.disableCollisionObject("plate_link");
  EXPECT_TRUE(contactAll(checker_).empty());

  // Moved while disabled: enabling it has to find it where it now is.
  checker_.setCollisionObjectsTransform("plate_link", platePoseClearOfTheBox());
  checker_.enableCollisionObject("plate_link");
  EXPECT_TRUE(contactAll(checker_).empty());

  checker_.setCollisionObjectsTransform("plate_link", Eigen::Isometry3d::Identity());
  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, RemovingTheActiveMeshLeavesNoPair)  // NOLINT
{
  // far_link keeps the active set non-empty once plate_link is removed: an empty set makes every link active.
  checker_.setActiveCollisionObjects({ "plate_link", "far_link" });
  EXPECT_TRUE(checker_.removeCollisionObject("plate_link"));
  EXPECT_TRUE(contactAll(checker_).empty());

  // Removal also drops the link from the active set, so the re-added plate is static until named again.
  checker_.addCollisionObject(
      "plate_link", 0, CollisionShapesConst{ makePlateMesh() }, { Eigen::Isometry3d::Identity() });
  EXPECT_TRUE(contactAll(checker_).empty());
  checker_.setActiveCollisionObjects({ "plate_link" });
  expectBoxPlateContactAtTheGap(contactAll(checker_));

  EXPECT_TRUE(checker_.removeCollisionObjects({ "plate_link" }));
  EXPECT_TRUE(contactAll(checker_).empty());
}

TEST_F(ActiveUncastMeshUnit, AddOfAMeshNamedActive)  // NOLINT
{
  // The single-object add applies the active set to the link it has just added.
  ASSERT_TRUE(checker_.removeCollisionObject("plate_link"));
  checker_.setActiveCollisionObjects({ "plate_link" });
  checker_.addCollisionObject(
      "plate_link", 0, CollisionShapesConst{ makePlateMesh() }, { Eigen::Isometry3d::Identity() });

  const auto* cast_cow = checker_.getCastCollisionObject("plate_link");
  ASSERT_NE(cast_cow, nullptr);
  EXPECT_TRUE(castCowNeedsSweptBuild(*cast_cow));
  expectBoxPlateContactAtTheGap(contactAll(checker_));
}

TEST_F(ActiveUncastMeshUnit, BulkAddOfAMeshNamedActive)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link", "second_plate_link" });

  Eigen::Isometry3d beside = Eigen::Isometry3d::Identity();
  beside.translation().x() = 3.0;
  EXPECT_TRUE(checker_.addCollisionObjects(
      { CollisionObjectSpec{ "second_plate_link", 0, CollisionShapesConst{ makePlateMesh() }, { beside } } }));

  const auto* cast_cow = checker_.getCastCollisionObject("second_plate_link");
  ASSERT_NE(cast_cow, nullptr);
  EXPECT_TRUE(castCowNeedsSweptBuild(*cast_cow));

  // The second plate is active, clear of everything; the first still reports its one contact.
  const ContactResultMap result = contactAll(checker_);
  expectBoxPlateContactAtTheGap(result);
  EXPECT_EQ(result.size(), 1U);
}

/// @p pose moved by one picometre along x: a real motion, far below any tolerance a comparison could use.
static Eigen::Isometry3d nudgedByOnePicometre(const Eigen::Isometry3d& pose)
{
  Eigen::Isometry3d nudged = pose;
  nudged.translation().x() += 1e-12;
  return nudged;
}

TEST_F(ActiveUncastMeshUnit, EqualPosesOnTheMeshAreASinglePoseUpdate)  // NOLINT
{
  // The environment applies a state to a continuous manager by sweeping each active link from its pose to that
  // same pose. On a link with no swept form that is a single-pose update: applied, no throw, still unswept.
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });
  const Eigen::Isometry3d clear = platePoseClearOfTheBox();
  const Eigen::Isometry3d at_origin = Eigen::Isometry3d::Identity();

  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform("plate_link", clear, clear));  // NOLINT
  EXPECT_TRUE(contactAll(checker_).empty());
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform("plate_link", at_origin, at_origin));  // NOLINT
  expectBoxPlateContactAtTheGap(contactAll(checker_));

  const tesseract::common::LinkIdTransformMap map_clear{ { "plate_link", clear } };
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform(map_clear, map_clear));  // NOLINT
  EXPECT_TRUE(contactAll(checker_).empty());

  const std::vector<LinkId> ids{ "plate_link" };
  const tesseract::common::VectorIsometry3d poses{ at_origin };
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform(ids, poses, poses));  // NOLINT
  expectBoxPlateContactAtTheGap(contactAll(checker_));

  EXPECT_TRUE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("plate_link")));
}

TEST_F(ActiveUncastMeshUnit, PosesOnePicometreApartAreANamedError)  // NOLINT
{
  // Equality is exact: a motion of any size asks for a sweep the mesh does not have, and is refused rather than
  // dropped.
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });
  const Eigen::Isometry3d pose1 = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d pose2 = nudgedByOnePicometre(pose1);
  ASSERT_FALSE(pose1.matrix() == pose2.matrix());

  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform("plate_link", pose1, pose2); }, "plate_link"));

  const tesseract::common::LinkIdTransformMap map1{ { "box_link", boxPoseAboveThePlate() }, { "plate_link", pose1 } };
  const tesseract::common::LinkIdTransformMap map2{ { "box_link", boxPoseAboveThePlate() }, { "plate_link", pose2 } };
  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform(map1, map2); }, "plate_link"));

  const std::vector<LinkId> ids{ "box_link", "plate_link" };
  const tesseract::common::VectorIsometry3d poses1{ boxPoseAboveThePlate(), pose1 };
  const tesseract::common::VectorIsometry3d poses2{ boxPoseAboveThePlate(), pose2 };
  EXPECT_TRUE(throwsNaming([&] { checker_.setCollisionObjectsTransform(ids, poses1, poses2); }, "plate_link"));
}

TEST_F(ActiveUncastMeshUnit, BatchSweepsThePrimitiveAndLeavesTheMeshUnswept)  // NOLINT
{
  // One batch: the box swept from clear of the plate to GAP_M above it, the mesh at equal poses. The contact
  // exists only through the box's sweep (its start pose is 2 m away), and moving the mesh clear in the same kind
  // of batch removes it, so both halves of the batch were applied.
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });
  Eigen::Isometry3d box_start = boxPoseAboveThePlate();
  box_start.translation().x() += 2.0;
  const Eigen::Isometry3d at_origin = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d clear = platePoseClearOfTheBox();

  const std::vector<LinkId> ids{ "box_link", "plate_link" };
  const tesseract::common::VectorIsometry3d poses1{ box_start, at_origin };
  const tesseract::common::VectorIsometry3d poses2{ boxPoseAboveThePlate(), at_origin };
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform(ids, poses1, poses2));  // NOLINT

  ContactResultMap result = contactAll(checker_);
  auto it = result.find(BOX_PLATE);
  ASSERT_NE(it, result.end());
  ASSERT_FALSE(it->second.empty());
  EXPECT_NEAR(it->second.front().distance, GAP_M, DISTANCE_TOL_M);
  EXPECT_FALSE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("box_link")));
  EXPECT_TRUE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("plate_link")));

  const tesseract::common::LinkIdTransformMap map1{ { "box_link", box_start }, { "plate_link", clear } };
  const tesseract::common::LinkIdTransformMap map2{ { "box_link", boxPoseAboveThePlate() }, { "plate_link", clear } };
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform(map1, map2));  // NOLINT
  EXPECT_TRUE(contactAll(checker_).empty());

  // Back at the origin through the map: the sweep reaches the plate again.
  const tesseract::common::LinkIdTransformMap map3{ { "box_link", box_start }, { "plate_link", at_origin } };
  const tesseract::common::LinkIdTransformMap map4{ { "box_link", boxPoseAboveThePlate() },
                                                    { "plate_link", at_origin } };
  EXPECT_NO_THROW(checker_.setCollisionObjectsTransform(map3, map4));  // NOLINT
  result = contactAll(checker_);
  it = result.find(BOX_PLATE);
  ASSERT_NE(it, result.end());
  EXPECT_NEAR(it->second.front().distance, GAP_M, DISTANCE_TOL_M);
  EXPECT_TRUE(castCowNeedsSweptBuild(*checker_.getCastCollisionObject("plate_link")));
}

TEST_F(ActiveUncastMeshUnit, CloneTakesEqualPosesAndRefusesDistinctOnes)  // NOLINT
{
  checker_.setActiveCollisionObjects({ "plate_link", "box_link" });

  auto clone = checker_.clone();
  auto* cast_clone = dynamic_cast<CoalCastBVHManager*>(clone.get());
  ASSERT_NE(cast_clone, nullptr);

  const Eigen::Isometry3d clear = platePoseClearOfTheBox();
  EXPECT_NO_THROW(cast_clone->setCollisionObjectsTransform("plate_link", clear, clear));  // NOLINT
  EXPECT_TRUE(contactAll(*cast_clone).empty());
  const std::vector<LinkId> ids{ "plate_link" };
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  EXPECT_NO_THROW(cast_clone->setCollisionObjectsTransform(ids, poses, poses));  // NOLINT
  expectBoxPlateContactAtTheGap(contactAll(*cast_clone));
  EXPECT_TRUE(castCowNeedsSweptBuild(*cast_clone->getCastCollisionObject("plate_link")));

  EXPECT_TRUE(
      throwsNaming([&] { cast_clone->setCollisionObjectsTransform("plate_link", clear, nudgedByOnePicometre(clear)); },
                   "plate_link"));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
