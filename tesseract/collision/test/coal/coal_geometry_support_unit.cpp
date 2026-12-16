#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <octomap/OcTree.h>
#include <coal/shape/geometric_shapes.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/collision/coal/coal_utils.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/common/types.h>

namespace tesseract::collision::tesseract_collision_coal
{
namespace
{
/// Octree leaf edge [m], and the centres of the two occupied leaves of the test octree.
constexpr double LEAF = 0.1;
const tesseract::common::VectorVector3d LEAF_CENTRES{ Eigen::Vector3d(0.05, 0.05, 0.05),
                                                      Eigen::Vector3d(0.55, -0.25, 0.15) };
constexpr double TOL = 1e-12;

std::shared_ptr<tesseract::geometry::Octree> makeSphereOctree(tesseract::geometry::OctreeSubType sub_type)
{
  auto tree = std::make_shared<octomap::OcTree>(LEAF);
  for (const auto& centre : LEAF_CENTRES)
    tree->updateNode(centre.x(), centre.y(), centre.z(), true);
  return std::make_shared<tesseract::geometry::Octree>(tree, sub_type);
}

std::shared_ptr<tesseract::geometry::PolygonMesh> makePolygonMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(0, 0, 0);
  vertices->emplace_back(1, 0, 0);
  vertices->emplace_back(0, 1, 0);
  auto faces = std::make_shared<Eigen::VectorXi>(4);
  (*faces) << 3, 0, 1, 2;
  return std::make_shared<tesseract::geometry::PolygonMesh>(vertices, faces, 1);
}

std::shared_ptr<tesseract::geometry::Mesh> makeEmptyMesh()
{
  return std::make_shared<tesseract::geometry::Mesh>(
      std::make_shared<tesseract::common::VectorVector3d>(), std::make_shared<Eigen::VectorXi>(), 0);
}

/// Add @p geometry to @p checker as link @p link and expect a refusal naming the link and the type.
template <class Manager>
void expectRefused(Manager& checker,
                   const std::string& link,
                   const CollisionShapePtr& geometry,
                   const std::string& type_name)
{
  try
  {
    checker.addCollisionObject(link, 0, { geometry }, { Eigen::Isometry3d::Identity() });
    ADD_FAILURE() << "adding a link with " << type_name << " geometry did not throw";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("'" + link + "'"), std::string::npos) << e.what();
    EXPECT_NE(std::string(e.what()).find(type_name), std::string::npos) << e.what();
  }
  EXPECT_FALSE(checker.hasCollisionObject(link));
}
}  // namespace

TEST(CoalGeometrySupportUnit, SphereOctreeBecomesOneSpherePerOccupiedLeaf)  // NOLINT
{
  // Bullet's radii (bullet_utils.cpp, createShapePrimitive for an Octree): half the leaf edge inside the
  // leaf, half its face diagonal around it.
  using tesseract::geometry::OctreeSubType;
  for (const auto& [sub_type, radius] : { std::pair{ OctreeSubType::SPHERE_INSIDE, LEAF / 2.0 },
                                          std::pair{ OctreeSubType::SPHERE_OUTSIDE, std::sqrt(2.0) * LEAF / 2.0 } })
  {
    Eigen::Isometry3d shape_pose = Eigen::Isometry3d::Identity();
    shape_pose.translation() = Eigen::Vector3d(1, 2, 3);
    shape_pose.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto cow = createCoalCollisionObject("octree_link", 0, { makeSphereOctree(sub_type) }, { shape_pose }, true);
    ASSERT_NE(cow, nullptr);

    Eigen::Isometry3d link_pose = Eigen::Isometry3d::Identity();
    link_pose.translation() = Eigen::Vector3d(-0.5, 0.25, 1.0);
    cow->setCollisionObjectsTransform(link_pose);

    const auto& objects = cow->getCollisionObjects();
    ASSERT_EQ(objects.size(), LEAF_CENTRES.size());
    std::vector<bool> seen(LEAF_CENTRES.size(), false);
    for (std::size_t i = 0; i < objects.size(); ++i)
    {
      const auto* sphere = dynamic_cast<const coal::Sphere*>(objects[i]->collisionGeometryPtr());
      ASSERT_NE(sphere, nullptr);
      EXPECT_NEAR(sphere->radius, radius, TOL);
      EXPECT_EQ(objects[i]->getSourceShapeIndex(), 0);
      EXPECT_EQ(objects[i]->getSourceSubshapeIndex(), static_cast<int>(i));

      // Each sphere sits at a leaf centre, carried by the shape pose and then the link pose.
      const Eigen::Vector3d local = objects[i]->getLocalOffset();
      const auto match = std::find_if(
          LEAF_CENTRES.begin(), LEAF_CENTRES.end(), [&](const Eigen::Vector3d& c) { return (c - local).norm() < TOL; });
      ASSERT_NE(match, LEAF_CENTRES.end()) << local.transpose();
      seen[static_cast<std::size_t>(std::distance(LEAF_CENTRES.begin(), match))] = true;
      const Eigen::Vector3d world = link_pose * shape_pose * local;
      EXPECT_TRUE(objects[i]->getTranslation().isApprox(world, TOL)) << objects[i]->getTranslation().transpose();
    }
    EXPECT_TRUE(std::all_of(seen.begin(), seen.end(), [](bool s) { return s; }));

    // Swept, each leaf becomes a cast hull at its own pose.
    auto cast_cow = makeCastCollisionObject(cow, /*build_swept=*/true, /*d_arc_compensation=*/false);
    const auto& cast_objects = cast_cow->getCollisionObjects();
    ASSERT_EQ(cast_objects.size(), objects.size());
    const auto& cast_poses = cast_cow->getCollisionGeometriesTransforms();
    for (std::size_t i = 0; i < cast_objects.size(); ++i)
    {
      const auto index = static_cast<std::size_t>(cast_objects[i]->getShapeIndex());
      EXPECT_TRUE(cast_poses.at(index).translation().isApprox(shape_pose * objects[i]->getLocalOffset(), TOL));
      EXPECT_TRUE(cast_objects[i]->getTranslation().isApprox(objects[i]->getTranslation(), TOL));
      EXPECT_EQ(cast_objects[i]->getSourceSubshapeIndex(), objects[i]->getSourceSubshapeIndex());
    }
  }
}

TEST(CoalGeometrySupportUnit, ManagersRefuseGeometryWithoutACoalShape)  // NOLINT
{
  CoalDiscreteBVHManager discrete;
  expectRefused(discrete, "polygon_link", makePolygonMesh(), "POLYGON_MESH");
  expectRefused(discrete, "empty_mesh_link", makeEmptyMesh(), "MESH");

  CoalCastBVHManager cast;
  expectRefused(cast, "polygon_link", makePolygonMesh(), "POLYGON_MESH");
  expectRefused(cast, "empty_mesh_link", makeEmptyMesh(), "MESH");
}

TEST(CoalGeometrySupportUnit, ACompoundMemberWithoutACoalShapeRefusesTheLink)  // NOLINT
{
  std::vector<tesseract::geometry::PolygonMesh::Ptr> members{ makePolygonMesh(), makeEmptyMesh() };
  CoalDiscreteBVHManager checker;
  expectRefused(checker, "compound_link", std::make_shared<tesseract::geometry::CompoundMesh>(members), "MESH");
}

TEST(CoalGeometrySupportUnit, ARefusedSpecAddsNothingFromItsBatch)  // NOLINT
{
  CollisionObjectSpec good{
    "good_link", 0, { std::make_shared<tesseract::geometry::Sphere>(0.1) }, { Eigen::Isometry3d::Identity() }
  };
  CollisionObjectSpec bad{ "polygon_link", 0, { makePolygonMesh() }, { Eigen::Isometry3d::Identity() } };

  CoalDiscreteBVHManager checker;
  EXPECT_THROW(checker.addCollisionObjects({ good, bad }), std::runtime_error);  // NOLINT
  EXPECT_FALSE(checker.hasCollisionObject("good_link"));
  EXPECT_FALSE(checker.hasCollisionObject("polygon_link"));
}
}  // namespace tesseract::collision::tesseract_collision_coal

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
