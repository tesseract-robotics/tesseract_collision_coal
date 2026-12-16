/**
 * @brief ClosestQuery::DISTANCE answers CLOSEST on a mesh-shape pair through Coal's bounded distance query.
 *
 * Two questions, in this order. Which requests does the distance query answer: CLOSEST on a pair of one mesh
 * and one shape, and nothing else. And is its answer the one the collision query gives: the same pairs, the
 * same distance where they are separated, and a penetrating triangle where they are not.
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/collision/coal/coal_utils.h>
#include <tesseract/collision/contact_result_validator.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using namespace tesseract::collision::tesseract_collision_coal;
using tesseract::common::LinkId;
using tesseract::common::VectorIsometry3d;
using tesseract::geometry::Geometry;

namespace
{
/// The two queries must agree on a separated pair's distance to this (m): both run GJK to convergence on the
/// same triangle with the same solver settings, from different initial guesses.
constexpr double DISTANCE_AGREEMENT = 1e-9;

/// Radius of the UV-sphere mesh the probes are placed around (m), and its resolution: 352 triangles
constexpr double MESH_RADIUS = 0.3;
constexpr int MESH_LAT_BANDS = 12;
constexpr int MESH_LON_SEGMENTS = 16;

/// The spherical probe placed at one face (m): its radius, its gap to the face when outside, and how far its
/// centre lies below the face when inside, so that it penetrates by the sum of the last and the first
constexpr double PROBE_RADIUS = 0.02;
constexpr double PROBE_GAP = 0.005;
constexpr double PROBE_CENTRE_DEPTH = 0.01;

/// How far apart the two queries' nearest points on a face may then lie (m). A point that is off by e along the
/// face is farther from the probe's centre, h above it, by e^2 / (2 h), so a distance good to
/// DISTANCE_AGREEMENT holds e to sqrt(2 h DISTANCE_AGREEMENT): 7e-6 m. The normal turns by e / h.
const double WITNESS_AGREEMENT = std::sqrt(2.0 * (PROBE_RADIUS + PROBE_GAP) * DISTANCE_AGREEMENT);
const double NORMAL_AGREEMENT = WITNESS_AGREEMENT / (PROBE_RADIUS + PROBE_GAP);

/// A margin that reaches the probe at its gap, and the triangles around the face it is placed at (m)
constexpr double MARGIN = 0.05;

/// Seed of the sweeps, fixed so that a failure names a pose that can be run again
constexpr std::uint32_t SWEEP_SEED = 20261111U;
/// Half-width of the cube a swept probe's origin is drawn from (m): past the mesh by about a probe's size
constexpr double SWEEP_HALF_WIDTH = 0.45;
constexpr int SWEEP_POSES = 200;
/// Fewer for the cast manager, whose swept hulls are slow to collide in a debug build
constexpr int SWEEP_CAST_POSES = 60;

/// A closed UV sphere centred on the origin, as a mesh or a convex mesh, with its triangles wound outward
template <typename MeshType>
std::shared_ptr<MeshType> makeUvSphere(double radius)
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(0, 0, radius);
  for (int lat = 1; lat < MESH_LAT_BANDS; ++lat)
  {
    const double theta = M_PI * lat / MESH_LAT_BANDS;
    for (int lon = 0; lon < MESH_LON_SEGMENTS; ++lon)
    {
      const double phi = 2.0 * M_PI * lon / MESH_LON_SEGMENTS;
      vertices->emplace_back(
          radius * std::sin(theta) * std::cos(phi), radius * std::sin(theta) * std::sin(phi), radius * std::cos(theta));
    }
  }
  vertices->emplace_back(0, 0, -radius);

  const int south = static_cast<int>(vertices->size()) - 1;
  const auto ring = [](int lat, int lon) { return 1 + ((lat - 1) * MESH_LON_SEGMENTS) + (lon % MESH_LON_SEGMENTS); };
  std::vector<Eigen::Vector3i> triangles;
  for (int lon = 0; lon < MESH_LON_SEGMENTS; ++lon)
  {
    triangles.emplace_back(0, ring(1, lon), ring(1, lon + 1));
    triangles.emplace_back(south, ring(MESH_LAT_BANDS - 1, lon + 1), ring(MESH_LAT_BANDS - 1, lon));
    for (int lat = 1; lat < MESH_LAT_BANDS - 1; ++lat)
    {
      triangles.emplace_back(ring(lat, lon), ring(lat + 1, lon), ring(lat + 1, lon + 1));
      triangles.emplace_back(ring(lat, lon), ring(lat + 1, lon + 1), ring(lat, lon + 1));
    }
  }

  auto faces = std::make_shared<Eigen::VectorXi>(static_cast<Eigen::Index>(4 * triangles.size()));
  for (std::size_t i = 0; i < triangles.size(); ++i)
    faces->segment<4>(static_cast<Eigen::Index>(4 * i)) << 3, triangles[i];
  return std::make_shared<MeshType>(vertices, faces, static_cast<int>(triangles.size()));
}

const std::shared_ptr<tesseract::geometry::Mesh>& sphereMesh()
{
  static const auto mesh = makeUvSphere<tesseract::geometry::Mesh>(MESH_RADIUS);
  return mesh;
}

/// One probe per kind of shape a mesh is collided against, each smaller than the mesh
std::vector<Geometry::ConstPtr> probeShapes()
{
  return { std::make_shared<tesseract::geometry::Box>(0.2, 0.1, 0.15),
           std::make_shared<tesseract::geometry::Cylinder>(0.05, 0.2),
           std::make_shared<tesseract::geometry::Cone>(0.05, 0.2),
           std::make_shared<tesseract::geometry::Capsule>(0.05, 0.2),
           std::make_shared<tesseract::geometry::Sphere>(0.08),
           makeUvSphere<tesseract::geometry::ConvexMesh>(0.08) };
}

Eigen::Isometry3d randomPose(std::mt19937& rng)
{
  std::uniform_real_distribution<double> position(-SWEEP_HALF_WIDTH, SWEEP_HALF_WIDTH);
  std::normal_distribution<double> gauss(0.0, 1.0);
  Eigen::Quaterniond rotation(gauss(rng), gauss(rng), gauss(rng), gauss(rng));
  rotation.normalize();
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
  pose.linear() = rotation.toRotationMatrix();
  pose.translation() = Eigen::Vector3d(position(rng), position(rng), position(rng));
  return pose;
}

/// The centroid and the outward unit normal of a face of sphereMesh()
std::pair<Eigen::Vector3d, Eigen::Vector3d> faceFrame(int face)
{
  const auto& vertices = *sphereMesh()->getVertices();
  const Eigen::Vector3i corners = sphereMesh()->getFaces()->segment<3>((4 * face) + 1);
  const Eigen::Vector3d& a = vertices[static_cast<std::size_t>(corners[0])];
  const Eigen::Vector3d& b = vertices[static_cast<std::size_t>(corners[1])];
  const Eigen::Vector3d& c = vertices[static_cast<std::size_t>(corners[2])];
  return { (a + b + c) / 3.0, (b - a).cross(c - a).normalized() };
}

/// A pose for a probe centred above (height > 0) or below a face of sphereMesh()
Eigen::Isometry3d atFace(int face, double height)
{
  const auto [centroid, normal] = faceFrame(face);
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
  pose.translation() = centroid + (height * normal);
  return pose;
}

/// A face on the mesh's equator, whose triangles are the least thin
int equatorFace()
{
  const auto face_count = static_cast<int>(sphereMesh()->getFaceCount());
  int best = 0;
  for (int face = 1; face < face_count; ++face)
    if (std::abs(faceFrame(face).second.z()) < std::abs(faceFrame(best).second.z()))
      best = face;
  return best;
}

template <typename Manager>
void addMeshAndProbe(Manager& manager, const Geometry::ConstPtr& probe, double margin)
{
  const VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  manager.addCollisionObject("mesh_link", 0, CollisionShapesConst{ sphereMesh() }, poses);
  manager.addCollisionObject("probe_link", 0, CollisionShapesConst{ probe }, poses);
  manager.setActiveCollisionObjects({ "probe_link" });
  manager.setDefaultCollisionMargin(margin);
}

template <typename Manager>
ContactResultVector contacts(Manager& manager, const ContactRequest& request)
{
  ContactResultMap result;
  manager.contactTest(result, request);
  ContactResultVector flat;
  result.flattenMoveResults(flat);
  return flat;
}

std::size_t meshSide(const ContactResult& contact) { return contact.link_ids[0].name() == "mesh_link" ? 0U : 1U; }

int triangleOf(const ContactResult& contact) { return contact.subshape_id[meshSide(contact)]; }

/// Refuses the contacts of one triangle of the mesh
class AllButOneTriangle : public ContactResultValidator
{
public:
  explicit AllButOneTriangle(int refused) : refused_(refused) {}
  bool operator()(const ContactResult& contact) const override { return triangleOf(contact) != refused_; }

private:
  int refused_;
};

/**
 * One pair handed straight to the managers' per-pair callback, with its cache entry in reach.
 *
 * markDistanceQuery replaces the entry's distance functor by one for a sphere MARK larger than the probe. A
 * request the distance query answers then reads MARK nearer than the truth, and a request the collision query
 * answers reads the truth, so a result tells which query it came from.
 */
class SpherePair
{
public:
  static constexpr double MARK = 0.01;

  SpherePair(const std::string& mesh_link, const std::string& probe_link, const Eigen::Isometry3d& probe_pose)
  {
    const VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
    const auto probe = std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS);
    mesh_ = createCoalCollisionObject(LinkId(mesh_link), 0, { sphereMesh() }, poses, true);
    probe_ = createCoalCollisionObject(LinkId(probe_link), 0, { probe }, poses, true);
    probe_->m_collisionFilterGroup = CollisionFilterGroups::KinematicFilter;
    applyCollisionFilterMask(*mesh_);
    applyCollisionFilterMask(*probe_);
    probe_->setCollisionObjectsTransform(probe_pose);
    data_.collision_cache = &cache_;
    data_.collision_margin_data = CollisionMarginData(MARGIN);
    data_.closest_query = ClosestQuery::DISTANCE;
  }

  ContactResultVector query(ContactTestType type)
  {
    ContactResultMap result;
    data_.req = ContactRequest(type);
    data_.res = &result;
    data_.done = false;
    CollisionCallback callback;
    callback.cdata = &data_;
    callback.collide(mesh_->getCollisionObjects()[0].get(), probe_->getCollisionObjects()[0].get());
    ContactResultVector flat;
    result.flattenMoveResults(flat);
    return flat;
  }

  /// @pre The pair has been queried once, which makes its entry
  CollisionCacheEntry& entry() { return cache_.begin()->second; }

  bool meshFirst() { return entry().first_geometry == mesh_->getCollisionObjects()[0]->collisionGeometryPtr(); }

  void markDistanceQuery()
  {
    const coal::CollisionGeometry* mesh = mesh_->getCollisionObjects()[0]->collisionGeometryPtr();
    if (meshFirst())
      entry().distance_functor.emplace(mesh, &marker_);
    else
      entry().distance_functor.emplace(&marker_, mesh);
  }

private:
  COW::Ptr mesh_;
  COW::Ptr probe_;
  coal::Sphere marker_{ PROBE_RADIUS + MARK };
  CollisionCacheMap cache_;
  ContactTestDataWrapper data_;
};
}  // namespace

TEST(CoalClosestQueryUnit, DistanceRequestTakesTheCollisionSolverSettings)  // NOLINT
{
  // Every setting differs from the default of both requests, so one that is not taken over is caught.
  coal::CollisionRequest collision;
  collision.gjk_variant = coal::GJKVariant::PolyakAcceleration;
  collision.gjk_convergence_criterion = coal::GJKConvergenceCriterion::Hybrid;
  collision.gjk_convergence_criterion_type = coal::GJKConvergenceCriterionType::Absolute;
  collision.gjk_tolerance = 3.5e-7;
  collision.gjk_max_iterations = 77;

  const coal::DistanceRequest distance = makeClosestDistanceRequest(collision, MARGIN);
  EXPECT_EQ(distance.gjk_variant, collision.gjk_variant);
  EXPECT_EQ(distance.gjk_convergence_criterion, collision.gjk_convergence_criterion);
  EXPECT_EQ(distance.gjk_convergence_criterion_type, collision.gjk_convergence_criterion_type);
  EXPECT_EQ(distance.gjk_tolerance, collision.gjk_tolerance);
  EXPECT_EQ(distance.gjk_max_iterations, collision.gjk_max_iterations);
  EXPECT_TRUE(distance.enable_signed_distance);
  EXPECT_EQ(distance.distance_upper_bound, MARGIN + collision.gjk_tolerance);
}

TEST(CoalClosestQueryUnit, OnlyAClosestRequestIsAnsweredByTheDistanceQuery)  // NOLINT
{
  const int face = equatorFace();
  std::size_t mesh_first = 0;
  std::size_t shape_first = 0;
  // The cache orders a pair by its links, so swapping the names gives the functor the shape first.
  for (const auto& [mesh_link, probe_link] :
       { std::pair<std::string, std::string>{ "a", "b" }, std::pair<std::string, std::string>{ "b", "a" } })
  {
    SpherePair pair(mesh_link, probe_link, atFace(face, PROBE_RADIUS + PROBE_GAP));
    const ContactResultVector truth = pair.query(ContactTestType::CLOSEST);
    ASSERT_EQ(truth.size(), 1U);
    EXPECT_NEAR(truth[0].distance, PROBE_GAP, DISTANCE_AGREEMENT);
    const std::size_t mesh_slot = (truth[0].link_ids[0].name() == mesh_link) ? 0U : 1U;
    EXPECT_EQ(truth[0].subshape_id[mesh_slot], face);
    EXPECT_EQ(truth[0].subshape_id[1 - mesh_slot], -1);

    ASSERT_TRUE(pair.entry().distance_functor.has_value());
    ++(pair.meshFirst() ? mesh_first : shape_first);
    pair.markDistanceQuery();

    const ContactResultVector closest = pair.query(ContactTestType::CLOSEST);
    ASSERT_EQ(closest.size(), 1U);
    EXPECT_NEAR(closest[0].distance, PROBE_GAP - SpherePair::MARK, DISTANCE_AGREEMENT);

    // The same entry, with its distance functor still set, answers the other requests by collision.
    const ContactResultVector first = pair.query(ContactTestType::FIRST);
    ASSERT_EQ(first.size(), 1U);
    EXPECT_GE(first[0].distance, PROBE_GAP - DISTANCE_AGREEMENT);
    const ContactResultVector all = pair.query(ContactTestType::ALL);
    EXPECT_GT(all.size(), 1U);
    for (const ContactResult& contact : all)
      EXPECT_GE(contact.distance, PROBE_GAP - DISTANCE_AGREEMENT);
  }
  EXPECT_EQ(mesh_first, 1U);
  EXPECT_EQ(shape_first, 1U);
}

TEST(CoalClosestQueryUnit, OtherPairsAreCollided)  // NOLINT
{
  // A pair of two shapes and a pair of two meshes give the same contact, to the bit, under either setting.
  const auto sphere = std::make_shared<tesseract::geometry::Sphere>(MESH_RADIUS);
  const auto box = std::make_shared<tesseract::geometry::Box>(0.2, 0.1, 0.15);
  const VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  Eigen::Isometry3d beside{ Eigen::Isometry3d::Identity() };
  beside.translation() = Eigen::Vector3d(0.42, 0.05, 0.02);
  Eigen::Isometry3d beside_mesh{ Eigen::Isometry3d::Identity() };
  beside_mesh.translation() = Eigen::Vector3d((2.0 * MESH_RADIUS) + 0.01, 0.05, 0.02);

  const std::vector<std::pair<std::pair<Geometry::ConstPtr, Geometry::ConstPtr>, Eigen::Isometry3d>> pairs{
    { { sphere, box }, beside }, { { sphereMesh(), sphereMesh() }, beside_mesh }
  };
  for (const auto& [geometries, pose] : pairs)
  {
    std::vector<ContactResultVector> found;
    for (const ClosestQuery query : { ClosestQuery::COLLIDE, ClosestQuery::DISTANCE })
    {
      CoalDiscreteBVHManager manager("manager", query);
      manager.addCollisionObject("link_a", 0, CollisionShapesConst{ geometries.first }, poses);
      manager.addCollisionObject("link_b", 0, CollisionShapesConst{ geometries.second }, poses);
      manager.setActiveCollisionObjects({ "link_b" });
      manager.setDefaultCollisionMargin(MARGIN);
      manager.setCollisionObjectsTransform("link_b", pose);
      found.push_back(contacts(manager, ContactRequest(ContactTestType::CLOSEST)));
    }
    ASSERT_EQ(found[0].size(), 1U);
    ASSERT_EQ(found[1].size(), 1U);
    EXPECT_EQ(found[0][0].distance, found[1][0].distance);
    EXPECT_EQ(found[0][0].normal, found[1][0].normal);
    EXPECT_EQ(found[0][0].nearest_points[0], found[1][0].nearest_points[0]);
    EXPECT_EQ(found[0][0].nearest_points[1], found[1][0].nearest_points[1]);
  }
}

TEST(CoalClosestQueryUnit, AValidatorIsOfferedEveryTriangle)  // NOLINT
{
  // The distance query finds one triangle. A validator may refuse it and accept the next, so a request with
  // one is collided: refusing the nearest triangle must leave the second nearest, not nothing.
  const int face = equatorFace();
  const auto probe = std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS);
  ContactRequest request(ContactTestType::CLOSEST);
  request.is_valid = std::make_shared<AllButOneTriangle>(face);

  std::vector<ContactResultVector> found;
  for (const ClosestQuery query : { ClosestQuery::COLLIDE, ClosestQuery::DISTANCE })
  {
    CoalDiscreteBVHManager manager("manager", query);
    addMeshAndProbe(manager, probe, MARGIN);
    manager.setCollisionObjectsTransform("probe_link", atFace(face, PROBE_RADIUS + PROBE_GAP));
    found.push_back(contacts(manager, request));
  }
  ASSERT_EQ(found[0].size(), 1U);
  ASSERT_EQ(found[1].size(), 1U);
  EXPECT_GT(found[1][0].distance, PROBE_GAP);
  EXPECT_EQ(found[1][0].distance, found[0][0].distance);
  EXPECT_EQ(triangleOf(found[1][0]), triangleOf(found[0][0]));
}

TEST(CoalClosestQueryUnit, ANegativeMarginIsRefusedNotReportedClear)  // NOLINT
{
  // Coal's collision query throws on a mesh with a negative margin. Its distance query does not, but finds
  // nothing however deep the pair penetrates: bounding-volume distances stop at zero, above a negative bound.
  // So a negative margin is collided, and is refused under either setting.
  const auto probe = std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS);
  for (const ClosestQuery query : { ClosestQuery::COLLIDE, ClosestQuery::DISTANCE })
  {
    CoalDiscreteBVHManager manager("manager", query);
    addMeshAndProbe(manager, probe, -0.5 * PROBE_RADIUS);
    manager.setCollisionObjectsTransform("probe_link", atFace(equatorFace(), -PROBE_CENTRE_DEPTH));
    EXPECT_THROW(contacts(manager, ContactRequest(ContactTestType::CLOSEST)), std::invalid_argument)  // NOLINT
        << ((query == ClosestQuery::DISTANCE) ? "distance" : "collide");
  }
}

TEST(CoalClosestQueryUnit, ReportsTheFaceTheProbeIsPlacedAt)  // NOLINT
{
  // A small sphere just outside the middle of a face has that face, and no other, for its nearest triangle.
  // Just inside, it penetrates that face deepest, and the distance query may report another it also penetrates.
  const auto probe = std::make_shared<tesseract::geometry::Sphere>(PROBE_RADIUS);
  const ContactRequest request(ContactTestType::CLOSEST);
  CoalDiscreteBVHManager discrete_collide("collide", ClosestQuery::COLLIDE);
  CoalDiscreteBVHManager discrete_distance("distance", ClosestQuery::DISTANCE);
  CoalCastBVHManager cast_collide(
      "cast_collide", kDefaultDArcCompensation, kDefaultRelativeCast, ClosestQuery::COLLIDE);
  CoalCastBVHManager cast_distance(
      "cast_distance", kDefaultDArcCompensation, kDefaultRelativeCast, ClosestQuery::DISTANCE);
  addMeshAndProbe(discrete_collide, probe, MARGIN);
  addMeshAndProbe(discrete_distance, probe, MARGIN);
  addMeshAndProbe(cast_collide, probe, MARGIN);
  addMeshAndProbe(cast_distance, probe, MARGIN);

  const auto face_count = static_cast<int>(sphereMesh()->getFaceCount());
  int checked = 0;
  for (int face = 0; face < face_count; ++face)
  {
    // The faces at the poles are thin: the middle of one lies close to its neighbours.
    constexpr double POLE_NORMAL_Z = 0.95;
    if (std::abs(faceFrame(face).second.z()) > POLE_NORMAL_Z)
      continue;
    ++checked;

    for (const bool penetrating : { false, true })
    {
      const std::string where = "face " + std::to_string(face) + (penetrating ? " penetrating" : " separated");
      const Eigen::Isometry3d pose = atFace(face, penetrating ? -PROBE_CENTRE_DEPTH : PROBE_RADIUS + PROBE_GAP);
      discrete_collide.setCollisionObjectsTransform("probe_link", pose);
      discrete_distance.setCollisionObjectsTransform("probe_link", pose);
      cast_collide.setCollisionObjectsTransform("probe_link", pose, pose);
      cast_distance.setCollisionObjectsTransform("probe_link", pose, pose);

      const std::pair<ContactResultVector, ContactResultVector> discrete{ contacts(discrete_collide, request),
                                                                          contacts(discrete_distance, request) };
      const std::pair<ContactResultVector, ContactResultVector> cast{ contacts(cast_collide, request),
                                                                      contacts(cast_distance, request) };
      for (const auto* found : { &discrete, &cast })
      {
        ASSERT_EQ(found->first.size(), 1U) << where;
        ASSERT_EQ(found->second.size(), 1U) << where;
        const ContactResult& collide = found->first[0];
        const ContactResult& distance = found->second[0];
        EXPECT_EQ(triangleOf(collide), face) << where;
        EXPECT_EQ(distance.subshape_id[1 - meshSide(distance)], -1) << where;
        if (penetrating)
        {
          EXPECT_GE(triangleOf(distance), 0) << where;
          EXPECT_LT(triangleOf(distance), face_count) << where;
          EXPECT_LT(collide.distance, 0.0) << where;
          EXPECT_LE(distance.distance, 0.0) << where;
          continue;
        }
        EXPECT_EQ(triangleOf(distance), face) << where;
        EXPECT_NEAR(distance.distance, PROBE_GAP, DISTANCE_AGREEMENT) << where;
        EXPECT_NEAR(distance.distance, collide.distance, DISTANCE_AGREEMENT) << where;
        EXPECT_LT((distance.normal - collide.normal).norm(), NORMAL_AGREEMENT) << where;
        for (std::size_t i = 0; i < 2; ++i)
        {
          EXPECT_LT((distance.nearest_points[i] - collide.nearest_points[i]).norm(), WITNESS_AGREEMENT) << where;
          EXPECT_LT((distance.nearest_points_local[i] - collide.nearest_points_local[i]).norm(), WITNESS_AGREEMENT)
              << where;
          EXPECT_EQ(distance.cc_type[i], collide.cc_type[i]) << where;
          EXPECT_NEAR(distance.cc_time[i], collide.cc_time[i], DISTANCE_AGREEMENT) << where;
        }
      }
    }
  }
  EXPECT_GT(checked, 200);
}

/// What a sweep over random poses saw, so that a test can tell it was not vacuous
struct SweepCounts
{
  std::size_t separated{ 0 };
  std::size_t penetrating{ 0 };
  std::size_t clear{ 0 };
};

/// Both queries report the pair or neither does, at one distance where it is separated and at or below zero
/// where it is not.
void expectAgreement(const ContactResultVector& collide,
                     const ContactResultVector& distance,
                     const std::string& where,
                     SweepCounts& counts)
{
  ASSERT_EQ(collide.size(), distance.size()) << where;
  if (collide.empty())
  {
    ++counts.clear;
    return;
  }
  EXPECT_GE(triangleOf(distance[0]), 0) << where;
  EXPECT_LT(triangleOf(distance[0]), static_cast<int>(sphereMesh()->getFaceCount())) << where;
  if (collide[0].distance > 0.0)
  {
    ++counts.separated;
    EXPECT_NEAR(distance[0].distance, collide[0].distance, DISTANCE_AGREEMENT) << where;
    return;
  }
  ++counts.penetrating;
  EXPECT_LE(distance[0].distance, 0.0) << where;
}

TEST(CoalClosestQueryUnit, DiscreteAnswersAgreeOverRandomPoses)  // NOLINT
{
  const ContactRequest request(ContactTestType::CLOSEST);
  std::mt19937 rng(SWEEP_SEED);
  for (const double margin : { 0.0, MARGIN })
  {
    for (const Geometry::ConstPtr& probe : probeShapes())
    {
      CoalDiscreteBVHManager collide("collide", ClosestQuery::COLLIDE);
      CoalDiscreteBVHManager distance("distance", ClosestQuery::DISTANCE);
      addMeshAndProbe(collide, probe, margin);
      addMeshAndProbe(distance, probe, margin);
      const std::string shape =
          "margin " + std::to_string(margin) + " shape " + std::to_string(static_cast<int>(probe->getType()));
      SweepCounts counts;
      for (int k = 0; k < SWEEP_POSES; ++k)
      {
        const Eigen::Isometry3d pose = randomPose(rng);
        collide.setCollisionObjectsTransform("probe_link", pose);
        distance.setCollisionObjectsTransform("probe_link", pose);
        expectAgreement(
            contacts(collide, request), contacts(distance, request), shape + " pose " + std::to_string(k), counts);
      }
      EXPECT_GT(counts.penetrating, 5U) << shape;
      EXPECT_GT(counts.clear, 5U) << shape;
      if (margin > 0.0)
      {
        EXPECT_GT(counts.separated, 5U) << shape;
      }
    }
  }
}

TEST(CoalClosestQueryUnit, CastAnswersAgreeOverRandomSweeps)  // NOLINT
{
  const ContactRequest request(ContactTestType::CLOSEST);
  std::mt19937 rng(SWEEP_SEED + 1U);
  SweepCounts counts;
  for (const Geometry::ConstPtr& probe : probeShapes())
  {
    CoalCastBVHManager collide("collide", kDefaultDArcCompensation, kDefaultRelativeCast, ClosestQuery::COLLIDE);
    CoalCastBVHManager distance("distance", kDefaultDArcCompensation, kDefaultRelativeCast, ClosestQuery::DISTANCE);
    addMeshAndProbe(collide, probe, MARGIN);
    addMeshAndProbe(distance, probe, MARGIN);
    const std::string shape = "shape " + std::to_string(static_cast<int>(probe->getType()));
    for (int k = 0; k < SWEEP_CAST_POSES; ++k)
    {
      const Eigen::Isometry3d start = randomPose(rng);
      const Eigen::Isometry3d end = randomPose(rng);
      collide.setCollisionObjectsTransform("probe_link", start, end);
      distance.setCollisionObjectsTransform("probe_link", start, end);
      expectAgreement(
          contacts(collide, request), contacts(distance, request), shape + " sweep " + std::to_string(k), counts);
    }
  }
  EXPECT_GT(counts.penetrating, 10U);
  EXPECT_GT(counts.separated, 10U);
  EXPECT_GT(counts.clear, 10U);
}

TEST(CoalClosestQueryUnit, APlaneAgrees)  // NOLINT
{
  // A plane is a shape without bounds, so the distance search has no finite box to prune against. The separated
  // height is within half the margin, which is as far as the broadphase sees a plane.
  const ContactRequest request(ContactTestType::CLOSEST);
  const auto plane = std::make_shared<tesseract::geometry::Plane>(0, 0, 1, 0);
  CoalDiscreteBVHManager collide("collide", ClosestQuery::COLLIDE);
  CoalDiscreteBVHManager distance("distance", ClosestQuery::DISTANCE);
  addMeshAndProbe(collide, plane, MARGIN);
  addMeshAndProbe(distance, plane, MARGIN);
  SweepCounts counts;
  for (const double height : { MESH_RADIUS + (2.0 * MARGIN), MESH_RADIUS + (0.25 * MARGIN), 0.5 * MESH_RADIUS })
  {
    Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
    pose.translation().z() = height;
    collide.setCollisionObjectsTransform("probe_link", pose);
    distance.setCollisionObjectsTransform("probe_link", pose);
    expectAgreement(
        contacts(collide, request), contacts(distance, request), "height " + std::to_string(height), counts);
  }
  EXPECT_EQ(counts.clear, 1U);
  EXPECT_EQ(counts.separated, 1U);
  EXPECT_EQ(counts.penetrating, 1U);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
