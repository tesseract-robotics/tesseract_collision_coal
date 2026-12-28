#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_cast_managers.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/sphere.h>

using namespace tesseract::collision;
using tesseract::collision::tesseract_collision_coal::CoalCastBVHManager;
using tesseract::collision::tesseract_collision_coal::CoalDiscreteBVHManager;
using tesseract::common::LinkId;

namespace
{
Eigen::Isometry3d at(double x)
{
  Eigen::Isometry3d tf{ Eigen::Isometry3d::Identity() };
  tf.translation() = Eigen::Vector3d(x, 0, 0);
  return tf;
}

/** @brief A unit-box spec centred at the origin; the caller positions it with setCollisionObjectsTransform */
CollisionObjectSpec boxSpec(const LinkId& id, double edge = 1.0)
{
  CollisionObjectSpec spec;
  spec.id = id;
  spec.shapes = CollisionShapesConst{ std::make_shared<tesseract::geometry::Box>(edge, edge, edge) };
  spec.shape_poses = tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() };
  return spec;
}

std::size_t countEntries(const std::vector<LinkId>& ids, const LinkId& id)
{
  return static_cast<std::size_t>(std::count(ids.begin(), ids.end(), id));
}

/**
 * @brief The contacts a result holds, as (pair signature, distance)
 *
 * Sorted, so map iteration order does not leak into a comparison, while the link ordering within each
 * contact — which the registration order decides — still does.
 */
std::vector<std::pair<std::string, double>> contactDigest(const ContactResultMap& result)
{
  ContactResultVector flat;
  result.flattenCopyResults(flat);

  std::vector<std::pair<std::string, double>> digest;
  digest.reserve(flat.size());
  for (const auto& contact : flat)
    digest.emplace_back(contact.link_ids[0].name() + "|" + contact.link_ids[1].name(), contact.distance);

  std::sort(digest.begin(), digest.end());
  return digest;
}

/**
 * @brief The distinct link pairs a result reports, each pair's names ordered so the comparison does not depend
 *        on which side of the pair a backend puts first
 */
std::vector<std::string> contactPairs(const ContactResultMap& result)
{
  ContactResultVector flat;
  result.flattenCopyResults(flat);

  std::vector<std::string> pairs;
  pairs.reserve(flat.size());
  for (const auto& contact : flat)
  {
    const std::string first = contact.link_ids[0].name();
    const std::string second = contact.link_ids[1].name();
    std::string key = (first < second) ? first : second;
    key += '|';
    key += (first < second) ? second : first;
    pairs.push_back(std::move(key));
  }

  std::sort(pairs.begin(), pairs.end());
  pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
  return pairs;
}
}  // namespace

template <typename ManagerType>
void runBulkAddEquivalenceTest()
{
  const std::vector<CollisionObjectSpec> specs{ boxSpec(LinkId("box_a")),
                                                boxSpec(LinkId("box_b")),
                                                boxSpec(LinkId("box_c")) };

  ManagerType bulk;
  EXPECT_TRUE(bulk.addCollisionObjects(specs));

  ManagerType looped;
  for (const auto& spec : specs)
    EXPECT_TRUE(looped.addCollisionObject(spec.id, spec.mask_id, spec.shapes, spec.shape_poses, spec.enabled));

  EXPECT_EQ(bulk.getCollisionObjects(), looped.getCollisionObjects());  // same ids, same order

  for (auto* checker : { &bulk, &looped })
  {
    checker->setActiveCollisionObjects({ LinkId("box_a"), LinkId("box_b"), LinkId("box_c") });
    checker->setDefaultCollisionMargin(0.0);
    // box_a overlaps box_b and box_b overlaps box_c, but box_a does not reach box_c
    checker->setCollisionObjectsTransform(std::vector<LinkId>{ "box_a", "box_b", "box_c" },
                                          tesseract::common::VectorIsometry3d{ at(-0.4), at(0.0), at(0.7) });
  }

  ContactResultMap bulk_result;
  bulk.contactTest(bulk_result, ContactRequest(ContactTestType::ALL));
  ContactResultMap looped_result;
  looped.contactTest(looped_result, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(bulk_result.count(), looped_result.count());
  EXPECT_FALSE(bulk_result.empty());

  // Same contacts, same link ordering within each, same distances - not merely the same number of them
  const std::vector<std::pair<std::string, double>> bulk_digest = contactDigest(bulk_result);
  const std::vector<std::pair<std::string, double>> looped_digest = contactDigest(looped_result);
  ASSERT_EQ(bulk_digest.size(), looped_digest.size());
  for (std::size_t i = 0; i < bulk_digest.size(); ++i)
  {
    EXPECT_EQ(bulk_digest[i].first, looped_digest[i].first);
    EXPECT_NEAR(bulk_digest[i].second, looped_digest[i].second, 1e-9);
  }
}

TEST(CoalBulkAddUnit, DiscreteEquivalence)  // NOLINT
{
  runBulkAddEquivalenceTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastEquivalence)  // NOLINT
{
  runBulkAddEquivalenceTest<CoalCastBVHManager>();
}

template <typename ManagerType>
void runBulkAddDuplicateIdTest()
{
  ManagerType checker;
  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("box_a"), 1.0), boxSpec(LinkId("box_b"), 1.0) }));

  // Re-register box_a with a box small enough that it no longer reaches box_b.
  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("box_a"), 0.1) }));

  // Half one: no second entry for the id.
  EXPECT_EQ(countEntries(checker.getCollisionObjects(), LinkId("box_a")), 1U);

  // Half two: the broadphase sees the new geometry, not the old one still sitting in the tree.
  checker.setActiveCollisionObjects({ LinkId("box_a"), LinkId("box_b") });
  checker.setDefaultCollisionMargin(0.0);
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "box_a", "box_b" },
                                       tesseract::common::VectorIsometry3d{ at(-0.4), at(0.4) });

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(result.empty()) << "the displaced 1.0 box is still in the broadphase";
}

TEST(CoalBulkAddUnit, DiscreteDuplicateIdReplaces)  // NOLINT
{
  runBulkAddDuplicateIdTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastDuplicateIdReplaces)  // NOLINT
{
  runBulkAddDuplicateIdTest<CoalCastBVHManager>();
}

// No filter reset between replacement and query. Reapplying the original list would hide the lost membership.
template <typename ManagerType>
void runActiveReplacementTest()
{
  const LinkId a("a");
  const LinkId b("b");
  const LinkId c("c");
  const std::unordered_set<LinkId> active{ a, b };
  auto sphere = [](const LinkId& id, double x) {
    CollisionObjectSpec spec;
    spec.id = id;
    spec.shapes = { std::make_shared<tesseract::geometry::Sphere>(0.5) };
    spec.shape_poses = { at(x) };
    return spec;
  };
  auto check = [&](auto& manager) {
    EXPECT_EQ(manager.getActiveCollisionObjects(), active);
    ContactResultMap result;
    manager.contactTest(result, ContactRequest(ContactTestType::ALL));
    ASSERT_EQ(contactPairs(result), std::vector<std::string>{ "a|c" });
    ContactResultVector flat;
    result.flattenCopyResults(flat);
    ASSERT_EQ(flat.size(), 1U);
    // Centres 0.75 m apart with two 0.5 m radii.
    EXPECT_DOUBLE_EQ(flat.front().distance, -0.25);
  };

  for (const bool bulk : { false, true })
  {
    SCOPED_TRACE(bulk ? "batch" : "scalar");
    ManagerType manager;
    manager.setActiveCollisionObjects(active);
    ASSERT_TRUE(manager.addCollisionObjects({ sphere(a, -4.0), sphere(b, 4.0), sphere(c, 0.75) }));
    const auto replacement = sphere(a, 0.0);
    if (bulk)
      ASSERT_TRUE(manager.addCollisionObjects({ sphere(a, -2.0), replacement }));
    else
      ASSERT_TRUE(manager.addCollisionObject(a, 0, replacement.shapes, replacement.shape_poses));
    check(manager);
    check(*manager.clone());

    // A bad spec displaces the old geometry. The ID, like one named before its first add, stays selected.
    CollisionObjectSpec bad;
    bad.id = a;
    if (bulk)
      EXPECT_FALSE(manager.addCollisionObjects({ bad }));
    else
      EXPECT_FALSE(manager.addCollisionObject(a, 0, bad.shapes, bad.shape_poses));
    ASSERT_FALSE(manager.hasCollisionObject(a));
    EXPECT_EQ(manager.getActiveCollisionObjects(), active);
    ASSERT_TRUE(manager.addCollisionObjects({ replacement }));
    check(manager);

    // Replacing a static link must leave it static. Explicit removal must forget a.
    ASSERT_TRUE(manager.addCollisionObjects({ sphere(c, 0.75) }));
    check(manager);
    if (bulk)
      EXPECT_TRUE(manager.removeCollisionObjects({ a }));
    else
      EXPECT_TRUE(manager.removeCollisionObject(a));
    EXPECT_EQ(manager.getActiveCollisionObjects(), std::unordered_set<LinkId>{ b });
    ASSERT_TRUE(manager.addCollisionObjects({ replacement }));
    ContactResultMap result;
    manager.contactTest(result, ContactRequest(ContactTestType::ALL));
    EXPECT_TRUE(result.empty());
  }
}

TEST(CoalBulkAddUnit, DiscreteReplacementPreservesActiveLinks)  // NOLINT
{
  runActiveReplacementTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastReplacementPreservesActiveLinks)  // NOLINT
{
  runActiveReplacementTest<CoalCastBVHManager>();
}

template <typename ManagerType>
void runBorrowedReplacementTest()
{
  ManagerType manager;
  const LinkId a("a");
  const LinkId b("b");
  manager.setActiveCollisionObjects({ a, b });
  ASSERT_TRUE(manager.addCollisionObjects({ boxSpec(a), boxSpec(b) }));

  // Erasing the first vector entry shifts b into a's slot. The shape arrays live on the displaced wrapper.
  ASSERT_TRUE(manager.addCollisionObject(manager.getCollisionObjects().front(),
                                         0,
                                         manager.getCollisionObjectGeometries(a),
                                         manager.getCollisionObjectGeometriesTransforms(a)));
  ASSERT_EQ(manager.getCollisionObjects(), std::vector<LinkId>({ b, a }));
  ASSERT_EQ(manager.getCollisionObjectGeometries(a).size(), 1U);
  ASSERT_TRUE(manager.removeCollisionObject(manager.getCollisionObjects().front()));
  EXPECT_EQ(manager.getCollisionObjects(), std::vector<LinkId>{ a });
  EXPECT_EQ(manager.getActiveCollisionObjects(), std::unordered_set<LinkId>{ a });
}

TEST(CoalBulkAddUnit, DiscreteReplacementWithBorrowedInputs)  // NOLINT
{
  runBorrowedReplacementTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastReplacementWithBorrowedInputs)  // NOLINT
{
  runBorrowedReplacementTest<CoalCastBVHManager>();
}

TEST(CoalBulkAddUnit, ReplacementWithInputsBorrowedFromCastWrapper)  // NOLINT
{
  CoalCastBVHManager manager;
  auto spec = boxSpec(LinkId("tool"));
  spec.mask_id = 17;
  spec.shape_poses = { at(0.25) };
  manager.setActiveCollisionObjects({ spec.id });
  ASSERT_TRUE(manager.addCollisionObjects({ spec }));

  // The cast wrapper has its own vectors. Its pointer expires on replacement, so obtain it again afterwards.
  const auto* original = manager.getCastCollisionObject(spec.id);
  ASSERT_NE(original, nullptr);
  ASSERT_TRUE(manager.addCollisionObject(original->getLinkId(),
                                         original->getTypeID(),
                                         original->getCollisionGeometries(),
                                         original->getCollisionGeometriesTransforms()));
  const auto* replacement = manager.getCastCollisionObject(spec.id);
  ASSERT_NE(replacement, nullptr);
  EXPECT_EQ(replacement->getTypeID(), spec.mask_id);
  EXPECT_EQ(replacement->getCollisionGeometries(), spec.shapes);
  const auto& poses = replacement->getCollisionGeometriesTransforms();
  ASSERT_EQ(poses.size(), 1U);
  EXPECT_EQ(poses.front().matrix(), spec.shape_poses.front().matrix());
}

// A repeated id inside one batch resolves the way the repeated single calls do: the earlier entry is displaced,
// so the last one decides the object and takes its position at the end of the list.
template <typename ManagerType>
void runBulkAddRepeatedIdWithinBatchTest()
{
  ManagerType checker;
  EXPECT_TRUE(checker.addCollisionObjects(
      { boxSpec(LinkId("box_a"), 1.0), boxSpec(LinkId("box_b"), 1.0), boxSpec(LinkId("box_a"), 0.1) }));

  EXPECT_EQ(countEntries(checker.getCollisionObjects(), LinkId("box_a")), 1U);
  EXPECT_EQ(checker.getCollisionObjects(), std::vector<LinkId>({ LinkId("box_b"), LinkId("box_a") }));

  // The surviving box_a is the 0.1 one, so it no longer reaches box_b.
  checker.setActiveCollisionObjects({ LinkId("box_a"), LinkId("box_b") });
  checker.setDefaultCollisionMargin(0.0);
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "box_a", "box_b" },
                                       tesseract::common::VectorIsometry3d{ at(-0.4), at(0.4) });

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(result.empty());
}

TEST(CoalBulkAddUnit, DiscreteRepeatedIdWithinBatch)  // NOLINT
{
  runBulkAddRepeatedIdWithinBatchTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastRepeatedIdWithinBatch)  // NOLINT
{
  runBulkAddRepeatedIdWithinBatchTest<CoalCastBVHManager>();
}

// The single-object form removes any existing object for the id before it tries to build the new one, so a spec
// that fails to build leaves the id unregistered rather than leaving the old object in place.
template <typename ManagerType>
void runBulkAddFailedSpecForRegisteredIdTest()
{
  CollisionObjectSpec bad;
  bad.id = LinkId("box_a");  // empty shapes and shape_poses

  ManagerType already_registered;
  EXPECT_TRUE(already_registered.addCollisionObjects({ boxSpec(LinkId("box_a")), boxSpec(LinkId("box_b")) }));
  ASSERT_TRUE(already_registered.hasCollisionObject(LinkId("box_a")));

  EXPECT_FALSE(already_registered.addCollisionObjects({ bad }));
  EXPECT_FALSE(already_registered.hasCollisionObject(LinkId("box_a")));
  EXPECT_EQ(already_registered.getCollisionObjects(), std::vector<LinkId>({ LinkId("box_b") }));

  // Same within a single batch: the failing spec displaces the entry the earlier one made.
  ManagerType within_batch;
  EXPECT_FALSE(within_batch.addCollisionObjects({ boxSpec(LinkId("box_a")), bad }));
  EXPECT_FALSE(within_batch.hasCollisionObject(LinkId("box_a")));
}

TEST(CoalBulkAddUnit, DiscreteFailedSpecForRegisteredId)  // NOLINT
{
  runBulkAddFailedSpecForRegisteredIdTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastFailedSpecForRegisteredId)  // NOLINT
{
  runBulkAddFailedSpecForRegisteredIdTest<CoalCastBVHManager>();
}

template <typename ManagerType>
void runBulkAddPartialFailureTest()
{
  CollisionObjectSpec bad;
  bad.id = LinkId("no_geometry");  // empty shapes and shape_poses

  ManagerType checker;
  EXPECT_FALSE(checker.addCollisionObjects({ boxSpec(LinkId("box_a")), bad, boxSpec(LinkId("box_b")) }));

  EXPECT_TRUE(checker.hasCollisionObject(LinkId("box_a")));
  EXPECT_TRUE(checker.hasCollisionObject(LinkId("box_b")));
  EXPECT_FALSE(checker.hasCollisionObject(LinkId("no_geometry")));
}

TEST(CoalBulkAddUnit, DiscretePartialFailure)  // NOLINT
{
  runBulkAddPartialFailureTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastPartialFailure)  // NOLINT
{
  runBulkAddPartialFailureTest<CoalCastBVHManager>();
}

template <typename ManagerType>
void runBulkAddBroadphaseLiveTest()
{
  ManagerType checker;
  // Position through the spec's own shape_poses, so nothing after the bulk add can refresh the broadphase.
  CollisionObjectSpec a = boxSpec(LinkId("box_a"));
  a.shape_poses = tesseract::common::VectorIsometry3d{ at(-0.25) };
  CollisionObjectSpec b = boxSpec(LinkId("box_b"));
  b.shape_poses = tesseract::common::VectorIsometry3d{ at(0.25) };

  checker.setActiveCollisionObjects({ LinkId("box_a"), LinkId("box_b") });
  checker.setDefaultCollisionMargin(0.0);
  EXPECT_TRUE(checker.addCollisionObjects({ a, b }));

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_FALSE(result.empty()) << "bulk add left the broadphase unrefreshed";
}

TEST(CoalBulkAddUnit, DiscreteBroadphaseLiveAfterBulkAdd)  // NOLINT
{
  runBulkAddBroadphaseLiveTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastBroadphaseLiveAfterBulkAdd)  // NOLINT
{
  runBulkAddBroadphaseLiveTest<CoalCastBVHManager>();
}

// Adding a batch to a manager that already holds objects and already has a non-empty active set, which is the
// shape a scene-graph insertion takes.
template <typename ManagerType>
void runBulkAddIntoPopulatedManagerTest()
{
  ManagerType checker;
  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("existing_a")), boxSpec(LinkId("existing_b")) }));

  // "added" is named active before it exists, so the batch below lands while active_ is already populated
  checker.setActiveCollisionObjects({ LinkId("existing_a"), LinkId("added") });
  checker.setDefaultCollisionMargin(0.0);
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "existing_a", "existing_b" },
                                       tesseract::common::VectorIsometry3d{ at(-0.25), at(20) });

  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("added")) }));

  // The batch appends without disturbing what was there
  EXPECT_EQ(checker.getCollisionObjects(),
            std::vector<LinkId>({ LinkId("existing_a"), LinkId("existing_b"), LinkId("added") }));

  // The new object went into the active tree and collides with the active object already registered, while the
  // out-of-reach static one is not reported
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "added" }, tesseract::common::VectorIsometry3d{ at(0.25) });
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(contactPairs(result), std::vector<std::string>({ "added|existing_a" }));

  // The pre-existing static object still answers once it is moved into reach, and only against the active ones
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "existing_b" },
                                       tesseract::common::VectorIsometry3d{ at(0.9) });
  ContactResultMap with_static;
  checker.contactTest(with_static, ContactRequest(ContactTestType::ALL));
  EXPECT_EQ(contactPairs(with_static), std::vector<std::string>({ "added|existing_a", "added|existing_b" }));
}

TEST(CoalBulkAddUnit, DiscreteBulkAddIntoPopulatedManager)  // NOLINT
{
  runBulkAddIntoPopulatedManagerTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastBulkAddIntoPopulatedManager)  // NOLINT
{
  runBulkAddIntoPopulatedManagerTest<CoalCastBVHManager>();
}

template <typename ManagerType>
void runBulkAddStaticDynamicSplitTest()
{
  ManagerType checker;
  checker.setActiveCollisionObjects({ LinkId("moving") });  // "fixed" is static
  checker.setDefaultCollisionMargin(0.0);
  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("moving")), boxSpec(LinkId("fixed")) }));

  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "moving", "fixed" },
                                       tesseract::common::VectorIsometry3d{ at(-0.25), at(0.25) });

  // An active-vs-static pair collides; a static-vs-static pair does not.
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_FALSE(result.empty());

  // An empty active set means every link is active, so demote both links by activating an unrelated one.
  checker.setActiveCollisionObjects({ LinkId("unrelated") });
  ContactResultMap none_active;
  checker.contactTest(none_active, ContactRequest(ContactTestType::ALL));
  EXPECT_TRUE(none_active.empty());
}

TEST(CoalBulkAddUnit, DiscreteStaticDynamicSplit)  // NOLINT
{
  runBulkAddStaticDynamicSplitTest<CoalDiscreteBVHManager>();
}

TEST(CoalBulkAddUnit, CastStaticDynamicSplit)  // NOLINT
{
  runBulkAddStaticDynamicSplitTest<CoalCastBVHManager>();
}

TEST(CoalBulkAddUnit, CastBulkAddLeavesStaticCastWrapperDeferred)  // NOLINT
{
  CoalCastBVHManager checker;
  checker.setActiveCollisionObjects({ LinkId("moving") });
  checker.setDefaultCollisionMargin(0.0);
  EXPECT_TRUE(checker.addCollisionObjects({ boxSpec(LinkId("moving")), boxSpec(LinkId("fixed")) }));

  // The swept path must work immediately: the moving box sweeps across the static one at the origin.
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "fixed" }, tesseract::common::VectorIsometry3d{ at(0) });
  checker.setCollisionObjectsTransform(std::vector<LinkId>{ "moving" },
                                       tesseract::common::VectorIsometry3d{ at(-5) },
                                       tesseract::common::VectorIsometry3d{ at(5) });

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  EXPECT_FALSE(result.empty());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
