/**
 * @file coal_discrete_managers.cpp
 * @brief Tesseract Coal contact checker implementation.
 *
 * @author Roelof Oomen, Levi Armstrong
 * @date Aug 04, 2025
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (BSD)
 * @par
 * All rights reserved.
 * @par
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * @par
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above
 *    copyright notice, this list of conditions and the following
 *    disclaimer in the documentation and/or other materials provided
 *    with the distribution.
 * @par
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <coal/broadphase/broadphase_dynamic_AABB_tree.h>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_collision_geometry_cache.h>
#include <tesseract/collision/coal/coal_discrete_managers.h>
#include <tesseract/common/utils.h>

namespace tesseract::collision::tesseract_collision_coal
{
static const CollisionShapesConst EMPTY_COLLISION_SHAPES_CONST;
static const tesseract::common::VectorIsometry3d EMPTY_COLLISION_SHAPES_TRANSFORMS;

CoalDiscreteBVHManager::CoalDiscreteBVHManager(std::string name) : name_(std::move(name))
{
  static_manager_ = std::make_unique<coal::DynamicAABBTreeCollisionManager>();
  dynamic_manager_ = std::make_unique<coal::DynamicAABBTreeCollisionManager>();
  contact_test_data_.collision_margin_data = CollisionMarginData(0);
  contact_test_data_.collision_cache = &collision_cache;
}

std::string CoalDiscreteBVHManager::getName() const { return name_; }

DiscreteContactManager::UPtr CoalDiscreteBVHManager::clone() const
{
  CoalCollisionGeometryCache::prune();

  auto manager = std::make_unique<CoalDiscreteBVHManager>(name_);

  std::vector<COW::Ptr> cloned_cows;
  cloned_cows.reserve(collision_objects_.size());
  for (const auto& id : collision_objects_)
    cloned_cows.push_back(link2cow_.at(id)->clone());

  manager->setCollisionMarginData(contact_test_data_.collision_margin_data);
  // The refit is deferred to the setActiveCollisionObjects below, which rebuilds both trees before any query.
  // FCL's clone deliberately does not defer, because on that backend the two build orders produce measurably
  // different normals; see the note in FCLDiscreteBVHManager::clone.
  manager->addCollisionObjects(cloned_cows, /*defer_update=*/true);
  manager->setActiveCollisionObjects(active_);
  manager->setContactAllowedValidator(contact_test_data_.validator);

  return manager;
}

bool CoalDiscreteBVHManager::addCollisionObject(const tesseract::common::LinkId& id,
                                                const int& mask_id,
                                                const CollisionShapesConst& shapes,
                                                const tesseract::common::VectorIsometry3d& shape_poses,
                                                bool enabled)
{
  if (link2cow_.find(id) != link2cow_.end())
    removeCollisionObject(id);

  const COW::Ptr new_cow = createCoalCollisionObject(id, mask_id, shapes, shape_poses, enabled);
  if (new_cow != nullptr)
  {
    addCollisionObject(new_cow);
    return true;
  }

  return false;
}

bool CoalDiscreteBVHManager::addCollisionObjects(const std::vector<CollisionObjectSpec>& objects)
{
  std::vector<COW::Ptr> cows;
  const bool success = buildCoalCollisionObjects(objects, cows);

  // The primitive does not displace an already-registered object, so do here what the single-object entry point
  // does. Skipping this orphans the old object's broadphase proxy. Every id the batch names is removed, including
  // one whose spec failed to build: the single-object form removes before it creates, so a failed spec leaves that
  // id unregistered. Bulk removal skips the ids it does not hold, so the batch is passed whole and its return,
  // which reports only those absences, is not the return of this call.
  std::vector<tesseract::common::LinkId> displaced;
  displaced.reserve(objects.size());
  for (const auto& obj : objects)
    displaced.push_back(obj.id);

  removeCollisionObjects(displaced);

  if (!cows.empty())
    addCollisionObjects(cows, /*defer_update=*/false);

  return success;
}

const CollisionShapesConst&
CoalDiscreteBVHManager::getCollisionObjectGeometries(const tesseract::common::LinkId& id) const
{
  auto cow = link2cow_.find(id);
  return (cow != link2cow_.end()) ? cow->second->getCollisionGeometries() : EMPTY_COLLISION_SHAPES_CONST;
}

const tesseract::common::VectorIsometry3d&
CoalDiscreteBVHManager::getCollisionObjectGeometriesTransforms(const tesseract::common::LinkId& id) const
{
  auto cow = link2cow_.find(id);
  return (cow != link2cow_.end()) ? cow->second->getCollisionGeometriesTransforms() : EMPTY_COLLISION_SHAPES_TRANSFORMS;
}

bool CoalDiscreteBVHManager::hasCollisionObject(const tesseract::common::LinkId& id) const
{
  return (link2cow_.find(id) != link2cow_.end());
}

bool CoalDiscreteBVHManager::removeCollisionObject(const tesseract::common::LinkId& id)
{
  auto it = link2cow_.find(id);
  if (it != link2cow_.end())
  {
    auto it_obj = std::find(collision_objects_.begin(), collision_objects_.end(), id);
    if (it_obj != collision_objects_.end())
      collision_objects_.erase(it_obj);
    const std::vector<CollisionObjectPtr>& objects = it->second->getCollisionObjects();
    coal_co_count_ -= objects.size();
    removeObjects(collision_cache, objects, isStatic(*it->second) ? *static_manager_ : *dynamic_manager_);
    link2cow_.erase(it);

    active_.erase(id);

    return true;
  }

  return false;
}

bool CoalDiscreteBVHManager::removeCollisionObjects(const std::vector<tesseract::common::LinkId>& ids)
{
  std::vector<CollisionObjectPtr> static_objs;
  std::vector<CollisionObjectPtr> dynamic_objs;
  std::vector<CollisionObjectPtr> all_objs;
  std::unordered_set<tesseract::common::LinkId> removed;
  removed.reserve(ids.size());

  bool success{ true };
  for (const auto& id : ids)
  {
    auto it = link2cow_.find(id);
    if (it == link2cow_.end())
    {
      success = false;
      continue;
    }

    const std::vector<CollisionObjectPtr>& objects = it->second->getCollisionObjects();
    coal_co_count_ -= objects.size();

    // Add registers a static link in the static tree and any other link in the dynamic tree. Removal must ask the
    // same question, or unregisterObjects removes a null node from the tree that does not hold the object.
    auto& target = isStatic(*it->second) ? static_objs : dynamic_objs;
    target.insert(target.end(), objects.begin(), objects.end());
    all_objs.insert(all_objs.end(), objects.begin(), objects.end());

    removed.insert(id);
    link2cow_.erase(it);
    active_.erase(id);
  }

  if (removed.empty())
    return success;

  // One pass over collision_objects_, preserving the order of the survivors.
  collision_objects_.erase(
      std::remove_if(collision_objects_.begin(),
                     collision_objects_.end(),
                     [&removed](const tesseract::common::LinkId& id) { return removed.find(id) != removed.end(); }),
      collision_objects_.end());

  if (!static_objs.empty())
    unregisterObjects(static_objs, *static_manager_);
  if (!dynamic_objs.empty())
    unregisterObjects(dynamic_objs, *dynamic_manager_);

  // A cache pass is linear in the whole cache, so the batch takes one instead of one per link.
  invalidateCacheFor(collision_cache, all_objs);

  return success;
}

bool CoalDiscreteBVHManager::enableCollisionObject(const tesseract::common::LinkId& id)
{
  return setCollisionObjectEnabled(id, true);
}

bool CoalDiscreteBVHManager::disableCollisionObject(const tesseract::common::LinkId& id)
{
  return setCollisionObjectEnabled(id, false);
}

bool CoalDiscreteBVHManager::setCollisionObjectEnabled(const tesseract::common::LinkId& id, bool enabled)
{
  auto it = link2cow_.find(id);
  if (it == link2cow_.end())
    return false;

  it->second->m_enabled = enabled;
  it->second->gjk_generation_++;
  return true;
}

bool CoalDiscreteBVHManager::isCollisionObjectEnabled(const tesseract::common::LinkId& id) const
{
  auto it = link2cow_.find(id);
  if (it != link2cow_.end())
    return it->second->m_enabled;

  return false;
}

void CoalDiscreteBVHManager::setCollisionObjectsTransform(const tesseract::common::LinkId& id,
                                                          const Eigen::Isometry3d& pose)
{
  auto it = link2cow_.find(id);
  if (it != link2cow_.end())
  {
    static_update_.clear();
    dynamic_update_.clear();
    collectTransformUpdate(it, pose);
    flushBatchUpdate();
  }
}

Eigen::Isometry3d CoalDiscreteBVHManager::getCollisionObjectsTransform(const tesseract::common::LinkId& id) const
{
  return link2cow_.at(id)->getCollisionObjectsTransform();
}

void CoalDiscreteBVHManager::setCollisionObjectsTransform(const tesseract::common::LinkIdTransformMap& transforms)
{
  static_update_.clear();
  dynamic_update_.clear();
  for (const auto& [id, tf] : transforms)
  {
    auto it = link2cow_.find(id);
    if (it != link2cow_.end())
      collectTransformUpdate(it, tf);
  }
  flushBatchUpdate();
}

void CoalDiscreteBVHManager::setCollisionObjectsTransform(const std::vector<tesseract::common::LinkId>& ids,
                                                          const tesseract::common::VectorIsometry3d& poses)
{
  if (ids.size() != poses.size())
    throw std::runtime_error("CoalDiscreteBVHManager, setCollisionObjectsTransform received " +
                             std::to_string(ids.size()) + " ids but " + std::to_string(poses.size()) + " poses!");

  static_update_.clear();
  dynamic_update_.clear();
  for (std::size_t i = 0; i < ids.size(); ++i)
  {
    auto it = link2cow_.find(ids[i]);
    if (it != link2cow_.end())
      collectTransformUpdate(it, poses[i]);
  }
  flushBatchUpdate();
}

const std::vector<tesseract::common::LinkId>& CoalDiscreteBVHManager::getCollisionObjects() const
{
  return collision_objects_;
}

void CoalDiscreteBVHManager::setActiveCollisionObjects(const std::unordered_set<tesseract::common::LinkId>& ids)
{
  active_ = ids;

  for (auto& co : link2cow_)
  {
    updateCollisionObjectFilters(active_, co.second, static_manager_, dynamic_manager_);
  }

  updateBroadphaseAndCache();
}

const std::unordered_set<tesseract::common::LinkId>& CoalDiscreteBVHManager::getActiveCollisionObjects() const
{
  return active_;
}

void CoalDiscreteBVHManager::setCollisionMarginData(CollisionMarginData collision_margin_data)
{
  contact_test_data_.collision_margin_data = std::move(collision_margin_data);
  onCollisionMarginDataChanged();
}

const CollisionMarginData& CoalDiscreteBVHManager::getCollisionMarginData() const
{
  return contact_test_data_.collision_margin_data;
}

void CoalDiscreteBVHManager::setCollisionMarginPairData(const CollisionMarginPairData& pair_margin_data,
                                                        CollisionMarginPairOverrideType override_type)
{
  contact_test_data_.collision_margin_data.apply(pair_margin_data, override_type);
  onCollisionMarginDataChanged();
}

void CoalDiscreteBVHManager::setDefaultCollisionMargin(double default_collision_margin)
{
  contact_test_data_.collision_margin_data.setDefaultCollisionMargin(default_collision_margin);
  onCollisionMarginDataChanged();
}

void CoalDiscreteBVHManager::setCollisionMarginPair(const tesseract::common::LinkId& id1,
                                                    const tesseract::common::LinkId& id2,
                                                    double collision_margin)
{
  contact_test_data_.collision_margin_data.setCollisionMargin(id1, id2, collision_margin);
  onCollisionMarginDataChanged();
}

void CoalDiscreteBVHManager::incrementCollisionMargin(double increment)
{
  contact_test_data_.collision_margin_data.incrementMargins(increment);
  onCollisionMarginDataChanged();
}

void CoalDiscreteBVHManager::setContactAllowedValidator(
    std::shared_ptr<const tesseract::common::ContactAllowedValidator> validator)
{
  contact_test_data_.validator = std::move(validator);
}

std::shared_ptr<const tesseract::common::ContactAllowedValidator>
CoalDiscreteBVHManager::getContactAllowedValidator() const
{
  return contact_test_data_.validator;
}

void CoalDiscreteBVHManager::contactTest(ContactResultMap& collisions, const ContactRequest& request)
{
  CollisionCallback callback;
  runContactTest(collisions, request, callback);
}

void CoalDiscreteBVHManager::contactTestIndependent(ContactResultMap& collisions, const ContactRequest& request)
{
  // Only broadphase candidates need a new guess. Keep the choice local to this query
  // so an early return or exception cannot change the next scalar or cast query.
  struct IndependentCallback final : CollisionCallback
  {
    bool collide(coal::CollisionObject* o1, coal::CollisionObject* o2) override { return collidePair(o1, o2, false); }
  } callback;
  runContactTest(collisions, request, callback);
}

void CoalDiscreteBVHManager::runContactTest(ContactResultMap& collisions,
                                            const ContactRequest& request,
                                            CollisionCallback& collisionCallback)
{
  contact_test_data_.res = &collisions;
  contact_test_data_.req = request;
  contact_test_data_.done = false;

  collisionCallback.cdata = &contact_test_data_;

  // Check static-vs-dynamic first (typically the larger pair set), then
  // dynamic-vs-dynamic (self-check). Order is not significant for correctness
  // but checking static-vs-dynamic first allows early exit via FIRST mode
  // before the self-check.
  if (!static_manager_->empty())
    static_manager_->collide(dynamic_manager_.get(), &collisionCallback);

  if (!contact_test_data_.done && !dynamic_manager_->empty())
    dynamic_manager_->collide(&collisionCallback);
}

void CoalDiscreteBVHManager::addCollisionObject(const COW::Ptr& cow)
{
  const std::size_t cnt = cow->getCollisionObjects().size();
  coal_co_count_ += cnt;
  static_update_.reserve(coal_co_count_);
  dynamic_update_.reserve(coal_co_count_);
  link2cow_[cow->getLinkId()] = cow;
  collision_objects_.push_back(cow->getLinkId());

  applyCollisionMarginThreshold(*cow, contact_test_data_.collision_margin_data);

  const std::vector<CollisionObjectPtr>& objects = cow->getCollisionObjects();
  if (isStatic(*cow))
  {
    // If static add to static manager
    for (const auto& co : objects)
      static_manager_->registerObject(co.get());
  }
  else
  {
    for (const auto& co : objects)
      dynamic_manager_->registerObject(co.get());
  }

  // If active links is not empty update filters to replace the active links list
  if (!active_.empty())
    updateCollisionObjectFilters(active_, cow, static_manager_, dynamic_manager_);

  updateBroadphaseAndCache();
}

void CoalDiscreteBVHManager::addCollisionObjects(const std::vector<COW::Ptr>& cows, bool defer_update)
{
  std::vector<coal::CollisionObject*> static_objs;
  std::vector<coal::CollisionObject*> dynamic_objs;
  static_objs.reserve(cows.size());
  dynamic_objs.reserve(cows.size());

  for (const auto& cow : cows)
  {
    const auto& objects = cow->getCollisionObjects();
    coal_co_count_ += objects.size();
    link2cow_[cow->getLinkId()] = cow;
    collision_objects_.push_back(cow->getLinkId());

    applyCollisionMarginThreshold(*cow, contact_test_data_.collision_margin_data);

    auto& target = isStatic(*cow) ? static_objs : dynamic_objs;
    for (const auto& co : objects)
      target.push_back(co.get());
  }

  static_update_.reserve(coal_co_count_);
  dynamic_update_.reserve(coal_co_count_);

  // Bulk init builds balanced trees via topdown construction.
  if (!static_objs.empty())
    static_manager_->registerObjects(static_objs);
  if (!dynamic_objs.empty())
    dynamic_manager_->registerObjects(dynamic_objs);

  if (!defer_update)
  {
    if (!active_.empty())
    {
      for (auto& co : link2cow_)
        updateCollisionObjectFilters(active_, co.second, static_manager_, dynamic_manager_);
    }

    updateBroadphaseAndCache();
  }
}

void CoalDiscreteBVHManager::collectTransformUpdate(Link2COW::iterator it, const Eigen::Isometry3d& pose)
{
  const Eigen::Isometry3d& cur_tf = it->second->getCollisionObjectsTransform();
  if (!tesseract::common::almostEqualRelativeAndAbs(cur_tf, pose))
  {
    it->second->gjk_generation_++;
    it->second->setCollisionObjectsTransform(pose);
    auto& update_vec = isStatic(*it->second) ? static_update_ : dynamic_update_;
    it->second->appendCollisionObjectsRaw(update_vec);
  }
}

void CoalDiscreteBVHManager::flushBatchUpdate()
{
  if (!static_update_.empty())
  {
    if (static_update_.size() * 2 >= static_manager_->size())
      static_manager_->update();
    else
      static_manager_->update(static_update_);
  }

  if (!dynamic_update_.empty())
  {
    // When most dynamic objects changed, a full refit is O(n) vs O(k*log n) for
    // per-object remove+reinsert. In trajectory optimization nearly all kinematic
    // objects move each step, so the refit path is typically faster.
    if (dynamic_update_.size() * 2 >= dynamic_manager_->size())
      dynamic_manager_->update();
    else
      dynamic_manager_->update(dynamic_update_);
  }
}

void CoalDiscreteBVHManager::updateBroadphaseAndCache()
{
  dynamic_manager_->update();
  static_manager_->update();

  const auto n_static = static_manager_->size();
  const auto n_dynamic = dynamic_manager_->size();
  collision_cache.reserve((n_static * n_dynamic) + (n_dynamic * (n_dynamic - 1) / 2));
}

void CoalDiscreteBVHManager::onCollisionMarginDataChanged()
{
  static_update_.clear();
  dynamic_update_.clear();

  for (auto& cow : link2cow_)
  {
    if (applyCollisionMarginThreshold(*cow.second, contact_test_data_.collision_margin_data))
    {
      auto& update_vec = isStatic(*cow.second) ? static_update_ : dynamic_update_;
      cow.second->appendCollisionObjectsRaw(update_vec);
    }
  }

  flushBatchUpdate();
}
}  // namespace tesseract::collision::tesseract_collision_coal
