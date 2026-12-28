/**
 * @file coal_collision_object_wrapper.cpp
 * @brief Collision Object Wrapper to modify AABB with contact distance threshold
 *
 * @author Levi Armstrong
 * @date April 14, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <coal/shape/geometric_shapes.h>
#include <algorithm>
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/coal/coal_collision_object_wrapper.h>

namespace tesseract::collision::tesseract_collision_coal
{
void CoalCollisionObjectWrapper::setContactDistanceThreshold(double contact_distance)
{
  contact_distance_ = contact_distance;

  // Coal's broadphase pairs a plane by testing the other object's AABB against the plane itself, not against
  // the plane's AABB (leafCollide in broadphase_dynamic_AABB_tree.cpp), so the half of the contact distance
  // updateAABB adds to a plane's AABB is never seen, and a pair with a plane is culled beyond half the contact
  // distance. That test does honour the plane's swept-sphere radius, so the broadphase is given a copy of the
  // plane that carries this half as its radius. The narrowphase collides the plane as given
  // (getNarrowphaseGeometry), so no distance changes. A copy rather than a write to the plane: it is shared, by
  // other objects through the geometry cache and by the clones of this one.
  if (getNodeType() == coal::GEOM_PLANE)
  {
    if (narrowphase_geometry_ == nullptr)
      narrowphase_geometry_ = collisionGeometry();
    auto plane = std::make_shared<coal::Plane>(static_cast<const coal::Plane&>(*narrowphase_geometry_));
    plane->setSweptSphereRadius(plane->getSweptSphereRadius() + (std::max(contact_distance_, 0.0) / 2.0));
    setCollisionGeometry(plane);
  }

  updateAABB();
}

const coal::CollisionGeometry* CoalCollisionObjectWrapper::getNarrowphaseGeometry() const
{
  return (narrowphase_geometry_ != nullptr) ? narrowphase_geometry_.get() : collisionGeometryPtr();
}

double CoalCollisionObjectWrapper::getContactDistanceThreshold() const { return contact_distance_; }

void CoalCollisionObjectWrapper::updateAABB()
{
  computeAABB();
  aabb.expand(contact_distance_ / 2.0);
}

void CoalCollisionObjectWrapper::setShapeIndex(int index) { shape_index_ = index; }

int CoalCollisionObjectWrapper::getShapeIndex() const
{
  assert(shape_index_ >= 0);
  return shape_index_;
}

void CoalCollisionObjectWrapper::setSourceShapeIndex(int index) { source_shape_index_ = index; }

int CoalCollisionObjectWrapper::getSourceShapeIndex() const
{
  if (source_shape_index_ >= 0)
    return source_shape_index_;

  return getShapeIndex();
}

void CoalCollisionObjectWrapper::setSourceSubshapeIndex(int index) { source_subshape_index_ = index; }

int CoalCollisionObjectWrapper::getSourceSubshapeIndex() const { return source_subshape_index_; }

}  // namespace tesseract::collision::tesseract_collision_coal
