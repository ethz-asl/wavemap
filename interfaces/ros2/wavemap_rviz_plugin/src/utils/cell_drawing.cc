#include "wavemap_rviz_plugin/utils/cell_drawing.h"

#include <string>

#include <OgreMaterialManager.h>
#include <OgreSceneManager.h>
#include <OgreTechnique.h>

namespace wavemap::rviz_plugin {
namespace {
// Clone Rviz's material for boxes, which shades their faces and draws their
// edges based on the texture coordinates
Ogre::MaterialPtr createMaterial() {
  static int instance_count = 0;
  const auto material =
      Ogre::MaterialManager::getSingleton()
          .getByName("rviz/PointCloudBox")
          ->clone("WavemapCells" + std::to_string(instance_count++));
  material->load();
  return material;
}
}  // namespace

CellMaterial::CellMaterial() : material_(createMaterial()) { setOpacity(1.f); }

CellMaterial::~CellMaterial() {
  Ogre::MaterialManager::getSingleton().remove(material_);
}

void CellMaterial::setOpacity(FloatingPoint opacity) {
  Ogre::Pass* pass = material_->getBestTechnique()->getPass(0);
  pass->getFragmentProgramParameters()->setNamedConstant("alpha", opacity);
  const bool is_opaque = 1.f <= opacity;
  pass->setSceneBlending(is_opaque ? Ogre::SBT_REPLACE
                                   : Ogre::SBT_TRANSPARENT_ALPHA);
  pass->setDepthWriteEnabled(is_opaque);
}

CellGroup::CellGroup(Ogre::SceneNode& parent_node, const CellMaterial& material)
    : material_(material.get()),
      object_(parent_node.getCreator()->createManualObject()) {
  parent_node.attachObject(object_.get());
}

void CellGroup::beginUpdate() {
  object_->clear();
  object_->begin(material_, Ogre::RenderOperation::OT_TRIANGLE_LIST);
}

void CellGroup::addCell(const Point3D& center, const Vector3D& size,
                        const Ogre::ColourValue& color) {
  // Add the corners. The bits of their index indicate whether they are on the
  // box's negative (0) or positive (1) side along the x, y and z axes.
  const auto first_index =
      static_cast<Ogre::uint32>(object_->getCurrentVertexCount());
  for (int corner_index = 0; corner_index < 8; ++corner_index) {
    const Vector3D corner{corner_index & 1 ? 0.5f : -0.5f,
                          corner_index & 2 ? 0.5f : -0.5f,
                          corner_index & 4 ? 0.5f : -0.5f};
    const Point3D position = center + size.cwiseProduct(corner);
    object_->position(position.x(), position.y(), position.z());
    object_->textureCoord(corner.x(), corner.y(), corner.z());
    object_->colour(color);
  }

  // Add the faces, with their corners in counterclockwise order when looking at
  // them from outside the box
  constexpr Ogre::uint32 kFaces[6][4] = {{0, 4, 6, 2}, {1, 3, 7, 5},
                                         {0, 1, 5, 4}, {2, 6, 7, 3},
                                         {0, 2, 3, 1}, {4, 5, 7, 6}};
  for (const auto& face : kFaces) {
    object_->quad(first_index + face[0], first_index + face[1],
                  first_index + face[2], first_index + face[3]);
  }
}

void CellGroup::endUpdate() { object_->end(); }

void CellGroup::ObjectDeleter::operator()(Ogre::ManualObject* object) const {
  object->_getManager()->destroyManualObject(object);
}
}  // namespace wavemap::rviz_plugin
