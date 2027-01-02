#ifndef WAVEMAP_RVIZ_PLUGIN_UTILS_CELL_DRAWING_H_
#define WAVEMAP_RVIZ_PLUGIN_UTILS_CELL_DRAWING_H_

#include <memory>

#include <OgreColourValue.h>
#include <OgreManualObject.h>
#include <OgreMaterial.h>
#include <OgreSceneNode.h>
#include <wavemap/core/common.h>

namespace wavemap::rviz_plugin {
/**
 * The material that cells are drawn with. It determines their opacity.
 */
class CellMaterial {
 public:
  CellMaterial();
  ~CellMaterial();
  CellMaterial(const CellMaterial&) = delete;
  CellMaterial& operator=(const CellMaterial&) = delete;

  //! Set the opacity, from 0 (invisible) to 1 (opaque).
  void setOpacity(FloatingPoint opacity);

  const Ogre::MaterialPtr& get() const { return material_; }

 private:
  const Ogre::MaterialPtr material_;
};

/**
 * A group of cells, drawn as boxes for as long as the group exists.
 */
class CellGroup {
 public:
  CellGroup(Ogre::SceneNode& parent_node, const CellMaterial& material);

  //! Remove all cells, and start adding new ones.
  void beginUpdate();
  void addCell(const Point3D& center, const Vector3D& size,
               const Ogre::ColourValue& color);
  //! Show the cells that were added since beginUpdate() was called.
  void endUpdate();

 private:
  struct ObjectDeleter {
    void operator()(Ogre::ManualObject* object) const;
  };

  Ogre::MaterialPtr material_;
  std::unique_ptr<Ogre::ManualObject, ObjectDeleter> object_;
};
}  // namespace wavemap::rviz_plugin

#endif  // WAVEMAP_RVIZ_PLUGIN_UTILS_CELL_DRAWING_H_
