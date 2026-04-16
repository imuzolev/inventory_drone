// Copyright 2026 drone_new_method
// Licensed under Apache-2.0

#ifndef DRONE_ICON_RVIZ_PLUGIN__DRONE_ICON_DISPLAY_HPP_
#define DRONE_ICON_RVIZ_PLUGIN__DRONE_ICON_DISPLAY_HPP_

#include <memory>
#include <string>

#include <OgreMaterial.h>
#include <OgreTexture.h>

#include "rviz_common/display.hpp"

namespace Ogre
{
class SceneNode;
class ManualObject;
}  // namespace Ogre

namespace rviz_common
{
namespace properties
{
class FloatProperty;
class StringProperty;
}  // namespace properties
}  // namespace rviz_common

namespace drone_icon_rviz_plugin
{

/// RViz2 Display: renders a PNG as a horizontal textured quad at a TF frame.
///
/// Bypasses Assimp entirely. PNG is loaded directly via Ogre::TextureManager,
/// so transparent PNGs render 1:1 regardless of glTF/OBJ/DAE material import bugs
/// in rviz_default_plugins::markers::MeshResourceMarker.
class DroneIconDisplay : public rviz_common::Display
{
  Q_OBJECT

public:
  DroneIconDisplay();
  ~DroneIconDisplay() override;

  // rviz_common::Display overrides
  void onInitialize() override;
  void reset() override;
  void update(float wall_dt, float ros_dt) override;

protected:
  void onEnable() override;
  void onDisable() override;

private Q_SLOTS:
  void updateImage();
  void updateGeometry();

private:
  void loadTexture();
  void rebuildQuad();
  void clearQuad();

  // Properties
  rviz_common::properties::StringProperty * frame_property_{nullptr};
  rviz_common::properties::StringProperty * image_path_property_{nullptr};
  rviz_common::properties::FloatProperty * size_property_{nullptr};
  rviz_common::properties::FloatProperty * z_offset_property_{nullptr};
  rviz_common::properties::FloatProperty * yaw_offset_property_{nullptr};

  // Ogre
  Ogre::SceneNode * scene_node_{nullptr};
  Ogre::ManualObject * manual_object_{nullptr};
  Ogre::MaterialPtr material_;
  Ogre::TexturePtr texture_;

  std::string current_image_path_;
  std::string material_name_;
  std::string object_name_;
};

}  // namespace drone_icon_rviz_plugin

#endif  // DRONE_ICON_RVIZ_PLUGIN__DRONE_ICON_DISPLAY_HPP_
