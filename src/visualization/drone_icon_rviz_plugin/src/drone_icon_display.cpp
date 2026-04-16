// Copyright 2026 drone_new_method
// Licensed under Apache-2.0

#include "drone_icon_rviz_plugin/drone_icon_display.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <OgreDataStream.h>
#include <OgreHardwarePixelBuffer.h>
#include <OgreImage.h>
#include <OgreManualObject.h>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreQuaternion.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <OgreTextureUnitState.h>
#include <OgreVector3.h>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/status_property.hpp"
#include "rviz_common/properties/string_property.hpp"

namespace drone_icon_rviz_plugin
{

namespace
{

// Unique counter to generate unique Ogre resource names per display instance.
std::atomic<uint32_t> g_instance_counter{0};

}  // namespace

DroneIconDisplay::DroneIconDisplay()
{
  const uint32_t id = g_instance_counter.fetch_add(1);
  material_name_ = "DroneIconDisplay/Material/" + std::to_string(id);
  object_name_ = "DroneIconDisplay/Quad/" + std::to_string(id);

  frame_property_ = new rviz_common::properties::StringProperty(
    "Frame", "base_link",
    "TF frame where the icon is rendered. The icon follows this frame's origin.",
    this, SLOT(updateGeometry()));

  image_path_property_ = new rviz_common::properties::StringProperty(
    "Image Path",
    "/mnt/c/CORTEXIS/Drone_new_method/simulation/models/drone_icon/drone_icon.png",
    "Absolute filesystem path to the PNG image (RGBA).",
    this, SLOT(updateImage()));

  size_property_ = new rviz_common::properties::FloatProperty(
    "Size (m)", 0.8f,
    "Side length of the icon quad in meters.",
    this, SLOT(updateGeometry()));
  size_property_->setMin(0.01f);

  z_offset_property_ = new rviz_common::properties::FloatProperty(
    "Z Offset (m)", 0.02f,
    "Vertical offset above frame origin (prevents Z-fighting with ground).",
    this, SLOT(updateGeometry()));

  yaw_offset_property_ = new rviz_common::properties::FloatProperty(
    "Yaw Offset (deg)", 0.0f,
    "Additional yaw rotation around Z (to match PNG orientation with body frame).",
    this, SLOT(updateGeometry()));
}

DroneIconDisplay::~DroneIconDisplay()
{
  clearQuad();
  if (!material_.isNull()) {
    Ogre::MaterialManager::getSingleton().remove(material_->getHandle());
    material_.setNull();
  }
  if (!texture_.isNull()) {
    Ogre::TextureManager::getSingleton().remove(texture_->getHandle());
    texture_.setNull();
  }
  if (scene_node_) {
    scene_manager_->destroySceneNode(scene_node_);
    scene_node_ = nullptr;
  }
}

void DroneIconDisplay::onInitialize()
{
  // scene_manager_ is set by the base Display class before this is called.
  scene_node_ = scene_manager_->getRootSceneNode()->createChildSceneNode();
  scene_node_->setVisible(false);

  loadTexture();
  rebuildQuad();
}

void DroneIconDisplay::onEnable()
{
  if (scene_node_) {
    scene_node_->setVisible(true);
  }
}

void DroneIconDisplay::onDisable()
{
  if (scene_node_) {
    scene_node_->setVisible(false);
  }
}

void DroneIconDisplay::reset()
{
  Display::reset();
  loadTexture();
  rebuildQuad();
}

void DroneIconDisplay::update(float /*wall_dt*/, float /*ros_dt*/)
{
  if (!scene_node_) {
    return;
  }

  const std::string frame = frame_property_->getStdString();
  if (frame.empty()) {
    setStatus(
      rviz_common::properties::StatusProperty::Warn,
      "Transform", "Frame name is empty");
    return;
  }

  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  auto frame_manager = context_->getFrameManager();
  if (!frame_manager->getTransform(frame, position, orientation)) {
    setStatus(
      rviz_common::properties::StatusProperty::Warn,
      "Transform",
      QString("No transform from '%1' to fixed frame").arg(QString::fromStdString(frame)));
    return;
  }

  setStatus(rviz_common::properties::StatusProperty::Ok, "Transform", "OK");

  // Position at frame origin + z offset.
  position.z += z_offset_property_->getFloat();
  scene_node_->setPosition(position);

  // Keep icon horizontal (top-down): discard frame roll/pitch, keep only yaw.
  // Extract yaw from orientation quaternion (rotation around world Z).
  const Ogre::Vector3 forward = orientation * Ogre::Vector3::UNIT_X;
  const double yaw_rad = std::atan2(forward.y, forward.x);
  const double yaw_offset_rad = yaw_offset_property_->getFloat() * M_PI / 180.0;
  Ogre::Quaternion horiz_orientation(
    Ogre::Radian(yaw_rad + yaw_offset_rad),
    Ogre::Vector3::UNIT_Z);
  scene_node_->setOrientation(horiz_orientation);
}

void DroneIconDisplay::updateImage()
{
  loadTexture();
  rebuildQuad();  // material must be rebound after texture change
}

void DroneIconDisplay::updateGeometry()
{
  rebuildQuad();
}

void DroneIconDisplay::loadTexture()
{
  const std::string path = image_path_property_->getStdString();
  current_image_path_ = path;

  // Drop previous texture / material so the image can be swapped at runtime.
  if (!texture_.isNull()) {
    Ogre::TextureManager::getSingleton().remove(texture_->getHandle());
    texture_.setNull();
  }
  if (!material_.isNull()) {
    Ogre::MaterialManager::getSingleton().remove(material_->getHandle());
    material_.setNull();
  }

  if (path.empty() || !std::filesystem::exists(path)) {
    setStatus(
      rviz_common::properties::StatusProperty::Error,
      "Image",
      QString("File not found: %1").arg(QString::fromStdString(path)));
    return;
  }

  try {
    // Read PNG bytes from disk and feed them to Ogre::Image as a memory stream.
    // Going through a memory stream avoids Ogre's resource-group file lookup
    // (which can't find paths outside registered groups).
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
      throw std::runtime_error("cannot open file");
    }
    const std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    std::vector<uint8_t> buffer(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char *>(buffer.data()), size)) {
      throw std::runtime_error("cannot read file");
    }

    Ogre::DataStreamPtr stream(
      new Ogre::MemoryDataStream(buffer.data(), buffer.size(), false, true));

    Ogre::Image image;
    image.load(stream, "png");

    const std::string tex_name = material_name_ + "/Texture";
    texture_ = Ogre::TextureManager::getSingleton().loadImage(
      tex_name,
      Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME,
      image,
      Ogre::TEX_TYPE_2D,
      0 /* numMipmaps — 0 = full chain; we use MIP_UNLIMITED via default */);

    material_ = Ogre::MaterialManager::getSingleton().create(
      material_name_,
      Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
    Ogre::Pass * pass = material_->getTechnique(0)->getPass(0);
    pass->setLightingEnabled(false);
    pass->setDepthWriteEnabled(false);
    pass->setCullingMode(Ogre::CULL_NONE);
    pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);

    Ogre::TextureUnitState * tu = pass->createTextureUnitState();
    tu->setTexture(texture_);
    tu->setTextureFiltering(Ogre::TFO_TRILINEAR);
    tu->setTextureAddressingMode(Ogre::TextureUnitState::TAM_CLAMP);

    setStatus(
      rviz_common::properties::StatusProperty::Ok, "Image",
      QString("Loaded %1x%2").arg(image.getWidth()).arg(image.getHeight()));
  } catch (const std::exception & e) {
    setStatus(
      rviz_common::properties::StatusProperty::Error,
      "Image",
      QString("Failed to load: %1").arg(e.what()));
  }
}

void DroneIconDisplay::clearQuad()
{
  if (manual_object_) {
    if (scene_node_) {
      scene_node_->detachObject(manual_object_);
    }
    scene_manager_->destroyManualObject(manual_object_);
    manual_object_ = nullptr;
  }
}

void DroneIconDisplay::rebuildQuad()
{
  if (!scene_node_) {
    return;
  }
  clearQuad();

  if (material_.isNull()) {
    return;  // loadTexture failed; nothing to draw
  }

  const float half = 0.5f * size_property_->getFloat();

  manual_object_ = scene_manager_->createManualObject(object_name_);
  manual_object_->setDynamic(false);

  manual_object_->begin(material_name_, Ogre::RenderOperation::OT_TRIANGLE_LIST);

  // Horizontal quad in local XY plane, normal = +Z, centered on origin.
  // UV mapping: top of PNG → +X direction in body frame (nose of drone).
  //
  //   +X (forward)
  //     ^
  //     |
  // (-Y)+---------+(+Y)
  //     |  quad   |
  //     |         |
  //     +---------+
  //
  // Vertex layout (position; uv):
  //   v0: (+half, -half, 0); (0, 0)   — front-left
  //   v1: (+half, +half, 0); (1, 0)   — front-right
  //   v2: (-half, +half, 0); (1, 1)   — rear-right
  //   v3: (-half, -half, 0); (0, 1)   — rear-left

  manual_object_->position(+half, -half, 0.0f);
  manual_object_->normal(0.0f, 0.0f, 1.0f);
  manual_object_->textureCoord(0.0f, 0.0f);

  manual_object_->position(+half, +half, 0.0f);
  manual_object_->normal(0.0f, 0.0f, 1.0f);
  manual_object_->textureCoord(1.0f, 0.0f);

  manual_object_->position(-half, +half, 0.0f);
  manual_object_->normal(0.0f, 0.0f, 1.0f);
  manual_object_->textureCoord(1.0f, 1.0f);

  manual_object_->position(-half, -half, 0.0f);
  manual_object_->normal(0.0f, 0.0f, 1.0f);
  manual_object_->textureCoord(0.0f, 1.0f);

  // Two triangles (CCW when viewed from +Z):
  manual_object_->triangle(0, 1, 2);
  manual_object_->triangle(0, 2, 3);

  manual_object_->end();

  // Render on top of most opaque geometry (but still depth-tested against itself).
  manual_object_->setRenderQueueGroup(Ogre::RENDER_QUEUE_MAIN + 1);

  scene_node_->attachObject(manual_object_);
}

}  // namespace drone_icon_rviz_plugin

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  drone_icon_rviz_plugin::DroneIconDisplay, rviz_common::Display)
