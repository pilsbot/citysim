/*
 * Copyright (C) 2017 Open Source Robotics Foundation
 * Copyright (C) 2026 pilsbot
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

// citysim::Bloom puts bloom on every sensor camera of the world.
//
// The Gazebo Fortress port of Classic citysim's BloomVisualPlugin, as a
// world system:
//
//   <plugin filename="citysim-bloom-system" name="citysim::Bloom">
//     <!-- optional, Classic's weights are the default -->
//     <original_image_weight>1.0</original_image_weight>
//     <blur_weight>0.2</blur_weight>
//   </plugin>
//
// Every colour camera (RGB and mono; not depth, thermal, segmentation,
// bounding box or lidar) gets a BloomPass before the Sensors system first
// renders it, cameras of models spawned later included. Without the element,
// the images have no bloom. The GUI's camera is another process's: the
// CitysimBloom GUI plugin does the same there.
//
// Looking for new cameras needs the render thread. The Sensors system's
// PreRender event would do, but while anything is connected to it, the
// Sensors system updates the scene at every physics step instead of at the
// cameras' rates: that cost the block world 40 % of its real-time factor with
// one camera. So the event is only used once, to put an OGRE frame listener
// in place from the render thread, and is disconnected then; the listener
// runs at the start of every frame that the sensors render.

#include <dlfcn.h>

#include <memory>

#include <ignition/common/Console.hh>
#include <ignition/common/Event.hh>
#include <ignition/gazebo/EventManager.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/rendering/Events.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Element.hh>

#include "BloomPass.hh"

namespace citysim
{
// Not `gz`: from Garden on, that is the top-level namespace (gz::sim, gz::msgs).
namespace ign_gazebo = ignition::gazebo;

namespace
{
/// \brief Keep this library loaded until the process ends: OGRE calls the
/// frame listener's code in it from the render thread, which may outlive
/// this system.
void PinThisLibrary()
{
  Dl_info info;
  if (dladdr(reinterpret_cast<void *>(&PinThisLibrary), &info) && info.dli_fname) {
    dlopen(info.dli_fname, RTLD_NOW | RTLD_NOLOAD | RTLD_NODELETE);
  }
}

/// \brief What the render thread uses; never deleted, as the frame listener
/// that holds the cameras.
struct RenderThreadHook
{
  std::shared_ptr<BloomCameras> cameras;
  ignition::common::ConnectionPtr preRender;
  bool listening{false};
};
}  // namespace

class Bloom
  : public ign_gazebo::System,
  public ign_gazebo::ISystemConfigure
{
public:
  void Configure(
    const ign_gazebo::Entity &, const std::shared_ptr<const sdf::Element> & _sdf,
    ign_gazebo::EntityComponentManager &, ign_gazebo::EventManager & _eventMgr) override
  {
    BloomWeights weights;
    weights.originalImage =
      _sdf->Get<double>("original_image_weight", weights.originalImage).first;
    weights.blur = _sdf->Get<double>("blur_weight", weights.blur).first;
    ignmsg << "[citysim::Bloom] original image weight " << weights.originalImage
           << ", blur weight " << weights.blur << "\n";

    PinThisLibrary();
    auto * hook = new RenderThreadHook;
    hook->cameras = std::make_shared<BloomCameras>(weights, "citysim::Bloom");
    // Emitted in the render thread before the sensors render; the render
    // thread does not run yet. The connection is dropped at the start of the
    // first frame, after the event is done.
    hook->preRender = _eventMgr.Connect<ign_gazebo::events::PreRender>(
      [hook]() {
        if (!hook->listening) {
          hook->listening = true;
          UpdateAtEveryFrameStart(hook->cameras, [hook]() {hook->preRender.reset();});
        }
      });
  }
};
}  // namespace citysim

IGNITION_ADD_PLUGIN(
  citysim::Bloom, ignition::gazebo::System, citysim::Bloom::ISystemConfigure)
