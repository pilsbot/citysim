/*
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

// Bloom for ign-rendering 6's ogre2 cameras: the Fortress port of Classic
// citysim's Bloom compositor (Bloom2.compositor, "Dark Sylinc's Bloom").
//
// ign-rendering 6 has no bloom pass. BloomPass is one: an ogre2 render pass,
// i.e. an OGRE-Next compositor node that ign-rendering chains between the
// camera's scene pass and its final pass, like its own Gaussian noise pass.
// BloomCameras puts one on every colour camera of a scene; the citysim::Bloom
// system does that for the sensor cameras, the CitysimBloom GUI plugin for
// the GUI's camera.

#ifndef CITYSIM_BLOOMPASS_HH_
#define CITYSIM_BLOOMPASS_HH_

#include <functional>
#include <memory>
#include <set>
#include <string>

#include <ignition/rendering/RenderTypes.hh>
#include <ignition/rendering/ogre2/Ogre2RenderPass.hh>

namespace Ogre
{
class Material;
}

namespace citysim
{
/// \brief The weights of the final blend, Classic's BloomBlend2 parameters:
/// image * originalImage + blurred bright pass * blur.
struct BloomWeights
{
  double originalImage{1.0};
  double blur{0.2};
};

/// \brief The bloom render pass of one camera.
///
/// Classic's chain, at 5 % of the camera's size: a bright pass of the image,
/// a vertical and a horizontal Gaussian blur, then the image and the blurred
/// bright pass blended with the weights.
class BloomPass : public ignition::rendering::Ogre2RenderPass
{
public:
  explicit BloomPass(const BloomWeights & _weights);
  ~BloomPass() override;

  // Documentation inherited. Sets the blend's weights.
  void PreRender() override;

  // Documentation inherited. Defines the compositor node, once.
  void CreateRenderPass() override;

private:
  BloomWeights weights;
  /// \brief This pass's copy of the blend material, which holds its weights.
  Ogre::Material * combineMaterial{nullptr};
};

/// \brief Puts a BloomPass on every colour camera of the first render
/// engine's scene, once per camera, including cameras created later.
///
/// Colour cameras are ign-rendering's plain cameras (Ogre2Camera): the
/// sensors' RGB and mono cameras and the GUI's camera. Depth, thermal,
/// segmentation and bounding box cameras and lidars are other classes and
/// keep their images as they are.
class BloomCameras
{
public:
  /// \param _weights The weights of every camera's pass.
  /// \param _owner Who puts bloom on the cameras, for the log.
  BloomCameras(const BloomWeights & _weights, const std::string & _owner);

  /// \brief Look for new colour cameras. Call in the render thread, before
  /// the cameras render.
  void Update();

private:
  BloomWeights weights;
  std::string owner;
  ignition::rendering::ScenePtr scene;
  /// \brief The ids of the cameras that were seen already.
  std::set<unsigned int> seen;
};

/// \brief Call _cameras->Update() at the start of every frame that OGRE
/// renders from now on, in the render thread: OGRE's frameStarted, which
/// ign-rendering fires in Scene::PreRender, before the cameras render.
///
/// Call it in the render thread. _onFirstFrame runs once, at the start of the
/// first frame. The listener is never removed: it keeps the cameras alive and
/// must outlive every frame, so the library that calls this must never be
/// unloaded.
void UpdateAtEveryFrameStart(
  std::shared_ptr<BloomCameras> _cameras, std::function<void()> _onFirstFrame);
}  // namespace citysim

#endif  // CITYSIM_BLOOMPASS_HH_
