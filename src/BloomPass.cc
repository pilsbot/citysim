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

#include "BloomPass.hh"

#include <Compositor/OgreCompositorManager2.h>
#include <Compositor/OgreCompositorNodeDef.h>
#include <Compositor/Pass/PassQuad/OgreCompositorPassQuadDef.h>
#include <OgreDepthBuffer.h>
#include <OgreFrameListener.h>
#include <OgreHighLevelGpuProgramManager.h>
#include <OgreHlmsDatablock.h>
#include <OgreHlmsSamplerblock.h>
#include <OgreMaterial.h>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreResourceGroupManager.h>
#include <OgreRoot.h>
#include <OgreTechnique.h>
#include <OgreTextureUnitState.h>
#include <OgreVector2.h>

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/rendering/Camera.hh>
#include <ignition/rendering/RenderingIface.hh>
#include <ignition/rendering/Scene.hh>
#include <ignition/rendering/ogre2/Ogre2Camera.hh>

#include "BloomShaders.hh"

namespace citysim
{
namespace
{
namespace rendering = ignition::rendering;

/// \brief Size of the bright pass and blur textures, relative to the camera's
/// image (Classic: target_width_scaled 0.05).
constexpr float kBlurScale = 0.05f;
/// \brief The blur's step between taps, in texture coordinates (Classic: 0.01).
constexpr float kBlurStep = 0.01f;

/// \brief Where the programs and materials go: OGRE's default group, as
/// ign-rendering's own.
const Ogre::String & Group()
{
  return Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME;
}

const char kQuadVs[] = "CitysimBloom/QuadVs";
const char kBrightFs[] = "CitysimBloom/BrightFs";
const char kBlurFs[] = "CitysimBloom/BlurFs";
const char kCombineFs[] = "CitysimBloom/CombineFs";
const char kBrightMaterial[] = "CitysimBloom/BrightPass";
const char kBlurVMaterial[] = "CitysimBloom/BlurV";
const char kBlurHMaterial[] = "CitysimBloom/BlurH";
const char kCombineMaterial[] = "CitysimBloom/Combine";

/// \brief A GLSL program from source, with the samplers bound to texture units
/// in the order given (OGRE's GL3+ needs that for GLSL 3.30).
void CreateProgram(
  const std::string & _name, Ogre::GpuProgramType _type, const char * _source,
  const std::vector<std::string> & _samplers = {})
{
  Ogre::HighLevelGpuProgramPtr program =
    Ogre::HighLevelGpuProgramManager::getSingleton().createProgram(
    _name, Group(), "glsl", _type);
  program->setSource(_source);
  Ogre::GpuProgramParametersSharedPtr params = program->getDefaultParameters();
  if (_type == Ogre::GPT_VERTEX_PROGRAM) {
    params->setNamedAutoConstant(
      "worldViewProj", Ogre::GpuProgramParameters::ACT_WORLDVIEWPROJ_MATRIX);
  }
  for (size_t unit = 0; unit < _samplers.size(); ++unit) {
    params->setNamedConstant(_samplers[unit], static_cast<int>(unit));
  }
}

/// \brief A material for a full-screen quad: no depth, no culling, and one
/// clamped texture unit per sampler with the given filter.
Ogre::MaterialPtr CreateQuadMaterial(
  const std::string & _name, const std::string & _fragmentProgram,
  const std::vector<Ogre::FilterOptions> & _filters)
{
  Ogre::MaterialPtr material = Ogre::MaterialManager::getSingleton().create(_name, Group());
  if (material->getNumTechniques() == 0) {
    material->createTechnique();
  }
  Ogre::Technique * technique = material->getTechnique(0);
  if (technique->getNumPasses() == 0) {
    technique->createPass();
  }
  Ogre::Pass * pass = technique->getPass(0);
  Ogre::HlmsMacroblock macroblock;
  macroblock.mDepthCheck = false;
  macroblock.mDepthWrite = false;
  macroblock.mCullMode = Ogre::CULL_NONE;
  pass->setMacroblock(macroblock);
  pass->setVertexProgram(kQuadVs);
  pass->setFragmentProgram(_fragmentProgram);
  for (Ogre::FilterOptions filter : _filters) {
    Ogre::HlmsSamplerblock sampler;
    sampler.mMinFilter = filter;
    sampler.mMagFilter = filter;
    sampler.mMipFilter = Ogre::FO_NONE;
    sampler.mU = sampler.mV = sampler.mW = Ogre::TAM_CLAMP;
    pass->createTextureUnitState()->setSamplerblock(sampler);
  }
  return material;
}

/// \brief The programs and materials that all passes share, created once.
void CreateSharedMaterials()
{
  if (Ogre::MaterialManager::getSingleton().resourceExists(kCombineMaterial)) {
    return;
  }
  CreateProgram(kQuadVs, Ogre::GPT_VERTEX_PROGRAM, bloom_shaders::kQuadVs);
  CreateProgram(kBrightFs, Ogre::GPT_FRAGMENT_PROGRAM, bloom_shaders::kBrightFs, {"RT"});
  CreateProgram(kBlurFs, Ogre::GPT_FRAGMENT_PROGRAM, bloom_shaders::kBlurFs, {"Blur0"});
  CreateProgram(
    kCombineFs, Ogre::GPT_FRAGMENT_PROGRAM, bloom_shaders::kCombineFs, {"RT", "Blur1"});

  // Classic sampled the image without filtering; bilinear here, so that a
  // small bright spot is not missed or flickering at 5 % of the size.
  CreateQuadMaterial(kBrightMaterial, kBrightFs, {Ogre::FO_LINEAR});
  for (const auto & [name, step] : {std::pair{kBlurVMaterial, Ogre::Vector2(0, kBlurStep)},
      std::pair{kBlurHMaterial, Ogre::Vector2(kBlurStep, 0)}})
  {
    Ogre::MaterialPtr blur = CreateQuadMaterial(name, kBlurFs, {Ogre::FO_LINEAR});
    blur->getTechnique(0)->getPass(0)->getFragmentProgramParameters()->setNamedConstant(
      "stepUv", step);
  }
  // The image unfiltered, the blur scaled up bilinearly, as in Classic.
  CreateQuadMaterial(kCombineMaterial, kCombineFs, {Ogre::FO_POINT, Ogre::FO_LINEAR});
}

/// \brief A target pass of the node: one quad with a material and its inputs.
void AddQuad(
  Ogre::CompositorNodeDef * _node, const std::string & _target, const std::string & _material,
  const std::vector<std::string> & _inputs)
{
  Ogre::CompositorTargetDef * target = _node->addTargetPass(_target);
  target->setNumPasses(1);
  auto * quad = static_cast<Ogre::CompositorPassQuadDef *>(target->addPass(Ogre::PASS_QUAD));
  quad->mMaterialName = _material;
  for (size_t unit = 0; unit < _inputs.size(); ++unit) {
    quad->addQuadTextureSource(unit, _inputs[unit]);
  }
}
}  // namespace

BloomPass::BloomPass(const BloomWeights & _weights)
: weights(_weights)
{
}

// Nothing to remove: the node and the material are shared, see
// CreateRenderPass.
BloomPass::~BloomPass() = default;

void BloomPass::PreRender()
{
  if (!this->combineMaterial) {
    return;
  }
  Ogre::GpuProgramParametersSharedPtr params =
    this->combineMaterial->getTechnique(0)->getPass(0)->getFragmentProgramParameters();
  params->setNamedConstant(
    "OriginalImageWeight", static_cast<Ogre::Real>(this->weights.originalImage));
  params->setNamedConstant("BlurWeight", static_cast<Ogre::Real>(this->weights.blur));
}

void BloomPass::CreateRenderPass()
{
  // ign-rendering calls this whenever it rebuilds the camera's chain; the
  // node stays the same.
  if (!this->ogreCompositorNodeDefName.empty()) {
    return;
  }
  // One node and one blend material for each pair of weights, shared by all
  // cameras with these weights: OGRE instantiates a node per camera, with
  // textures of that camera's size. A camera that is destroyed and created
  // again (a robot respawn) creates nothing new, and its pass leaves nothing
  // behind. Only called in the render thread.
  static std::map<std::pair<double, double>, std::string> ids;
  const std::string & id = ids.try_emplace(
    std::pair{this->weights.originalImage, this->weights.blur},
    std::to_string(ids.size())).first->second;
  const std::string nodeName = "CitysimBloom_" + id;
  const std::string combineName = std::string(kCombineMaterial) + "_" + id;
  Ogre::CompositorManager2 * compositors = Ogre::Root::getSingleton().getCompositorManager2();
  if (compositors->hasNodeDefinition(nodeName)) {
    this->combineMaterial =
      Ogre::MaterialManager::getSingleton().getByName(combineName, Group()).get();
    this->ogreCompositorNodeDefName = nodeName;
    return;
  }

  CreateSharedMaterials();
  Ogre::MaterialPtr combine = Ogre::MaterialManager::getSingleton().getByName(
    kCombineMaterial, Group())->clone(combineName);
  this->combineMaterial = combine.get();

  // The node, as an OGRE-Next compositor script:
  //
  //   compositor_node CitysimBloom_<id>
  //   {
  //     in 0 rt_input    // the image so far
  //     in 1 rt_output   // where this pass writes its result
  //     texture rt_bright target_width_scaled 0.05 target_height_scaled 0.05 PFG_RGBA8_UNORM
  //     texture rt_blur   target_width_scaled 0.05 target_height_scaled 0.05 PFG_RGBA8_UNORM
  //     target rt_bright { pass render_quad { material BrightPass  input 0 rt_input } }
  //     target rt_blur   { pass render_quad { material BlurV  input 0 rt_bright } }
  //     target rt_bright { pass render_quad { material BlurH  input 0 rt_blur } }
  //     target rt_output { pass render_quad { material Combine_<id>
  //                                           input 0 rt_input  input 1 rt_bright } }
  //     out 0 rt_output  // to the next pass
  //     out 1 rt_input   // reused by the next pass for its result
  //   }
  Ogre::CompositorNodeDef * node = compositors->addNodeDefinition(nodeName);
  node->addTextureSourceName("rt_input", 0, Ogre::TextureDefinitionBase::TEXTURE_INPUT);
  node->addTextureSourceName("rt_output", 1, Ogre::TextureDefinitionBase::TEXTURE_INPUT);

  const std::vector<std::string> small{"rt_bright", "rt_blur"};
  node->setNumLocalTextureDefinitions(small.size());
  for (const std::string & name : small) {
    Ogre::TextureDefinitionBase::TextureDefinition * texture = node->addTextureDefinition(name);
    texture->width = 0;
    texture->height = 0;
    texture->widthFactor = kBlurScale;
    texture->heightFactor = kBlurScale;
    // Not sRGB: they hold encoded values, as Classic's 8-bit textures did.
    texture->format = Ogre::PFG_RGBA8_UNORM;
    texture->depthBufferId = Ogre::DepthBuffer::POOL_NO_DEPTH;
  }
  // After all textures: adding one may move the others.
  auto & textures = node->getLocalTextureDefinitionsNonConst();
  for (size_t i = 0; i < small.size(); ++i) {
    node->addRenderTextureView(small[i])->setForTextureDefinition(small[i], &textures[i]);
  }

  node->setNumTargetPass(4);
  AddQuad(node, "rt_bright", kBrightMaterial, {"rt_input"});
  AddQuad(node, "rt_blur", kBlurVMaterial, {"rt_bright"});
  AddQuad(node, "rt_bright", kBlurHMaterial, {"rt_blur"});
  AddQuad(node, "rt_output", combine->getName(), {"rt_input", "rt_bright"});
  node->mapOutputChannel(0, "rt_output");
  node->mapOutputChannel(1, "rt_input");

  this->ogreCompositorNodeDefName = nodeName;
}

BloomCameras::BloomCameras(const BloomWeights & _weights, const std::string & _owner)
: weights(_weights), owner(_owner)
{
}

void BloomCameras::Update()
{
  if (!this->scene) {
    this->scene = rendering::sceneFromFirstRenderEngine();
    if (!this->scene) {
      return;
    }
  }
  for (unsigned int i = 0; i < this->scene->SensorCount(); ++i) {
    rendering::SensorPtr sensor = this->scene->SensorByIndex(i);
    if (!sensor || !this->seen.insert(sensor->Id()).second) {
      continue;
    }
    auto camera = std::dynamic_pointer_cast<rendering::Ogre2Camera>(sensor);
    if (!camera) {
      continue;
    }
    camera->AddRenderPass(std::make_shared<BloomPass>(this->weights));
    ignmsg << "[" << this->owner << "] bloom on camera [" << camera->Name() << "]\n";
  }
}

namespace
{
class FrameStartListener : public Ogre::FrameListener
{
public:
  FrameStartListener(std::shared_ptr<BloomCameras> _cameras, std::function<void()> _onFirstFrame)
  : cameras(std::move(_cameras)), onFirstFrame(std::move(_onFirstFrame))
  {
  }

  bool frameStarted(const Ogre::FrameEvent &) override
  {
    if (this->onFirstFrame) {
      std::function<void()> once;
      std::swap(once, this->onFirstFrame);
      once();
    }
    this->cameras->Update();
    return true;
  }

private:
  std::shared_ptr<BloomCameras> cameras;
  std::function<void()> onFirstFrame;
};
}  // namespace

void UpdateAtEveryFrameStart(
  std::shared_ptr<BloomCameras> _cameras, std::function<void()> _onFirstFrame)
{
  // Never deleted, see the header.
  Ogre::Root::getSingleton().addFrameListener(
    new FrameStartListener(std::move(_cameras), std::move(_onFirstFrame)));
}
}  // namespace citysim
