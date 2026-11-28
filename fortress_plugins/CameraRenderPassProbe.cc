// SPIKE (pilsbot_simulation#4): proof that a Fortress *system* plugin can put
// an ign-rendering RenderPass on every sensor camera, the mechanism a Bloom or
// LensFlare port needs (Classic: an OGRE1 compositor on every camera from a
// visual plugin). It uses the built-in GaussianNoisePass as a stand-in for a
// custom Ogre2RenderPass (BloomPass), which would be registered with
// IGN_RENDERING_REGISTER_RENDER_PASS and created the same way.
//
// <plugin filename="CameraRenderPassProbe" name="citysim::CameraRenderPassProbe">
//   <stddev>0.3</stddev>
// </plugin>
#include <memory>
#include <set>
#include <string>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/rendering/Events.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/rendering/Camera.hh>
#include <ignition/rendering/DepthCamera.hh>
#include <ignition/rendering/GaussianNoisePass.hh>
#include <ignition/rendering/RenderEngine.hh>
#include <ignition/rendering/RenderPassSystem.hh>
#include <ignition/rendering/RenderingIface.hh>
#include <ignition/rendering/Scene.hh>

namespace citysim
{
using namespace ignition;

class CameraRenderPassProbe : public gazebo::System, public gazebo::ISystemConfigure
{
public:
  void Configure(const gazebo::Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
                 gazebo::EntityComponentManager &, gazebo::EventManager &_eventMgr) override
  {
    this->stddev = _sdf->Get<double>("stddev", 0.3).first;
    // Emitted by the Sensors system in its render thread, before rendering.
    this->conn = _eventMgr.Connect<gazebo::events::PreRender>(
        std::bind(&CameraRenderPassProbe::OnPreRender, this));
  }

private:
  void OnPreRender()
  {
    if (!this->scene)
    {
      this->scene = rendering::sceneFromFirstRenderEngine();
      if (!this->scene)
        return;
    }
    for (unsigned int i = 0; i < this->scene->SensorCount(); ++i)
    {
      auto cam = std::dynamic_pointer_cast<rendering::Camera>(this->scene->SensorByIndex(i));
      if (!cam || this->done.count(cam->Name()))
        continue;
      this->done.insert(cam->Name());
      if (std::dynamic_pointer_cast<rendering::DepthCamera>(cam))
      {
        ignmsg << "[CameraRenderPassProbe] skip depth camera " << cam->Name() << "\n";
        continue;
      }
      auto rpSystem = this->scene->Engine()->RenderPassSystem();
      if (!rpSystem)
        return;
      auto pass = std::dynamic_pointer_cast<rendering::GaussianNoisePass>(
          rpSystem->Create<rendering::GaussianNoisePass>());
      pass->SetMean(0.0);
      pass->SetStdDev(this->stddev);
      pass->SetEnabled(true);
      cam->AddRenderPass(pass);
      ignmsg << "[CameraRenderPassProbe] render pass added to camera " << cam->Name() << "\n";
    }
  }

  double stddev{0.3};
  rendering::ScenePtr scene;
  std::set<std::string> done;
  common::ConnectionPtr conn;
};
}  // namespace citysim

IGNITION_ADD_PLUGIN(citysim::CameraRenderPassProbe, ignition::gazebo::System,
                    citysim::CameraRenderPassProbe::ISystemConfigure)
