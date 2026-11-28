/*
 * Copyright (C) 2015 Open Source Robotics Foundation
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

// citysim::TrafficLights switches the city's stop lights on key presses.
//
// The Gazebo Fortress port of Classic citysim's TrafficLightsGUIPlugin, with
// the same configuration, as a world system:
//
//   <plugin filename="citysim-traffic-lights-system" name="citysim::TrafficLights">
//     <!-- optional, the default is the KeyPublisher's topic -->
//     <topic>/keyboard/keypress</topic>
//     <key value="113" model="stop_light_post_475" color="red"/>
//     ...
//   </plugin>
//
// A key press (ignition.msgs.Int32 on the topic, as the GUI's KeyPublisher
// publishes it) lights `color` on both lights of every `<key>` with that
// value: the visuals <model>::{right_light,center_light}::link::{red,yellow,
// green} of a stop light post. The other two colours of those lights go dark.
//
// Key values: the KeyPublisher sends Qt key codes, upper case for letters
// (Q = 81); Classic's keyboard plugin sent ASCII, and the worlds keep its
// lower-case values (q = 113). Both match: a lower-case letter counts as its
// upper case.
//
// The visuals change through the VisualCmd component, as the UserCommands
// system's /world/<world>/visual_config service does: the rendering of the
// sensors and of the GUI applies it. The visuals are found by entity, from
// their scoped names; a name alone is not unique (every light has a link
// "link" with a visual "red").

#include <ignition/msgs/int32.pb.h>
#include <ignition/msgs/visual.pb.h>

#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Visual.hh>
#include <ignition/gazebo/components/VisualCmd.hh>
#include <ignition/math/Color.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <sdf/Element.hh>

namespace citysim
{
// Not `gz`: from Garden on, that is the top-level namespace (gz::sim, gz::msgs).
namespace ign_gazebo = ignition::gazebo;

/// \brief A stop light post's lights and their colours.
const std::array<const char *, 2> kLights{"right_light", "center_light"};
const std::map<std::string, ignition::math::Color> kColors{
  {"red", ignition::math::Color::Red},
  {"yellow", ignition::math::Color::Yellow},
  {"green", ignition::math::Color::Green}};

/// \brief A key value as the KeyPublisher sends it: Qt key codes, where a
/// letter is its upper-case ASCII code.
int canonicalKey(int _key)
{
  return (_key >= 'a' && _key <= 'z') ? _key - 'a' + 'A' : _key;
}

class TrafficLights
  : public ign_gazebo::System,
  public ign_gazebo::ISystemConfigure,
  public ign_gazebo::ISystemPreUpdate
{
public:
  void Configure(
    const ign_gazebo::Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
    ign_gazebo::EntityComponentManager &, ign_gazebo::EventManager &) override
  {
    this->world = _entity;
    auto sdf = _sdf->Clone();
    for (auto elem = sdf->FindElement("key"); elem; elem = elem->GetNextElement("key")) {
      Key key;
      key.model = elem->Get<std::string>("model");
      key.color = elem->Get<std::string>("color");
      if (!elem->HasAttribute("value") || key.model.empty() || kColors.count(key.color) == 0) {
        ignerr << "[citysim::TrafficLights] ignoring a <key> of model [" << key.model
               << "], color [" << key.color
               << "]: needs a value, a model and a color of red, yellow, green\n";
        continue;
      }
      key.value = canonicalKey(elem->Get<int>("value"));
      this->keys.push_back(key);
    }

    const auto topic = sdf->Get<std::string>("topic", "/keyboard/keypress").first;
    if (!this->node.Subscribe(topic, &TrafficLights::OnKey, this)) {
      ignerr << "[citysim::TrafficLights] cannot subscribe to [" << topic << "]\n";
      return;
    }
    ignmsg << "[citysim::TrafficLights] " << this->keys.size() << " keys, listening on ["
           << topic << "]\n";
  }

  void PreUpdate(const ign_gazebo::UpdateInfo &, ign_gazebo::EntityComponentManager & _ecm) override
  {
    // The world's models exist from the first update on.
    if (!this->resolved) {
      this->Resolve(_ecm);
      this->resolved = true;
    }

    std::vector<int> pressed;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      pressed.swap(this->pressedKeys);
    }
    for (const int value : pressed) {
      for (const auto & key : this->keys) {
        if (key.value != value) {
          continue;
        }
        for (const auto & [color, visuals] : this->lights[key.model]) {
          const auto & lightColor = kColors.at(color);
          const auto shown = color == key.color ? lightColor : ignition::math::Color::Black;
          for (const auto visual : visuals) {
            SetColor(_ecm, visual, shown, lightColor);
          }
        }
      }
    }
  }

private:
  struct Key
  {
    int value;
    std::string model;
    std::string color;
  };

  void OnKey(const ignition::msgs::Int32 & _msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->pressedKeys.push_back(canonicalKey(_msg.data()));
  }

  /// \brief Find the light visuals of every model that a key names.
  void Resolve(const ign_gazebo::EntityComponentManager & _ecm)
  {
    for (const auto & key : this->keys) {
      if (this->lights.count(key.model)) {
        continue;
      }
      auto & colors = this->lights[key.model];
      std::size_t found = 0;
      for (const auto & [color, _] : kColors) {
        for (const auto * light : kLights) {
          const auto name = key.model + "::" + light + "::link::" + color;
          for (const auto entity : ign_gazebo::entitiesFromScopedName(name, _ecm, this->world)) {
            if (_ecm.Component<ign_gazebo::components::Visual>(entity)) {
              colors[color].push_back(entity);
              ++found;
            }
          }
        }
      }
      if (found != kLights.size() * kColors.size()) {
        ignerr << "[citysim::TrafficLights] model [" << key.model << "]: found " << found
               << " of the " << kLights.size() * kColors.size()
               << " light visuals <model>::{right_light,center_light}::link::"
               << "{red,yellow,green}\n";
      }
    }
  }

  /// \brief Set a light visual's colour: lit (`_shown` is its colour) or dark.
  static void SetColor(
    ign_gazebo::EntityComponentManager & _ecm, ign_gazebo::Entity _visual,
    const ignition::math::Color & _shown, const ignition::math::Color & _lightColor)
  {
    ignition::msgs::Visual msg;
    msg.set_id(_visual);
    auto * material = msg.mutable_material();
    ignition::msgs::Set(material->mutable_ambient(), _shown);
    ignition::msgs::Set(material->mutable_diffuse(), _shown);
    ignition::msgs::Set(material->mutable_emissive(), _shown);
    // As in the stop light model.
    ignition::msgs::Set(material->mutable_specular(), _lightColor);

    auto * cmd = _ecm.Component<ign_gazebo::components::VisualCmd>(_visual);
    if (!cmd) {
      _ecm.CreateComponent(_visual, ign_gazebo::components::VisualCmd(msg));
    } else {
      cmd->Data() = msg;
      _ecm.SetChanged(
        _visual, ign_gazebo::components::VisualCmd::typeId,
        ign_gazebo::ComponentState::OneTimeChange);
    }
  }

  ign_gazebo::Entity world{ign_gazebo::kNullEntity};
  std::vector<Key> keys;
  /// \brief Per model a key names: per colour, its light visuals.
  std::map<std::string, std::map<std::string, std::vector<ign_gazebo::Entity>>> lights;
  bool resolved{false};

  /// \brief Keys pressed since the last update, from the transport thread.
  std::mutex mutex;
  std::vector<int> pressedKeys;
  /// \brief Last, so that it unsubscribes before the members its callback uses go.
  ignition::transport::Node node;
};
}  // namespace citysim

IGNITION_ADD_PLUGIN(
  citysim::TrafficLights, ignition::gazebo::System,
  citysim::TrafficLights::ISystemConfigure,
  citysim::TrafficLights::ISystemPreUpdate)
