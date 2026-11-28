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

// CitysimBloom puts bloom on the GUI's camera, as citysim::Bloom does on the
// sensor cameras. A GUI plugin without a window, in the world's <gui>:
//
//   <plugin filename="CitysimBloom" name="Bloom">
//     <ignition-gui> ... (floating, 5 x 5, no title bar) </ignition-gui>
//     <original_image_weight>1.0</original_image_weight>
//     <blur_weight>0.2</blur_weight>
//   </plugin>
//
// The 3D view (MinimalScene) renders in its render thread and sends a Render
// event to the main window there; on it, every colour camera of the GUI's
// scene gets a BloomPass once.

#include <tinyxml2.h>

#include <memory>

#include <ignition/common/Console.hh>
#include <ignition/gui/Application.hh>
#include <ignition/gui/GuiEvents.hh>
#include <ignition/gui/MainWindow.hh>
#include <ignition/gui/Plugin.hh>
#include <ignition/plugin/Register.hh>

#include "BloomPass.hh"

namespace citysim
{
class BloomGui : public ignition::gui::Plugin
{
  Q_OBJECT

public:
  void LoadConfig(const tinyxml2::XMLElement * _pluginElem) override
  {
    BloomWeights weights;
    if (_pluginElem) {
      ReadWeight(_pluginElem, "original_image_weight", weights.originalImage);
      ReadWeight(_pluginElem, "blur_weight", weights.blur);
    }
    this->cameras = std::make_unique<BloomCameras>(weights, "CitysimBloom");
    auto * window = ignition::gui::App()->findChild<ignition::gui::MainWindow *>();
    if (!window) {
      ignerr << "[CitysimBloom] no main window: the GUI's camera gets no bloom\n";
      return;
    }
    window->installEventFilter(this);
  }

protected:
  bool eventFilter(QObject * _obj, QEvent * _event) override
  {
    if (_event->type() == ignition::gui::events::Render::kType && this->cameras) {
      this->cameras->Update();
    }
    return QObject::eventFilter(_obj, _event);
  }

private:
  static void ReadWeight(
    const tinyxml2::XMLElement * _pluginElem, const char * _name, double & _weight)
  {
    if (const tinyxml2::XMLElement * element = _pluginElem->FirstChildElement(_name)) {
      element->QueryDoubleText(&_weight);
    }
  }

  std::unique_ptr<BloomCameras> cameras;
};
}  // namespace citysim

#include "BloomGui.moc"

IGNITION_ADD_PLUGIN(citysim::BloomGui, ignition::gui::Plugin)
