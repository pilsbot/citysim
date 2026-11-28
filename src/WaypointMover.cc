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

// citysim::WaypointMover moves a static model along waypoints, kinematically.
//
// Classic citysim drove its moving cars as <actor>s wrapping a car model,
// along the actor's <script> trajectory. Fortress actors are skinned meshes
// only, so the cars are static models, and this model system moves one:
//
//   <include>
//     <name>car_622</name>
//     <pose>-43.15 -90 5.01 0 0 1.5708</pose>
//     <static>true</static>
//     <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Hatchback red</uri>
//     <plugin filename="citysim-waypoint-mover-system" name="citysim::WaypointMover">
//       <!-- optional, the default is true, as Classic's <script> -->
//       <loop>true</loop>
//       <!-- optional [Hz of sim time], the default is 10 -->
//       <collision_update_rate>10</collision_update_rate>
//       <waypoint><time>0</time><pose>-43.15 -90 5.01 0 0 1.5708</pose></waypoint>
//       <waypoint><time>47</time><pose>-43.15 100 5.01 0 0 1.5708</pose></waypoint>
//     </plugin>
//   </include>
//
// A waypoint is a sim time [s] and the model's world pose then. Between two
// waypoints the position is linear in time and the rotation a slerp (the
// shorter way); before the first waypoint the model is at the first. After
// the last one it starts again at time 0, like Classic's looping script
// (and jumps back to the start), or with <loop>false</loop> stays at the
// last. With Classic's two-waypoint trajectories this is Classic's motion;
// with more waypoints Classic used a spline, this is piecewise linear.
//
// Kinematic, no forces: the model stays static, and the system sets its
// pose, at two rates.
// - What is seen: the model's Pose component at every step, the pose of
//   time t in the step that ends at t. The sensors' rendering and the GUI
//   show the model there.
// - Its collisions: through the model's WorldPoseCmd, as the UserCommands
//   system's set_pose service does, at <collision_update_rate> per second of
//   sim time; the Physics system moves the model's collisions there. Moving
//   a static model through Physics is expensive: at every 2 ms step, the 8
//   cars of the full city took a third of its real-time factor (server
//   only: 0.18 instead of 0.27, boxes as costly as the car meshes), at
//   10 Hz 1.5 % (0.266), and setting the Pose alone costs nothing
//   measurable. Between these updates the collisions lag up to a period
//   behind the model: at 10 Hz, 0.87 m for the full city's fastest car
//   (car_628, 8.7 m/s).
// What stands in the model's way is not pushed aside: the model has no
// velocity, only a new pose, and DART barely separates what it overlaps.
// Meant for static top-level models; the world needs the Physics system for
// the collisions.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/PoseCmd.hh>
#include <ignition/gazebo/components/World.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Element.hh>

namespace citysim
{
// Not `gz`: from Garden on, that is the top-level namespace (gz::sim, gz::msgs).
namespace ign_gazebo = ignition::gazebo;

class WaypointMover
  : public ign_gazebo::System,
  public ign_gazebo::ISystemConfigure,
  public ign_gazebo::ISystemPreUpdate
{
public:
  void Configure(
    const ign_gazebo::Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
    ign_gazebo::EntityComponentManager & _ecm, ign_gazebo::EventManager &) override
  {
    this->model = ign_gazebo::Model(_entity);
    if (!this->model.Valid(_ecm)) {
      ignerr << "[citysim::WaypointMover] is a model system: put it in a model's <include> "
             << "or <model>\n";
      return;
    }
    const auto name = this->model.Name(_ecm);
    auto sdf = _sdf->Clone();
    this->loop = sdf->Get<bool>("loop", true).first;
    this->collisionUpdateRate = sdf->Get<double>("collision_update_rate", 10.0).first;
    // sdformat gives a missing <time> or <pose> its default, 0 s or the
    // world origin, without a word: a waypoint lacking one is an error.
    std::string error;
    for (auto elem = sdf->FindElement("waypoint"); elem; elem = elem->GetNextElement("waypoint")) {
      const auto number = this->waypoints.size() + 1;
      for (const char * tag : {"time", "pose"}) {
        if (error.empty() && !elem->HasElement(tag)) {
          error = "waypoint " + std::to_string(number) + " has no <" + tag + ">";
        }
      }
      this->waypoints.push_back(
        {elem->Get<double>("time"), elem->Get<ignition::math::Pose3d>("pose")});
    }
    if (error.empty()) {
      error = this->CheckWaypoints();
    }
    if (error.empty() && !(this->collisionUpdateRate > 0)) {
      error = "<collision_update_rate> must be positive";
    }
    if (!error.empty()) {
      ignerr << "[citysim::WaypointMover] model [" << name << "]: " << error
             << "; the model stays where it is\n";
      this->waypoints.clear();
      return;
    }
    if (!this->model.Static(_ecm)) {
      ignwarn << "[citysim::WaypointMover] model [" << name << "] is not static: "
              << "physics moves it between the poses this system sets\n";
    }
    ignmsg << "[citysim::WaypointMover] model [" << name << "]: " << this->waypoints.size()
           << " waypoints over " << this->waypoints.back().time << " s"
           << (this->loop ? ", looping" : "") << ", collisions at "
           << this->collisionUpdateRate << " Hz\n";
  }

  void PreUpdate(
    const ign_gazebo::UpdateInfo & _info, ign_gazebo::EntityComponentManager & _ecm) override
  {
    if (!this->checkedTopLevel) {
      // The model's parent is set after its systems are configured.
      this->checkedTopLevel = true;
      const auto entity = this->model.Entity();
      const auto * parent = _ecm.Component<ign_gazebo::components::ParentEntity>(entity);
      if (!this->waypoints.empty() &&
        (!parent || !_ecm.Component<ign_gazebo::components::World>(parent->Data())))
      {
        // The Physics system sets the world pose of top-level models only.
        ignerr << "[citysim::WaypointMover] model [" << this->model.Name(_ecm)
               << "] is nested in another model; only a top-level model can be moved\n";
        this->waypoints.clear();
      }
    }
    if (_info.paused || this->waypoints.empty()) {
      return;
    }
    const double t = std::chrono::duration<double>(_info.simTime).count();
    const auto pose = this->PoseAt(t);
    // The collisions once per period of sim time (a time going back, a world
    // reset, starts a period too), when the pose changed.
    const auto period = static_cast<std::int64_t>(std::floor(t * this->collisionUpdateRate));
    if (period != this->collisionPeriod) {
      this->collisionPeriod = period;
      if (pose != this->collisionPose) {
        this->collisionPose = pose;
        // Physics sets the Pose too, as a one-time change.
        this->model.SetWorldPoseCmd(_ecm, pose);
        return;
      }
    }
    // Physics keeps a pose command for one more step and would apply it
    // again, over the Pose set here.
    _ecm.RemoveComponent<ign_gazebo::components::WorldPoseCmd>(this->model.Entity());
    // What is seen, at every step.
    auto * poseComp = _ecm.Component<ign_gazebo::components::Pose>(this->model.Entity());
    if (poseComp && poseComp->SetData(pose, PosesEqual)) {
      _ecm.SetChanged(
        this->model.Entity(), ign_gazebo::components::Pose::typeId,
        ign_gazebo::ComponentState::PeriodicChange);
    }
  }

private:
  struct Waypoint
  {
    double time;
    ignition::math::Pose3d pose;
  };

  static bool PosesEqual(const ignition::math::Pose3d & _a, const ignition::math::Pose3d & _b)
  {
    return _a == _b;
  }

  /// \brief What is wrong with the waypoints, or an empty string.
  std::string CheckWaypoints() const
  {
    std::ostringstream error;
    if (this->waypoints.empty()) {
      error << "no <waypoint> (each with a <time> and a <pose>)";
    } else if (this->waypoints.front().time < 0) {
      error << "the first waypoint's time is negative (" << this->waypoints.front().time << " s)";
    }
    for (std::size_t i = 1; i < this->waypoints.size() && error.str().empty(); ++i) {
      if (this->waypoints[i].time < this->waypoints[i - 1].time) {
        error << "waypoint " << i + 1 << " at " << this->waypoints[i].time
              << " s comes before the one at " << this->waypoints[i - 1].time
              << " s: the times must not go back";
      }
    }
    return error.str();
  }

  /// \brief The model's world pose at sim time `_t` [s].
  ignition::math::Pose3d PoseAt(double _t) const
  {
    const double end = this->waypoints.back().time;
    if (this->loop && end > 0) {
      _t = std::fmod(_t, end);
    }
    if (_t >= end) {
      return this->waypoints.back().pose;
    }
    // The first waypoint after _t; the one before it starts the segment.
    const auto next = std::upper_bound(
      this->waypoints.begin(), this->waypoints.end(), _t,
      [](double _time, const Waypoint & _w) {return _time < _w.time;});
    if (next == this->waypoints.begin()) {
      return next->pose;
    }
    const auto & from = *(next - 1);
    const auto & to = *next;
    const double s = (_t - from.time) / (to.time - from.time);
    return ignition::math::Pose3d(
      from.pose.Pos() + s * (to.pose.Pos() - from.pose.Pos()),
      ignition::math::Quaterniond::Slerp(s, from.pose.Rot(), to.pose.Rot(), true));
  }

  ign_gazebo::Model model{ign_gazebo::kNullEntity};
  bool loop{true};
  double collisionUpdateRate{10.0};
  std::vector<Waypoint> waypoints;
  bool checkedTopLevel{false};
  /// \brief The sim time period of the last collision update, and its pose.
  std::optional<std::int64_t> collisionPeriod;
  std::optional<ignition::math::Pose3d> collisionPose;
};
}  // namespace citysim

IGNITION_ADD_PLUGIN(
  citysim::WaypointMover, ignition::gazebo::System,
  citysim::WaypointMover::ISystemConfigure,
  citysim::WaypointMover::ISystemPreUpdate)
