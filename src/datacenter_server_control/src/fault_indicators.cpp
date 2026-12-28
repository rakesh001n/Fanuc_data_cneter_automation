#include <boost/weak_ptr.hpp>
#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "datacenter_fault_interfaces/srv/reset_indicator.hpp"
#include "datacenter_fault_interfaces/srv/set_indicator.hpp"
#include "std_msgs/msg/color_rgba.hpp"

namespace gazebo
{
namespace
{
using SetIndicator = datacenter_fault_interfaces::srv::SetIndicator;
using ResetIndicator = datacenter_fault_interfaces::srv::ResetIndicator;
using Color = std_msgs::msg::ColorRGBA;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kPendingLimit = 64;
constexpr unsigned int kVisualQueueLimit = 512;  // A five-rack reset submits 300 visuals.
constexpr int kUpdatesPerTick = 8;
constexpr auto kRequestTimeout = std::chrono::seconds(2);

struct Target
{
  std::string model;
  std::string link;
  std::string visual;
};

struct Result
{
  bool success;
  std::string message;
};

struct Command
{
  std::vector<Target> targets;
  std::optional<Color> color;  // Empty means reset.
  bool all_loaded_servers;
  Clock::time_point deadline;
  std::optional<Result> result;
};

struct State
{
  std::map<std::string, std::map<std::string, std::vector<Target>>> targets;
  std::mutex mutex;
  std::condition_variable changed;
  std::list<std::shared_ptr<Command>> pending;
  bool stopping{false};
};

void AddUniqueTargets(
  const std::map<std::string, std::vector<Target>> & indicators,
  std::vector<Target> & targets)
{
  // A group and a single-piece ID can refer to the same visual.
  std::set<std::tuple<std::string, std::string, std::string>> seen;
  for (const auto & indicator : indicators) {
    for (const auto & target : indicator.second) {
      if (seen.emplace(target.model, target.link, target.visual).second) {
        targets.push_back(target);
      }
    }
  }
}

Result Submit(
  State & state, const std::string & server_id, const std::string & indicator_id,
  std::optional<Color> color)
{
  const bool bulk_reset = !color && indicator_id == "all";
  const bool all_loaded_servers = bulk_reset && server_id == "all";
  std::vector<Target> targets;
  if (all_loaded_servers) {
    for (const auto & server : state.targets) {
      AddUniqueTargets(server.second, targets);
    }
  } else {
    const auto server = state.targets.find(server_id);
    if (server == state.targets.end()) {
      return {false, "Unknown server_id: " + server_id};
    }
    if (bulk_reset) {
      AddUniqueTargets(server->second, targets);
    } else {
      const auto indicator = server->second.find(indicator_id);
      if (indicator == server->second.end()) {
        return {false, "Unknown indicator_id '" + indicator_id + "' for " + server_id};
      }
      targets = indicator->second;
    }
  }

  if (color) {
    for (const float channel : {color->r, color->g, color->b, color->a}) {
      if (!std::isfinite(channel)) {
        return {false, "All RGBA channels must be finite"};
      }
      if (channel < 0.0f || channel > 1.0f) {
        return {false, "All RGBA channels must be in [0, 1]"};
      }
    }
  }

  auto command = std::make_shared<Command>(
    Command{std::move(targets), color, all_loaded_servers,
      Clock::now() + kRequestTimeout, std::nullopt});

  std::unique_lock<std::mutex> lock(state.mutex);
  if (state.stopping) {
    return {false, "Fault indicator plugin is shutting down"};
  }
  if (state.pending.size() >= kPendingLimit) {
    return {false, "Fault indicator queue is full; retry"};
  }

  state.pending.push_back(command);
  if (!state.changed.wait_until(lock, command->deadline, [&] {
    return command->result.has_value() || state.stopping;
  })) {
    // Remove an expired request before the update thread can publish it.
    state.pending.remove(command);
    return {false, "Timed out waiting for Gazebo; check that the world is running"};
  }
  if (command->result) {
    return *command->result;
  }
  return {false, "Fault indicator plugin is shutting down"};
}

std::optional<std::string> PrepareUpdate(
  const physics::ModelPtr & model, const Target & target,
  const std::optional<Color> & requested_color, msgs::Visual & update)
{
  const auto link = model->GetLink(target.link);
  if (!link) {
    return "Missing Gazebo link: " + target.model + "::" + target.link;
  }

  const auto scoped_name = link->GetScopedName() + "::" + target.visual;
  const auto original = link->GetVisualMessage(scoped_name);
  if (!original.IsInitialized() || !original.has_id()) {
    return "Missing Gazebo visual: " + scoped_name;
  }

  // ~/visual updates the render scenes without mutating the physics-side
  // visual message. The live link still provides this instance's spawn colors.
  const auto & baseline = original.material();
  if (!baseline.has_ambient() || !baseline.has_diffuse() || !baseline.has_emissive()) {
    return "Missing original material colors for " + scoped_name;
  }

  update.set_name(original.name());
  update.set_parent_name(original.parent_name());
  update.set_id(original.id());

  auto * material = update.mutable_material();
  if (requested_color) {
    const auto & input = *requested_color;
    msgs::Color color;
    color.set_r(input.r);
    color.set_g(input.g);
    color.set_b(input.b);
    color.set_a(input.a);
    material->mutable_ambient()->CopyFrom(color);
    material->mutable_diffuse()->CopyFrom(color);
    material->mutable_emissive()->CopyFrom(color);
  } else {
    material->mutable_ambient()->CopyFrom(baseline.ambient());
    material->mutable_diffuse()->CopyFrom(baseline.diffuse());
    material->mutable_emissive()->CopyFrom(baseline.emissive());
  }

  return std::nullopt;
}

Result Apply(
  const physics::WorldPtr & world, const transport::PublisherPtr & publisher,
  const Command & command)
{
  // Resolve every piece before submitting any material update for the indicator.
  std::vector<msgs::Visual> updates;
  updates.reserve(command.targets.size());
  for (const auto & target : command.targets) {
    const auto model = world->ModelByName(target.model);
    if (!model) {
      if (command.all_loaded_servers) {
        continue;
      }
      return {false, "Gazebo model is not present: " + target.model};
    }
    auto & update = updates.emplace_back();
    if (const auto error = PrepareUpdate(model, target, command.color, update)) {
      return {false, *error};
    }
  }
  if (updates.empty()) {
    return {false, "No configured server racks are loaded in Gazebo"};
  }
  if (!publisher->HasConnections()) {
    return {false, "Gazebo visual transport has no subscribers; retry when the scene is ready"};
  }
  if (publisher->GetOutgoingCount() + updates.size() > kVisualQueueLimit) {
    return {false, "Gazebo visual transport queue lacks room for all indicator pieces; retry"};
  }

  for (const auto & update : updates) {
    publisher->Publish(update);
  }
  const auto action = command.color ? "Color submitted for " : "Original colors submitted for ";
  if (updates.size() > 2) {
    return {true, action + std::to_string(updates.size()) + " indicator visuals"};
  }
  std::string message = action;
  for (const auto & update : updates) {
    if (&update != &updates.front()) {
      message += ", ";
    }
    message += update.name();
  }
  return {true, message};
}
}  // namespace

class FaultIndicators : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    try {
      LoadTargets(sdf);
    } catch (const std::exception & error) {
      gzerr << "Fault indicator configuration error: " << error.what() << '\n';
      return;
    }

    ros_node_ = gazebo_ros::Node::Get(sdf);
    if (!ros_node_) {
      gzerr << "Could not create the fault_indicators ROS node\n";
      return;
    }

    transport_node_.reset(new transport::Node());
    transport_node_->Init(world->Name());
    auto publisher = transport_node_->Advertise<msgs::Visual>("~/visual", kVisualQueueLimit);

    const boost::weak_ptr<physics::World> weak_world(world);
    update_ = event::Events::ConnectWorldUpdateBegin(
      [state = state_, weak_world, publisher](const common::UpdateInfo & info) {
        const auto current_world = weak_world.lock();
        if (!current_world || info.worldName != current_world->Name()) {
          return;
        }

        std::lock_guard<std::mutex> lock(state->mutex);
        for (int count = 0; count < kUpdatesPerTick && !state->pending.empty(); ++count) {
          const auto command = state->pending.front();
          state->pending.pop_front();
          try {
            if (Clock::now() >= command->deadline) {
              command->result = Result{false, "Timed out before Gazebo could apply the request"};
            } else {
              command->result = Apply(current_world, publisher, *command);
            }
          } catch (const std::exception & error) {
            command->result = Result{false, std::string("Gazebo update failed: ") + error.what()};
          }
          state->changed.notify_all();
        }
      });

    set_service_ = ros_node_->create_service<SetIndicator>(
      "/fault_sim/set_indicator",
      [state = state_](
        SetIndicator::Request::SharedPtr request, SetIndicator::Response::SharedPtr response)
      {
        const auto result = Submit(
          *state, request->server_id, request->indicator_id, request->color);
        response->success = result.success;
        response->message = result.message;
      });

    reset_service_ = ros_node_->create_service<ResetIndicator>(
      "/fault_sim/reset_indicator",
      [state = state_](
        ResetIndicator::Request::SharedPtr request, ResetIndicator::Response::SharedPtr response)
      {
        const auto result = Submit(
          *state, request->server_id, request->indicator_id, std::nullopt);
        response->success = result.success;
        response->message = result.message;
      });
  }

  ~FaultIndicators() override
  {
    update_.reset();
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->stopping = true;
    state_->pending.clear();
    state_->changed.notify_all();
  }

private:
  void LoadTargets(const sdf::ElementPtr & sdf)
  {
    if (!sdf->HasElement("target")) {
      throw std::runtime_error("No configured targets");
    }
    for (auto item = sdf->GetElement("target"); item; item = item->GetNextElement("target")) {
      auto & indicators = state_->targets[item->Get<std::string>("server_id")];
      indicators[item->Get<std::string>("indicator_id")].push_back(
        Target{item->Get<std::string>("model"), item->Get<std::string>("link"),
          item->Get<std::string>("visual")});
    }
  }

  std::shared_ptr<State> state_ = std::make_shared<State>();
  gazebo_ros::Node::SharedPtr ros_node_;
  transport::NodePtr transport_node_;
  rclcpp::Service<SetIndicator>::SharedPtr set_service_;
  rclcpp::Service<ResetIndicator>::SharedPtr reset_service_;
  event::ConnectionPtr update_;
};

GZ_REGISTER_WORLD_PLUGIN(FaultIndicators)
}  // namespace gazebo
