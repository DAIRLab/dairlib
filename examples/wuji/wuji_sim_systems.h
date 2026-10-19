#pragma once
#include <chrono>
#include <deque>

#include <optional>

#include "dairlib/lcmt_robot_input.hpp"
#include "examples/wuji/wuji_common.h"

#include "drake/systems/framework/leaf_system.h"
namespace dairlib::wuji {
class Actuation final : public drake::systems::LeafSystem<double> {
 public:
  explicit Actuation(const Settings& settings);
  void Receive(const lcmt_robot_input& message);

 private:
  drake::systems::EventStatus Update(
      const Context&, drake::systems::DiscreteValues<double>*) const;
  void Output(const Context&, drake::systems::BasicVector<double>*) const;
  Settings settings_;
  Plant plant_{0};
  std::unique_ptr<Context> plant_context_;
  struct Command {
    double time;
    VectorXd torque;
    std::chrono::steady_clock::time_point received;
  };
  mutable std::deque<Command> pending_;
  mutable std::optional<Command> command_;
  mutable VectorXd standby_q_, efforts_;
  mutable bool was_active_{false};
};
}  // namespace dairlib::wuji
