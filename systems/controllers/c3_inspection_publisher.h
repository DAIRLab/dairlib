#pragma once

#include <string>
#include <utility>

#include "dairlib/lcmt_c3_inspection.hpp"

#include "drake/lcm/drake_lcm_interface.h"
#include "drake/systems/framework/leaf_system.h"

namespace dairlib::systems {

// Publishes an lcmt_c3_inspection input (LLMC3Controller's
// get_output_port_c3_inspection, or a wrapper's copy of it) once per solve:
// on forced publish events (each LcmDrivenLoop step) and periodic ones, only
// when its solve_count changed and it carries layers.
class C3InspectionPublisher final : public drake::systems::LeafSystem<double> {
 public:
  C3InspectionPublisher(std::string channel,
                        drake::lcm::DrakeLcmInterface* lcm,
                        double period = 0)
      : channel_(std::move(channel)), lcm_(lcm) {
    DeclareAbstractInputPort("c3_inspection",
                             drake::Value<lcmt_c3_inspection>{});
    DeclareForcedPublishEvent(&C3InspectionPublisher::Publish);
    if (period > 0)
      DeclarePeriodicPublishEvent(period, 0, &C3InspectionPublisher::Publish);
  }

 private:
  drake::systems::EventStatus Publish(
      const drake::systems::Context<double>& context) const {
    const auto& message =
        get_input_port(0).Eval<lcmt_c3_inspection>(context);
    if (message.num_layers > 0 && message.solve_count != last_count_) {
      last_count_ = message.solve_count;
      drake::lcm::Publish(lcm_, channel_, message);
    }
    return drake::systems::EventStatus::Succeeded();
  }
  std::string channel_;
  drake::lcm::DrakeLcmInterface* lcm_;
  mutable int last_count_{-1};
};

}  // namespace dairlib::systems
