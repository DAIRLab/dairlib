#pragma once

#include <fstream>

#include "examples/wuji/wuji_reduced_model.h"

namespace dairlib::wuji {
// Read-only diagnostics of C3 plans and independent contact/physics rollouts.
class ReducedDiagnostics {
 public:
  ReducedDiagnostics(const std::string& prefix, const Settings&,
                     const ReducedOptions&, const Plant&, Index hand,
                     const drake::systems::Diagram<double>&);
  void Observe(double time, const VectorXd& q);
  void Record(double time, WujiReducedModel&, const VectorXd& q,
              const VectorXd& v, const Context& root_context);

 private:
  const Plant& plant_;
  Index hand_;
  const drake::systems::Diagram<double>& diagram_;
  WujiReducedModel rollout_model_;
  std::ofstream plans_, contacts_, steps_, rollouts_, models_, admm_;
  int count_{};
  double pending_time_{-1};
  VectorXd pending_q_, pending_prediction_, pending_lcp_;
};
}  // namespace dairlib::wuji
