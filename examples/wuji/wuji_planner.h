#pragma once
#include "examples/wuji/wuji_common.h"
#include "systems/controllers/LLM_c3_controller.h"
namespace dairlib::wuji {
class WujiPlanner {
 public:
  explicit WujiPlanner(const Settings& settings);
  void Update(const VectorXd& measured, const VectorXd& sample,
              const VectorXd& subgoal, const VectorXd& final, bool ready,
              double time, bool force_c3 = false);
  systems::LLMC3Controller& controller() { return *controller_; }
  const Context& context() const { return *context_; }

 private:
  SamplingC3ControllerParams params_;
  std::vector<std::vector<drake::SortedPair<drake::geometry::GeometryId>>>
      pairs_;
  std::unique_ptr<drake::systems::Diagram<double>> diagram_;
  std::unique_ptr<Context> model_context_, context_;
  std::unique_ptr<drake::multibody::MultibodyPlant<drake::AutoDiffXd>>
      plant_ad_;
  std::unique_ptr<drake::systems::Context<drake::AutoDiffXd>> autodiff_context_;
  std::unique_ptr<systems::LLMC3Controller> controller_;
};
}  // namespace dairlib::wuji
