#include "examples/wuji/wuji_sim_systems.h"
namespace dairlib::wuji {
Actuation::Actuation(const Settings& s)
    : settings_(s), standby_q_(s.initial_q) {
  const auto hand = AddHand(&plant_, nullptr, s.hand);
  plant_.Finalize();
  plant_context_ = plant_.CreateDefaultContext();
  efforts_.resize(20);
  for (auto ai : plant_.GetJointActuatorIndices(hand))
    efforts_[plant_.get_joint_actuator(ai).input_start()] =
        plant_.get_joint_actuator(ai).effort_limit();
  DeclareVectorInputPort("hand_state", drake::systems::BasicVector<double>(40));
  DeclareDiscreteState(20);
  DeclarePeriodicDiscreteUpdateEvent(1 / s.sim.wuji_publish_rate, 0,
                                     &Actuation::Update);
  DeclareVectorOutputPort("torque", drake::systems::BasicVector<double>(20),
                          &Actuation::Output);
}
void Actuation::Receive(const lcmt_robot_input& msg) {
  if (msg.num_efforts != 20 || msg.efforts.size() != 20) return;
  VectorXd tau = Eigen::Map<const VectorXd>(msg.efforts.data(), 20);
  if (!tau.allFinite()) return;
  pending_.push_back({msg.utime * 1e-6 + settings_.sim.actuator_delay, tau,
                      std::chrono::steady_clock::now()});
  if (pending_.size() > 256) pending_.pop_front();
}
drake::systems::EventStatus Actuation::Update(
    const Context& context,
    drake::systems::DiscreteValues<double>* state) const {
  const auto qv = get_input_port().Eval(context);
  const auto& s = settings_.sim;
  while (!pending_.empty() &&
         pending_.front().time <= context.get_time() + 1e-9) {
    command_ = pending_.front();
    pending_.pop_front();
  }
  const bool active =
      command_ && context.get_time() - command_->time <= s.command_timeout &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    command_->received)
              .count() <= s.command_timeout;
  VectorXd tau;
  if (active)
    tau = command_->torque;
  else {
    if (was_active_) standby_q_ = qv.head(20);
    plant_.SetPositions(plant_context_.get(), qv.head(20));
    plant_.SetVelocities(plant_context_.get(), qv.tail(20));
    const VectorXd accel = (s.standby_joint_kp * (standby_q_ - qv.head(20)) -
                            s.standby_joint_kd * qv.tail(20))
                               .cwiseMax(-s.standby_joint_acceleration)
                               .cwiseMin(s.standby_joint_acceleration);
    MatrixXd M(20, 20);
    plant_.CalcMassMatrix(*plant_context_, &M);
    VectorXd bias(20);
    plant_.CalcBiasTerm(*plant_context_, &bias);
    tau =
        M * accel + bias - plant_.CalcGravityGeneralizedForces(*plant_context_);
  }
  was_active_ = active;
  state->get_mutable_vector().SetFromVector(
      tau.cwiseMax(-efforts_).cwiseMin(efforts_));
  return drake::systems::EventStatus::Succeeded();
}
void Actuation::Output(const Context& context,
                       drake::systems::BasicVector<double>* out) const {
  out->SetFromVector(context.get_discrete_state_vector().get_value());
}
}  // namespace dairlib::wuji
