// Operational-space mass of the Franka at the EE tip:  what the EE weighs to
// the closed loop of the operational space controller, which holds the EE's
// orientation and joint 2 as well.  Used to set ee_effective_mass and the
// rollout's PD gains (T-054).
//
// Usage: franka_effective_mass q1 ... q7 [q1 ... q7 ...]
#include <cstdlib>
#include <iostream>

#include <drake/multibody/plant/multibody_plant.h>

#include "examples/deform/deform_utils.h"

int main(int argc, char** argv) {
  using Eigen::MatrixXd;
  drake::multibody::MultibodyPlant<double> plant(0.0);
  dairlib::AddFrankaToPlant(&plant);
  plant.Finalize();
  auto context = plant.CreateDefaultContext();
  const auto& tip = plant.GetFrameByName(dairlib::kEndEffectorName);
  for (int a = 1; a + 6 < argc; a += 7) {
    Eigen::VectorXd q(7);
    for (int i = 0; i < 7; i++) q(i) = std::atof(argv[a + i]);
    plant.SetPositions(context.get(), q);
    MatrixXd M(7, 7), J(6, 7);
    plant.CalcMassMatrix(*context, &M);
    plant.CalcJacobianSpatialVelocity(
        *context, drake::multibody::JacobianWrtVariable::kV, tip,
        Eigen::Vector3d::Zero(), plant.world_frame(), plant.world_frame(), &J);
    const MatrixXd Jv = J.bottomRows(3);
    MatrixXd J7(7, 7);
    J7 << Jv, J.topRows(3), Eigen::RowVectorXd::Unit(7, 1);
    const MatrixXd Minv = M.inverse();
    // Force on the tip vs. its acceleration, EE free to rotate:
    const MatrixXd L3 = (Jv * Minv * Jv.transpose()).inverse();
    // and with the orientation and joint 2 held:
    const MatrixXd L7 = (J7 * Minv * J7.transpose()).inverse();
    std::cout << "position only: diag "
              << L3.diagonal().transpose() << " | orientation, joint 2 held: "
              << L7.topLeftCorner(3, 3).diagonal().transpose() << "\n"
              << L7.topLeftCorner(3, 3) << std::endl;
  }
}
