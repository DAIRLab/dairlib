// Replays recorded C3 states (one per line: "<c3 flag> x0..x30") through the
// jack's LLMC3Controller and audits every constraint of each C3+ QP it builds:
//  - counts OSQP failures in the real ADMM solves (captured drake warnings);
//  - re-solves the constraints alone (costs removed) with Clarabel, an
//    interior-point solver with reliable infeasibility certificates;
//  - if infeasible, removes each constraint group to find the culprit;
//  - reports each group's tightest residual at the Clarabel solution.
#include <fstream>
#include <unistd.h>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>

#include <gflags/gflags.h>
#include <spdlog/sinks/base_sink.h>

#include "dairlib/lcmt_radio_out.hpp"
#include "examples/trifinger_LLM/trifinger_utils.h"
#include "systems/framework/timestamped_vector.h"

#include "drake/common/text_logging.h"
#include "drake/solvers/clarabel_solver.h"
#include "drake/solvers/osqp_solver.h"
#include <c3/core/c3_plus.h>

DEFINE_string(states, "", "Recorded states file");
DEFINE_int32(goal_seed, 3, "ToppleFinalGoal seed used in the recorded run");
DEFINE_bool(all, false, "Also replay repositioning-mode states");
DEFINE_bool(repeat_test, false, "Only re-solve unchanged 5 times");
DEFINE_bool(verify_restore, false, "Re-solve the baseline after each restore");
DEFINE_int32(analyze, 0,
             "Analyze the final QP of the first N updates with an OSQP failure: "
             "re-solve it with OSQP (as configured, and with 100x iterations) and "
             "Clarabel, with and without the velocity limits, and print the "
             "solutions' active bounds and magnitudes");
DEFINE_string(iter_stats, "",
              "Write, for every C3 update, the OSQP iterations and status of each "
              "ADMM QP with max_iter raised to 100000, with the velocity limits "
              "as configured and removed, to this file");
DEFINE_int32(timing_test, 0,
             "For the first N updates with an OSQP failure, solve their final QP "
             "30 times each with the velocity limits as configured and relaxed, "
             "and print the spread of OSQP outcomes, iterations, rho updates and "
             "setup/solve times");
DEFINE_string(osqp_settings_file, "",
              "Diagnostic only: override the OSQP settings file C3 uses");
DEFINE_int32(position_constraints, -1, "Override task c3_position_constraints (0/1)");
DEFINE_int32(velocity_constraints, -1, "Override task c3_velocity_constraints (0/1)");
DEFINE_bool(ablate, true,
            "For each update with an OSQP failure, re-solve the same C3 problem "
            "(full ADMM, same OSQP settings) once per constraint/cost group with "
            "that group removed, and count the remaining OSQP failures");

namespace dairlib::trifinger_llm {
namespace {
using drake::solvers::Binding;
using drake::solvers::LinearConstraint;
using drake::solvers::MathematicalProgram;

// C3::prog_ is protected; a member pointer formed through a derived class
// reads it without changing the library.
struct ProgAccess : c3::C3 {
  static MathematicalProgram c3::C3::*Pointer() { return &ProgAccess::prog_; }
  static std::unique_ptr<std::vector<Eigen::VectorXd>> c3::C3::*Z() {
    return &ProgAccess::z_sol_;
  }
  static std::vector<drake::solvers::VectorXDecisionVariable> c3::C3::*X() {
    return &ProgAccess::x_;
  }
  static std::vector<drake::solvers::VectorXDecisionVariable> c3::C3::*U() {
    return &ProgAccess::u_;
  }
  static std::vector<drake::solvers::VectorXDecisionVariable> c3::C3::*Lambda() {
    return &ProgAccess::lambda_;
  }
};
// C3Plus is final with private eta_; find its eta<k> variables by name.
std::vector<std::vector<drake::symbolic::Variable>> EtaVariables(
    const MathematicalProgram& prog, int N) {
  std::vector<std::vector<drake::symbolic::Variable>> eta(N);
  for (int i = 0; i < prog.num_vars(); ++i) {
    const auto& v = prog.decision_variable(i);
    const std::string name = v.get_name();
    if (name.rfind("eta", 0) != 0) continue;
    eta.at(std::stoi(name.substr(3, name.find('(') - 3))).push_back(v);
  }
  return eta;
}

class CaptureSink : public spdlog::sinks::base_sink<std::mutex> {
 public:
  std::vector<std::string> messages;

 protected:
  void sink_it_(const spdlog::details::log_msg& msg) override {
    messages.emplace_back(msg.payload.data(), msg.payload.size());
  }
  void flush_() override {}
};

struct Group {
  std::string name;
  std::vector<Binding<drake::solvers::Constraint>> bindings;
};

// Groups in the order LLMC3Controller adds them (checked against each A row).
std::vector<Group> Classify(const MathematicalProgram& prog, int N, int n_x,
                            int n_lambda, int n_workspace, int n_finger,
                            int n_velocity) {
  std::vector<Group> groups{{"dynamics x[k+1]=Ax+Bu+Dλ+d", {}},
                            {"C3+ eta=Ex+Fλ+Hu+c", {}},
                            {"initial state x[0]=x0", {}},
                            {"global workspace_limits on fingertips", {}},
                            {"global workspace_limits on jack position", {}},
                            {"per-finger end_effector_workspace_limits", {}},
                            {"fingertip velocity limits (ee_velocity_limits)", {}},
                            {"input limits (u_horizontal/vertical_limits)", {}}};
  for (const auto& b : prog.linear_equality_constraints()) {
    const int rows = b.evaluator()->num_constraints();
    if (rows == n_x && b.variables().size() == n_x)
      groups[2].bindings.push_back(b);
    else if (rows == n_x)
      groups[0].bindings.push_back(b);
    else if (rows == n_lambda)
      groups[1].bindings.push_back(b);
    else
      throw std::runtime_error("Unknown equality constraint");
  }
  const auto& linear = prog.linear_constraints();
  const int stages = N - 1;
  const std::vector<std::pair<int, int>> counts{
      {3, 3 * n_workspace * stages}, {4, n_workspace * stages},
      {5, n_finger * stages}, {6, n_velocity * stages},
      {7, 9 * N}};
  size_t index = 0;
  for (const auto& [group, count] : counts)
    for (int i = 0; i < count; ++i, ++index) {
      if (index >= linear.size()) throw std::runtime_error("Too few constraints");
      const auto& b = linear[index];
      // Verify the variable each row touches matches its group.
      const auto& A = b.evaluator()->GetDenseA();
      int column = -1;
      for (int j = 0; j < A.cols(); ++j)
        if (A(0, j) != 0) column = j;
      const std::string var = b.variables()[column].get_name();
      const bool input = var[0] == 'k';
      // Variable names are "x<k>(<index>)" / "k<k>(<index>)".
      const int element = std::stoi(var.substr(var.find('(') + 1));
      const bool ok = group == 7 ? input
                    : group == 4 ? (!input && element >= 13 && element < 16)
                    : group == 6 ? (!input && element >= 16 && element < 25)
                                 : (!input && element < 9);
      if (!ok) throw std::runtime_error("Constraint order mismatch at " + var);
      groups[group].bindings.push_back(b);
    }
  if (index != linear.size())
    throw std::runtime_error("Unclassified linear constraints: " +
                             std::to_string(linear.size() - index));
  return groups;
}

// Minimum-violation relaxation: every constraint row gets its own slack s,
// A z + s in [lower, upper], minimizing |s|^2. It always has a solution, its
// optimum is zero exactly when the original constraints are feasible, and the
// remaining slacks show which constraints conflict. Returns each group's
// largest |s| (empty if the solver failed); `skip` drops one group entirely.
std::vector<double> MinViolation(const MathematicalProgram& original,
                                 const std::vector<Group>& groups, int skip,
                                 std::string* status, bool detail = false) {
  MathematicalProgram prog;
  prog.AddDecisionVariables(original.decision_variables());
  std::vector<std::vector<drake::solvers::VectorXDecisionVariable>> slacks(
      groups.size());
  std::vector<std::vector<Binding<drake::solvers::Constraint>>> sources(
      groups.size());
  for (size_t g = 0; g < groups.size(); ++g) {
    if (static_cast<int>(g) == skip) continue;
    for (const auto& b : groups[g].bindings) {
      const auto* linear =
          dynamic_cast<const drake::solvers::LinearConstraint*>(b.evaluator().get());
      const Eigen::MatrixXd A = linear->GetDenseA();
      const auto s = prog.NewContinuousVariables(A.rows(), "s");
      Eigen::MatrixXd As(A.rows(), A.cols() + A.rows());
      As << A, Eigen::MatrixXd::Identity(A.rows(), A.rows());
      drake::solvers::VectorXDecisionVariable vars(A.cols() + A.rows());
      vars << b.variables(), s;
      prog.AddLinearConstraint(As, linear->lower_bound(), linear->upper_bound(),
                               vars);
      prog.AddQuadraticCost(Eigen::MatrixXd::Identity(s.size(), s.size()) * 2,
                            Eigen::VectorXd::Zero(s.size()), s, true);
      slacks[g].push_back(s);
      sources[g].push_back(b);
    }
  }
  drake::solvers::ClarabelSolver clarabel;
  const auto result = clarabel.Solve(prog);
  std::ostringstream out;
  out << result.get_solution_result();
  *status = out.str();
  if (!result.is_success()) return {};
  std::vector<double> worst(groups.size(), 0);
  std::vector<std::pair<double, std::string>> rows;
  for (size_t g = 0; g < groups.size(); ++g)
    for (size_t k = 0; k < slacks[g].size(); ++k) {
      const Eigen::VectorXd s = result.GetSolution(slacks[g][k]);
      worst[g] = std::max(worst[g], s.cwiseAbs().maxCoeff());
      if (!detail) continue;
      const auto& b = sources[g][k];
      const auto* linear = dynamic_cast<const LinearConstraint*>(b.evaluator().get());
      const Eigen::MatrixXd A = linear->GetDenseA();
      for (int r = 0; r < s.size(); ++r) {
        if (std::abs(s[r]) < 1e-6) continue;
        std::ostringstream row;
        row << groups[g].name << " row " << r << ": " << linear->lower_bound()[r]
            << " <= ";
        int terms = 0;
        for (int j = 0; j < A.cols(); ++j)
          if (std::abs(A(r, j)) > 1e-12 && terms++ < 8)
            row << (A(r, j) >= 0 ? "+" : "") << A(r, j) << "*"
                << b.variables()[j].get_name() << " ";
        if (terms > 8) row << "...(" << terms << " terms) ";
        row << "<= " << linear->upper_bound()[r] << ", slack " << s[r];
        rows.emplace_back(std::abs(s[r]), row.str());
      }
    }
  std::sort(rows.rbegin(), rows.rend());
  for (size_t i = 0; i < std::min<size_t>(rows.size(), 12); ++i)
    std::cout << "    " << rows[i].second << "\n";
  return worst;
}

void Fingerprint(const MathematicalProgram& prog, const std::string& tag) {
  double costs = 0, constraints = 0;
  double input_b = 0;
  for (const auto& b : prog.quadratic_costs()) {
    const std::string name = b.variables()[0].get_name();
    if (b.variables().size() == 9 && name[0] == 'k') input_b += b.evaluator()->b().norm();
    if (name[0] == 'x' && b.variables().size() == 31)
      costs += b.evaluator()->Q().norm() + b.evaluator()->b().norm();
  }
  std::cout << "  input-cost |b| " << input_b;
  for (const auto& b : prog.GetAllLinearConstraints()) {
    const auto& e = b.evaluator();
    constraints += e->GetDenseA().norm();
    for (int i = 0; i < e->num_constraints(); ++i)
      constraints += std::tanh(e->lower_bound()[i]) + 2 * std::tanh(e->upper_bound()[i]);
  }
  const Eigen::VectorXd guess = prog.initial_guess();
  int finite = 0;
  double guess_norm = 0;
  for (int i = 0; i < guess.size(); ++i)
    if (!std::isnan(guess[i])) ++finite, guess_norm += guess[i] * guess[i];
  std::cout << "  [" << tag << "] costs " << prog.quadratic_costs().size() << " "
            << std::setprecision(15) << costs << " constraints "
            << prog.GetAllLinearConstraints().size() << " " << constraints
            << " guess finite " << finite << " norm " << guess_norm
            << " options"
            << std::setprecision(6) << "\n";
}

// Solves `prog` (the C3 QP left in the program after C3::Solve: the final
// ADMM QP with its augmented cost) and prints what the solution looks like.
void Describe(const std::string& tag, const MathematicalProgram& prog,
              const drake::solvers::MathematicalProgramResult& r, c3::C3* plan) {
  std::cout << "    " << std::left << std::setw(34) << tag << std::right
            << r.get_solver_id().name() << " " << r.get_solution_result();
  if (r.get_solver_id() == drake::solvers::OsqpSolver::id()) {
    const auto& d = r.get_solver_details<drake::solvers::OsqpSolver>();
    std::cout << " iter " << d.iter << " prim_res " << d.primal_res << " dual_res "
              << d.dual_res << " rho_updates " << d.rho_updates;
  }
  if (!r.is_success()) {
    std::cout << "\n";
    return;
  }
  const auto& x = plan->*ProgAccess::X();
  const auto& u = plan->*ProgAccess::U();
  const auto& lambda = plan->*ProgAccess::Lambda();
  const auto eta = EtaVariables(prog, u.size());
  std::cout << " cost " << r.get_optimal_cost() << "\n      tip |v|max per stage:";
  for (size_t k = 0; k < x.size(); ++k)
    std::cout << " " << r.GetSolution(x[k]).segment(16, 9).cwiseAbs().maxCoeff();
  std::cout << "  |u|max:";
  for (const auto& v : u) std::cout << " " << r.GetSolution(v).cwiseAbs().maxCoeff();
  std::cout << "  |λ|max:";
  for (const auto& v : lambda) std::cout << " " << r.GetSolution(v).cwiseAbs().maxCoeff();
  std::cout << "  |η|max:";
  for (const auto& stage : eta) {
    double worst = 0;
    for (const auto& v : stage) worst = std::max(worst, std::abs(r.GetSolution(v)));
    std::cout << " " << worst;
  }
  std::cout << "\n";
}

void Analyze(c3::C3* plan, MathematicalProgram* prog, const Group& velocity) {
  using drake::solvers::OsqpSolver;
  drake::solvers::OsqpSolver osqp;
  drake::solvers::ClarabelSolver clarabel;
  drake::solvers::SolverOptions many = prog->solver_options();
  many.SetOption(OsqpSolver::id(), "max_iter", 100000);
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<std::pair<Eigen::VectorXd, Eigen::VectorXd>> saved;
  for (const auto& b : velocity.bindings) {
    auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
    saved.emplace_back(c->lower_bound(), c->upper_bound());
  }
  const auto set_velocity = [&](double limit) {
    for (size_t i = 0; i < velocity.bindings.size(); ++i) {
      auto* c = dynamic_cast<LinearConstraint*>(velocity.bindings[i].evaluator().get());
      if (limit < 0) c->set_bounds(saved[i].first, saved[i].second);
      else c->set_bounds(Eigen::VectorXd::Constant(1, -limit),
                         Eigen::VectorXd::Constant(1, limit));
    }
  };
  for (double limit : {-1., .12, .5, 5., inf}) {
    set_velocity(limit);
    const std::string name = limit < 0 ? "vel limit as configured"
                             : "vel limit " + std::to_string(limit).substr(0, 4);
    Describe(name + ", OSQP", *prog, osqp.Solve(*prog), plan);
    Describe(name + ", OSQP 100k iter", *prog,
             osqp.Solve(*prog, std::nullopt, many), plan);
    Describe(name + ", Clarabel", *prog, clarabel.Solve(*prog), plan);
  }
  set_velocity(-1);
  // Same limits, also on the terminal state x_N (C3 constrains x_1..x_{N-1}).
  const auto& x = plan->*ProgAccess::X();
  std::vector<Binding<LinearConstraint>> terminal;
  for (int i = 0; i < 9; ++i) {
    Eigen::RowVectorXd row = Eigen::RowVectorXd::Zero(1);
    row[0] = 1;
    terminal.push_back(prog->AddLinearConstraint(row, saved[0].first, saved[0].second,
                                                 x.back().segment(16 + i, 1)));
  }
  Describe("vel limit also on x_N, OSQP", *prog, osqp.Solve(*prog), plan);
  Describe("vel limit also on x_N, OSQP 100k", *prog,
           osqp.Solve(*prog, std::nullopt, many), plan);
  Describe("vel limit also on x_N, Clarabel", *prog, clarabel.Solve(*prog), plan);
  for (const auto& b : terminal) prog->RemoveConstraint(b);
}

// Runs C3::Solve with OSQP's verbose summary on (written to stdout by OSQP's
// C code) and returns each QP's (iterations, status) parsed from it.
std::vector<std::pair<int, std::string>> SolveWithOsqpSummary(
    c3::C3* plan, MathematicalProgram* prog, const VectorXd& x0) {
  using drake::solvers::OsqpSolver;
  const auto original = prog->solver_options();
  prog->SetSolverOption(OsqpSolver::id(), "max_iter", 100000);
  prog->SetSolverOption(OsqpSolver::id(), "verbose", 1);
  for (auto& z : *(plan->*ProgAccess::Z())) z.setZero();
  std::fflush(stdout);
  char path[] = "/tmp/claude-1004/osqp_summary_XXXXXX";
  const int fd = mkstemp(path);
  const int saved = dup(1);
  dup2(fd, 1);
  plan->Solve(x0);
  std::fflush(stdout);
  dup2(saved, 1);
  close(saved);
  close(fd);
  prog->SetSolverOptions(original);
  std::ifstream in(path);
  std::string line, status;
  std::vector<std::pair<int, std::string>> qps;
  while (std::getline(in, line)) {
    if (line.rfind("status:", 0) == 0) {
      status = line.substr(line.find(':') + 1);
      status.erase(0, status.find_first_not_of(' '));
      for (auto& ch : status) if (ch == ' ') ch = '_';
    }
    if (line.rfind("number of iterations:", 0) == 0)
      qps.emplace_back(std::stoi(line.substr(line.find(':') + 1)), status);
  }
  std::remove(path);
  return qps;
}

void TimingTest(MathematicalProgram* prog, const Group& velocity) {
  drake::solvers::OsqpSolver osqp;
  std::vector<std::pair<Eigen::VectorXd, Eigen::VectorXd>> saved;
  for (const auto& b : velocity.bindings) {
    auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
    saved.emplace_back(c->lower_bound(), c->upper_bound());
  }
  for (bool relaxed : {false, true}) {
    for (size_t i = 0; i < saved.size(); ++i) {
      auto* c = dynamic_cast<LinearConstraint*>(velocity.bindings[i].evaluator().get());
      if (relaxed) c->set_bounds(Eigen::VectorXd::Constant(1, -1e30),
                                 Eigen::VectorXd::Constant(1, 1e30));
      else c->set_bounds(saved[i].first, saved[i].second);
    }
    std::map<std::string, int> outcomes;
    double setup = 0, solve = 0;
    for (int trial = 0; trial < 30; ++trial) {
      const auto r = osqp.Solve(*prog);
      const auto& d = r.get_solver_details<drake::solvers::OsqpSolver>();
      std::ostringstream key;
      key << r.get_solution_result() << " iter " << d.iter << " rho_updates "
          << d.rho_updates;
      ++outcomes[key.str()];
      setup += d.setup_time / 30;
      solve += d.solve_time / 30;
    }
    std::cout << "    velocity limits " << (relaxed ? "relaxed   " : "configured")
              << " mean setup " << setup * 1e3 << " ms, solve " << solve * 1e3
              << " ms; outcomes over 30 solves:";
    for (const auto& [key, count] : outcomes) std::cout << " [" << key << "] x" << count;
    std::cout << "\n";
  }
  for (size_t i = 0; i < saved.size(); ++i)
    dynamic_cast<LinearConstraint*>(velocity.bindings[i].evaluator().get())
        ->set_bounds(saved[i].first, saved[i].second);
}

int CountFailures(const CaptureSink& sink, std::map<std::string, int>* statuses) {
  int failures = 0;
  for (const auto& m : sink.messages) {
    const auto at = m.find("status: ");
    if (at == std::string::npos) continue;
    if (statuses) ++(*statuses)[m.substr(at + 8)];
    ++failures;
  }
  return failures;
}

// Target cost x_k' Q x_k blocks (z = [tips 0-8, jack quat 9-12, jack pos
// 13-15, tip vel 16-24, jack vel 25-30]) and input cost u' R u.
struct CostBlock {
  std::string name;
  bool input;
  int start, size;
};
const std::vector<CostBlock> kCostBlocks{
    {"cost: Q all (target tracking)", false, 0, 31},
    {"cost: Q fingertip positions", false, 0, 9},
    {"cost: Q jack quaternion", false, 9, 4},
    {"cost: Q jack position", false, 13, 3},
    {"cost: Q fingertip velocities", false, 16, 9},
    {"cost: Q jack velocities", false, 25, 6},
    {"cost: R (input)", true, 0, 9}};

// Re-runs C3::Solve (all ADMM QPs) on the plan the controller just built,
// first unchanged, then once per group removed. Returns failure counts:
// [baseline, constraint groups..., cost blocks...].
std::vector<int> Ablate(c3::C3* plan, MathematicalProgram* prog,
                        const std::vector<Group>& groups, const VectorXd& x0,
                        CaptureSink* sink) {
  std::vector<int> failures;
  const auto solve = [&] {
    // A fresh C3 (as the controller builds every update) starts with z = 0.
    // C3::SetFallbackSolution does not reset z's C3+ eta block, so a failed
    // QP's fallback carries eta from the last successful QP into the
    // projection; reset it so every re-solve matches a fresh solve.
    for (auto& z : *(plan->*ProgAccess::Z())) z.setZero();
    sink->messages.clear();
    plan->Solve(x0);
    failures.push_back(CountFailures(*sink, nullptr));
  };
  solve();
  if (FLAGS_repeat_test) {
    Fingerprint(*prog, "before");
    for (int i = 0; i < 2; ++i) solve();
    Fingerprint(*prog, "after repeats");
    std::vector<std::pair<Eigen::VectorXd, Eigen::VectorXd>> saved;
    for (const auto& b : groups[7].bindings) {
      auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
      saved.emplace_back(c->lower_bound(), c->upper_bound());
      c->set_bounds(Eigen::VectorXd::Constant(1, -1e30), Eigen::VectorXd::Constant(1, 1e30));
    }
    solve();
    std::cout << "  input-relaxed: " << failures.back() << "\n";
    for (size_t i = 0; i < saved.size(); ++i)
      dynamic_cast<LinearConstraint*>(groups[7].bindings[i].evaluator().get())
          ->set_bounds(saved[i].first, saved[i].second);
    Fingerprint(*prog, "after relax+restore");
    // Relax and restore the input limits without solving in between.
    for (const auto& b : groups[7].bindings) {
      auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
      const Eigen::VectorXd lb = c->lower_bound(), ub = c->upper_bound();
      std::cout << "  input row bounds " << lb.transpose() << " / " << ub.transpose() << "\n";
      c->set_bounds(lb, ub);
    }
    solve();
    return failures;
  }
  // OSQP failures here are sensitive to the row order of the program, so
  // every ablation keeps the program's constraint and cost order: an
  // inequality group is removed by relaxing its bounds to +-infinity
  // (OSQP drops such rows' bounds), a cost block by zeroing it in place.
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto& group : groups) {
    std::vector<std::pair<Eigen::VectorXd, Eigen::VectorXd>> saved;
    bool equality = false;
    for (const auto& b : group.bindings) {
      auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
      if (dynamic_cast<drake::solvers::LinearEqualityConstraint*>(c)) {
        equality = true;
        break;
      }
      saved.emplace_back(c->lower_bound(), c->upper_bound());
      c->set_bounds(Eigen::VectorXd::Constant(c->num_constraints(), -inf),
                    Eigen::VectorXd::Constant(c->num_constraints(), inf));
    }
    if (equality) {
      failures.push_back(-1);  // Defines the problem; not ablated.
      continue;
    }
    solve();
    for (size_t i = 0; i < saved.size(); ++i)
      dynamic_cast<LinearConstraint*>(group.bindings[i].evaluator().get())
          ->set_bounds(saved[i].first, saved[i].second);    if (FLAGS_verify_restore) {
      solve();
      std::cout << "  restored after " << group.name << ": " << failures.back() << "\n";
      failures.pop_back();
    }
  }
  // Classify quadratic costs by their variables: n_x "x" variables (target),
  // n_u "k" variables (input). Augmented (G) costs are rebuilt every QP.
  std::vector<Binding<drake::solvers::QuadraticCost>> target, input;
  for (const auto& b : prog->quadratic_costs()) {
    const std::string name = b.variables()[0].get_name();
    if (b.variables().size() == 31 && name[0] == 'x') target.push_back(b);
    if (b.variables().size() == 9 && name[0] == 'k') input.push_back(b);
  }
  for (const auto& block : kCostBlocks) {
    auto& costs = block.input ? input : target;
    std::vector<std::pair<Eigen::MatrixXd, Eigen::VectorXd>> saved;
    for (auto& b : costs) {
      const auto& e = b.evaluator();
      saved.emplace_back(e->Q(), e->b());
      Eigen::MatrixXd Q = e->Q();
      Eigen::VectorXd c = e->b();
      Q.middleRows(block.start, block.size).setZero();
      Q.middleCols(block.start, block.size).setZero();
      c.segment(block.start, block.size).setZero();
      // The block's cross terms with the other states are zero (Q is
      // block diagonal), so b's other entries are unaffected.
      e->UpdateCoefficients(Q, c);
    }
    solve();
    for (size_t i = 0; i < costs.size(); ++i)
      costs[i].evaluator()->UpdateCoefficients(saved[i].first, saved[i].second);
    if (FLAGS_verify_restore) {
      solve();
      std::cout << "  restored after " << block.name << ": " << failures.back() << "\n";
      failures.pop_back();
    }
  }
  solve();  // Restore and confirm the baseline is reproducible.
  return failures;
}

int Run() {
  Settings settings("", "jack");
  if (!FLAGS_osqp_settings_file.empty())
    settings.controller.osqp_settings_file = FLAGS_osqp_settings_file;
  if (FLAGS_position_constraints >= 0)
    settings.task.c3_position_constraints = FLAGS_position_constraints;
  if (FLAGS_velocity_constraints >= 0)
    settings.task.c3_velocity_constraints = FLAGS_velocity_constraints;
  ToppleFinalGoal(&settings, FLAGS_goal_seed);
  ReducedModel model(settings.controller.object_models.at(0),
                     settings.task.ground_contacts);
  systems::LLMC3Controller controller(*model.plant, model.context,
                                      *model.autodiff, model.ad_context.get(),
                                      model.pairs, settings.controller, 3);
  controller.set_workspace_checks_enabled(false);
  controller.set_position_constraints_enabled(settings.task.c3_position_constraints);
  controller.set_velocity_constraints_enabled(settings.task.c3_velocity_constraints);
  auto context = controller.CreateDefaultContext();
  lcmt_radio_out radio{};
  radio.channel[12] = 1;  // Force C3 mode: plan from the measured state.
  controller.get_input_port_radio().FixValue(context.get(), radio);
  controller.get_input_port_sample().FixValue(context.get(), settings.initial_tips);
  controller.get_input_port_target().FixValue(context.get(), settings.final);
  controller.get_input_port_final_target().FixValue(context.get(), settings.final);
  controller.get_input_port_reposition_ready().FixValue(context.get(),
                                                        VectorXd::Ones(1));
  auto sink = std::make_shared<CaptureSink>();
  drake::log()->sinks().push_back(sink);

  const int N = settings.controller.sampling_c3_options.N;
  std::ifstream file(FLAGS_states);
  std::string line;
  int replayed = 0, infeasible = 0, osqp_failed_states = 0, solver_failures = 0;
  int total_qp_failures = 0, ablated_states = 0, baseline_failures = 0;
  int analyzed = 0, timed = 0;
  std::map<std::string, int> ablation;
  constexpr double kTolerance = 1e-6;
  std::map<std::string, double> max_slack;
  std::map<std::string, int> statuses, culprits;
  double time = 0;
  while (std::getline(file, line)) {
    std::istringstream in(line);
    int c3_mode;
    in >> c3_mode;
    VectorXd x(31), target(31);
    for (int i = 0; i < 31; ++i) in >> x[i];
    if (!in) throw std::runtime_error("Malformed state line: " + line);
    // Optional: the controller's target (the LLM subgoal) for this update.
    bool has_target = true;
    for (int i = 0; i < 31 && has_target; ++i) has_target = bool(in >> target[i]);
    if (has_target) {
      target.segment<4>(9).normalize();
      controller.get_input_port_target().FixValue(context.get(), target);
    }
    if (!c3_mode && !FLAGS_all) continue;
    x.segment<4>(9).normalize();
    time += settings.controller.sampling_c3_options.planning_dt_pose;
    context->SetTime(time);
    systems::TimestampedVector<double> measured(x);
    measured.set_timestamp(time);
    controller.get_input_port_lcs_state().FixValue(context.get(), measured);
    sink->messages.clear();
    auto discrete = controller.AllocateDiscreteVariables();
    controller.CalcForcedDiscreteVariableUpdate(*context, discrete.get());
    context->get_mutable_discrete_state().SetFrom(*discrete);
    ++replayed;
    const int qp_failures = CountFailures(*sink, &statuses);
    const bool failed = qp_failures > 0;
    osqp_failed_states += failed;
    total_qp_failures += qp_failures;

    c3::C3* plan = const_cast<c3::C3*>(controller.c3_plan());
    MathematicalProgram& prog = plan->*ProgAccess::Pointer();
    // C3+ stacks z = [x, λ, u, η].
    const int n_x = 31;
    const auto& options = settings.controller.sampling_c3_options;
    int n_finger = 0;
    for (const auto& limits : options.end_effector_workspace_limits)
      n_finger += limits.size();
    const bool positions = settings.task.c3_position_constraints;
    const auto groups = Classify(prog, N, n_x, (plan->GetZSize() - n_x - 9) / 2,
                                 positions ? options.workspace_limits.size() : 0,
                                 positions ? n_finger : 0,
                                 settings.task.c3_velocity_constraints ? 9 : 0);
    if (!FLAGS_iter_stats.empty()) {
      static std::ofstream stats(FLAGS_iter_stats);
      stats << replayed << " " << qp_failures;
      for (bool velocity : {true, false}) {
        std::vector<std::pair<Eigen::VectorXd, Eigen::VectorXd>> saved;
        for (const auto& b : groups[6].bindings) {
          auto* c = dynamic_cast<LinearConstraint*>(b.evaluator().get());
          saved.emplace_back(c->lower_bound(), c->upper_bound());
          if (!velocity)
            c->set_bounds(Eigen::VectorXd::Constant(1, -1e30),
                          Eigen::VectorXd::Constant(1, 1e30));
        }
        stats << " |";
        for (const auto& [iter, status] : SolveWithOsqpSummary(plan, &prog, x))
          stats << " " << iter << ":" << status;
        for (size_t i = 0; i < saved.size(); ++i)
          dynamic_cast<LinearConstraint*>(groups[6].bindings[i].evaluator().get())
              ->set_bounds(saved[i].first, saved[i].second);
      }
      stats << "\n" << std::flush;
    }
    if (failed && timed < FLAGS_timing_test) {
      ++timed;
      std::cout << "TIMING update " << replayed << " (" << qp_failures
                << " failed QPs in the controller):\n";
      TimingTest(&prog, groups[6]);
    }
    if (failed && analyzed < FLAGS_analyze) {
      ++analyzed;
      std::cout << "ANALYZE update " << replayed << " (" << qp_failures
                << " failed QPs), x0 tip |v|max "
                << x.segment(16, 9).cwiseAbs().maxCoeff() << ":\n";
      Analyze(plan, &prog, groups[6]);
    }
    if (failed && FLAGS_ablate) {
      const auto counts = Ablate(plan, &prog, groups, x, sink.get());
      std::cout << "update " << replayed << ": " << qp_failures
                << " failed QPs in the controller, re-solve " << counts[0]
                << " (repeat " << counts.back() << "); removing each group:";
      ++ablated_states;
      baseline_failures += counts[0];
      for (size_t g = 0; g < groups.size(); ++g) {
        std::cout << " [" << groups[g].name << ": " << counts[1 + g] << "]";
        if (counts[1 + g] >= 0) ablation[groups[g].name] += counts[1 + g];
      }
      for (size_t c = 0; c < kCostBlocks.size(); ++c) {
        const int count = counts[1 + groups.size() + c];
        std::cout << " [" << kCostBlocks[c].name << ": " << count << "]";
        ablation[kCostBlocks[c].name] += count;
      }
      std::cout << "\n  x0 = [" << x.transpose() << "]\n";
    }
    std::string status;
    auto worst = MinViolation(prog, groups, -1, &status);
    if (worst.empty()) {
      ++solver_failures;
      std::cout << "Relaxation failed (" << status << ") at update " << replayed
                << "\n";
      continue;
    }
    double total = 0;
    for (size_t g = 0; g < groups.size(); ++g) {
      total = std::max(total, worst[g]);
      max_slack[groups[g].name] = std::max(max_slack[groups[g].name], worst[g]);
    }
    if (total > kTolerance) {
      ++infeasible;
      std::cout << "INFEASIBLE update " << replayed << " (OSQP failed: " << failed
                << "), largest slack per group:";
      for (size_t g = 0; g < groups.size(); ++g)
        if (worst[g] > kTolerance)
          std::cout << " [" << groups[g].name << ": " << worst[g] << "]";
      std::cout << "\n  x0 = [" << x.transpose() << "]\n";
      MinViolation(prog, groups, -1, &status, true);
      for (size_t g = 0; g < groups.size(); ++g) {
        std::string skip_status;
        const auto without = MinViolation(prog, groups, g, &skip_status);
        if (!without.empty() &&
            *std::max_element(without.begin(), without.end()) <= kTolerance)
          ++culprits[groups[g].name];
      }
    }
  }
  std::cout << "\nReplayed " << replayed << " C3 updates; "
            << osqp_failed_states << " had an OSQP failure in some ADMM solve:";
  for (const auto& [status, count] : statuses)
    std::cout << " " << status << " x" << count;
  std::cout << "\nTotal failed QPs: " << total_qp_failures << "\n";
  if (ablated_states) {
    std::cout << "Ablation over the " << ablated_states
              << " failing updates (failed QPs when re-solved; baseline "
              << baseline_failures << "):\n";
    for (const auto& [name, count] : ablation)
      std::cout << "  without " << name << ": " << count << "\n";
  }
  std::cout << "\nConstraint sets infeasible (min-violation > " << kTolerance
            << "): " << infeasible << "; relaxation solver failures: "
            << solver_failures << "\n";
  for (const auto& [name, count] : culprits)
    std::cout << "  removing '" << name << "' alone restores feasibility in "
              << count << "\n";
  std::cout << "Largest slack each group needed over all updates:\n";
  for (const auto& group : {"dynamics x[k+1]=Ax+Bu+Dλ+d", "C3+ eta=Ex+Fλ+Hu+c",
                            "initial state x[0]=x0",
                            "global workspace_limits on fingertips",
                            "global workspace_limits on jack position",
                            "per-finger end_effector_workspace_limits",
                            "fingertip velocity limits (ee_velocity_limits)",
                            "input limits (u_horizontal/vertical_limits)"})
    std::cout << "  " << group << ": " << max_slack[group] << "\n";
  return 0;
}
}  // namespace
}  // namespace dairlib::trifinger_llm

int main(int argc, char** argv) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return dairlib::trifinger_llm::Run();
}
