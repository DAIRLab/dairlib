#pragma once

// Command-line flags of the hybrid LQR low-level controller
// (LLMC3Controller::set_hybrid_lqr). Include in exactly one translation unit
// of each controller binary.

#include <string>

#include <gflags/gflags.h>

#include "systems/controllers/LLM_c3_controller.h"

DEFINE_bool(hybrid_lqr, false,
            "Use a hybrid LQR about the LLM's predicted object/actor states "
            "(query_*_lqr.py) as the low-level controller in place of C3");
DEFINE_string(lqr_reference_channel, "LLM_LQR_REFERENCE",
              "--hybrid_lqr: LCM channel of the LLM's predicted LCS positions "
              "(lcmt_saved_traj, trajectory lcs_position_reference)");
DEFINE_double(lqr_horizon, 5.0,
              "--hybrid_lqr: stage length (s); the LQR runs over the LLM's "
              "predicted horizon, then the stage returns to the LLM");
DEFINE_double(lqr_contact_distance, 0.001,
              "--hybrid_lqr: a resolved pair is in contact at a reference state "
              "when its signed distance is at most this (m)");
DEFINE_double(lqr_slide_speed, 0.002,
              "--hybrid_lqr: a loaded contact slides (only its cone edge most "
              "opposed to the slip active) when the predicted tangential speed "
              "at its witness points exceeds this (m/s); otherwise it sticks");
DEFINE_double(lqr_reference_weight, 0.0,
              "--hybrid_lqr: weight (times C3's Q) on deviation from the "
              "predicted states, added to the subgoal cost");

namespace dairlib::systems {
inline LLMC3Controller::HybridLQROptions HybridLQROptionsFromFlags() {
  LLMC3Controller::HybridLQROptions options;
  options.horizon = FLAGS_lqr_horizon;
  options.contact_distance = FLAGS_lqr_contact_distance;
  options.slide_speed = FLAGS_lqr_slide_speed;
  options.reference_weight = FLAGS_lqr_reference_weight;
  return options;
}
}  // namespace dairlib::systems
