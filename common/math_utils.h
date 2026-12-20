#pragma once
#include <random>

/// Blending utilities
enum BLEND_FUNC { kSigmoid, kExponential };

double blend_sigmoid(double t, double tau, double window);

double blend_exp(double t, double tau, double window);

/// Random sampling utilities.  Each thread has its own engine, seeded from
/// std::random_device unless SeedRandom() is called on that thread (e.g. with a
/// controller's --seed flag, for repeatable experiments).
inline std::mt19937& RandomEngine() {
  static thread_local std::mt19937 rng{std::random_device{}()};
  return rng;
}

inline void SeedRandom(unsigned int seed) { RandomEngine().seed(seed); }

inline double RandomUniform(double min, double max) {
  std::uniform_real_distribution<double> dist(min, max);
  return dist(RandomEngine());
}

int FindBin(const double* bins, int n, double x);