#include <algorithm>
#include <array>
#include <cmath>

#if defined(_WIN32)
#define TERRA_EXPORT __declspec(dllexport)
#else
#define TERRA_EXPORT __attribute__((visibility("default")))
#endif

extern "C" TERRA_EXPORT void terra_arm_bounded_step(
    const double* jacobian, const double* error, const double* lower,
    const double* upper, double* step) {
  // Cholesky solve of (J^T J + damping^2 I) dq = J^T error.
  double h[3][3]{};
  double rhs[3]{};
  double l[3][3]{};
  double intermediate[3]{};
  for (int i = 0; i < 3; ++i) {
    for (int row = 0; row < 3; ++row) {
      rhs[i] += jacobian[3 * row + i] * error[row];
    }
    for (int j = 0; j <= i; ++j) {
      double entry = i == j ? 0.003 * 0.003 : 0.0;
      for (int row = 0; row < 3; ++row) {
        entry += jacobian[3 * row + i] * jacobian[3 * row + j];
      }
      h[i][j] = h[j][i] = entry;
      for (int k = 0; k < j; ++k) {
        entry -= l[i][k] * l[j][k];
      }
      l[i][j] = i == j ? std::sqrt(entry) : entry / l[j][j];
    }
    double value = rhs[i];
    for (int j = 0; j < i; ++j) {
      value -= l[i][j] * intermediate[j];
    }
    intermediate[i] = value / l[i][i];
  }
  bool feasible = true;
  for (int i = 2; i >= 0; --i) {
    double value = intermediate[i];
    for (int j = i + 1; j < 3; ++j) {
      value -= l[j][i] * step[j];
    }
    step[i] = value / l[i][i];
    feasible = feasible && step[i] >= lower[i] && step[i] <= upper[i];
  }
  if (feasible) {
    return;
  }
  for (int i = 0; i < 3; ++i) {
    step[i] = std::clamp(step[i], lower[i], upper[i]);
  }
  // Projected Gauss-Seidel with a hard iteration budget to bound jog latency.
  for (int sweep = 0; sweep < 8; ++sweep) {
    for (int i = 0; i < 3; ++i) {
      double residual = rhs[i];
      for (int j = 0; j < 3; ++j) {
        residual -= h[i][j] * step[j];
      }
      step[i] = std::clamp(step[i] + residual / h[i][i], lower[i], upper[i]);
    }
  }
}
