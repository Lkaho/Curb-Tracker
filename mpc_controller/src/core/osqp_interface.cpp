#include "mpc_controller/core/osqp_interface.h"

#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCore>

#include "osqp.h"

namespace mpcc {
namespace {

// Tolerance of the solution (absolute and relative, in normalized coordinates).
// 1e-3, the default of OSQP, is visible in the tracking error.
constexpr c_float kTolerance = 1e-5;
// Typically 30, at most a few hundred iterations are needed; the limit bounds
// the time of one QP well within the control period.
constexpr c_int kMaxIterations = 2000;

static_assert(NPC == 1 && NS == 1, "one soft track constraint per stage");

// The QP: min 1/2 z' P z + q' z  subject to  l <= A z <= u  with
//   z = [u_0 | x_1 u_1 | ... | x_{N-1} u_{N-1} | x_N | sl_1 su_1 | ... | sl_N su_N]
// x_0 is not a variable. sl and su are the slacks of the lower and the upper
// side of the track constraint.
constexpr int kNumVariables = N * (NX + NU) + 2 * N;

constexpr int stateIndex(int k) { return NU + (k - 1) * (NX + NU); }                 // k = 1..N
constexpr int inputIndex(int k) { return k == 0 ? 0 : stateIndex(k) + NX; }          // k = 0..N-1
constexpr int lowerSlackIndex(int k) { return N * (NX + NU) + 2 * (k - 1); }         // k = 1..N
constexpr int upperSlackIndex(int k) { return lowerSlackIndex(k) + 1; }              // k = 1..N

// Rows of A: dynamics, bounds on u, bounds on x, track constraint and slack bounds.
constexpr int kNumConstraints = N * NX + N * NU + N * NX + N * 4;

using SparseMatrix = Eigen::SparseMatrix<c_float, Eigen::ColMajor, c_int>;
using Vector = Eigen::Matrix<c_float, Eigen::Dynamic, 1>;

struct Entry {
  int row;
  int col;
  double value;
};

// Nonzero entries of the block that starts at (row, col).
template <typename Derived>
void addBlock(const Eigen::MatrixBase<Derived>& block, int row, int col, std::vector<Entry>* entries) {
  for (int j = 0; j < block.cols(); ++j) {
    for (int i = 0; i < block.rows(); ++i) {
      if (block(i, j) != 0.0) entries->push_back({row + i, col + j, block(i, j)});
    }
  }
}

// Writes the entries into matrix and zero into all other places of its pattern.
// The pattern grows where it has no place for an entry; returns whether it did.
bool assign(const std::vector<Entry>& entries, SparseMatrix* matrix) {
  const Eigen::Index size = matrix->nonZeros();
  matrix->coeffs().setZero();
  for (const Entry& entry : entries) {
    matrix->coeffRef(entry.row, entry.col) = entry.value;
  }
  matrix->makeCompressed();
  return matrix->nonZeros() != size;
}

csc view(SparseMatrix* matrix) {
  csc m;
  m.m = matrix->rows();
  m.n = matrix->cols();
  m.nzmax = matrix->nonZeros();
  m.nz = -1;  // compressed columns
  m.p = matrix->outerIndexPtr();
  m.i = matrix->innerIndexPtr();
  m.x = matrix->valuePtr();
  return m;
}

}  // namespace

struct OsqpInterface::Impl {
  SparseMatrix P{kNumVariables, kNumVariables};  // upper triangle
  SparseMatrix A{kNumConstraints, kNumVariables};
  Vector q{kNumVariables};
  Vector l{kNumConstraints};
  Vector u{kNumConstraints};
  OSQPWorkspace* workspace = nullptr;

  ~Impl() { discardWorkspace(); }

  void discardWorkspace() {
    if (workspace != nullptr) osqp_cleanup(workspace);
    workspace = nullptr;
  }

  bool setCost(const std::array<Stage, N + 1>& stages);
  bool setConstraints(const std::array<Stage, N + 1>& stages, const State& x0);
  bool updateWorkspace(bool pattern_changed);
};

// Returns whether the pattern of P has changed.
bool OsqpInterface::Impl::setCost(const std::array<Stage, N + 1>& stages) {
  std::vector<Entry> entries;
  for (int k = 0; k <= N; ++k) {
    const CostMatrix& cost = stages[k].cost_mat;
    if (k > 0) {
      addBlock(Q_MPC(cost.Q.triangularView<Eigen::Upper>()), stateIndex(k), stateIndex(k), &entries);
      q.segment<NX>(stateIndex(k)) = cost.q;
      for (const int slack : {lowerSlackIndex(k), upperSlackIndex(k)}) {
        addBlock(cost.Z, slack, slack, &entries);
        q(slack) = cost.z(0);
      }
    }
    if (k < N) {
      addBlock(R_MPC(cost.R.triangularView<Eigen::Upper>()), inputIndex(k), inputIndex(k), &entries);
      q.segment<NU>(inputIndex(k)) = cost.r;
    }
    if (k > 0 && k < N) {
      addBlock(cost.S, stateIndex(k), inputIndex(k), &entries);
    }
  }
  return assign(entries, &P);
}

// Returns whether the pattern of A has changed.
bool OsqpInterface::Impl::setConstraints(const std::array<Stage, N + 1>& stages, const State& x0) {
  std::vector<Entry> entries;
  int row = 0;

  // x_{k+1} - A_k x_k - B_k u_k = g_k, where A_0 x_0 is known.
  for (int k = 0; k < N; ++k, row += NX) {
    const LinModelMatrix& model = stages[k].lin_model;
    g_MPC rhs = model.g;
    addBlock(A_MPC::Identity(), row, stateIndex(k + 1), &entries);
    if (k == 0) {
      rhs += model.A * stateToVector(x0);
    } else {
      addBlock(-model.A, row, stateIndex(k), &entries);
    }
    addBlock(-model.B, row, inputIndex(k), &entries);
    l.segment<NX>(row) = rhs;
    u.segment<NX>(row) = rhs;
  }

  const auto add_bounds = [&](const auto& lower, const auto& upper, int variable) {
    for (int j = 0; j < lower.size(); ++j, ++row) {
      const bool bounded = lower(j) > -INF && upper(j) < INF;
      entries.push_back({row, variable + j, 1.0});
      l(row) = bounded ? lower(j) : -OSQP_INFTY;
      u(row) = bounded ? upper(j) : OSQP_INFTY;
    }
  };
  for (int k = 0; k < N; ++k) {
    add_bounds(stages[k].l_bounds_u, stages[k].u_bounds_u, inputIndex(k));
  }
  for (int k = 1; k <= N; ++k) {
    add_bounds(stages[k].l_bounds_x, stages[k].u_bounds_x, stateIndex(k));
  }

  // dl <= C x + D u + sl,  C x + D u - su <= du,  sl and su not below their bounds.
  const auto add_track = [&](int k) {
    const ConstraintsMatrix& track = stages[k].constraints_mat;
    addBlock(track.C, row, stateIndex(k), &entries);
    if (k < N) addBlock(track.D, row, inputIndex(k), &entries);
  };
  const auto add_slack = [&](int slack, double sign, double lower, double upper) {
    entries.push_back({row, slack, sign});
    l(row) = lower;
    u(row) = upper;
    ++row;
  };
  for (int k = 1; k <= N; ++k) {
    add_track(k);
    add_slack(lowerSlackIndex(k), 1.0, stages[k].constraints_mat.dl(0), OSQP_INFTY);
    add_track(k);
    add_slack(upperSlackIndex(k), -1.0, -OSQP_INFTY, stages[k].constraints_mat.du(0));
    add_slack(lowerSlackIndex(k), 1.0, stages[k].l_bounds_s(0), OSQP_INFTY);
    add_slack(upperSlackIndex(k), 1.0, stages[k].u_bounds_s(0), OSQP_INFTY);
  }
  return assign(entries, &A);
}

// Hands P, q, A, l and u to OSQP; false if it rejects them.
bool OsqpInterface::Impl::updateWorkspace(const bool pattern_changed) {
  if (workspace != nullptr && !pattern_changed) {
    return osqp_update_P_A(workspace, P.valuePtr(), OSQP_NULL, P.nonZeros(),
                           A.valuePtr(), OSQP_NULL, A.nonZeros()) == 0 &&
           osqp_update_lin_cost(workspace, q.data()) == 0 &&
           osqp_update_bounds(workspace, l.data(), u.data()) == 0;
  }

  discardWorkspace();
  csc p_view = view(&P);
  csc a_view = view(&A);
  OSQPData data;  // copied by osqp_setup
  data.n = kNumVariables;
  data.m = kNumConstraints;
  data.P = &p_view;
  data.A = &a_view;
  data.q = q.data();
  data.l = l.data();
  data.u = u.data();
  OSQPSettings settings;
  osqp_set_default_settings(&settings);
  settings.verbose = 0;
  settings.eps_abs = kTolerance;
  settings.eps_rel = kTolerance;
  settings.max_iter = kMaxIterations;
  settings.check_termination = 10;
  // The default interval depends on the measured setup time: the same QP would
  // not always get the same solution.
  settings.adaptive_rho_interval = 50;
  return osqp_setup(&workspace, &data, &settings) == 0;
}

OsqpInterface::OsqpInterface() : impl_(std::make_unique<Impl>()) {}

OsqpInterface::~OsqpInterface() = default;

Horizon OsqpInterface::solveMPC(std::array<Stage, N + 1>& stages, const State& x0, int* status) {
  const bool new_cost_pattern = impl_->setCost(stages);
  const bool new_constraint_pattern = impl_->setConstraints(stages, x0);

  *status = 2;
  if (impl_->updateWorkspace(new_cost_pattern || new_constraint_pattern) &&
      osqp_solve(impl_->workspace) == 0) {
    const c_int result = impl_->workspace->info->status_val;
    // OSQP reports a QP with NaN in its data as solved.
    if (Eigen::Map<const Vector>(impl_->workspace->solution->x, kNumVariables).allFinite()) {
      if (result == OSQP_SOLVED) *status = 0;
      if (result == OSQP_SOLVED_INACCURATE) *status = 1;
    }
  }

  Horizon horizon;
  horizon[0].xk = x0;
  if (*status == 2) {
    impl_->discardWorkspace();
    return horizon;
  }
  const c_float* z = impl_->workspace->solution->x;
  for (int k = 0; k < N; ++k) {
    horizon[k].uk = arrayToInput(z + inputIndex(k));
    horizon[k + 1].xk = arrayToState(z + stateIndex(k + 1));
  }
  return horizon;
}

}  // namespace mpcc
