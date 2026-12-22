#include "mpc_controller/core/config_loader.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <istream>
#include <string>
#include <system_error>
#include <vector>

#include <nlohmann/json.hpp>

#include "mpc_controller/core/integrator.h"
#include "mpc_controller/core/types.h"

namespace mpcc {
namespace {

namespace fs = std::filesystem;
using Json = nlohmann::json;

// JSON key of a state or input component and its si_index position. These
// tables drive the bounds and normalization readers and the validator, so the
// key names in messages always match the files. Bound keys append "l" / "u".
struct IndexedKey {
  const char* name;
  int index;
};

constexpr IndexedKey kStateKeys[] = {
    {"X", si_index.X}, {"Y", si_index.Y},         {"phi", si_index.phi}, {"s", si_index.s},
    {"v", si_index.v}, {"delta", si_index.delta}, {"vs", si_index.vs}};

constexpr IndexedKey kInputKeys[] = {
    {"a", si_index.a}, {"dDelta", si_index.dDelta}, {"dVs", si_index.dVs}};

// JSON key of a double member of a parameter struct (reader and validator).
template <typename Params>
struct FieldKey {
  const char* name;
  double Params::*field;
};

constexpr FieldKey<ModelParams> kModelKeys[] = {
    {"car_l", &ModelParams::car_l},
    {"R_in", &ModelParams::r_in},
    {"R_out", &ModelParams::r_out},
    {"initial_velocity", &ModelParams::initial_velocity},
    {"vx_zero", &ModelParams::vx_zero}};

constexpr FieldKey<CostParams> kCostKeys[] = {
    {"qC", &CostParams::q_c},
    {"qL", &CostParams::q_l},
    {"qVs", &CostParams::q_vs},
    {"qMu", &CostParams::q_mu},
    {"qR", &CostParams::q_r},
    {"rv", &CostParams::r_v},
    {"rVs", &CostParams::r_vs},
    {"ra", &CostParams::r_a},
    {"rdw", &CostParams::r_dw},
    {"rdVs", &CostParams::r_dVs},
    {"qCNmult", &CostParams::q_c_N_mult},
    {"sc_quad_track", &CostParams::sc_quad_track}};

// Labels that prefix the messages of one validation run: file paths when called
// by loadMpccConfig, section names when called by validateMpccConfig.
struct SectionLabels {
  std::string solver;
  std::string model;
  std::string cost;
  std::string bounds;
  std::string normalization;
};

std::string lowerKey(const IndexedKey& key) { return std::string(key.name) + "l"; }

std::string upperKey(const IndexedKey& key) { return std::string(key.name) + "u"; }

std::string quoted(const std::string& text) { return "'" + text + "'"; }

// Shortest "%g" text (6 to 17 significant digits) that reads back as value.
std::string formatNumber(double value) {
  char buffer[32];
  for (int precision = 6; precision <= 17; ++precision) {
    std::snprintf(buffer, sizeof(buffer), "%.*g", precision, value);
    if (std::strtod(buffer, nullptr) == value) {
      break;
    }
  }
  return buffer;
}

// " (<reason>)" for a failed file system query, "" if the query succeeded.
std::string failureReason(const std::error_code& error) {
  return error ? " (" + error.message() + ")" : "";
}

// ---------------------------------------------------------------------------
// JSON reading

// Reads the first JSON value of @p file the way the original code did
// (stream >> json): parsing stops after that value and any content after it is
// ignored. Such content gets a warning, because it often is a stray brace or a
// second object that was meant to be part of the configuration.
Json readJsonFile(const std::string& file, std::vector<std::string>& warnings) {
  std::error_code error;
  if (!fs::is_regular_file(file, error)) {
    throw ConfigError(file + ": cannot open file: not an existing regular file" +
                      failureReason(error));
  }
  std::ifstream stream(file);
  if (!stream.is_open()) {
    throw ConfigError(file + ": cannot open file");
  }
  Json json;
  try {
    stream >> json;
  } catch (const Json::exception& e) {
    throw ConfigError(file + ": invalid JSON: " + e.what());
  }
  if (!json.is_object()) {
    throw ConfigError(file + ": top-level JSON value must be an object");
  }
  stream >> std::ws;
  if (stream.peek() != std::char_traits<char>::eof()) {
    warnings.push_back(file + ": content after the first JSON value is ignored");
  }
  return json;
}

const Json& requireKey(const Json& object, const std::string& key, const std::string& file) {
  if (!object.contains(key)) {
    throw ConfigError(file + ": missing required key " + quoted(key));
  }
  return object.at(key);
}

// Booleans, strings and null are rejected; integers and floats are accepted.
const Json& requireNumber(const Json& object, const std::string& key, const std::string& file) {
  const Json& value = requireKey(object, key, file);
  if (!value.is_number()) {
    throw ConfigError(file + ": key " + quoted(key) + " must be a number");
  }
  return value;
}

double readDouble(const Json& object, const std::string& key, const std::string& file) {
  return requireNumber(object, key, file).get<double>();
}

// Converts like the original code (a float is truncated, 2.7 -> 2, P22), but
// rejects values outside the int range, whose conversion is undefined.
int readInt(const Json& object, const std::string& key, const std::string& file) {
  const Json& value = requireNumber(object, key, file);
  const double number = value.get<double>();
  if (!std::isfinite(number) || number < static_cast<double>(INT_MIN) ||
      number > static_cast<double>(INT_MAX)) {
    throw ConfigError(file + ": key " + quoted(key) + " (" + formatNumber(number) +
                      ") is outside the int range [" + std::to_string(INT_MIN) + ", " +
                      std::to_string(INT_MAX) + "]");
  }
  return value.get<int>();
}

std::string readPath(const Json& object, const std::string& key, const std::string& file) {
  const Json& value = requireKey(object, key, file);
  if (!value.is_string()) {
    throw ConfigError(file + ": key " + quoted(key) + " must be a string");
  }
  std::string path = value.get<std::string>();
  if (path.empty()) {
    throw ConfigError(file + ": key " + quoted(key) + " must not be empty");
  }
  return path;
}

ModelParams readModel(const Json& json, const std::string& file) {
  ModelParams model;
  for (const FieldKey<ModelParams>& key : kModelKeys) {
    model.*(key.field) = readDouble(json, key.name, file);
  }
  return model;
}

CostParams readCost(const Json& json, const std::string& file) {
  CostParams cost;
  for (const FieldKey<CostParams>& key : kCostKeys) {
    cost.*(key.field) = readDouble(json, key.name, file);
  }
  return cost;
}

BoundsParams readBounds(const Json& json, const std::string& file) {
  BoundsParams bounds;
  for (const IndexedKey& key : kStateKeys) {
    bounds.x_lower(key.index) = readDouble(json, lowerKey(key), file);
    bounds.x_upper(key.index) = readDouble(json, upperKey(key), file);
  }
  for (const IndexedKey& key : kInputKeys) {
    bounds.u_lower(key.index) = readDouble(json, lowerKey(key), file);
    bounds.u_upper(key.index) = readDouble(json, upperKey(key), file);
  }
  return bounds;
}

NormalizationParams readNormalization(const Json& json, const std::string& file) {
  NormalizationParams normalization;
  for (const IndexedKey& key : kStateKeys) {
    normalization.x(key.index) = readDouble(json, key.name, file);
  }
  for (const IndexedKey& key : kInputKeys) {
    normalization.u(key.index) = readDouble(json, key.name, file);
  }
  return normalization;
}

// ---------------------------------------------------------------------------
// Path resolution

// Resolves the *_path entry @p key of config.json. An absolute entry is used as
// is. A relative entry is tried (a) relative to config_dir, then (b) relative to
// each lexical ancestor of config_dir, nearest first, root included. The first
// existing regular file wins; a (b) hit adds a legacy warning. All candidates
// are absolute, so the working directory never matters, and symbolic links in
// config_dir are kept, so a package linked into <ws>/src still sees <ws>.
std::string resolveSubFile(const std::string& config_file, const fs::path& config_dir,
                           const std::string& key, const std::string& entry,
                           std::vector<std::string>& warnings) {
  const fs::path entry_path(entry);
  std::vector<fs::path> candidates;
  const auto add_candidate = [&candidates](const fs::path& candidate) {
    const fs::path normal = candidate.lexically_normal();
    if (std::find(candidates.begin(), candidates.end(), normal) == candidates.end()) {
      candidates.push_back(normal);
    }
  };
  if (entry_path.is_absolute()) {
    add_candidate(entry_path);
  } else {
    add_candidate(config_dir / entry_path);
    fs::path dir = config_dir;
    for (fs::path parent = dir.parent_path(); parent != dir; dir = parent, parent = dir.parent_path()) {
      add_candidate(parent / entry_path);
    }
  }

  // A candidate that does not exist is the normal case and is listed without a
  // reason; any other failure (e.g. a directory without search permission) is
  // listed with it.
  std::string tried;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    std::error_code error;
    if (fs::is_regular_file(candidates[i], error)) {
      const std::string winner = candidates[i].string();
      if (i > 0) {
        warnings.push_back(config_file + ": " + key + ": legacy relative path " + quoted(entry) +
                           " resolved to " + quoted(winner) + "; prefer a path relative to " +
                           quoted(config_dir.string()));
      }
      return winner;
    }
    if (error == std::errc::no_such_file_or_directory || error == std::errc::not_a_directory) {
      error.clear();
    }
    tried += (tried.empty() ? "" : ", ") + quoted(candidates[i].string()) + failureReason(error);
  }
  throw ConfigError(config_file + ": cannot find " + key + " " + quoted(entry) + "; tried: " + tried);
}

// ---------------------------------------------------------------------------
// Validation

void requireFinite(double value, const std::string& label, const std::string& key) {
  if (!std::isfinite(value)) {
    throw ConfigError(label + ": " + quoted(key) + " must be finite (got " + formatNumber(value) + ")");
  }
}

std::vector<std::string> validate(const MpccConfig& config, const SectionLabels& labels) {
  const SolverParams& solver = config.solver;
  const BoundsParams& bounds = config.bounds;
  const NormalizationParams& normalization = config.normalization;

  // 1. Every double is finite.
  requireFinite(solver.sqp_mixing, labels.solver, "sqp_mixing");
  requireFinite(solver.Ts, labels.solver, "Ts");
  for (const FieldKey<ModelParams>& key : kModelKeys) {
    requireFinite(config.model.*(key.field), labels.model, key.name);
  }
  for (const FieldKey<CostParams>& key : kCostKeys) {
    requireFinite(config.cost.*(key.field), labels.cost, key.name);
  }
  for (const IndexedKey& key : kStateKeys) {
    requireFinite(bounds.x_lower(key.index), labels.bounds, lowerKey(key));
    requireFinite(bounds.x_upper(key.index), labels.bounds, upperKey(key));
  }
  for (const IndexedKey& key : kInputKeys) {
    requireFinite(bounds.u_lower(key.index), labels.bounds, lowerKey(key));
    requireFinite(bounds.u_upper(key.index), labels.bounds, upperKey(key));
  }
  for (const IndexedKey& key : kStateKeys) {
    requireFinite(normalization.x(key.index), labels.normalization, key.name);
  }
  for (const IndexedKey& key : kInputKeys) {
    requireFinite(normalization.u(key.index), labels.normalization, key.name);
  }

  // 2. Ranges of the scalars.
  if (solver.Ts <= 0) {
    throw ConfigError(labels.solver + ": 'Ts' must be > 0 (got " + formatNumber(solver.Ts) + ")");
  }
  if (solver.n_sqp < 1) {
    throw ConfigError(labels.solver + ": 'n_sqp' must be >= 1 (got " + std::to_string(solver.n_sqp) +
                      ")");
  }
  if (solver.n_reset < 0) {
    throw ConfigError(labels.solver + ": 'n_reset' must be >= 0 (got " +
                      std::to_string(solver.n_reset) + ")");
  }
  if (config.model.car_l <= 0) {
    throw ConfigError(labels.model + ": 'car_l' must be > 0 (got " + formatNumber(config.model.car_l) +
                      ")");
  }

  // 3. Normalization factors are inverted.
  for (const IndexedKey& key : kStateKeys) {
    if (normalization.x(key.index) == 0) {
      throw ConfigError(labels.normalization + ": " + quoted(key.name) + " must not be 0");
    }
  }
  for (const IndexedKey& key : kInputKeys) {
    if (normalization.u(key.index) == 0) {
      throw ConfigError(labels.normalization + ": " + quoted(key.name) + " must not be 0");
    }
  }

  // 4. Bound pairs are ordered.
  const auto require_ordered = [&labels](const IndexedKey& key, double lower, double upper) {
    if (lower > upper) {
      throw ConfigError(labels.bounds + ": " + quoted(lowerKey(key)) + " (" + formatNumber(lower) +
                        ") > " + quoted(upperKey(key)) + " (" + formatNumber(upper) + ")");
    }
  };
  for (const IndexedKey& key : kStateKeys) {
    require_ordered(key, bounds.x_lower(key.index), bounds.x_upper(key.index));
  }
  for (const IndexedKey& key : kInputKeys) {
    require_ordered(key, bounds.u_lower(key.index), bounds.u_upper(key.index));
  }

  // 5. The integration step count of Integrator::simTimeStep fits into an int.
  const double fine_steps = solver.Ts / Integrator::kFineTimeStep;
  if (fine_steps > static_cast<double>(INT_MAX)) {
    throw ConfigError(labels.solver + ": Ts too large: 'Ts' = " + formatNumber(solver.Ts) +
                      " s needs more than " + std::to_string(INT_MAX) +
                      " integration steps of 1 ms");
  }

  std::vector<std::string> warnings;

  // (a) The SQP update guess = m * solution + (1 - m) * guess.
  if (!(solver.sqp_mixing > 0 && solver.sqp_mixing <= 1)) {
    warnings.push_back(labels.solver + ": 'sqp_mixing' = " + formatNumber(solver.sqp_mixing) +
                       " is outside (0, 1]");
  }

  // (b) Same predicate and arithmetic as Integrator::simTimeStep (P7): the
  // number of 1 ms RK4 steps is truncated, without tolerance.
  const int steps = static_cast<int>(fine_steps);
  if (fine_steps != steps) {
    const std::string covered = std::to_string(steps);
    warnings.push_back(labels.solver + ": 'Ts' = " + formatNumber(solver.Ts) +
                       " s is not an integer multiple of 1 ms (Ts / 0.001 = " +
                       formatNumber(fine_steps) + " in floating point): the internal state "
                       "integration covers " + covered + " ms (" + covered +
                       " RK4 steps of 1 ms) per control cycle instead of Ts");
  }

  // (c) The solver keeps a bound pair only if, after scaling by 1 / T_x or
  // 1 / T_u, -INF < l and u < INF (P6); a pair with one finite side is dropped.
  const auto check_sides = [&labels, &warnings](const IndexedKey& key, double scale, double lower,
                                                double upper) {
    const double l = (1.0 / scale) * lower;
    const double u = (1.0 / scale) * upper;
    if ((l > -INF) != (u < INF)) {
      warnings.push_back(labels.bounds + ": bounds " + quoted(lowerKey(key)) + "/" +
                         quoted(upperKey(key)) +
                         ": only one side is finite after normalization (" + formatNumber(l) +
                         ", " + formatNumber(u) +
                         "); the QP ignores the whole pair unless both sides satisfy -INF < l and "
                         "u < INF (INF = " + formatNumber(INF) + ")");
    }
  };
  for (const IndexedKey& key : kStateKeys) {
    check_sides(key, normalization.x(key.index), bounds.x_lower(key.index), bounds.x_upper(key.index));
  }
  for (const IndexedKey& key : kInputKeys) {
    check_sides(key, normalization.u(key.index), bounds.u_lower(key.index), bounds.u_upper(key.index));
  }

  return warnings;
}

}  // namespace

std::string resolveConfigFilePath(const std::string& value, const std::string& base_dir) {
  if (value.empty()) {
    throw ConfigError("the configuration file path is empty");
  }
  const fs::path path(value);
  if (path.is_absolute()) {
    return path.lexically_normal().string();
  }
  return (fs::path(base_dir) / path).lexically_normal().string();
}

LoadedConfig loadMpccConfig(const std::string& config_file) {
  const fs::path config_path(config_file);
  if (!config_path.is_absolute()) {
    throw ConfigError("the configuration file path must be absolute, got " + quoted(config_file));
  }

  LoadedConfig loaded;
  loaded.config_file = config_path.lexically_normal().string();
  const std::string& file = loaded.config_file;
  const fs::path config_dir = fs::path(file).parent_path();

  const Json root = readJsonFile(file, loaded.warnings);
  const std::string model_entry = readPath(root, "model_path", file);
  const std::string cost_entry = readPath(root, "cost_path", file);
  const std::string bounds_entry = readPath(root, "bounds_path", file);
  const std::string normalization_entry = readPath(root, "normalization_path", file);
  loaded.config.solver.n_sqp = readInt(root, "n_sqp", file);
  loaded.config.solver.n_reset = readInt(root, "n_reset", file);
  loaded.config.solver.sqp_mixing = readDouble(root, "sqp_mixing", file);
  loaded.config.solver.Ts = readDouble(root, "Ts", file);

  const std::string model_file =
      resolveSubFile(file, config_dir, "model_path", model_entry, loaded.warnings);
  const std::string cost_file =
      resolveSubFile(file, config_dir, "cost_path", cost_entry, loaded.warnings);
  const std::string bounds_file =
      resolveSubFile(file, config_dir, "bounds_path", bounds_entry, loaded.warnings);
  const std::string normalization_file = resolveSubFile(
      file, config_dir, "normalization_path", normalization_entry, loaded.warnings);
  loaded.resolved_files = {model_file, cost_file, bounds_file, normalization_file};

  loaded.config.model = readModel(readJsonFile(model_file, loaded.warnings), model_file);
  loaded.config.cost = readCost(readJsonFile(cost_file, loaded.warnings), cost_file);
  loaded.config.bounds = readBounds(readJsonFile(bounds_file, loaded.warnings), bounds_file);
  loaded.config.normalization =
      readNormalization(readJsonFile(normalization_file, loaded.warnings), normalization_file);

  const std::vector<std::string> warnings = validate(
      loaded.config, SectionLabels{file, model_file, cost_file, bounds_file, normalization_file});
  loaded.warnings.insert(loaded.warnings.end(), warnings.begin(), warnings.end());
  return loaded;
}

std::vector<std::string> validateMpccConfig(const MpccConfig& config) {
  return validate(config, SectionLabels{"config", "model", "cost", "bounds", "normalization"});
}

}  // namespace mpcc
