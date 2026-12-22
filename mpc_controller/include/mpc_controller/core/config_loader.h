#pragma once

#include <stdexcept>
#include <string>
#include <vector>

#include "mpc_controller/core/config.h"

namespace mpcc {

// Any configuration problem. what() names the file (or the section label of
// validateMpccConfig) and the JSON key.
class ConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct LoadedConfig {
  MpccConfig config;
  std::string config_file;                  // config.json, lexically normalized
  std::vector<std::string> resolved_files;  // model, cost, bounds and normalization files read
  std::vector<std::string> warnings;        // file reading and legacy path resolution, then validation
};

// Location of config.json: an absolute value is lexically normalized, a
// relative one is appended to base_dir and normalized. The process working
// directory is never used and existence is not checked. Throws ConfigError if
// value is empty.
std::string resolveConfigFilePath(const std::string& value, const std::string& base_dir);

// Reads config.json (absolute path required) and the model, cost, bounds and
// normalization files it names, then validates the values (validateMpccConfig).
// An absolute *_path entry is used as is. A relative entry is tried relative to
// the directory of config.json first, then relative to each lexical ancestor of
// that directory up to the root (legacy layout, reported as a warning); symbolic
// links are not resolved and the process working directory is never used.
// Only the keys the controller uses are required; other keys are ignored. As in
// the original code, only the first JSON value of each file is read; content
// after it is ignored and reported as a warning.
// Throws ConfigError; writes nothing to stdout or stderr.
LoadedConfig loadMpccConfig(const std::string& config_file);

// Throws ConfigError for non-finite values, Ts <= 0, n_sqp < 1, n_reset < 0,
// car_l <= 0, a zero normalization factor, a bound pair with lower > upper or a
// Ts that needs more than INT_MAX integration steps of 1 ms. Returns warnings
// that do not change the QP: sqp_mixing outside (0, 1], Ts not an integer
// multiple of 1 ms (the internal integration is truncated), and bound pairs with
// exactly one side finite after normalization (the solver ignores such pairs).
// Messages use the section labels "config", "model", "cost", "bounds" and
// "normalization" and the JSON keys.
std::vector<std::string> validateMpccConfig(const MpccConfig& config);

}  // namespace mpcc
