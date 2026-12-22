// Tests of the configuration loader (docs/REFACTOR_PLAN.md section 7.3): the
// shipped example, the legacy layouts (sub-file paths relative to the root of the
// workspace, also through a symlinked package), the key -> field mapping, path
// resolution, content after the first JSON value, ConfigError messages,
// validation errors and warnings, and the silence of the loader.

#include <cstddef>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <gtest/gtest.h>

#include "mpc_controller/core/config.h"
#include "mpc_controller/core/config_loader.h"
#include "mpc_controller/core/types.h"

#include "test_configs.h"
#include "test_utils.h"

namespace {

namespace fs = std::filesystem;

// Files of the original layout with all 62 keys the original parameter reader
// required (values of REFACTOR_PLAN.md Appendices B and C, including the 15
// keys that are unused at run time), formerly written by writeGoldenJson. The
// normalization is the non-identity one of goldenConfig().
constexpr char kLegacyModelJson[] =
    R"({"car_l":0.98,"car_w":0.5,"g":9.81,"R_in":1.5,"R_out":0.0,"lateral_shift":0.0,)"
    R"("max_dist_proj":1.0,"E_long":0,"E_eps":0,"maxAlpha":0,"initial_velocity":0.3,)"
    R"("s_trust_region":1.0,"vx_zero":0.1})";
constexpr char kLegacyCostJson[] =
    R"({"qC":10,"qL":100,"qVs":1,"qMu":0.1,"qR":0.1,"rv":0.1,"rw":0,"rVs":0.1,"ra":0.1,)"
    R"("rdw":1,"rdVs":0.1,"qCNmult":10,"qRNmult":1,"sc_quad_track":100,"sc_quad_tire":0,)"
    R"("sc_quad_alpha":0,"sc_lin_track":1,"sc_lin_tire":0,"sc_lin_alpha":0})";
constexpr char kLegacyBoundsJson[] =
    R"({"Xl":-1e5,"Xu":1e5,"Yl":-1e5,"Yu":1e5,"phil":-1e5,"phiu":1e5,"sl":-1e5,"su":1e5,)"
    R"("vl":0,"vu":1.0,"deltal":-0.6,"deltau":0.6,"vsl":0,"vsu":1.0,"al":-1,"au":1,)"
    R"("dDeltal":-1,"dDeltau":1,"dVsl":-2,"dVsu":2})";
constexpr char kGoldenNormalizationJson[] =
    R"({"X":2,"Y":2,"phi":1,"s":4,"v":1,"delta":0.5,"vs":1,"a":1,"dDelta":0.5,"dVs":1})";

/// config.json of the original layout: sub-file entries @p prefix + "<name>.json",
/// a track_path entry (the track file is never opened) and the Appendix C solver values.
std::string legacyConfigJson(const std::string& prefix) {
  return R"({"model_path":")" + prefix + R"(model.json","cost_path":")" + prefix +
         R"(cost.json","bounds_path":")" + prefix + R"(bounds.json","track_path":")" + prefix +
         R"(track.json","normalization_path":")" + prefix +
         R"(normalization.json","n_sqp":2,"n_reset":5,"sqp_mixing":0.8,"Ts":0.05})";
}

/// Text of the five configuration files.
struct ConfigTexts {
  std::string config;
  std::string model;
  std::string cost;
  std::string bounds;
  std::string normalization;
};

/// Legacy files whose values equal goldenConfig().
ConfigTexts legacyTexts(const std::string& prefix) {
  return {legacyConfigJson(prefix), kLegacyModelJson, kLegacyCostJson, kLegacyBoundsJson,
          kGoldenNormalizationJson};
}

/// Writes config.json into @p config_dir and the four sub-files into @p sub_dir
/// (both created if needed); returns the path of config.json.
std::string writeConfigFiles(const ConfigTexts& texts, const fs::path& config_dir,
                             const fs::path& sub_dir) {
  fs::create_directories(config_dir);
  fs::create_directories(sub_dir);
  mpcc_test::writeTextFile((sub_dir / "model.json").string(), texts.model);
  mpcc_test::writeTextFile((sub_dir / "cost.json").string(), texts.cost);
  mpcc_test::writeTextFile((sub_dir / "bounds.json").string(), texts.bounds);
  mpcc_test::writeTextFile((sub_dir / "normalization.json").string(), texts.normalization);
  const std::string config_file = (config_dir / "config.json").string();
  mpcc_test::writeTextFile(config_file, texts.config);
  return config_file;
}

/// @p text with the single occurrence of @p from replaced by @p to.
std::string replaced(const std::string& text, const std::string& from, const std::string& to) {
  const std::size_t position = text.find(from);
  if (position == std::string::npos || text.find(from, position + 1) != std::string::npos) {
    throw std::invalid_argument("'" + from + "' must occur exactly once in " + text);
  }
  return text.substr(0, position) + to + text.substr(position + from.size());
}

std::string normal(const fs::path& path) { return path.lexically_normal().string(); }

std::string joined(const std::vector<std::string>& lines) {
  std::string text;
  for (const std::string& line : lines) {
    text += line + "\n";
  }
  return text;
}

void expectContains(const std::string& text, const std::string& part) {
  EXPECT_NE(text.find(part), std::string::npos) << "\"" << text << "\"\ndoes not contain \"" << part
                                                << "\"";
}

/// Message of the ConfigError thrown by loadMpccConfig(@p config_file).
std::string loadError(const std::string& config_file) {
  try {
    mpcc::loadMpccConfig(config_file);
  } catch (const mpcc::ConfigError& e) {
    return e.what();
  }
  ADD_FAILURE() << "loadMpccConfig(\"" << config_file << "\") did not throw ConfigError";
  return std::string();
}

/// Message of the ConfigError thrown by validateMpccConfig(@p config).
std::string validateError(const mpcc::MpccConfig& config) {
  try {
    mpcc::validateMpccConfig(config);
  } catch (const mpcc::ConfigError& e) {
    return e.what();
  }
  ADD_FAILURE() << "validateMpccConfig did not throw ConfigError";
  return std::string();
}

/// Paths of the four sub-files in @p dir, in the order of LoadedConfig::resolved_files.
std::vector<std::string> subFiles(const fs::path& dir) {
  return {normal(dir / "model.json"), normal(dir / "cost.json"), normal(dir / "bounds.json"),
          normal(dir / "normalization.json")};
}

// ---------------------------------------------------------------------------
// Loading valid configurations

TEST(ConfigLoader, ExampleConfigLoadsWithoutWarnings) {
  const fs::path example_dir = fs::path(MPCC_SOURCE_DIR) / "config" / "example";
  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig((example_dir / "config.json").string());
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::exampleConfig());
  EXPECT_TRUE(loaded.warnings.empty()) << joined(loaded.warnings);
  EXPECT_EQ(loaded.config_file, normal(example_dir / "config.json"));
  EXPECT_EQ(loaded.resolved_files, subFiles(example_dir));
}

// Original layout: config.json in <ws>/src/mpc_controller/config/ names its
// sub-files relative to the workspace <ws> (the original node had to run from
// <ws>); they are found via the ancestor <ws>, each with a legacy warning.
TEST(ConfigLoader, LegacyWorkspaceRelativePathsResolveViaAncestor) {
  const mpcc_test::TempDir tmp;
  const fs::path config_dir = fs::path(tmp.path()) / "ws" / "src" / "mpc_controller" / "config";
  const std::string config_file =
      writeConfigFiles(legacyTexts("src/mpc_controller/config/"), config_dir, config_dir);
  ASSERT_FALSE(fs::exists(config_dir / "track.json"));

  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig(config_file);
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::goldenConfig());
  EXPECT_EQ(loaded.resolved_files, subFiles(config_dir));
  ASSERT_EQ(loaded.warnings.size(), 4u) << joined(loaded.warnings);
  const std::vector<std::string> files = subFiles(config_dir);
  for (std::size_t i = 0; i < files.size(); ++i) {
    expectContains(loaded.warnings[i], "legacy relative path");
    expectContains(loaded.warnings[i], files[i]);
  }
}

// A package lookup reports a package linked into <ws>/src under the link path. Ancestors
// are lexical, so <ws2> is an ancestor of the config directory although the
// files physically live in real_pkg.
TEST(ConfigLoader, LegacyPathsResolveThroughSymlinkedPackage) {
  const mpcc_test::TempDir tmp;
  const fs::path root(tmp.path());
  const fs::path real_config_dir = root / "real_pkg" / "config";
  writeConfigFiles(legacyTexts("src/mpc_controller/config/"), real_config_dir, real_config_dir);
  const fs::path link = root / "ws2" / "src" / "mpc_controller";
  fs::create_directories(link.parent_path());
  fs::create_directory_symlink(root / "real_pkg", link);
  ASSERT_TRUE(fs::is_symlink(link));

  const mpcc::LoadedConfig loaded =
      mpcc::loadMpccConfig((link / "config" / "config.json").string());
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::goldenConfig());
  EXPECT_EQ(loaded.warnings.size(), 4u) << joined(loaded.warnings);
  for (const std::string& warning : loaded.warnings) {
    expectContains(warning, "legacy relative path");
  }
  const std::string prefix = normal(root / "ws2") + "/";
  ASSERT_EQ(loaded.resolved_files.size(), 4u);
  for (const std::string& file : loaded.resolved_files) {
    EXPECT_EQ(file.rfind(prefix, 0), 0u) << file << " does not start with " << prefix;
  }
  EXPECT_EQ(loaded.resolved_files, subFiles(link / "config"));
}

// The directory of config.json wins over its ancestors, and the nearest
// ancestor wins over farther ones (the decoys are not even valid JSON).
TEST(ConfigLoader, NearestCandidateWins) {
  const mpcc_test::TempDir tmp;
  const fs::path root(tmp.path());
  const fs::path config_dir = root / "a" / "b" / "config";
  ConfigTexts texts = legacyTexts("");
  texts.config = replaced(texts.config, R"("cost_path":"cost.json")",
                          R"("cost_path":"shared/cost.json")");
  const std::string config_file = writeConfigFiles(texts, config_dir, config_dir);
  fs::create_directories(root / "a" / "b" / "shared");
  mpcc_test::writeTextFile((root / "a" / "b" / "shared" / "cost.json").string(), kLegacyCostJson);
  fs::create_directories(root / "shared");
  mpcc_test::writeTextFile((root / "shared" / "cost.json").string(), "decoy");
  mpcc_test::writeTextFile((root / "a" / "b" / "model.json").string(), "decoy");

  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig(config_file);
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::goldenConfig());
  ASSERT_EQ(loaded.resolved_files.size(), 4u);
  EXPECT_EQ(loaded.resolved_files[0], normal(config_dir / "model.json"));
  EXPECT_EQ(loaded.resolved_files[1], normal(root / "a" / "b" / "shared" / "cost.json"));
  ASSERT_EQ(loaded.warnings.size(), 1u) << joined(loaded.warnings);
  expectContains(loaded.warnings[0], "cost_path");
  expectContains(loaded.warnings[0], "legacy relative path 'shared/cost.json'");
}

// Every required key has its own value, so a swapped key -> field or si_index
// mapping cannot go unnoticed (the example repeats many values).
TEST(ConfigLoader, EveryKeyMapsToItsField) {
  const mpcc_test::TempDir tmp;
  ConfigTexts texts;
  texts.config =
      R"({"model_path":"model.json","cost_path":"cost.json","bounds_path":"bounds.json",)"
      R"("normalization_path":"normalization.json","n_sqp":3,"n_reset":7,"sqp_mixing":0.75,"Ts":0.05})";
  texts.model = R"({"car_l":1.25,"R_in":1.75,"R_out":0.25,"initial_velocity":0.35,"vx_zero":0.15})";
  texts.cost =
      R"({"qC":11,"qL":12,"qVs":13,"qMu":14,"qR":15,"rv":16,"rVs":17,"ra":18,"rdw":19,"rdVs":20,)"
      R"("qCNmult":21,"sc_quad_track":22})";
  texts.bounds =
      R"({"Xl":-101,"Xu":102,"Yl":-103,"Yu":104,"phil":-3.5,"phiu":3.25,"sl":-105,"su":106,)"
      R"("vl":-0.5,"vu":1.5,"deltal":-0.45,"deltau":0.55,"vsl":-0.05,"vsu":1.05,)"
      R"("al":-1.1,"au":1.2,"dDeltal":-1.3,"dDeltau":1.4,"dVsl":-2.1,"dVsu":2.2})";
  texts.normalization =
      R"({"X":1.5,"Y":2.5,"phi":4.5,"s":5.5,"v":6.5,"delta":7.5,"vs":8.5,"a":9.5,"dDelta":10.5,)"
      R"("dVs":11.5})";
  const mpcc::LoadedConfig loaded =
      mpcc::loadMpccConfig(writeConfigFiles(texts, tmp.path(), tmp.path()));
  const mpcc::MpccConfig& c = loaded.config;
  EXPECT_TRUE(loaded.warnings.empty()) << joined(loaded.warnings);

  EXPECT_EQ(c.solver.n_sqp, 3);
  EXPECT_EQ(c.solver.n_reset, 7);
  EXPECT_EQ(c.solver.sqp_mixing, 0.75);
  EXPECT_EQ(c.solver.Ts, 0.05);

  EXPECT_EQ(c.model.car_l, 1.25);
  EXPECT_EQ(c.model.r_in, 1.75);
  EXPECT_EQ(c.model.r_out, 0.25);
  EXPECT_EQ(c.model.initial_velocity, 0.35);
  EXPECT_EQ(c.model.vx_zero, 0.15);

  EXPECT_EQ(c.cost.q_c, 11);
  EXPECT_EQ(c.cost.q_l, 12);
  EXPECT_EQ(c.cost.q_vs, 13);
  EXPECT_EQ(c.cost.q_mu, 14);
  EXPECT_EQ(c.cost.q_r, 15);
  EXPECT_EQ(c.cost.r_v, 16);
  EXPECT_EQ(c.cost.r_vs, 17);
  EXPECT_EQ(c.cost.r_a, 18);
  EXPECT_EQ(c.cost.r_dw, 19);
  EXPECT_EQ(c.cost.r_dVs, 20);
  EXPECT_EQ(c.cost.q_c_N_mult, 21);
  EXPECT_EQ(c.cost.sc_quad_track, 22);

  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.X), -101);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.X), 102);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.Y), -103);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.Y), 104);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.phi), -3.5);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.phi), 3.25);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.s), -105);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.s), 106);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.v), -0.5);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.v), 1.5);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.delta), -0.45);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.delta), 0.55);
  EXPECT_EQ(c.bounds.x_lower(mpcc::si_index.vs), -0.05);
  EXPECT_EQ(c.bounds.x_upper(mpcc::si_index.vs), 1.05);
  EXPECT_EQ(c.bounds.u_lower(mpcc::si_index.a), -1.1);
  EXPECT_EQ(c.bounds.u_upper(mpcc::si_index.a), 1.2);
  EXPECT_EQ(c.bounds.u_lower(mpcc::si_index.dDelta), -1.3);
  EXPECT_EQ(c.bounds.u_upper(mpcc::si_index.dDelta), 1.4);
  EXPECT_EQ(c.bounds.u_lower(mpcc::si_index.dVs), -2.1);
  EXPECT_EQ(c.bounds.u_upper(mpcc::si_index.dVs), 2.2);

  EXPECT_EQ(c.normalization.x(mpcc::si_index.X), 1.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.Y), 2.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.phi), 4.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.s), 5.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.v), 6.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.delta), 7.5);
  EXPECT_EQ(c.normalization.x(mpcc::si_index.vs), 8.5);
  EXPECT_EQ(c.normalization.u(mpcc::si_index.a), 9.5);
  EXPECT_EQ(c.normalization.u(mpcc::si_index.dDelta), 10.5);
  EXPECT_EQ(c.normalization.u(mpcc::si_index.dVs), 11.5);
}

TEST(ConfigLoader, AbsoluteSubFilePathsAreUsedAsIs) {
  const mpcc_test::TempDir config_tmp;
  const mpcc_test::TempDir sub_tmp;
  const fs::path sub_dir(sub_tmp.path());
  const std::string config_file =
      writeConfigFiles(legacyTexts(sub_dir.string() + "/"), config_tmp.path(), sub_dir);

  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig(config_file);
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::goldenConfig());
  EXPECT_TRUE(loaded.warnings.empty()) << joined(loaded.warnings);
  EXPECT_EQ(loaded.resolved_files, subFiles(sub_dir));
}

TEST(ConfigLoader, MissingAbsoluteSubFileIsAnError) {
  const mpcc_test::TempDir config_tmp;
  const mpcc_test::TempDir sub_tmp;
  const std::string sub_dir = sub_tmp.path() + "/";
  ConfigTexts texts = legacyTexts(sub_dir);
  texts.config = replaced(texts.config, sub_dir + "cost.json", sub_dir + "missing_cost.json");
  const std::string message = loadError(writeConfigFiles(texts, config_tmp.path(), sub_dir));
  expectContains(message, "cost_path");
  expectContains(message, "'" + sub_dir + "missing_cost.json'");
}

TEST(ConfigLoader, ConfigFilePathIsNormalized) {
  const mpcc_test::TempDir tmp;
  const std::string config_file = writeConfigFiles(legacyTexts(""), tmp.path(), tmp.path());
  fs::create_directories(fs::path(tmp.path()) / "sub");
  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig(tmp.path() + "/sub/../config.json");
  EXPECT_EQ(loaded.config_file, normal(config_file));
  EXPECT_TRUE(loaded.warnings.empty()) << joined(loaded.warnings);
  EXPECT_EQ(loaded.resolved_files, subFiles(tmp.path()));
}

TEST(ConfigLoader, RelativeConfigFileIsRejected) {
  const std::string message = loadError("config/config.json");
  expectContains(message, "absolute");
  expectContains(message, "config/config.json");
}

TEST(ConfigLoader, ResolveConfigFilePath) {
  EXPECT_EQ(mpcc::resolveConfigFilePath("/a/b/../c.json", "/ignored"), "/a/c.json");
  EXPECT_EQ(mpcc::resolveConfigFilePath("cfg/x.json", "/pkg"), "/pkg/cfg/x.json");
  EXPECT_EQ(mpcc::resolveConfigFilePath("./cfg/../x.json", "/pkg/"), "/pkg/x.json");
  EXPECT_THROW(mpcc::resolveConfigFilePath("", "/pkg"), mpcc::ConfigError);
}

// The loader returns its warnings and prints nothing itself.
TEST(ConfigLoader, LoaderIsSilent) {
  const mpcc_test::TempDir tmp;
  const fs::path config_dir = fs::path(tmp.path()) / "ws" / "src" / "mpc_controller" / "config";
  const std::string config_file =
      writeConfigFiles(legacyTexts("src/mpc_controller/config/"), config_dir, config_dir);
  std::size_t warning_count = 0;

  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  try {
    warning_count = mpcc::loadMpccConfig(config_file).warnings.size();
  } catch (const mpcc::ConfigError&) {
  }
  const std::string error_output = testing::internal::GetCapturedStderr();
  const std::string output = testing::internal::GetCapturedStdout();

  EXPECT_EQ(warning_count, 4u);
  EXPECT_EQ(output, "");
  EXPECT_EQ(error_output, "");
}

// P22: integer keys keep the truncating conversion of the original code.
TEST(ConfigLoader, IntegerKeysTruncate) {
  const mpcc_test::TempDir tmp;
  ConfigTexts texts = legacyTexts("");
  texts.config = replaced(texts.config, R"("n_sqp":2)", R"("n_sqp":2.7)");
  const mpcc::LoadedConfig loaded =
      mpcc::loadMpccConfig(writeConfigFiles(texts, tmp.path(), tmp.path()));
  EXPECT_EQ(loaded.config.solver.n_sqp, 2);
}

// Like the original `stream >> json`, only the first JSON value of a file is
// read and anything after it is ignored, now with a warning per file. Trailing
// whitespace is not reported.
TEST(ConfigLoader, ContentAfterFirstJsonValueIsIgnored) {
  const mpcc_test::TempDir tmp;
  ConfigTexts texts = legacyTexts("");
  texts.config += "\n}\n";
  texts.cost += " notes: qC was 20 before";
  texts.bounds += "\n" + replaced(kLegacyBoundsJson, R"("vl":0,)", R"("vl":0.5,)");
  texts.normalization += "\n\n \t\r\n";
  const std::string config_file = writeConfigFiles(texts, tmp.path(), tmp.path());

  const mpcc::LoadedConfig loaded = mpcc::loadMpccConfig(config_file);
  mpcc_test::expectConfigEq(loaded.config, mpcc_test::goldenConfig());
  const std::vector<std::string> files = {normal(config_file), normal(fs::path(tmp.path()) / "cost.json"),
                                          normal(fs::path(tmp.path()) / "bounds.json")};
  ASSERT_EQ(loaded.warnings.size(), files.size()) << joined(loaded.warnings);
  for (std::size_t i = 0; i < files.size(); ++i) {
    EXPECT_EQ(loaded.warnings[i], files[i] + ": content after the first JSON value is ignored");
  }
}

// ---------------------------------------------------------------------------
// ConfigError messages name the file and the key

/// Legacy files with "<name>.json" entries in a temporary directory; a test
/// modifies texts_ and calls write().
class ConfigErrors : public ::testing::Test {
 protected:
  ConfigErrors() : texts_(legacyTexts("")) {}

  std::string write() { return writeConfigFiles(texts_, tmp_.path(), tmp_.path()); }
  std::string file(const std::string& name) const { return normal(fs::path(tmp_.path()) / name); }

  mpcc_test::TempDir tmp_;
  ConfigTexts texts_;
};

TEST_F(ConfigErrors, MissingConfigFile) {
  const std::string missing = file("nonexistent.json");
  const std::string message = loadError(missing);
  expectContains(message, missing);
  expectContains(message, "cannot open file");
  expectContains(message, std::make_error_code(std::errc::no_such_file_or_directory).message());
}

// A failed file system query other than "does not exist" keeps its reason. A
// symbolic link to itself makes every path below it fail with ELOOP (as root,
// a permission problem cannot be provoked).
TEST_F(ConfigErrors, FileSystemErrorReasonIsReported) {
  // Named after the unique temporary directory, so no ancestor has such an entry.
  const std::string loop_name = "loop_" + fs::path(tmp_.path()).filename().string();
  const fs::path loop = fs::path(tmp_.path()) / loop_name;
  fs::create_symlink(loop, loop);
  const std::string reason =
      std::make_error_code(std::errc::too_many_symbolic_link_levels).message();

  const std::string config_in_loop = normal(loop / "config.json");
  const std::string config_message = loadError(config_in_loop);
  expectContains(config_message, config_in_loop + ": cannot open file");
  expectContains(config_message, "(" + reason + ")");

  texts_.config = replaced(texts_.config, R"("model_path":"model.json")",
                           R"("model_path":")" + loop_name + R"(/model.json")");
  const std::string message = loadError(write());
  expectContains(message, "'" + normal(loop / "model.json") + "' (" + reason + ")");
  // Candidates in the ancestors simply do not exist and carry no reason.
  EXPECT_EQ(message.find(std::make_error_code(std::errc::no_such_file_or_directory).message()),
            std::string::npos)
      << message;
}

TEST_F(ConfigErrors, MissingSubFileListsEveryCandidate) {
  // The name contains the unique temporary directory name, so no ancestor of
  // the configuration directory can hold such a file by accident.
  const std::string entry = "missing_" + fs::path(tmp_.path()).filename().string() + ".json";
  texts_.config = replaced(texts_.config, R"("model_path":"model.json")",
                           R"("model_path":")" + entry + R"(")");
  const fs::path config_dir = fs::path(tmp_.path()) / "a" / "b";
  const std::string config_file = writeConfigFiles(texts_, config_dir, config_dir);

  const std::string message = loadError(config_file);
  expectContains(message, config_file);
  expectContains(message, "model_path");
  expectContains(message, "'" + entry + "'");

  // The configuration directory, then every ancestor up to the root, nearest first.
  std::vector<std::string> candidates;
  for (fs::path dir = config_dir;; dir = dir.parent_path()) {
    candidates.push_back(normal(dir / entry));
    if (dir == dir.parent_path()) {
      break;
    }
  }
  ASSERT_GE(candidates.size(), 4u);
  EXPECT_EQ(candidates.back(), "/" + entry);
  std::size_t previous = 0;
  for (const std::string& candidate : candidates) {
    const std::size_t position = message.find("'" + candidate + "'");
    ASSERT_NE(position, std::string::npos) << candidate << " is missing in\n" << message;
    EXPECT_GT(position, previous) << candidate << " is out of order in\n" << message;
    previous = position;
  }
}

TEST_F(ConfigErrors, InvalidJson) {
  texts_.config = R"({"n_sqp": 2,)";
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "invalid JSON");
}

TEST_F(ConfigErrors, TopLevelValueMustBeAnObject) {
  texts_.cost = "[1, 2]";
  const std::string message = loadError(write());
  expectContains(message, file("cost.json"));
  expectContains(message, "top-level JSON value must be an object");
}

TEST_F(ConfigErrors, MissingKey) {
  texts_.cost = replaced(texts_.cost, R"("qL":100,)", "");
  const std::string message = loadError(write());
  expectContains(message, file("cost.json"));
  expectContains(message, "missing required key 'qL'");
}

TEST_F(ConfigErrors, NonNumberForNumber) {
  for (const char* value : {R"("0.05")", "true", "null"}) {
    SCOPED_TRACE(value);
    texts_.config = replaced(legacyConfigJson(""), R"("Ts":0.05)", std::string(R"("Ts":)") + value);
    const std::string message = loadError(write());
    expectContains(message, file("config.json"));
    expectContains(message, "key 'Ts' must be a number");
  }
}

TEST_F(ConfigErrors, BooleanForNumberInSubFile) {
  texts_.cost = replaced(texts_.cost, R"("qC":10,)", R"("qC":true,)");
  const std::string message = loadError(write());
  expectContains(message, file("cost.json"));
  expectContains(message, "key 'qC' must be a number");
}

TEST_F(ConfigErrors, NumberForPath) {
  texts_.config = replaced(texts_.config, R"("model_path":"model.json")", R"("model_path":5)");
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "key 'model_path' must be a string");
}

TEST_F(ConfigErrors, EmptyPath) {
  texts_.config = replaced(texts_.config, R"("cost_path":"cost.json")", R"("cost_path":"")");
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "key 'cost_path' must not be empty");
}

TEST_F(ConfigErrors, TsMustBePositive) {
  texts_.config = replaced(texts_.config, R"("Ts":0.05)", R"("Ts":0)");
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "'Ts' must be > 0");
}

TEST_F(ConfigErrors, NSqpMustBeAtLeastOne) {
  texts_.config = replaced(texts_.config, R"("n_sqp":2)", R"("n_sqp":0)");
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "'n_sqp' must be >= 1");
}

TEST_F(ConfigErrors, IntegerOutOfRange) {
  texts_.config = replaced(texts_.config, R"("n_sqp":2)", R"("n_sqp":1e10)");
  const std::string message = loadError(write());
  expectContains(message, file("config.json"));
  expectContains(message, "key 'n_sqp'");
  expectContains(message, "outside the int range");
}

TEST_F(ConfigErrors, ZeroNormalizationFactor) {
  texts_.normalization = replaced(texts_.normalization, R"("delta":0.5)", R"("delta":0)");
  const std::string message = loadError(write());
  expectContains(message, file("normalization.json"));
  expectContains(message, "'delta' must not be 0");
}

TEST_F(ConfigErrors, LowerBoundAboveUpperBound) {
  texts_.bounds = replaced(texts_.bounds, R"("vl":0,)", R"("vl":2,)");
  const std::string message = loadError(write());
  expectContains(message, file("bounds.json"));
  expectContains(message, "'vl' (2) > 'vu' (1)");
}

// ---------------------------------------------------------------------------
// validateMpccConfig

TEST(ValidateConfig, NonFiniteValuesAreErrors) {
  mpcc::MpccConfig config = mpcc_test::goldenConfig();
  config.cost.q_c = std::numeric_limits<double>::quiet_NaN();
  expectContains(validateError(config), "cost: 'qC' must be finite");

  config = mpcc_test::goldenConfig();
  config.bounds.x_upper(mpcc::si_index.vs) = std::numeric_limits<double>::infinity();
  expectContains(validateError(config), "bounds: 'vsu' must be finite");

  config = mpcc_test::goldenConfig();
  config.normalization.u(mpcc::si_index.dDelta) = std::numeric_limits<double>::quiet_NaN();
  expectContains(validateError(config), "normalization: 'dDelta' must be finite");
}

TEST(ValidateConfig, RangeErrors) {
  mpcc::MpccConfig config = mpcc_test::goldenConfig();
  config.solver.n_reset = -1;
  expectContains(validateError(config), "config: 'n_reset' must be >= 0");

  config = mpcc_test::goldenConfig();
  config.model.car_l = 0;
  expectContains(validateError(config), "model: 'car_l' must be > 0");

  config = mpcc_test::goldenConfig();
  config.bounds.u_lower(mpcc::si_index.dVs) = 3;
  expectContains(validateError(config), "bounds: 'dVsl' (3) > 'dVsu' (2)");

  config = mpcc_test::goldenConfig();
  config.solver.Ts = 1e7;
  expectContains(validateError(config), "config: Ts too large");
}

TEST(ValidateConfig, ShippedConfigurationsHaveNoWarnings) {
  EXPECT_TRUE(mpcc::validateMpccConfig(mpcc_test::goldenConfig()).empty());
  EXPECT_TRUE(mpcc::validateMpccConfig(mpcc_test::exampleConfig()).empty());
  EXPECT_TRUE(mpcc::validateMpccConfig(mpcc_test::unitTestConfig()).empty());
}

TEST(ValidateConfig, SqpMixingOutsideUnitIntervalWarns) {
  for (const double mixing : {1.5, 0.0, -0.2}) {
    SCOPED_TRACE(mixing);
    mpcc::MpccConfig config = mpcc_test::goldenConfig();
    config.solver.sqp_mixing = mixing;
    const std::vector<std::string> warnings = mpcc::validateMpccConfig(config);
    ASSERT_EQ(warnings.size(), 1u) << joined(warnings);
    expectContains(warnings[0], "config: 'sqp_mixing'");
  }
  mpcc::MpccConfig config = mpcc_test::goldenConfig();
  config.solver.sqp_mixing = 1.0;
  EXPECT_TRUE(mpcc::validateMpccConfig(config).empty());
}

// L1b/P7: the warning uses the integrator's truncated step count, so floating
// point truncation (0.051 / 0.001 = 50.99...) is reported as well.
TEST(ValidateConfig, TsNotAMultipleOfOneMillisecondWarns) {
  struct TsCase {
    double ts;
    const char* covered;
  };
  for (const TsCase& ts_case : {TsCase{0.0125, "covers 12 ms (12 RK4 steps of 1 ms)"},
                                TsCase{0.051, "covers 50 ms (50 RK4 steps of 1 ms)"},
                                TsCase{0.043, "covers 42 ms (42 RK4 steps of 1 ms)"}}) {
    SCOPED_TRACE(ts_case.ts);
    mpcc::MpccConfig config = mpcc_test::goldenConfig();
    config.solver.Ts = ts_case.ts;
    const std::vector<std::string> warnings = mpcc::validateMpccConfig(config);
    ASSERT_EQ(warnings.size(), 1u) << joined(warnings);
    expectContains(warnings[0], "config: 'Ts'");
    expectContains(warnings[0], ts_case.covered);
  }
  for (const double ts : {0.05, 0.02, 0.1}) {
    SCOPED_TRACE(ts);
    mpcc::MpccConfig config = mpcc_test::goldenConfig();
    config.solver.Ts = ts;
    EXPECT_TRUE(mpcc::validateMpccConfig(config).empty());
  }
}

// P6: a bound pair reaches the QP only if both sides are finite after
// normalization; a pair with exactly one finite side is reported.
TEST(ValidateConfig, OneSidedBoundPairWarns) {
  mpcc::MpccConfig config = mpcc_test::unitTestConfig();
  config.bounds.x_upper(mpcc::si_index.v) = 1e5;
  std::vector<std::string> warnings = mpcc::validateMpccConfig(config);
  ASSERT_EQ(warnings.size(), 1u) << joined(warnings);
  expectContains(warnings[0], "bounds: bounds 'vl'/'vu': only one side is finite");

  config = mpcc_test::unitTestConfig();
  config.bounds.u_lower(mpcc::si_index.a) = -1e5;
  warnings = mpcc::validateMpccConfig(config);
  ASSERT_EQ(warnings.size(), 1u) << joined(warnings);
  expectContains(warnings[0], "bounds 'al'/'au'");

  config = mpcc_test::unitTestConfig();
  config.bounds.x_upper(mpcc::si_index.X) = 5e4;
  warnings = mpcc::validateMpccConfig(config);
  ASSERT_EQ(warnings.size(), 1u) << joined(warnings);
  expectContains(warnings[0], "bounds 'Xl'/'Xu'");
}

// Normalization decides finiteness: with factor 2, +-1e5 becomes +-5e4 and the
// pair is enforced on both sides, so there is nothing to report.
TEST(ValidateConfig, ScaledBoundsWithBothSidesFiniteDoNotWarn) {
  mpcc::MpccConfig config = mpcc_test::unitTestConfig();
  config.normalization.x(mpcc::si_index.X) = 2;
  EXPECT_TRUE(mpcc::validateMpccConfig(config).empty());
}

}  // namespace
