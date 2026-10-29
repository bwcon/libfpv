// libfpv - the model list: sorting, categories and tags in the quad JSON,
// the EdgeTX backup reader. Pure logic, without the library.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "config/edgetx.h"
#include "config/preset.h"
#include "nlohmann/json.hpp"

// the zlib decoder the EdgeTX reader uses (libfpv builds it in osd.cpp)
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#include "stb/stb_image.h"

namespace fs = std::filesystem;
using namespace fpv;

static int g_checks = 0, g_failures = 0;
#define CHECK(cond, ...)                                                    \
    do {                                                                    \
        g_checks++;                                                         \
        if (!(cond)) {                                                      \
            g_failures++;                                                   \
            std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
            std::printf(__VA_ARGS__);                                       \
            std::printf("\n");                                              \
        }                                                                   \
    } while (0)

static std::string join(const std::vector<std::string> &v) {
    std::string s;
    for (auto &x : v) s += (s.empty() ? "" : "|") + x;
    return s;
}

static void testSort() {
    std::vector<DronePreset> v(4);
    v[0].name = "propEater";
    v[1].name = "Cinewhoop Zeta";
    v[2].name = "betaFPV Air65";
    v[3].name = "Betafpv air65";  // same name, any case: by file name
    v[2].fileName = "z";
    v[3].fileName = "a";
    sortPresets(v);
    CHECK(v[0].fileName == "a" && v[1].fileName == "z", "case ties by file name: %s %s", v[0].fileName.c_str(),
          v[1].fileName.c_str());
    CHECK(v[2].name == "Cinewhoop Zeta" && v[3].name == "propEater", "ignores case: %s, %s", v[2].name.c_str(),
          v[3].name.c_str());

    std::vector<std::string> errors;
    std::vector<DronePreset> shipped = loadPresetDirectory(LIBFPV_ASSETS_DIR "/presets", errors);
    CHECK(shipped.size() >= 5 && errors.empty(), "%zu shipped presets, %zu errors", shipped.size(), errors.size());
    for (size_t i = 1; i < shipped.size(); i++) {
        std::string a = shipped[i - 1].name, b = shipped[i].name;
        for (char &c : a) c = (char)tolower((unsigned char)c);
        for (char &c : b) c = (char)tolower((unsigned char)c);
        CHECK(a <= b, "shipped list sorted: \"%s\" before \"%s\"", shipped[i - 1].name.c_str(), shipped[i].name.c_str());
    }
}

static void testLabels(const fs::path &dir) {
    CHECK(join(splitTags(" stock, tuned,,stock , racing ")) == "stock|tuned|racing", "%s",
          join(splitTags(" stock, tuned,,stock , racing ")).c_str());
    std::string err;
    // an old preset has neither field
    DronePreset p = loadPresetFile((dir / "quad" / "freestyler-5.json").string());
    CHECK(p.category.empty() && p.tags.empty(), "no labels in a shipped preset");
    CHECK(savePresetLabels(dir.string(), "freestyler-5", "5 inch", {"stock", "racing"}, err), "%s", err.c_str());
    DronePreset q = loadPresetFile((dir / "quad" / "freestyler-5.json").string());
    CHECK(q.category == "5 inch" && join(q.tags) == "stock|racing", "round trip: %s / %s", q.category.c_str(),
          join(q.tags).c_str());
    CHECK(q.name == p.name && q.physics.quadMass == p.physics.quadMass && q.physics.motorKV[2] == p.physics.motorKV[2],
          "other fields kept");

    // an upgrade rewrites the shipped file and keeps the player's labels
    std::ifstream f(LIBFPV_ASSETS_DIR "/presets/quad/freestyler-5.json", std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    std::string kept = keepPresetLabels(dir / "quad" / "freestyler-5.json", ss.str());
    nlohmann::json k = nlohmann::json::parse(kept);
    CHECK(k.value("category", "") == "5 inch" && k["tags"].size() == 2, "labels kept over an upgrade");
    CHECK(keepPresetLabels(dir / "quad" / "propeater-5.json", ss.str()) == ss.str(), "no labels: shipped as is");

    CHECK(savePresetLabels(dir.string(), "freestyler-5", "", {}, err), "%s", err.c_str());
    nlohmann::json cleared = nlohmann::json::parse(std::ifstream(dir / "quad" / "freestyler-5.json"));
    CHECK(!cleared.contains("category") && !cleared.contains("tags"), "empty labels remove the keys");
    CHECK(!savePresetLabels(dir.string(), "no-such-quad", "x", {}, err) && !err.empty(), "missing file reported");

    // a model made from another, with its tune
    std::string made = clonePreset(dir.string(), "betafpv-air65-ii", "Night Hawk 3", "Whoops",
                                   {"tuned"}, "From EdgeTX", err);
    CHECK(made == "night-hawk-3", "file name %s (%s)", made.c_str(), err.c_str());
    DronePreset c = loadPresetFile((dir / "quad" / (made + ".json")).string());
    DronePreset base = loadPresetFile((dir / "quad" / "betafpv-air65-ii.json").string());
    CHECK(c.name == "Night Hawk 3" && c.fileName == made && c.description == "From EdgeTX", "%s",
          c.name.c_str());
    CHECK(c.category == "Whoops" && join(c.tags) == "tuned", "clone labels %s %s", c.category.c_str(),
          join(c.tags).c_str());
    CHECK(c.physics.quadMass == base.physics.quadMass && !c.betaflightDiff.empty() &&
              c.betaflightDiff == base.betaflightDiff,
          "physics and Betaflight tune copied");
    nlohmann::json cj = nlohmann::json::parse(std::ifstream(dir / "quad" / (made + ".json")));
    CHECK(!cj.contains("buildIn"), "a player's model");
    std::string again = clonePreset(dir.string(), "betafpv-air65-ii", "Night Hawk 3", "", {}, "", err);
    CHECK(again == made + "-2", "second copy gets its own file: %s", again.c_str());
    CHECK(clonePreset(dir.string(), "no-such-base", "X", "", {}, "", err).empty(), "missing base reported");
}

static void testYaml() {
    auto kv = yamlScalars("a: 1\nb:\n  c: \"x: \\\"y\\\"\"\n  d:\n    e: 'it''s'\nf: 2\nlist:\n  - k: v\n    l: w\n");
    std::string flat;
    for (auto &p : kv) flat += p.first + "=" + p.second + ";";
    CHECK(flat == "a=1;b/c=x: \"y\";b/d/e=it's;f=2;list/k=v;list/l=w;", "%s", flat.c_str());
}

static void checkBackup(const std::string &path, const char *what) {
    std::string err;
    std::vector<EdgeTxModel> m = readEdgeTxBackup(path, err);
    CHECK(m.size() == 3, "%s: %zu models (%s)", what, m.size(), err.c_str());
    if (m.size() != 3) return;
    CHECK(m[0].file == "model1.yml" && m[1].file == "model2.yml" && m[2].file == "model10.yml",
          "%s: in file order %s %s %s", what, m[0].file.c_str(), m[1].file.c_str(), m[2].file.c_str());
    CHECK(m[0].name == "Air65" && join(m[0].labels) == "Whoops|Indoor", "%s: %s %s", what, m[0].name.c_str(),
          join(m[0].labels).c_str());
    CHECK(m[1].name == "Samurai \"5\"" && join(m[1].labels) == "Freestyle, 5 inch|racing|a/b",
          "%s: escapes %s %s", what, m[1].name.c_str(), join(m[1].labels).c_str());
    CHECK(m[2].name == "Wing" && join(m[2].labels) == "Fixed wing", "%s: labels.yml fallback %s",
          what, join(m[2].labels).c_str());
}

static void testEdgeTx() {
    checkBackup(LIBFPV_FIXTURES_DIR "/edgetx", "SD card folder");
    checkBackup(LIBFPV_FIXTURES_DIR "/edgetx/MODELS", "MODELS folder");
    checkBackup(LIBFPV_FIXTURES_DIR "/edgetx-backup.etx", ".etx");
    std::string err;
    CHECK(readEdgeTxBackup(LIBFPV_FIXTURES_DIR "/none.etx", err).empty() && !err.empty(), "missing file");
    err.clear();
    CHECK(readEdgeTxBackup(LIBFPV_FIXTURES_DIR "/edgetx/RADIO/radio.yml", err).empty() && err == "not a zip file",
          "not a zip: %s", err.c_str());
    err.clear();
    CHECK(readEdgeTxBackup(LIBFPV_FIXTURES_DIR "/edgetx/RADIO", err).empty() && !err.empty(), "no models: %s",
          err.c_str());
}

int main() {
    fs::path dir = fs::temp_directory_path() / "libfpv-model-tests";
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::copy(LIBFPV_ASSETS_DIR "/presets", dir, fs::copy_options::recursive, ec);
    testSort();
    testLabels(dir);
    testYaml();
    testEdgeTx();
    fs::remove_all(dir, ec);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
