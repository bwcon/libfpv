// libfpv - reads the model list of an EdgeTX radio backup (names and labels).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace fpv {

struct EdgeTxModel {
    std::string file;                 // "model3.yml"
    std::string name;                 // header.name
    std::vector<std::string> labels;  // header.labels, in the radio's order
};

// `path` is an EdgeTX SD card backup: a folder holding MODELS/model*.yml (or
// the MODELS folder itself), or an .etx / .zip file of one. Models come in
// file order (model1, model2, ... model10). Empty with `error` on failure.
std::vector<EdgeTxModel> readEdgeTxBackup(const std::string &path, std::string &error);

// The pieces, for tests.
// Scalar values of a YAML block-mapping document, keyed by "a/b/c". Only the
// subset EdgeTX writes: indented maps, "- " list items, quoted strings.
std::vector<std::pair<std::string, std::string>> yamlScalars(const std::string &text);
// The files of a zip archive (stored or deflated entries only).
bool readZip(const std::string &data, std::vector<std::pair<std::string, std::string>> &files, std::string &error);

}  // namespace fpv
