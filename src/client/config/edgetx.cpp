// libfpv - reads the model list of an EdgeTX radio backup.
//
// EdgeTX (2.6+) keeps one MODELS/modelN.yml per model. Its "header" holds the
// name and, since 2.8, the labels as one comma-separated string (EdgeTX
// writes a comma inside a label as "/c" and a slash as "//"). MODELS/labels.yml
// caches the same per model (EdgeTX radio/src/storage/modelslist.cpp). A
// Companion backup (.etx) is a zip of the SD card's RADIO and MODELS folders.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "config/edgetx.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>

#include "stb/stb_image.h"  // stbi_zlib_decode_noheader_buffer (implemented in osd.cpp)
#include "util/fs.h"

namespace fpv {

namespace fs = std::filesystem;

static std::string trim(const std::string &s) {
    size_t a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

// "quoted \"text\"" or 'it''s' or plain
static std::string unquote(const std::string &v) {
    if (v.size() >= 2 && v[0] == '\'' && v.back() == '\'') {
        std::string out;
        for (size_t i = 1; i + 1 < v.size(); i++) {
            out += v[i];
            if (v[i] == '\'' && v[i + 1] == '\'') i++;
        }
        return out;
    }
    if (v.empty() || v[0] != '"') return v;
    std::string out;
    for (size_t i = 1; i < v.size() && v[i] != '"'; i++) {
        if (v[i] == '\\' && i + 1 < v.size()) {
            char c = v[++i];
            out += c == 'n' ? '\n' : c == 't' ? '\t' : c;
        } else {
            out += v[i];
        }
    }
    return out;
}

std::vector<std::pair<std::string, std::string>> yamlScalars(const std::string &text) {
    std::vector<std::pair<std::string, std::string>> out;
    std::vector<std::pair<size_t, std::string>> stack;  // (indent, key) of the open maps
    size_t pos = 0;
    while (pos < text.size()) {
        size_t end = text.find('\n', pos);
        if (end == std::string::npos) end = text.size();
        std::string line = text.substr(pos, end - pos);
        pos = end + 1;
        size_t indent = line.find_first_not_of(' ');
        if (indent == std::string::npos) continue;
        std::string content = trim(line.substr(indent));
        if (content.empty() || content[0] == '#' || content == "---") continue;
        // a list item is read as a map entry one level deeper
        if (content.rfind("- ", 0) == 0) {
            content = trim(content.substr(2));
            indent += 2;
        }
        size_t colon;
        std::string key;
        if (content[0] == '"' || content[0] == '\'') {
            size_t q = content.find(content[0], 1);
            if (q == std::string::npos || q + 1 >= content.size() || content[q + 1] != ':') continue;
            key = unquote(content.substr(0, q + 1));
            colon = q + 1;
        } else {
            colon = content.find(':');
            while (colon != std::string::npos && colon + 1 < content.size() && content[colon + 1] != ' ')
                colon = content.find(':', colon + 1);
            if (colon == std::string::npos) continue;
            key = trim(content.substr(0, colon));
        }
        std::string value = trim(content.substr(colon + 1));
        while (!stack.empty() && stack.back().first >= indent) stack.pop_back();
        std::string path;
        for (auto &s : stack) path += s.second + "/";
        path += key;
        if (value.empty()) stack.push_back({indent, key});
        else out.push_back({path, unquote(value)});
    }
    return out;
}

static uint32_t le16(const std::string &d, size_t at) {
    return (uint8_t)d[at] | (uint8_t)d[at + 1] << 8;
}
static uint32_t le32(const std::string &d, size_t at) {
    return le16(d, at) | le16(d, at + 2) << 16;
}

static bool readZipFiltered(const std::string &d, std::vector<std::pair<std::string, std::string>> &files,
                            std::string &error, const std::function<bool(const std::string &)> &want) {
    // the end-of-central-directory record, after which only a comment follows
    size_t eocd = std::string::npos;
    size_t lowest = d.size() > 22 + 0xffff ? d.size() - 22 - 0xffff : 0;
    for (size_t i = d.size() >= 22 ? d.size() - 21 : 0; i-- > lowest;) {
        if (le32(d, i) == 0x06054b50) {
            eocd = i;
            break;
        }
    }
    if (eocd == std::string::npos) {
        error = "not a zip file";
        return false;
    }
    uint32_t count = le16(d, eocd + 10);
    size_t at = le32(d, eocd + 16);
    for (uint32_t n = 0; n < count; n++) {
        if (at + 46 > d.size() || le32(d, at) != 0x02014b50) {
            error = "damaged zip directory";
            return false;
        }
        uint32_t flags = le16(d, at + 8), method = le16(d, at + 10);
        uint32_t packed = le32(d, at + 20), size = le32(d, at + 24);
        uint32_t nameLen = le16(d, at + 28), extraLen = le16(d, at + 30), commentLen = le16(d, at + 32);
        size_t local = le32(d, at + 42);
        if (at + 46 + nameLen > d.size()) {
            error = "damaged zip directory";
            return false;
        }
        std::string name = d.substr(at + 46, nameLen);
        at += 46 + nameLen + extraLen + commentLen;
        // ponytail: no ZIP64 or encryption, EdgeTX backups are small and plain
        if (!want(name) || (flags & 1) || size > (16u << 20) || local + 30 > d.size() ||
            le32(d, local) != 0x04034b50)
            continue;
        size_t data = local + 30 + le16(d, local + 26) + le16(d, local + 28);
        if (data + packed > d.size()) continue;
        std::string content;
        if (method == 0) {
            content = d.substr(data, packed);
        } else if (method == 8) {
            content.resize(size);
            int got = stbi_zlib_decode_noheader_buffer(size ? &content[0] : nullptr, (int)size, d.data() + data,
                                                       (int)packed);
            if (got != (int)size) continue;
        } else {
            continue;
        }
        files.push_back({name, std::move(content)});
    }
    return true;
}

bool readZip(const std::string &data, std::vector<std::pair<std::string, std::string>> &files, std::string &error) {
    return readZipFiltered(data, files, error, [](const std::string &) { return true; });
}

static std::string lower(std::string s) {
    for (char &c : s) c = (char)tolower((unsigned char)c);
    return s;
}

static std::string baseName(const std::string &path) {
    size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

// modelN.yml -> N, otherwise -1
static long modelNumber(const std::string &file) {
    std::string f = lower(file);
    if (f.size() <= 9 || f.rfind("model", 0) != 0 || f.compare(f.size() - 4, 4, ".yml") != 0) return -1;
    std::string digits = f.substr(5, f.size() - 9);
    if (digits.find_first_not_of("0123456789") != std::string::npos) return -1;
    return std::strtol(digits.c_str(), nullptr, 10);
}

static bool wanted(const std::string &path) {
    std::string b = baseName(path);
    return modelNumber(b) >= 0 || lower(b) == "labels.yml";
}

static std::vector<std::string> splitLabels(const std::string &csv) {
    std::vector<std::string> out;
    std::string cur;
    for (size_t i = 0; i <= csv.size(); i++) {
        if (i == csv.size() || csv[i] == ',') {
            cur = trim(cur);
            if (!cur.empty()) out.push_back(cur);
            cur.clear();
        } else if (csv[i] == '/' && i + 1 < csv.size() && (csv[i + 1] == 'c' || csv[i + 1] == '/')) {
            cur += csv[++i] == 'c' ? ',' : '/';
        } else {
            cur += csv[i];
        }
    }
    return out;
}

std::vector<EdgeTxModel> readEdgeTxBackup(const std::string &path, std::string &error) {
    std::vector<std::pair<std::string, std::string>> files;  // base name, content
    fs::path p = pathFromUtf8(path);
    std::error_code ec;
    if (fs::is_directory(p, ec)) {
        fs::path models = p / "MODELS";
        if (!fs::is_directory(models, ec)) models = p / "models";
        if (!fs::is_directory(models, ec)) models = p;
        for (auto &e : fs::directory_iterator(models, ec)) {
            std::string name = pathToUtf8(e.path().filename()), content;
            if (wanted(name) && readTextFile(e.path(), content)) files.push_back({name, content});
        }
    } else {
        std::string data;
        if (!readTextFile(p, data)) {
            error = "cannot open " + path;
            return {};
        }
        if (!readZipFiltered(data, files, error, wanted)) return {};
        for (auto &f : files) f.first = baseName(f.first);
    }

    // labels.yml: Models/<file>/name and labels, for model files without a header
    std::vector<std::pair<std::string, std::string>> cache;
    for (auto &f : files)
        if (lower(f.first) == "labels.yml") cache = yamlScalars(f.second);
    auto cached = [&](const std::string &file, const char *field) {
        for (auto &kv : cache)
            if (kv.first == "Models/" + file + "/" + field) return kv.second;
        return std::string();
    };

    std::vector<EdgeTxModel> out;
    for (auto &f : files) {
        if (modelNumber(f.first) < 0) continue;
        EdgeTxModel m;
        m.file = f.first;
        bool hasLabels = false;
        std::string labels;
        for (auto &kv : yamlScalars(f.second)) {
            if (kv.first == "header/name") m.name = kv.second;
            if (kv.first == "header/labels") {
                labels = kv.second;
                hasLabels = true;
            }
        }
        if (m.name.empty()) m.name = cached(f.first, "name");
        if (m.name.empty()) m.name = f.first.substr(0, f.first.size() - 4);
        m.labels = splitLabels(hasLabels ? labels : cached(f.first, "labels"));
        out.push_back(std::move(m));
    }
    std::sort(out.begin(), out.end(),
              [](const EdgeTxModel &a, const EdgeTxModel &b) { return modelNumber(a.file) < modelNumber(b.file); });
    if (out.empty() && error.empty()) error = "no EdgeTX models (MODELS/model*.yml) in " + path;
    return out;
}

}  // namespace fpv
