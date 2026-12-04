// Reads `const <type> NAME = value;` constants straight out of the firmware
// source so host tests can never drift from the values the machine runs.
// Only handles a single numeric literal (optional sign / 'f' suffix); anything
// computed from other constants must be recomputed by the caller.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

static inline std::string fwSource() {
  std::string here = __FILE__;
  std::string dir = here.substr(0, here.find_last_of("/\\"));
  std::ifstream f(dir + "/../mk9-as5600pid-implementation.ino");
  if (!f) {
    fprintf(stderr, "cannot open firmware source next to tests/\n");
    exit(2);
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

static inline float fwConst(const char *name) {
  static const std::string src = fwSource();
  std::string key = std::string(name) + " = ";
  size_t p = 0;
  while ((p = src.find(key, p)) != std::string::npos) {
    // must be a whole identifier (preceded by a space) of a const float decl
    size_t ls = src.rfind('\n', p);
    std::string line = src.substr(ls + 1, p - ls - 1);
    if (line.find("const ") != std::string::npos &&
        (p == 0 || src[p - 1] == ' ')) {
      return strtof(src.c_str() + p + key.size(), nullptr);
    }
    p += key.size();
  }
  fprintf(stderr, "constant %s not found in firmware source\n", name);
  exit(2);
}
