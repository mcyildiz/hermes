#pragma once

#include <string>
#include <vector>

namespace hermes {

/// File names, with '*' and '?' in the last part of a path replaced by the
/// files that match, in alphabetical order. Throws std::runtime_error for a
/// name without a file.
std::vector<std::string> expand_files(const std::vector<std::string>& patterns);

}  // namespace hermes
