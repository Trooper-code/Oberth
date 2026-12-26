#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>
#include "sim_context.hpp"

namespace oberth {

// Deterministic binary checkpoint serialization (exact IEEE-754 little-endian)
bool serialize_sim_context(const SimContext& ctx, std::vector<uint8_t>& out_bytes);
std::unique_ptr<SimContext> deserialize_sim_context(const uint8_t* bytes, size_t len);

} // namespace oberth
