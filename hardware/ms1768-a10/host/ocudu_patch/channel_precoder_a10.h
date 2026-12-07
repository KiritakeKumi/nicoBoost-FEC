// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/generic_functions/precoding/channel_precoder.h"
#include <memory>

namespace ocudu {

/// Creates a Phase 5B hardware-accelerated PDSCH channel precoder backed by MS1768 Arria 10
/// OP_PDSCH_PRECODE (1-2 layers x 1-4 ports, ci8_t -> cbf16_t), wrapping a transparent
/// software (NEON/AVX/generic) fallback for small RE spans, cf_t precoding, or >2 layers.
/// Gated by caps.has_phase5b and OCUDU_A10_PRECODER=1 (default: 0, explicit opt-in).
std::unique_ptr<channel_precoder> create_channel_precoder_a10(std::unique_ptr<channel_precoder> sw_fallback);

} // namespace ocudu
