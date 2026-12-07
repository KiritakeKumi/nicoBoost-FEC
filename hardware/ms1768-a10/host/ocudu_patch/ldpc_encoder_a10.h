// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_encoder.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_encoder_buffer.h"
#include <memory>

namespace ocudu {

/// Thread-local RAII guard to force ldpc_encoder_a10 onto its pure-software fallback
/// (used by TB-level pdsch_encoder_a10 / pdsch_block_processor_a10 for SW fallback & VERIFY mode).
class ldpc_encoder_a10_sw_bypass_guard
{
public:
  ldpc_encoder_a10_sw_bypass_guard();
  ~ldpc_encoder_a10_sw_bypass_guard();
  ldpc_encoder_a10_sw_bypass_guard(const ldpc_encoder_a10_sw_bypass_guard&)            = delete;
  ldpc_encoder_a10_sw_bypass_guard& operator=(const ldpc_encoder_a10_sw_bypass_guard&) = delete;

private:
  bool prev = false;
};

/// Creates an LDPC encoder backed by the MS1768 Arria 10 PCIe DMA FEC accelerator
/// (activated via OCUDU_A10_BDF), supporting all 51 3GPP TS 38.212 lifting sizes
/// (Z=2..384) for BG1 and BG2, with transparent software fallback on error.
std::unique_ptr<ldpc_encoder> create_ldpc_encoder_a10(std::unique_ptr<ldpc_encoder> fallback);

} // namespace ocudu
