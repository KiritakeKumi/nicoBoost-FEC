// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_decoder.h"
#include <memory>

namespace ocudu {

/// Thread-local RAII guard to force ldpc_decoder_a10 onto its pure-software fallback
/// (used by TB-level pusch_decoder_a10 for SW fallback & VERIFY mode).
class ldpc_decoder_a10_sw_bypass_guard
{
public:
  ldpc_decoder_a10_sw_bypass_guard();
  ~ldpc_decoder_a10_sw_bypass_guard();
  ldpc_decoder_a10_sw_bypass_guard(const ldpc_decoder_a10_sw_bypass_guard&)            = delete;
  ldpc_decoder_a10_sw_bypass_guard& operator=(const ldpc_decoder_a10_sw_bypass_guard&) = delete;

private:
  bool prev = false;
};

/// Creates an LDPC decoder backed by the MS1768 Arria 10 PCIe DMA FEC accelerator
/// (activated via OCUDU_A10_BDF when the device advertises ext_dec capability),
/// falling back transparently to the supplied software decoder otherwise.
std::unique_ptr<ldpc_decoder> create_ldpc_decoder_a10(std::unique_ptr<ldpc_decoder> fallback,
                                                      bool                          force_decoding = false);

} // namespace ocudu
