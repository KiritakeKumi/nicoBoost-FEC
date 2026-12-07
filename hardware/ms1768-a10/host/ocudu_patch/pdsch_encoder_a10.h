// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_encoder.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_rate_matcher.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_segmenter_tx.h"
#include "ocudu/phy/upper/channel_modulation/modulation_mapper.h"
#include "ocudu/phy/upper/channel_processors/pdsch/pdsch_block_processor.h"
#include "ocudu/phy/upper/channel_processors/pdsch/pdsch_encoder.h"
#include "ocudu/phy/upper/sequence_generators/pseudo_random_generator.h"
#include <memory>

namespace ocudu {

/// Creates a TB-level batched PDSCH encoder backed by the MS1768 Arria 10 PCIe DMA
/// full 3GPP TS 38.212 encode chain (Filler + LDPC Encode + Rate Match + Bit Interleave),
/// with transparent software fallback.
std::unique_ptr<pdsch_encoder> create_pdsch_encoder_a10(std::unique_ptr<ldpc_segmenter_tx> segmenter,
                                                        std::unique_ptr<ldpc_encoder>      encoder,
                                                        std::unique_ptr<ldpc_rate_matcher> rate_matcher);

/// Creates a batched PDSCH block processor (used by pdsch_processor_flexible_impl in gNB)
/// that offloads all codeblocks in a batch via a single a10fec_encode_batch() call
/// (hardware Filler + LDPC Encode + Rate Match + Bit Interleave), feeding packed bits
/// directly into scrambling and modulation.
std::unique_ptr<pdsch_block_processor>
create_pdsch_block_processor_a10(std::unique_ptr<ldpc_encoder>            encoder,
                                 std::unique_ptr<ldpc_rate_matcher>       rate_matcher,
                                 std::unique_ptr<pseudo_random_generator> scrambler,
                                 std::unique_ptr<modulation_mapper>       modulator);

} // namespace ocudu
