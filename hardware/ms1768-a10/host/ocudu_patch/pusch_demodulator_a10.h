// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/upper/channel_processors/pusch/pusch_demodulator.h"
#include "ocudu/phy/upper/sequence_generators/pseudo_random_generator.h"
#include <memory>

namespace ocudu {

/// Creates a Phase 5B hardware-accelerated PUSCH demodulator backed by MS1768 Arria 10
/// batched OP_PUSCH_RX_FE (UL_DO_EQ: 1x1/1x2/1x4 MRC + 2x2/2x4 LMMSE MIMO Equalizer +
/// Max-Log-MAP QAM Soft Demapper + 38.211 Gold Descrambler), wrapping a transparent
/// software fallback for transform-precoded, EVM-enabled, or >2-layer slots.
std::unique_ptr<pusch_demodulator>
create_pusch_demodulator_a10(std::unique_ptr<pusch_demodulator>       sw_fallback,
                             std::unique_ptr<pseudo_random_generator> descrambler,
                             bool                                     has_evm_calc,
                             bool                                     compute_post_eq_sinr);

} // namespace ocudu
