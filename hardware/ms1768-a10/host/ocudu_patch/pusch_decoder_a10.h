// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "pusch_decoder_impl.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_segmenter_rx.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_decoder.h"
#include "ocudu/support/executors/task_executor.h"
#include <memory>

namespace ocudu {

/// Creates a TB-level batched PUSCH decoder backed by the MS1768 Arria 10 PCIe DMA
/// FEC accelerator (unlocking all 4x parallel hardware decode cores + live 4 GiB
/// DDR4-2133 HARQ IR soft combining), with transparent software fallback.
std::unique_ptr<pusch_decoder>
create_pusch_decoder_a10(std::unique_ptr<ldpc_segmenter_rx>                       segmenter,
                         std::shared_ptr<pusch_decoder_impl::codeblock_decoder_pool> decoder_pool,
                         pusch_decoder_impl::sch_crc                              crc_set,
                         task_executor*                                           executor,
                         unsigned                                                 nof_prb,
                         unsigned                                                 nof_layers);

} // namespace ocudu
