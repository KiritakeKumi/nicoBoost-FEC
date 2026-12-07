// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
#pragma once

#include "ocudu/phy/upper/signal_processors/pusch/dmrs_pusch_estimator.h"
#include <memory>

namespace ocudu {

/// Creates an optional Phase 5B hardware-accelerated PUSCH DMRS Type 1 channel estimator
/// backed by MS1768 Arria 10 OP_PUSCH_RX_FE (UL_DO_DMRS_CE), wrapping a transparent SW
/// fallback. Gated by caps.has_phase5b, OCUDU_A10_DMRS_CE=1 (default: 0, explicit opt-in),
/// and !compensate_cfo so live OTA timing-advance / CFO tracking is preserved when required.
std::unique_ptr<dmrs_pusch_estimator>
create_dmrs_pusch_estimator_a10(std::unique_ptr<dmrs_pusch_estimator> sw_fallback, bool compensate_cfo);

} // namespace ocudu
