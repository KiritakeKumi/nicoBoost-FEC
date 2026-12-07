// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "dmrs_pusch_estimator_a10.h"
#include "../../channel_coding/ldpc/liba10fec.h"
#include "ocudu/adt/complex.h"
#include "ocudu/phy/support/resource_grid_reader.h"
#include "ocudu/ran/resource_block.h"
#include "ocudu/support/math/math_utils.h"
#include "ocudu/support/ocudu_assert.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

using namespace ocudu;

namespace {

bool env_flag_enabled(const char* name, bool default_val)
{
  const char* val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return default_val;
  }
  return std::atoi(val) != 0;
}

class dmrs_pusch_estimator_a10 final : public dmrs_pusch_estimator, private dmrs_pusch_estimator_results
{
public:
  dmrs_pusch_estimator_a10(std::unique_ptr<dmrs_pusch_estimator> sw_fallback_, bool compensate_cfo_) :
    sw_fallback(std::move(sw_fallback_)),
    compensate_cfo(compensate_cfo_),
    hw_enabled(env_flag_enabled("OCUDU_A10_DMRS_CE", false))
  {
    ocudu_assert(sw_fallback, "Invalid DMRS PUSCH estimator fallback.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (hw_enabled && bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_phase5b   = caps.has_phase5b;
          staging_bytes = caps.staging_bytes;
          std::fprintf(stderr,
                       "A10 DMRS PUSCH estimator: device %s phase5b=%u compensate_cfo=%u staging=%u B\n",
                       bdf,
                       has_phase5b ? 1u : 0u,
                       compensate_cfo ? 1u : 0u,
                       staging_bytes);
        }
      } else {
        std::fprintf(stderr, "A10 DMRS PUSCH estimator: failed to open %s; falling back to SW\n", bdf);
      }
    }
  }

  ~dmrs_pusch_estimator_a10() override
  {
    if (hw_slots != 0 || fallback_slots != 0) {
      std::fprintf(stderr,
                   "A10_DMRS_CE_STATS hw_slots=%llu hw_dmrs_syms=%llu fallback_slots=%llu\n",
                   static_cast<unsigned long long>(hw_slots),
                   static_cast<unsigned long long>(hw_dmrs_syms),
                   static_cast<unsigned long long>(fallback_slots));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  void estimate(dmrs_pusch_estimator_notifier& notifier,
                const resource_grid_reader&    grid,
                const configuration&           config) override
  {
    if (dev == nullptr || !has_phase5b || !hw_enabled || compensate_cfo ||
        config.c_prefix != cyclic_prefix::NORMAL ||
        !std::holds_alternative<pseudo_random_sequence_configuration>(config.sequence_config)) {
      ++fallback_slots;
      sw_fallback->estimate(notifier, grid, config);
      return;
    }

    const auto&    seq_cfg   = std::get<pseudo_random_sequence_configuration>(config.sequence_config);
    const unsigned nof_ports = static_cast<unsigned>(config.rx_ports.size());
    const unsigned nof_layers = seq_cfg.nof_tx_layers;
    const int      low_rb    = config.rb_mask.find_lowest();
    const int      high_rb   = config.rb_mask.find_highest();
    const unsigned nof_prb   = config.rb_mask.count();

    const bool contig_rb = (low_rb >= 0) && (high_rb >= low_rb) &&
                           (nof_prb == static_cast<unsigned>(high_rb - low_rb + 1));
    const bool ports_ok  = (nof_ports == 1u) || (nof_ports == 2u) || (nof_ports == 4u);
    const bool layers_ok = (nof_layers == 1u) || (nof_layers == 2u);
    const unsigned pilot_offset = contig_rb ? (static_cast<unsigned>(low_rb) * 6u) : 0u;

    if (seq_cfg.type != dmrs_config_type::type1 || !contig_rb || !ports_ok || !layers_ok ||
        nof_prb == 0u || nof_prb > A10FEC_PHASE5_MAX_PRB || pilot_offset > 0x0FFFu) {
      ++fallback_slots;
      sw_fallback->estimate(notifier, grid, config);
      return;
    }

    dmrs_sym_indices.clear();
    for (unsigned s = config.first_symbol, s_end = config.first_symbol + config.nof_symbols; s != s_end; ++s) {
      if (config.symbols_mask.test(s)) {
        dmrs_sym_indices.push_back(s);
      }
    }
    if (dmrs_sym_indices.empty()) {
      ++fallback_slots;
      sw_fallback->estimate(notifier, grid, config);
      return;
    }

    const unsigned n_pil     = 6u * nof_prb;
    const unsigned n_sc      = 12u * nof_prb;
    const uint32_t src_bytes = nof_ports * n_pil * static_cast<uint32_t>(sizeof(cbf16_t));
    const uint32_t dst_bytes = nof_ports * nof_layers * n_sc * static_cast<uint32_t>(sizeof(cbf16_t));
    if (src_bytes + dst_bytes + 512u > staging_bytes) {
      ++fallback_slots;
      sw_fallback->estimate(notifier, grid, config);
      return;
    }

    const size_t n_dmrs_syms = dmrs_sym_indices.size();
    if (pil_bufs.size() < n_dmrs_syms) {
      pil_bufs.resize(n_dmrs_syms);
      h_sym_bufs.resize(n_dmrs_syms);
    }
    batch_params.resize(n_dmrs_syms);
    batch_results.resize(n_dmrs_syms);

    const unsigned first_sc = static_cast<unsigned>(low_rb) * NOF_SUBCARRIERS_PER_RB;
    const unsigned nslot    = config.slot.slot_index();
    const unsigned nidnscid = seq_cfg.scrambling_id;
    const unsigned nscid    = seq_cfg.n_scid ? 1u : 0u;
    const unsigned nsymb    = get_nsymb_per_slot(cyclic_prefix::NORMAL);

    std::array<double, MAX_PORTS> epre_accum{};
    for (size_t k = 0u; k != n_dmrs_syms; ++k) {
      const unsigned i_sym = dmrs_sym_indices[k];
      pil_bufs[k].resize(static_cast<size_t>(nof_ports) * n_pil);
      h_sym_bufs[k].resize(static_cast<size_t>(nof_ports) * nof_layers * n_sc);

      for (unsigned p = 0u; p != nof_ports; ++p) {
        span<const cbf16_t> grid_view = grid.get_view(config.rx_ports[p], i_sym);
        cbf16_t*            dst_pil   = pil_bufs[k].data() + static_cast<size_t>(p) * n_pil;
        for (unsigned m = 0u; m != n_pil; ++m) {
          const cbf16_t y = grid_view[first_sc + 2u * m];
          dst_pil[m]      = y;
          const cf_t yf   = to_cf(y);
          epre_accum[p] += static_cast<double>(yf.real() * yf.real() + yf.imag() * yf.imag());
        }
      }

      // TS 38.211 Section 6.4.1.1.1.1 DMRS Gold sequence c_init (exact match to dmrs_pusch_estimator_impl)
      const uint64_t c_init_64 =
          ((static_cast<uint64_t>(nsymb * nslot + i_sym + 1u) * (2ull * nidnscid + 1ull) * (1ull << 17)) +
           (2ull * nidnscid + nscid)) &
          0x7FFFFFFFull;

      a10fec_pusch_rx_fe_params_t fp{};
      fp.mode_flag    = A10FEC_FLAG_UL_DO_DMRS_CE;
      fp.nof_layers   = static_cast<uint8_t>(nof_layers);
      fp.nof_ports    = static_cast<uint8_t>(nof_ports);
      fp.dmrs_cfg     = 0u; // Type 1 CDM group 0
      fp.nof_re       = nof_prb;
      fp.scram_c_init = static_cast<uint32_t>(c_init_64);
      fp.scram_offset = pilot_offset;
      fp.tx_scaling   = config.scaling;
      fp.src          = pil_bufs[k].data();
      fp.src_len      = src_bytes;
      fp.dst          = h_sym_bufs[k].data();
      fp.dst_cap      = dst_bytes;
      batch_params[k] = fp;
    }

    if (a10fec_pusch_rx_fe_batch(dev, batch_params.data(), batch_results.data(),
                                 static_cast<uint32_t>(n_dmrs_syms)) != 0) {
      ++fallback_slots;
      sw_fallback->estimate(notifier, grid, config);
      return;
    }

    ++hw_slots;
    hw_dmrs_syms += n_dmrs_syms;

    // Cache averaged channel estimates across DMRS symbols & compute RSRP / EPRE / SNR telemetry.
    cur_nof_ports  = nof_ports;
    cur_nof_layers = nof_layers;
    cur_nof_sc     = n_sc;
    h_avg.resize(static_cast<size_t>(nof_ports) * nof_layers * n_sc);

    const float inv_syms = 1.0f / static_cast<float>(n_dmrs_syms);
    for (unsigned p = 0u; p != nof_ports; ++p) {
      double nv_sum = 0.0;
      for (size_t k = 0u; k != n_dmrs_syms; ++k) {
        nv_sum += static_cast<double>(batch_results[k].est_noise_var[p]);
      }
      port_noise_var[p] = static_cast<float>(nv_sum * static_cast<double>(inv_syms));
      port_epre[p]      = static_cast<float>(epre_accum[p] / static_cast<double>(n_dmrs_syms * n_pil));

      for (unsigned l = 0u; l != nof_layers; ++l) {
        const size_t pl_off = (static_cast<size_t>(p) * nof_layers + l) * n_sc;
        double       pwr    = 0.0;
        for (unsigned sc = 0u; sc != n_sc; ++sc) {
          float re_acc = 0.0f;
          float im_acc = 0.0f;
          for (size_t k = 0u; k != n_dmrs_syms; ++k) {
            const cf_t hv = to_cf(h_sym_bufs[k][pl_off + sc]);
            re_acc += hv.real();
            im_acc += hv.imag();
          }
          const cf_t avg_h(re_acc * inv_syms, im_acc * inv_syms);
          h_avg[pl_off + sc] = to_cbf16(avg_h);
          pwr += static_cast<double>(avg_h.real() * avg_h.real() + avg_h.imag() * avg_h.imag());
        }
        port_layer_rsrp[p][l] = static_cast<float>(pwr / static_cast<double>(n_sc));
      }
    }

    notifier.on_estimation_complete(*this);
  }

private:
  // ---------------------------------------------------------------------------
  // dmrs_pusch_estimator_results interface
  // ---------------------------------------------------------------------------
  float get_noise_variance(unsigned rx_port) const override
  {
    ocudu_assert(rx_port < cur_nof_ports, "Rx port out of range.");
    return port_noise_var[rx_port];
  }

  float get_rsrp(unsigned rx_port, unsigned tx_layer) const override
  {
    ocudu_assert(rx_port < cur_nof_ports && tx_layer < cur_nof_layers, "Port/layer out of range.");
    return port_layer_rsrp[rx_port][tx_layer];
  }

  static_vector<float, MAX_PORTS> get_rsrp_all_ports(unsigned tx_layer) const override
  {
    static_vector<float, MAX_PORTS> out(cur_nof_ports);
    for (unsigned p = 0u; p != cur_nof_ports; ++p) {
      out[p] = port_layer_rsrp[p][tx_layer];
    }
    return out;
  }

  float get_epre(unsigned rx_port) const override
  {
    ocudu_assert(rx_port < cur_nof_ports, "Rx port out of range.");
    return port_epre[rx_port];
  }

  float get_snr(unsigned rx_port) const override
  {
    ocudu_assert(rx_port < cur_nof_ports, "Rx port out of range.");
    const float nv = port_noise_var[rx_port];
    if (!(nv > 0.0f) || !std::isfinite(nv)) {
      return std::numeric_limits<float>::infinity();
    }
    return port_layer_rsrp[rx_port][0] / nv;
  }

  float get_layer_average_snr(unsigned tx_layer) const override
  {
    ocudu_assert(tx_layer < cur_nof_layers, "Tx layer out of range.");
    double sig = 0.0;
    double noi = 0.0;
    for (unsigned p = 0u; p != cur_nof_ports; ++p) {
      sig += static_cast<double>(port_layer_rsrp[p][tx_layer]);
      noi += static_cast<double>(port_noise_var[p]);
    }
    if (!(noi > 0.0) || !std::isfinite(noi)) {
      return std::numeric_limits<float>::infinity();
    }
    return static_cast<float>(sig / noi);
  }

  phy_time_unit get_time_alignment(unsigned /*rx_port*/) const override
  {
    return phy_time_unit::from_seconds(0.0);
  }

  std::optional<float> get_cfo_Hz(unsigned /*rx_port*/) const override { return std::nullopt; }

  void get_symbol_ch_estimate(span<cbf16_t> estimates,
                              unsigned /*i_symbol*/,
                              unsigned rx_port,
                              unsigned tx_layer) const override
  {
    ocudu_assert(rx_port < cur_nof_ports && tx_layer < cur_nof_layers, "Port/layer out of range.");
    ocudu_assert(estimates.size() == cur_nof_sc, "Channel estimate buffer size mismatch.");
    const size_t pl_off = (static_cast<size_t>(rx_port) * cur_nof_layers + tx_layer) * cur_nof_sc;
    std::memcpy(static_cast<void*>(estimates.data()),
                static_cast<const void*>(h_avg.data() + pl_off),
                cur_nof_sc * sizeof(cbf16_t));
  }

  void get_symbol_ch_estimate(span<cbf16_t>                              estimates,
                              unsigned /*i_symbol*/,
                              unsigned                                   rx_port,
                              unsigned                                   tx_layer,
                              const bounded_bitset<MAX_NOF_SUBCARRIERS>& re_mask) const override
  {
    ocudu_assert(rx_port < cur_nof_ports && tx_layer < cur_nof_layers, "Port/layer out of range.");
    const size_t   pl_off = (static_cast<size_t>(rx_port) * cur_nof_layers + tx_layer) * cur_nof_sc;
    const cbf16_t* src_h  = h_avg.data() + pl_off;
    unsigned       out_i  = 0u;
    const unsigned limit  = std::min(static_cast<unsigned>(re_mask.size()), cur_nof_sc);
    for (unsigned sc = 0u; sc != limit; ++sc) {
      if (re_mask.test(sc)) {
        estimates[out_i++] = src_h[sc];
      }
    }
    ocudu_assert(out_i == estimates.size(), "Active RE mask count mismatch.");
  }

  void get_channel_state_information(channel_state_information& csi) const override
  {
    float    epre_lin     = 0.0f;
    unsigned best_rx_port = 0u;
    float    best_snr     = -std::numeric_limits<float>::infinity();
    for (unsigned p = 0u; p != cur_nof_ports; ++p) {
      epre_lin += get_epre(p);
      const float s = get_snr(p);
      if (s > best_snr) {
        best_snr     = s;
        best_rx_port = p;
      }
    }
    static_vector<float, MAX_PORTS> rsrp_all = get_rsrp_all_ports(0u);
    csi.set_rsrp_lin(rsrp_all);
    csi.set_epre(convert_power_to_dB(epre_lin / static_cast<float>(cur_nof_ports)));
    csi.set_time_alignment(get_time_alignment(best_rx_port));
    csi.set_sinr_dB(channel_state_information::sinr_type::channel_estimator,
                    convert_power_to_dB(get_layer_average_snr(0u)));
  }

  std::unique_ptr<dmrs_pusch_estimator> sw_fallback;
  bool                                  compensate_cfo;
  bool                                  hw_enabled;

  a10fec_dev_t* dev           = nullptr;
  bool          has_phase5b   = false;
  uint32_t      staging_bytes = 262144u;

  std::vector<unsigned>                    dmrs_sym_indices;
  std::vector<std::vector<cbf16_t>>        pil_bufs;
  std::vector<std::vector<cbf16_t>>        h_sym_bufs;
  std::vector<a10fec_pusch_rx_fe_params_t> batch_params;
  std::vector<a10fec_pusch_rx_fe_result_t> batch_results;

  unsigned                         cur_nof_ports  = 0u;
  unsigned                         cur_nof_layers = 0u;
  unsigned                         cur_nof_sc     = 0u;
  std::vector<cbf16_t>             h_avg;
  std::array<float, MAX_PORTS>     port_noise_var{};
  std::array<float, MAX_PORTS>     port_epre{};
  std::array<std::array<float, 2>, MAX_PORTS> port_layer_rsrp{};

  uint64_t hw_slots       = 0;
  uint64_t hw_dmrs_syms   = 0;
  uint64_t fallback_slots = 0;
};

} // namespace

std::unique_ptr<dmrs_pusch_estimator>
ocudu::create_dmrs_pusch_estimator_a10(std::unique_ptr<dmrs_pusch_estimator> sw_fallback, bool compensate_cfo)
{
  return std::make_unique<dmrs_pusch_estimator_a10>(std::move(sw_fallback), compensate_cfo);
}
