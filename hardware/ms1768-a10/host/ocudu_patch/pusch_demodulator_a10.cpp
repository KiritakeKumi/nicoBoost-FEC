// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "pusch_demodulator_a10.h"
#include "../../channel_coding/ldpc/liba10fec.h"
#include "ocudu/adt/bit_buffer.h"
#include "ocudu/adt/bounded_bitset.h"
#include "ocudu/adt/complex.h"
#include "ocudu/adt/interval.h"
#include "ocudu/phy/support/resource_grid_reader.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_codeword_buffer.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_demodulator_notifier.h"
#include "ocudu/ran/pusch/pusch_constants.h"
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

/// Capture buffer used in OCUDU_A10_VERIFY=1 mode to compare FPGA LLRs vs SW fallback.
class verify_cw_capture final : public pusch_codeword_buffer
{
public:
  void reset() { captured.clear(); }

  span<log_likelihood_ratio> get_next_block_view(unsigned block_size) override
  {
    scratch.resize(block_size);
    return scratch;
  }

  void on_new_block(span<const log_likelihood_ratio> data, const bit_buffer& /*scrambling_seq*/) override
  {
    captured.insert(captured.end(), data.begin(), data.end());
  }

  void on_end_codeword() override {}

  std::vector<log_likelihood_ratio> captured;

private:
  std::vector<log_likelihood_ratio> scratch;
};

class verify_noop_notifier final : public pusch_demodulator_notifier
{
public:
  void on_provisional_stats(unsigned /*i_symbol*/, const demodulation_stats& /*stats*/) override {}
  void on_end_stats(const demodulation_stats& /*stats*/) override {}
};

class pusch_demodulator_a10 final : public pusch_demodulator
{
public:
  pusch_demodulator_a10(std::unique_ptr<pusch_demodulator>       sw_fallback_,
                        std::unique_ptr<pseudo_random_generator> descrambler_,
                        bool                                     has_evm_calc_,
                        bool                                     compute_post_eq_sinr_) :
    sw_fallback(std::move(sw_fallback_)),
    descrambler(std::move(descrambler_)),
    has_evm_calc(has_evm_calc_),
    compute_post_eq_sinr(compute_post_eq_sinr_),
    hw_enabled(env_flag_enabled("OCUDU_A10_PUSCH_DEMOD", true)),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY", false))
  {
    ocudu_assert(sw_fallback && descrambler, "Invalid PUSCH demodulator A10 dependencies.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_phase5b   = caps.has_phase5b;
          staging_bytes = caps.staging_bytes;
          std::fprintf(stderr,
                       "A10 PUSCH demodulator: device %s phase5b=%u(en=%u) staging=%u B verify=%u\n",
                       bdf,
                       has_phase5b ? 1u : 0u,
                       hw_enabled ? 1u : 0u,
                       staging_bytes,
                       verify_mode ? 1u : 0u);
        }
      } else {
        std::fprintf(stderr, "A10 PUSCH demodulator: failed to open %s; falling back to SW\n", bdf);
      }
    }
  }

  ~pusch_demodulator_a10() override
  {
    if (total_slots != 0 || hw_slots != 0 || fallback_slots != 0 || verify_total_llrs != 0) {
      const double match_pct =
          (verify_total_llrs != 0)
              ? (100.0 * static_cast<double>(verify_within_1lsb) / static_cast<double>(verify_total_llrs))
              : 100.0;
      std::fprintf(stderr,
                   "A10_PUSCH_DEMOD_STATS total_slots=%llu hw_slots=%llu hw_syms=%llu fallback_slots=%llu "
                   "verify_llrs=%llu exact=%llu within_1lsb=%.3f%% gt1_diff=%llu max_abs_diff=%u\n",
                   static_cast<unsigned long long>(total_slots),
                   static_cast<unsigned long long>(hw_slots),
                   static_cast<unsigned long long>(hw_syms),
                   static_cast<unsigned long long>(fallback_slots),
                   static_cast<unsigned long long>(verify_total_llrs),
                   static_cast<unsigned long long>(verify_exact_llrs),
                   match_pct,
                   static_cast<unsigned long long>(verify_gt1_llrs),
                   static_cast<unsigned>(verify_max_diff));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  void demodulate(pusch_codeword_buffer&              codeword_buffer,
                  pusch_demodulator_notifier&         notifier,
                  const resource_grid_reader&         grid,
                  const dmrs_pusch_estimator_results& est_results,
                  const configuration&                config) override
  {
    ++total_slots;

    const unsigned nof_rx_ports = static_cast<unsigned>(config.rx_ports.size());
    const unsigned nof_layers   = config.nof_tx_layers;
    const uint8_t  q_m          = static_cast<uint8_t>(get_bits_per_symbol(config.modulation));

    const bool ports_ok  = (nof_rx_ports == 1u) || (nof_rx_ports == 2u) || (nof_rx_ports == 4u);
    const bool layers_ok = (nof_layers == 1u) || ((nof_layers == 2u) && (nof_rx_ports >= 2u));
    const bool qm_ok     = (q_m == 2u) || (q_m == 4u) || (q_m == 6u) || (q_m == 8u);

    uint32_t c_init = (static_cast<uint32_t>(to_value(config.rnti)) << 15u) + config.n_id;
    if (config.n_rapid.has_value()) {
      c_init = (static_cast<uint32_t>(to_value(config.rnti)) << 16u) + (*config.n_rapid << 10u) + config.n_id;
    }

    if (dev == nullptr || !has_phase5b || !hw_enabled || config.enable_transform_precoding || has_evm_calc ||
        !ports_ok || !layers_ok || !qm_ok || c_init > 0x7FFFFFFFu) {
      ++fallback_slots;
      sw_fallback->demodulate(codeword_buffer, notifier, grid, est_results, config);
      return;
    }

    // Prepare RE masks identically to pusch_demodulator_impl.
    re_prb_mask active_re_per_prb      = ~re_prb_mask();
    re_prb_mask active_re_per_prb_dmrs = ~get_dmrs_prb_mask(config.dmrs_type, config.nof_cdm_groups_without_data);

    re_symbol_mask_type re_mask      = config.rb_mask.kronecker_product<NOF_SUBCARRIERS_PER_RB>(active_re_per_prb);
    re_symbol_mask_type re_mask_dmrs = config.rb_mask.kronecker_product<NOF_SUBCARRIERS_PER_RB>(active_re_per_prb_dmrs);

    const unsigned nof_bits_per_re = nof_layers * static_cast<unsigned>(q_m);

    const int lowest_rb  = config.rb_mask.find_lowest();
    const int highest_rb = config.rb_mask.find_highest();
    if (lowest_rb < 0 || highest_rb < lowest_rb) {
      ++fallback_slots;
      sw_fallback->demodulate(codeword_buffer, notifier, grid, est_results, config);
      return;
    }
    const interval<unsigned> re_interval(static_cast<unsigned>(lowest_rb) * NOF_SUBCARRIERS_PER_RB,
                                         static_cast<unsigned>(highest_rb + 1) * NOF_SUBCARRIERS_PER_RB);

    std::optional<unsigned> dc_position_local = std::nullopt;
    if (config.dc_position.has_value() && re_interval.contains(*config.dc_position)) {
      dc_position_local = *config.dc_position - re_interval.start();
    }

    std::array<float, 4> noise_vars = {0.0f, 0.0f, 0.0f, 0.0f};
    for (unsigned p = 0u; p != nof_rx_ports; ++p) {
      noise_vars[p] = est_results.get_noise_variance(p);
    }

    active_syms.clear();
    batch_params.clear();
    uint32_t running_bit_offset = 0u;
    bool     slot_fits          = true;

    for (unsigned i_symbol = config.start_symbol_index, i_symbol_end = config.start_symbol_index + config.nof_symbols;
         i_symbol != i_symbol_end;
         ++i_symbol) {
      const re_symbol_mask_type& symbol_re_mask = config.dmrs_symb_pos.test(i_symbol) ? re_mask_dmrs : re_mask;
      const unsigned             nof_re_symbol  = symbol_re_mask.count();
      if (nof_re_symbol == 0u) {
        continue;
      }

      const uint32_t src_bytes = (1u + nof_layers) * nof_rx_ports * nof_re_symbol * static_cast<uint32_t>(sizeof(cbf16_t));
      const uint32_t dst_bytes = nof_re_symbol * nof_bits_per_re;
      if (running_bit_offset > 0x1FFFFFu || nof_re_symbol > A10FEC_PHASE5_MAX_RE ||
          (src_bytes + dst_bytes + 512u > staging_bytes)) {
        slot_fits = false;
        break;
      }

      const size_t idx = active_syms.size();
      active_syms.push_back({i_symbol, nof_re_symbol, running_bit_offset});
      if (sym_src_bufs.size() <= idx) {
        sym_src_bufs.resize(idx + 1u);
        sym_dst_bufs.resize(idx + 1u);
      }
      sym_src_bufs[idx].resize(src_bytes / sizeof(cbf16_t));
      sym_dst_bufs[idx].resize(dst_bytes);

      // Pack Y[p][re] at [0 .. P*nof_re)
      const int mask_begin = symbol_re_mask.find_lowest();
      const int mask_end   = symbol_re_mask.find_highest();
      const bool is_contig = (nof_re_symbol == static_cast<unsigned>(mask_end + 1 - mask_begin));
      for (unsigned p = 0u; p != nof_rx_ports; ++p) {
        span<cbf16_t> y_dst(sym_src_bufs[idx].data() + static_cast<size_t>(p) * nof_re_symbol, nof_re_symbol);
        if (is_contig) {
          span<const cbf16_t> view = grid.get_view(config.rx_ports[p], i_symbol);
          std::memcpy(static_cast<void*>(y_dst.data()),
                      static_cast<const void*>(view.data() + mask_begin),
                      nof_re_symbol * sizeof(cbf16_t));
        } else {
          span<cbf16_t> rem = grid.get(y_dst, config.rx_ports[p], i_symbol, 0, symbol_re_mask);
          ocudu_assert(rem.empty(), "Missing REs when extracting PUSCH grid.");
        }
      }

      // Pack H[p][l][re] at (P + p*L + l) * nof_re (matches fec_phase5_worker.sv & nr_dmrs_ch_est),
      // zeroing DC subcarrier if present.
      re_symbol_mask_type symbol_re_mask_local = symbol_re_mask.slice(re_interval.start(), re_interval.stop());
      const int           local_begin          = symbol_re_mask_local.find_lowest();
      std::optional<unsigned> dc_rel_pos       = std::nullopt;
      if (dc_position_local.has_value() && symbol_re_mask_local.test(*dc_position_local)) {
        re_symbol_mask_type prefix = symbol_re_mask_local.slice(static_cast<unsigned>(local_begin), *dc_position_local);
        dc_rel_pos                 = prefix.count();
      }
      for (unsigned p = 0u; p != nof_rx_ports; ++p) {
        for (unsigned l = 0u; l != nof_layers; ++l) {
          const size_t  h_off = (static_cast<size_t>(nof_rx_ports) + static_cast<size_t>(p) * nof_layers + l) * nof_re_symbol;
          span<cbf16_t> h_dst(sym_src_bufs[idx].data() + h_off, nof_re_symbol);
          est_results.get_symbol_ch_estimate(h_dst, i_symbol, p, l, symbol_re_mask_local);
          if (dc_rel_pos.has_value()) {
            h_dst[*dc_rel_pos] = cbf16_t(0.0f, 0.0f);
          }
        }
      }

      a10fec_pusch_rx_fe_params_t fp{};
      fp.mode_flag    = A10FEC_FLAG_UL_DO_EQ;
      fp.nof_layers   = static_cast<uint8_t>(nof_layers);
      fp.nof_ports    = static_cast<uint8_t>(nof_rx_ports);
      fp.nof_re       = nof_re_symbol;
      fp.q_m          = q_m;
      fp.scram_en     = 1u;
      fp.scram_c_init = c_init;
      fp.scram_offset = running_bit_offset;
      fp.tx_scaling   = 1.0f;
      for (unsigned p = 0u; p != 4u; ++p) {
        fp.noise_var[p] = noise_vars[p];
      }
      fp.src     = sym_src_bufs[idx].data();
      fp.src_len = src_bytes;
      fp.dst     = sym_dst_bufs[idx].data();
      fp.dst_cap = dst_bytes;
      batch_params.push_back(fp);

      running_bit_offset += dst_bytes;
    }

    if (!slot_fits || active_syms.empty()) {
      ++fallback_slots;
      sw_fallback->demodulate(codeword_buffer, notifier, grid, est_results, config);
      return;
    }

    batch_results.resize(batch_params.size());
    if (a10fec_pusch_rx_fe_batch(dev, batch_params.data(), batch_results.data(),
                                 static_cast<uint32_t>(batch_params.size())) != 0) {
      ++fallback_slots;
      sw_fallback->demodulate(codeword_buffer, notifier, grid, est_results, config);
      return;
    }

    ++hw_slots;
    hw_syms += active_syms.size();

    if (verify_mode) {
      verify_cap.reset();
      verify_noop_notifier noop_notif;
      sw_fallback->demodulate(verify_cap, noop_notif, grid, est_results, config);

      size_t sw_pos = 0u;
      for (size_t idx = 0u; idx != active_syms.size(); ++idx) {
        const auto& hw_llrs = sym_dst_bufs[idx];
        for (size_t k = 0u; k != hw_llrs.size() && sw_pos < verify_cap.captured.size(); ++k, ++sw_pos) {
          const int hw_v = static_cast<int>(hw_llrs[k]);
          const int sw_v = static_cast<int>(verify_cap.captured[sw_pos].to_value_type());
          const unsigned diff = static_cast<unsigned>(std::abs(hw_v - sw_v));
          ++verify_total_llrs;
          if (diff == 0u) {
            ++verify_exact_llrs;
            ++verify_within_1lsb;
          } else if (diff <= 1u) {
            ++verify_within_1lsb;
          } else {
            ++verify_gt1_llrs;
          }
          if (diff > verify_max_diff) {
            verify_max_diff = diff;
          }
        }
      }
    }

    // Generate exact Gold scrambling sequence chunks so UCI-on-PUSCH placeholders in
    // ulsch_demultiplex_impl work bit-identically to SW pusch_demodulator_impl.
    descrambler->init(c_init);

    uint64_t total_sinr_cnt  = 0u;
    double   total_nvar_sum  = 0.0;

    for (size_t idx = 0u; idx != active_syms.size(); ++idx) {
      const unsigned i_symbol      = active_syms[idx].symbol_idx;
      const unsigned nof_re_symbol = active_syms[idx].nof_re;
      const int8_t*  sym_llrs      = sym_dst_bufs[idx].data();

      const uint32_t sym_sinr_cnt = compute_post_eq_sinr ? batch_results[idx].sinr_valid_cnt : 0u;
      const float    sym_nvar_sum = compute_post_eq_sinr ? batch_results[idx].sinr_nvar_sum : 0.0f;

      unsigned count_re_symbol = 0u;
      while (count_re_symbol != nof_re_symbol) {
        const unsigned             remain_re = nof_re_symbol - count_re_symbol;
        span<log_likelihood_ratio> codeword  = codeword_buffer.get_next_block_view(remain_re * nof_bits_per_re);
        const unsigned             n_soft    = static_cast<unsigned>(codeword.size());
        ocudu_assert(n_soft % nof_bits_per_re == 0u, "Codeword block size must be multiple of bits/RE.");

        const unsigned bit_off = count_re_symbol * nof_bits_per_re;
        static_assert(sizeof(log_likelihood_ratio) == sizeof(int8_t), "LLR must be 1 byte");
        std::memcpy(static_cast<void*>(codeword.data()), sym_llrs + bit_off, n_soft);

        static_bit_buffer<pusch_constants::MAX_NOF_BITS_PER_OFDM_SYMBOL> scrambling_seq(n_soft);
        descrambler->generate(scrambling_seq);

        count_re_symbol += n_soft / nof_bits_per_re;

        // Notify provisional symbol stats BEFORE on_new_block on the final block of the symbol.
        if (count_re_symbol == nof_re_symbol) {
          pusch_demodulator_notifier::demodulation_stats stats;
          if ((sym_sinr_cnt != 0u) && (sym_nvar_sum > 0.0f) && std::isfinite(sym_nvar_sum)) {
            const float mean_nv = sym_nvar_sum / static_cast<float>(sym_sinr_cnt);
            stats.sinr_dB.emplace(-convert_power_to_dB(mean_nv));
          } else {
            stats.sinr_dB.emplace(std::numeric_limits<float>::infinity());
          }
          notifier.on_provisional_stats(i_symbol, stats);
          total_sinr_cnt += sym_sinr_cnt;
          total_nvar_sum += static_cast<double>(sym_nvar_sum);
        }

        codeword_buffer.on_new_block(codeword, scrambling_seq);
      }
    }

    pusch_demodulator_notifier::demodulation_stats end_stats;
    if ((total_sinr_cnt != 0u) && (total_nvar_sum > 0.0) && std::isfinite(total_nvar_sum)) {
      const float mean_nv = static_cast<float>(total_nvar_sum / static_cast<double>(total_sinr_cnt));
      end_stats.sinr_dB.emplace(-convert_power_to_dB(mean_nv));
    } else {
      end_stats.sinr_dB.emplace(std::numeric_limits<float>::infinity());
    }
    notifier.on_end_stats(end_stats);
    codeword_buffer.on_end_codeword();
  }

private:
  using re_symbol_mask_type = bounded_bitset<MAX_NOF_SUBCARRIERS>;

  struct active_sym_info {
    unsigned symbol_idx;
    unsigned nof_re;
    uint32_t scram_offset;
  };

  std::unique_ptr<pusch_demodulator>       sw_fallback;
  std::unique_ptr<pseudo_random_generator> descrambler;
  bool                                     has_evm_calc;
  bool                                     compute_post_eq_sinr;
  bool                                     hw_enabled;
  bool                                     verify_mode;

  a10fec_dev_t* dev           = nullptr;
  bool          has_phase5b   = false;
  uint32_t      staging_bytes = 262144u;

  std::vector<active_sym_info>             active_syms;
  std::vector<std::vector<cbf16_t>>        sym_src_bufs;
  std::vector<std::vector<int8_t>>         sym_dst_bufs;
  std::vector<a10fec_pusch_rx_fe_params_t> batch_params;
  std::vector<a10fec_pusch_rx_fe_result_t> batch_results;
  verify_cw_capture                        verify_cap;

  uint64_t total_slots        = 0;
  uint64_t hw_slots           = 0;
  uint64_t hw_syms            = 0;
  uint64_t fallback_slots     = 0;
  uint64_t verify_total_llrs  = 0;
  uint64_t verify_exact_llrs  = 0;
  uint64_t verify_within_1lsb = 0;
  uint64_t verify_gt1_llrs    = 0;
  unsigned verify_max_diff    = 0;
};

} // namespace

std::unique_ptr<pusch_demodulator>
ocudu::create_pusch_demodulator_a10(std::unique_ptr<pusch_demodulator>       sw_fallback,
                                    std::unique_ptr<pseudo_random_generator> descrambler,
                                    bool                                     has_evm_calc,
                                    bool                                     compute_post_eq_sinr)
{
  return std::make_unique<pusch_demodulator_a10>(
      std::move(sw_fallback), std::move(descrambler), has_evm_calc, compute_post_eq_sinr);
}
