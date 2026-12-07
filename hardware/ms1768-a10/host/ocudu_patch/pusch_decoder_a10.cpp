// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "pusch_decoder_a10.h"
#include "../../channel_coding/ldpc/ldpc_decoder_a10.h"
#include "../../channel_coding/ldpc/liba10fec.h"
#include "ocudu/adt/bit_buffer.h"
#include "ocudu/adt/static_vector.h"
#include "ocudu/ocudulog/ocudulog.h"
#include "ocudu/ocuduvec/bit.h"
#include "ocudu/ocuduvec/copy.h"
#include "ocudu/ocuduvec/zero.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_decoder_buffer.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_decoder_notifier.h"
#include "ocudu/phy/upper/channel_processors/pusch/pusch_decoder_result.h"
#include "ocudu/phy/upper/rx_buffer_decoder_callback.h"
#include "ocudu/phy/upper/unique_rx_buffer.h"
#include "ocudu/ran/pusch/pusch_constants.h"
#include "ocudu/ran/sch/sch_segmentation.h"
#include "ocudu/support/ocudu_assert.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

using namespace ocudu;

static_assert(sizeof(log_likelihood_ratio) == sizeof(int8_t),
              "OCUDU log_likelihood_ratio must be 1-byte int8_t for zero-copy A10 DMA");

namespace {

bool env_flag_enabled(const char* name, bool default_val)
{
  const char* val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return default_val;
  }
  return std::atoi(val) != 0;
}

// Per-DDR4-HARQ-slot 8-bit generation tag (131,072 slots = 128 KiB, lock-free).
// Advancing tag by +1 on every new_data==true guarantees tag_reg != tag_rd_data in
// harq_ddr4_mgr, triggering zero-read RV0 fast path / 2-cycle isolation clear + DDR4
// writeback with zero extra PCIe transactions and zero stale LLR leakage.
std::array<std::atomic<uint8_t>, A10FEC_HARQ_NUM_SLOTS> g_harq_slot_tag{};
std::once_flag                                          g_harq_scrub_once;

constexpr unsigned A10_MAX_BITS_CRC16 = 3824u;
constexpr unsigned A10_BITS_PER_BYTE  = 8u;

crc_calculator* select_cb_crc(const pusch_decoder_impl::sch_crc& crcs, unsigned tbs_bits, unsigned nof_blocks)
{
  if (nof_blocks > 1u) {
    return crcs.crc24B.get();
  }
  if (tbs_bits > A10_MAX_BITS_CRC16) {
    return crcs.crc24A.get();
  }
  return crcs.crc16.get();
}

std::tuple<unsigned, unsigned, unsigned> get_cb_bit_breakdown(const codeblock_metadata& cb_meta)
{
  const unsigned cb_length = cb_meta.cb_specific.full_length;
  const unsigned inv_rate  = (cb_meta.tb_common.base_graph == ldpc_base_graph_type::BG1) ? 3u : 5u;
  const unsigned msg_len   = cb_length / inv_rate;
  const unsigned data_bits = msg_len - cb_meta.cb_specific.nof_crc_bits - cb_meta.cb_specific.nof_filler_bits;
  return {cb_length, msg_len, data_bits};
}

// Fast check to detect all-zero DTX LLR vectors before submitting to nr_ldpc_decoder_full
// (whose hard decision V < 0 maps V==0 to bit 0, which would otherwise pass all-zero syndrome & CRC).
bool has_any_nonzero_llr(span<const log_likelihood_ratio> llrs)
{
  const uint8_t* p   = reinterpret_cast<const uint8_t*>(llrs.data());
  size_t         len = llrs.size();
  while (len >= 8u) {
    uint64_t w = 0;
    std::memcpy(&w, p, 8u);
    if (w != 0u) {
      return true;
    }
    p += 8u;
    len -= 8u;
  }
  while (len > 0u) {
    if (*p++ != 0u) {
      return true;
    }
    --len;
  }
  return false;
}

class pusch_decoder_a10 final : public pusch_decoder,
                                private pusch_decoder_buffer,
                                private rx_buffer_decoder_callback
{
public:
  pusch_decoder_a10(std::unique_ptr<ldpc_segmenter_rx>                          segmenter_,
                    std::shared_ptr<pusch_decoder_impl::codeblock_decoder_pool> decoder_pool_,
                    pusch_decoder_impl::sch_crc                                 crc_set_,
                    task_executor*                                              executor_,
                    unsigned                                                    nof_prb,
                    unsigned                                                    nof_layers) :
    logger(ocudulog::fetch_basic_logger("PHY")),
    segmenter(std::move(segmenter_)),
    decoder_pool(std::move(decoder_pool_)),
    crc_set(std::move(crc_set_)),
    executor(executor_),
    softbits_buffer(pusch_constants::get_max_codeword_size(nof_prb, nof_layers).value()),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY", false)),
    harq_env_enabled(env_flag_enabled("OCUDU_A10_HARQ", true))
  {
    ocudu_assert(segmenter, "Invalid segmenter.");
    ocudu_assert(decoder_pool, "Invalid codeblock decoder pool.");
    ocudu_assert(crc_set.crc16 && crc_set.crc24A && crc_set.crc24B, "Invalid CRC calculators.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_ext_dec   = caps.has_ext_dec;
          num_dec_cores = caps.num_dec_cores;
          use_ddr4_harq = harq_env_enabled && caps.has_harq && caps.top_cal_ok && caps.bot_cal_ok;
          if (use_ddr4_harq) {
            a10fec_dev_t* scrub_dev = dev;
            std::call_once(g_harq_scrub_once, [scrub_dev]() {
              int rc = a10fec_harq_scrub(scrub_dev);
              if (rc != 0) {
                std::fprintf(stderr, "A10 PUSCH decoder: HARQ_SCRUB failed (rc=%d)\n", rc);
              }
            });
          }
          std::fprintf(stderr,
                       "A10 PUSCH TB decoder: device %s ext_dec=%u cores=%u ddr4_harq=%u (top_cal=%u bot_cal=%u) verify=%u\n",
                       bdf,
                       has_ext_dec ? 1u : 0u,
                       static_cast<unsigned>(num_dec_cores),
                       use_ddr4_harq ? 1u : 0u,
                       caps.top_cal_ok ? 1u : 0u,
                       caps.bot_cal_ok ? 1u : 0u,
                       verify_mode ? 1u : 0u);
        }
      } else {
        std::fprintf(stderr, "A10 PUSCH TB decoder: failed to open %s; falling back to SW\n", bdf);
      }
    }
  }

  ~pusch_decoder_a10() override
  {
    if (total_tbs != 0 || total_cbs != 0 || fallback_tbs != 0 || compare_mismatch != 0) {
      if (dev != nullptr && use_ddr4_harq) {
        a10fec_harq_status_t hst{};
        if (a10fec_get_harq_status(dev, &hst) == 0) {
          std::fprintf(stderr,
                       "A10_PUSCH_DEC_STATS total_tbs=%llu total_cbs=%llu batched_cbs=%llu "
                       "harq_retrans_cbs=%llu fallback_tbs=%llu compare_mismatch=%llu "
                       "hw_comb_hits=%u hw_fast_path=%u ch0_rd=%u ch0_wr=%u ch1_rd=%u ch1_wr=%u\n",
                       static_cast<unsigned long long>(total_tbs),
                       static_cast<unsigned long long>(total_cbs),
                       static_cast<unsigned long long>(batched_cbs),
                       static_cast<unsigned long long>(harq_retrans_cbs),
                       static_cast<unsigned long long>(fallback_tbs),
                       static_cast<unsigned long long>(compare_mismatch),
                       static_cast<unsigned>(hst.combine_hits),
                       static_cast<unsigned>(hst.fast_path_hits),
                       static_cast<unsigned>(hst.ch0_rd_beats),
                       static_cast<unsigned>(hst.ch0_wr_beats),
                       static_cast<unsigned>(hst.ch1_rd_beats),
                       static_cast<unsigned>(hst.ch1_wr_beats));
        }
      } else {
        std::fprintf(stderr,
                     "A10_PUSCH_DEC_STATS total_tbs=%llu total_cbs=%llu batched_cbs=%llu "
                     "harq_retrans_cbs=%llu fallback_tbs=%llu compare_mismatch=%llu\n",
                     static_cast<unsigned long long>(total_tbs),
                     static_cast<unsigned long long>(total_cbs),
                     static_cast<unsigned long long>(batched_cbs),
                     static_cast<unsigned long long>(harq_retrans_cbs),
                     static_cast<unsigned long long>(fallback_tbs),
                     static_cast<unsigned long long>(compare_mismatch));
      }
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  pusch_decoder_buffer& new_data(span<uint8_t>           transport_block_,
                                 unique_rx_buffer        rm_buffer_,
                                 pusch_decoder_notifier& notifier_,
                                 const configuration&    cfg_) override
  {
    transport_block = transport_block_;
    softbuffer      = std::move(rm_buffer_);
    result_notifier = &notifier_;
    current_config  = cfg_;
    softbits_count  = 0;
    nof_ulsch_softbits.reset();
    codeblock_llrs.clear();
    return *this;
  }

  void set_nof_softbits(units::bits nof_softbits) override { nof_ulsch_softbits.emplace(nof_softbits); }

private:
  span<log_likelihood_ratio> get_next_block_view(unsigned block_size) override
  {
    ocudu_assert(softbits_count + block_size <= softbits_buffer.size(),
                 "PUSCH softbits buffer overflow ({} + {} > {}).",
                 softbits_count,
                 block_size,
                 softbits_buffer.size());
    return span<log_likelihood_ratio>(softbits_buffer).subspan(softbits_count, block_size);
  }

  void on_new_softbits(span<const log_likelihood_ratio> softbits) override
  {
    span<log_likelihood_ratio> block = get_next_block_view(softbits.size());
    if (block.data() != softbits.data()) {
      ocuduvec::copy(block, softbits);
    }
    softbits_count += softbits.size();
  }

  void on_end_softbits() override
  {
    ocudu_assert(!nof_ulsch_softbits.has_value() || (*nof_ulsch_softbits == units::bits(softbits_count)),
                 "PUSCH softbits count mismatch.");
    // Serialize HARQ retransmissions in exact sequence on the rx_buffer before decoding.
    softbuffer.decode_cb_in_sequence(0, *this);
  }

  void codeblock_decode(unsigned /*cb_id*/) override
  {
    auto task = [this]() { run_tb_decode(); };
    bool enqueued = false;
    if (executor != nullptr) {
      enqueued = executor->defer(task);
    }
    if (!enqueued) {
      task();
    }
  }

  void run_sw_fallback(span<bool> cb_crcs, unsigned nof_cbs, crc_calculator* block_crc)
  {
    ldpc_decoder_a10_sw_bypass_guard sw_guard;
    auto                             cb_dec = decoder_pool->get();
    if (!cb_dec) {
      logger.error("A10 PUSCH fallback: no software codeblock decoder available.");
      for (unsigned cb_id = 0; cb_id != nof_cbs; ++cb_id) {
        cb_stats[cb_id] = current_config.nof_ldpc_iterations;
      }
      return;
    }

    for (unsigned cb_id = 0; cb_id != nof_cbs; ++cb_id) {
      span<const log_likelihood_ratio> cb_llrs = codeblock_llrs[cb_id].first;
      const codeblock_metadata&        cb_meta = codeblock_llrs[cb_id].second;

      unsigned cb_length = 0, msg_length = 0, nof_data_bits = 0;
      std::tie(cb_length, msg_length, nof_data_bits) = get_cb_bit_breakdown(cb_meta);
      (void)nof_data_bits;

      bit_buffer                 message   = softbuffer->get_codeblock_data_bits(cb_id, msg_length);
      span<log_likelihood_ratio> rm_buffer = softbuffer->get_codeblock_soft_bits(cb_id, cb_length);

      if (cb_crcs[cb_id]) {
        cb_dec->rate_match(rm_buffer, cb_llrs, current_config.new_data, cb_meta);
        continue;
      }

      std::optional<unsigned> iters = cb_dec->decode(message,
                                                     rm_buffer,
                                                     cb_llrs,
                                                     current_config.new_data,
                                                     block_crc->get_generator_poly(),
                                                     current_config.use_early_stop,
                                                     current_config.nof_ldpc_iterations,
                                                     cb_meta);
      if (iters.has_value()) {
        cb_crcs[cb_id]  = true;
        cb_stats[cb_id] = *iters;
      } else {
        cb_stats[cb_id] = current_config.nof_ldpc_iterations;
      }
    }
  }

  unsigned concatenate_codeblocks(span<uint8_t> dst_tb, unsigned nof_cbs)
  {
    bit_buffer tb_data     = bit_buffer::from_bytes(dst_tb);
    unsigned   tb_offset   = 0;
    unsigned   tb_checksum = 0;

    for (unsigned cb_id = 0; cb_id != nof_cbs; ++cb_id) {
      const codeblock_metadata& cb_meta = codeblock_llrs[cb_id].second;
      unsigned                  cb_length = 0, msg_length = 0, nof_data_bits = 0;
      std::tie(cb_length, msg_length, nof_data_bits) = get_cb_bit_breakdown(cb_meta);
      (void)cb_length;
      (void)msg_length;

      unsigned   free_tb_bits = tb_data.size() - tb_offset;
      unsigned   nof_new_bits = std::min(free_tb_bits, nof_data_bits);
      bit_buffer cb_data      = softbuffer->get_codeblock_data_bits(cb_id, nof_data_bits);

      ocuduvec::copy_offset(tb_data, tb_offset, cb_data, 0, nof_new_bits);

      if (cb_id == nof_cbs - 1u) {
        for (unsigned i_byte = 0; i_byte != 3u; ++i_byte) {
          tb_checksum = (tb_checksum << 8u) | cb_data.extract(nof_new_bits + i_byte * 8u, 8u);
        }
      }
      tb_offset += nof_new_bits;
    }

    ocudu_assert(tb_offset == tb_data.size(), "All TB bits should be filled.");
    return tb_checksum;
  }

  void run_tb_decode()
  {
    const unsigned modulation_order = get_bits_per_symbol(current_config.mod);
    ocudu_assert(softbits_count % modulation_order == 0, "PUSCH softbits not divisible by modulation order.");

    const unsigned tb_size_bits = static_cast<unsigned>(transport_block.size()) * A10_BITS_PER_BYTE;

    segmenter_config seg_cfg = {.transport_block_size = units::bytes(transport_block.size()),
                                .base_graph           = current_config.base_graph,
                                .rv                   = current_config.rv,
                                .mod                  = current_config.mod,
                                .Nref                 = current_config.Nref,
                                .nof_layers           = current_config.nof_layers,
                                .nof_ch_symbols       = softbits_count / modulation_order};

    span<const log_likelihood_ratio> llrs = span<const log_likelihood_ratio>(softbits_buffer).first(softbits_count);
    codeblock_llrs.clear();
    segmenter->segment(codeblock_llrs, llrs, seg_cfg);

    const unsigned nof_cbs = static_cast<unsigned>(codeblock_llrs.size());
    ocudu_assert(nof_cbs == softbuffer->get_nof_codeblocks(), "Codeblock count mismatch.");

    span<bool> cb_crcs = softbuffer->get_codeblocks_crc();
    if (current_config.new_data) {
      ocuduvec::zero(cb_crcs);
      std::fill_n(cb_stats.begin(), nof_cbs, 0u);
    }

    crc_calculator* block_crc = select_cb_crc(crc_set, tb_size_bits, nof_cbs);

    ++total_tbs;
    total_cbs += nof_cbs;

    // Check hardware eligibility for this TB.
    bool hw_eligible = (dev != nullptr) && has_ext_dec && (use_ddr4_harq || current_config.new_data);
    if (hw_eligible) {
      for (unsigned cb_id = 0; cb_id != nof_cbs; ++cb_id) {
        if (cb_crcs[cb_id]) {
          continue;
        }
        const auto&    cb_llrs = codeblock_llrs[cb_id].first;
        const auto&    cb_meta = codeblock_llrs[cb_id].second;
        const uint16_t z_val   = static_cast<uint16_t>(cb_meta.tb_common.lifting_size);
        const uint8_t  q_m     = static_cast<uint8_t>(get_bits_per_symbol(cb_meta.tb_common.mod));
        const uint32_t e_bits  = static_cast<uint32_t>(cb_llrs.size());
        if (!a10fec_is_valid_z(z_val) || e_bits == 0u || e_bits > A10FEC_DEC_MAX_E ||
            (q_m != 1u && q_m != 2u && q_m != 4u && q_m != 6u && q_m != 8u) || (e_bits % q_m) != 0u) {
          hw_eligible = false;
          break;
        }
      }
    }

    // Optional VERIFY mode: preserve initial CRC flags before HW modifies them.
    static_vector<bool, MAX_NOF_SEGMENTS> init_cb_crcs;
    if (verify_mode && hw_eligible) {
      init_cb_crcs.assign(cb_crcs.begin(), cb_crcs.end());
    }

    bool used_hw = false;
    if (hw_eligible) {
      batch_params.clear();
      batch_cb_ids.clear();
      batch_out_bits.clear();
      batch_out_bytes.clear();
      // Pre-allocate BEFORE storing raw .data() pointers in batch_params[i].dst
      // so hw_cb_out never reallocates mid-loop!
      if (hw_cb_out.size() < nof_cbs) {
        hw_cb_out.resize(nof_cbs);
      }

      const uint8_t  crc_req    = (nof_cbs > 1u) ? A10FEC_CRC_DROP_24B : A10FEC_CRC_NONE;
      const uint16_t iter_limit = static_cast<uint16_t>(std::min(current_config.nof_ldpc_iterations, 63u));
      const uint8_t  early_stop = current_config.use_early_stop ? 1u : 0u;

      for (unsigned cb_id = 0; cb_id != nof_cbs; ++cb_id) {
        if (cb_crcs[cb_id]) {
          // Already passed CRC on an earlier HARQ transmission; skip re-decoding.
          continue;
        }

        const auto&    cb_llrs = codeblock_llrs[cb_id].first;
        const auto&    cb_meta = codeblock_llrs[cb_id].second;
        const uint8_t  bg_num  = (cb_meta.tb_common.base_graph == ldpc_base_graph_type::BG1) ? 1u : 2u;
        const uint16_t z_val   = static_cast<uint16_t>(cb_meta.tb_common.lifting_size);
        const uint32_t k_bits  = a10fec_k_bits(bg_num, z_val);
        const uint32_t n_short = a10fec_n_short_bits(bg_num, z_val);
        const uint32_t ncb     = (cb_meta.tb_common.Nref > 0u) ? std::min(cb_meta.tb_common.Nref, n_short) : n_short;
        const uint16_t filler  = static_cast<uint16_t>(cb_meta.cb_specific.nof_filler_bits);
        const uint32_t kp_bits = k_bits - filler;
        const uint32_t out_b   = (crc_req == A10FEC_CRC_DROP_24B) ? (kp_bits - 24u) : kp_bits;
        const uint32_t dst_len = (out_b + 7u) / 8u;

        // DTX guard: reject all-zero incoming LLRs on new transmissions before hardware decode.
        if (current_config.new_data && !has_any_nonzero_llr(cb_llrs)) {
          if (use_ddr4_harq) {
            const uint32_t slot = softbuffer->get_absolute_codeblock_id(cb_id) & (A10FEC_HARQ_NUM_SLOTS - 1u);
            g_harq_slot_tag[slot].fetch_add(1u, std::memory_order_acq_rel);
          }
          cb_stats[cb_id] = current_config.nof_ldpc_iterations;
          continue;
        }

        const size_t bidx = batch_params.size();

        a10fec_decode_params_t p{};
        p.bg              = bg_num;
        p.z               = z_val;
        p.rv              = static_cast<uint8_t>(cb_meta.tb_common.rv);
        p.q_m             = static_cast<uint8_t>(get_bits_per_symbol(cb_meta.tb_common.mod));
        p.n_filler        = filler;
        p.e_bits          = static_cast<uint32_t>(cb_llrs.size());
        p.ncb             = ncb;
        p.crc_request     = crc_req;
        p.iteration_limit = iter_limit;
        p.early_stop      = early_stop;
        p.cb_index        = static_cast<uint16_t>(cb_id);
        p.llrs            = reinterpret_cast<const int8_t*>(cb_llrs.data());
        p.dst             = hw_cb_out[bidx].data();
        p.dst_cap         = dst_len;

        if (use_ddr4_harq) {
          const uint32_t slot = softbuffer->get_absolute_codeblock_id(cb_id) & (A10FEC_HARQ_NUM_SLOTS - 1u);
          uint8_t        tag  = 0u;
          if (current_config.new_data) {
            tag = static_cast<uint8_t>(g_harq_slot_tag[slot].fetch_add(1u, std::memory_order_acq_rel) + 1u);
          } else {
            tag = g_harq_slot_tag[slot].load(std::memory_order_acquire);
            ++harq_retrans_cbs;
          }
          p.flags          = A10FEC_DESC_FLAG_HARQ_COMBINE_IN;
          p.absolute_cb_id = static_cast<uint64_t>(slot);
          p.harq_id        = static_cast<uint64_t>(tag);
        } else {
          p.flags          = 0u;
          p.absolute_cb_id = static_cast<uint64_t>(cb_id);
          p.harq_id        = 0ull;
        }

        batch_params.push_back(p);
        batch_cb_ids.push_back(cb_id);
        batch_out_bits.push_back(out_b);
        batch_out_bytes.push_back(dst_len);
      }

      if (batch_params.empty()) {
        // Every CB was either already CRC-OK or DTX all-zero.
        used_hw = true;
      } else {
        batch_results.resize(batch_params.size());
        int rc = a10fec_decode_batch(
            dev, batch_params.data(), static_cast<uint32_t>(batch_params.size()), batch_results.data());
        if (rc == 0) {
          used_hw = true;
          batched_cbs += batch_params.size();

          for (size_t i = 0; i != batch_params.size(); ++i) {
            const unsigned                cb_id   = batch_cb_ids[i];
            const unsigned                out_b   = batch_out_bits[i];
            const unsigned                dst_len = batch_out_bytes[i];
            const a10fec_decode_result_t& res     = batch_results[i];

            if (!res.converged || res.output_length != dst_len) {
              cb_stats[cb_id] = current_config.nof_ldpc_iterations;
              continue;
            }

            if ((out_b & 7u) != 0u) {
              const uint8_t tail_mask = static_cast<uint8_t>(0xFFu << (8u - (out_b & 7u)));
              hw_cb_out[i][dst_len - 1u] &= tail_mask;
            }

            if (nof_cbs > 1u) {
              // Hardware evaluated CRC-24B and stripped it (DROP_24B).
              if (res.crc_result == 1u) {
                bit_buffer cb_data = softbuffer->get_codeblock_data_bits(cb_id, out_b);
                std::memcpy(cb_data.get_buffer().data(), hw_cb_out[i].data(), dst_len);
                cb_crcs[cb_id]  = true;
                cb_stats[cb_id] = (res.actual_iters == 0u) ? 1u : static_cast<unsigned>(res.actual_iters);
              } else {
                cb_stats[cb_id] = current_config.nof_ldpc_iterations;
              }
            } else {
              // Single-CB TB: verify TB CRC-16 or CRC-24A on host over K' bits.
              bit_buffer cb_view = bit_buffer::from_bytes(span<uint8_t>(hw_cb_out[i].data(), dst_len)).first(out_b);
              if (block_crc->calculate(cb_view) == 0u) {
                bit_buffer cb_data = softbuffer->get_codeblock_data_bits(0u, tb_size_bits);
                std::memcpy(cb_data.get_buffer().data(), hw_cb_out[i].data(), transport_block.size());
                cb_crcs[0]  = true;
                cb_stats[0] = (res.actual_iters == 0u) ? 1u : static_cast<unsigned>(res.actual_iters);
              } else {
                cb_stats[0] = current_config.nof_ldpc_iterations;
              }
            }
          }
        }
      }
    }

    if (!used_hw) {
      ++fallback_tbs;
      run_sw_fallback(cb_crcs, nof_cbs, block_crc);
    }

    // Assemble TB and check global TB CRC-24A (for multi-CB TBs).
    pusch_decoder_result stats;
    stats.tb_crc_ok            = false;
    stats.nof_codeblocks_total = nof_cbs;
    stats.ldpc_decoder_stats.reset();
    std::for_each_n(cb_stats.begin(), nof_cbs, [&stats](unsigned v) { stats.ldpc_decoder_stats.update(v); });

    if (nof_cbs == 1u) {
      stats.tb_crc_ok = cb_crcs[0];
      if (stats.tb_crc_ok) {
        const bit_buffer cb_data = softbuffer->get_codeblock_data_bits(0u, tb_size_bits);
        ocuduvec::copy(transport_block, cb_data.get_buffer());
      }
    } else if (std::all_of(cb_crcs.begin(), cb_crcs.end(), [](bool ok) { return ok; })) {
      unsigned   tb_checksum = concatenate_codeblocks(transport_block, nof_cbs);
      bit_buffer tb_data     = bit_buffer::from_bytes(transport_block);
      if (crc_set.crc24A->calculate(tb_data) == tb_checksum) {
        stats.tb_crc_ok = true;
      } else {
        softbuffer->reset_codeblocks_crc();
      }
    }

    // Optional bit-exact verification against pure SW NEON path (OCUDU_A10_VERIFY=1).
    if (verify_mode && used_hw) {
      std::vector<uint8_t> hw_tb_copy(transport_block.begin(), transport_block.end());
      bool                 hw_ok_flag = stats.tb_crc_ok;

      // Restore initial CB CRCs and run pure SW fallback into transport_block.
      std::copy(init_cb_crcs.begin(), init_cb_crcs.end(), cb_crcs.begin());
      run_sw_fallback(cb_crcs, nof_cbs, block_crc);

      bool sw_ok_flag = false;
      if (nof_cbs == 1u) {
        sw_ok_flag = cb_crcs[0];
        if (sw_ok_flag) {
          const bit_buffer cb_data = softbuffer->get_codeblock_data_bits(0u, tb_size_bits);
          ocuduvec::copy(transport_block, cb_data.get_buffer());
        }
      } else if (std::all_of(cb_crcs.begin(), cb_crcs.end(), [](bool ok) { return ok; })) {
        unsigned   tb_checksum = concatenate_codeblocks(transport_block, nof_cbs);
        bit_buffer tb_data     = bit_buffer::from_bytes(transport_block);
        if (crc_set.crc24A->calculate(tb_data) == tb_checksum) {
          sw_ok_flag = true;
        } else {
          softbuffer->reset_codeblocks_crc();
        }
      }

      if (hw_ok_flag != sw_ok_flag ||
          (hw_ok_flag && std::memcmp(hw_tb_copy.data(), transport_block.data(), transport_block.size()) != 0)) {
        ++compare_mismatch;
        stats.tb_crc_ok = sw_ok_flag;
      } else if (hw_ok_flag) {
        std::memcpy(transport_block.data(), hw_tb_copy.data(), transport_block.size());
      }
    }

    // Transfer state to stack before notifying (decoder may be reused immediately in callback).
    bool                    last_repetition   = current_config.last_repetition;
    unique_rx_buffer        current_rm_buffer = std::move(softbuffer);
    pusch_decoder_notifier* notifier          = std::exchange(result_notifier, nullptr);

    notifier->on_sch_data(stats);

    if (stats.tb_crc_ok && last_repetition) {
      current_rm_buffer.release();
    } else {
      current_rm_buffer.unlock();
    }
  }

  static constexpr size_t max_cb_out_bytes = (22u * 384u) / 8u; // 1056 B

  ocudulog::basic_logger&                                     logger;
  std::unique_ptr<ldpc_segmenter_rx>                          segmenter;
  std::shared_ptr<pusch_decoder_impl::codeblock_decoder_pool> decoder_pool;
  pusch_decoder_impl::sch_crc                                 crc_set;
  task_executor*                                              executor = nullptr;

  std::vector<log_likelihood_ratio>                       softbits_buffer;
  static_vector<described_rx_codeblock, MAX_NOF_SEGMENTS> codeblock_llrs;
  std::array<unsigned, MAX_NOF_SEGMENTS>                  cb_stats{};
  unsigned                                                softbits_count = 0;
  std::optional<units::bits>                              nof_ulsch_softbits;

  span<uint8_t>           transport_block;
  unique_rx_buffer        softbuffer;
  pusch_decoder_notifier* result_notifier = nullptr;
  configuration           current_config{};

  // Reusable per-TB batch buffers (zero hot-path allocations after warmup)
  std::vector<a10fec_decode_params_t>             batch_params;
  std::vector<a10fec_decode_result_t>             batch_results;
  std::vector<unsigned>                           batch_cb_ids;
  std::vector<unsigned>                           batch_out_bits;
  std::vector<unsigned>                           batch_out_bytes;
  std::vector<std::array<uint8_t, max_cb_out_bytes>> hw_cb_out;

  a10fec_dev_t* dev              = nullptr;
  bool          has_ext_dec      = false;
  uint8_t       num_dec_cores    = 0u;
  bool          use_ddr4_harq    = false;
  bool          verify_mode      = false;
  bool          harq_env_enabled = true;

  uint64_t total_tbs        = 0;
  uint64_t total_cbs        = 0;
  uint64_t batched_cbs      = 0;
  uint64_t harq_retrans_cbs = 0;
  uint64_t fallback_tbs     = 0;
  uint64_t compare_mismatch = 0;
};

} // namespace

std::unique_ptr<pusch_decoder>
ocudu::create_pusch_decoder_a10(std::unique_ptr<ldpc_segmenter_rx>                          segmenter,
                                std::shared_ptr<pusch_decoder_impl::codeblock_decoder_pool> decoder_pool,
                                pusch_decoder_impl::sch_crc                                 crc_set,
                                task_executor*                                              executor,
                                unsigned                                                    nof_prb,
                                unsigned                                                    nof_layers)
{
  return std::make_unique<pusch_decoder_a10>(
      std::move(segmenter), std::move(decoder_pool), std::move(crc_set), executor, nof_prb, nof_layers);
}
