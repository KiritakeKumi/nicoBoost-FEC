// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "pdsch_encoder_a10.h"
#include "../../channel_coding/ldpc/ldpc_encoder_a10.h"
#include "../../channel_coding/ldpc/liba10fec.h"
#include "ocudu/adt/bit_buffer.h"
#include "ocudu/ocuduvec/bit.h"
#include "ocudu/phy/support/resource_grid_mapper.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_segmenter_buffer.h"
#include "ocudu/phy/upper/codeblock_metadata.h"
#include "ocudu/ran/pdsch/pdsch_constants.h"
#include "ocudu/support/ocudu_assert.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace ocudu;

namespace {

constexpr uint32_t A10_ENC_MAX_E_BITS = 0x000FFFFFu;

bool env_flag_enabled(const char* name, bool default_val)
{
  const char* val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return default_val;
  }
  return std::atoi(val) != 0;
}

bool is_cb_enc_eligible(const codeblock_metadata& cb_meta, unsigned rm_length, uint32_t staging_bytes)
{
  const uint8_t  bg_num    = (cb_meta.tb_common.base_graph == ldpc_base_graph_type::BG1) ? 1u : 2u;
  const uint16_t z_val     = static_cast<uint16_t>(cb_meta.tb_common.lifting_size);
  const uint8_t  q_m       = static_cast<uint8_t>(get_bits_per_symbol(cb_meta.tb_common.mod));
  const uint32_t dst_bytes = (rm_length + 7u) / 8u;
  const uint32_t k_bits    = a10fec_k_bits(bg_num, z_val);
  const uint32_t src_bytes = (k_bits >= cb_meta.cb_specific.nof_filler_bits)
                                 ? ((k_bits - cb_meta.cb_specific.nof_filler_bits + 7u) / 8u)
                                 : 0u;

  if (!a10fec_is_valid_z(z_val) || rm_length == 0u || rm_length > A10_ENC_MAX_E_BITS) {
    return false;
  }
  if ((q_m != 1u && q_m != 2u && q_m != 4u && q_m != 6u && q_m != 8u) || (rm_length % q_m) != 0u) {
    return false;
  }
  // Ensure a single CB fits comfortably inside one staging RAM window.
  if (src_bytes + dst_bytes + 512u > staging_bytes) {
    return false;
  }
  return true;
}

void build_cb_encode_param(a10fec_encode_params_t&   p,
                           const codeblock_metadata& cb_meta,
                           unsigned                  cb_index,
                           unsigned                  rm_length,
                           const uint8_t*            src_ptr,
                           uint8_t*                  dst_ptr)
{
  const uint8_t  bg_num    = (cb_meta.tb_common.base_graph == ldpc_base_graph_type::BG1) ? 1u : 2u;
  const uint16_t z_val     = static_cast<uint16_t>(cb_meta.tb_common.lifting_size);
  const uint32_t k_bits    = a10fec_k_bits(bg_num, z_val);
  const uint32_t n_short   = a10fec_n_short_bits(bg_num, z_val);
  const uint32_t ncb       = (cb_meta.tb_common.Nref > 0u) ? std::min(cb_meta.tb_common.Nref, n_short) : n_short;
  const uint16_t n_filler  = static_cast<uint16_t>(cb_meta.cb_specific.nof_filler_bits);
  const uint32_t kp_bits   = k_bits - n_filler;
  const uint32_t src_bytes = (kp_bits + 7u) / 8u;
  const uint32_t dst_bytes = (rm_length + 7u) / 8u;

  p             = {};
  p.bg          = bg_num;
  p.z           = z_val;
  p.rv          = static_cast<uint8_t>(cb_meta.tb_common.rv);
  p.q_m         = static_cast<uint8_t>(get_bits_per_symbol(cb_meta.tb_common.mod));
  p.n_filler    = n_filler;
  p.e_bits      = rm_length;
  p.ncb         = ncb;
  p.crc_request = A10FEC_CRC_NONE; // OCUDU segmenter already attaches TB/CB CRC into cb_data
  p.cb_index    = static_cast<uint16_t>(cb_index);
  p.src         = src_ptr;
  p.src_len     = src_bytes;
  p.dst         = dst_ptr;
  p.dst_cap     = dst_bytes;
}

// =============================================================================
// 1. TB-Level Batched pdsch_encoder Implementation
// =============================================================================
class pdsch_encoder_a10 final : public pdsch_encoder
{
public:
  pdsch_encoder_a10(std::unique_ptr<ldpc_segmenter_tx> segmenter_,
                    std::unique_ptr<ldpc_encoder>      encoder_,
                    std::unique_ptr<ldpc_rate_matcher> rate_matcher_) :
    segmenter(std::move(segmenter_)),
    encoder(std::move(encoder_)),
    rate_matcher(std::move(rate_matcher_)),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY", false))
  {
    ocudu_assert(segmenter && encoder && rate_matcher, "Invalid PDSCH encoder dependencies.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_ext_enc   = caps.has_ext_enc;
          staging_bytes = caps.staging_bytes;
        }
      }
    }
  }

  ~pdsch_encoder_a10() override
  {
    if (total_tbs != 0 || total_cbs != 0 || fallback_tbs != 0 || compare_mismatch != 0) {
      std::fprintf(stderr,
                   "A10_PDSCH_ENC_STATS (pdsch_encoder) total_tbs=%llu total_cbs=%llu batched_cbs=%llu "
                   "fallback_tbs=%llu compare_mismatch=%llu\n",
                   static_cast<unsigned long long>(total_tbs),
                   static_cast<unsigned long long>(total_cbs),
                   static_cast<unsigned long long>(batched_cbs),
                   static_cast<unsigned long long>(fallback_tbs),
                   static_cast<unsigned long long>(compare_mismatch));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  void encode(span<uint8_t> codeword, span<const uint8_t> transport_block, const configuration& config) override
  {
    segmenter_config seg_cfg = {.transport_block_size = units::bytes(transport_block.size()),
                                .base_graph           = config.base_graph,
                                .rv                   = config.rv,
                                .mod                  = config.mod,
                                .Nref                 = config.Nref,
                                .nof_layers           = config.nof_layers,
                                .nof_ch_symbols       = config.nof_ch_symbols};

    const ldpc_segmenter_buffer& seg_buf = segmenter->new_transmission(seg_cfg);
    const unsigned               nof_cbs = seg_buf.get_nof_codeblocks();
    const units::bits            cb_size = seg_buf.get_segment_length();
    cb_data.resize(cb_size.value());

    ++total_tbs;
    total_cbs += nof_cbs;

    bool eligible = (dev != nullptr) && has_ext_enc && (nof_cbs > 0u);
    if (eligible) {
      for (unsigned i_cb = 0; i_cb != nof_cbs; ++i_cb) {
        if (!is_cb_enc_eligible(seg_buf.get_cb_metadata(i_cb), seg_buf.get_rm_length(i_cb), staging_bytes)) {
          eligible = false;
          break;
        }
      }
    }

    bool used_hw = false;
    if (eligible) {
      if (in_bufs.size() < nof_cbs) {
        in_bufs.resize(nof_cbs);
      }
      if (out_bufs.size() < nof_cbs) {
        out_bufs.resize(nof_cbs);
      }
      batch_params.resize(nof_cbs);
      batch_results.resize(nof_cbs);

      for (unsigned i_cb = 0; i_cb != nof_cbs; ++i_cb) {
        const codeblock_metadata cb_meta   = seg_buf.get_cb_metadata(i_cb);
        const unsigned           rm_length = seg_buf.get_rm_length(i_cb);
        const unsigned           dst_bytes = (rm_length + 7u) / 8u;
        const unsigned           kp_bits   = cb_size.value() - cb_meta.cb_specific.nof_filler_bits;
        const unsigned           src_bytes = (kp_bits + 7u) / 8u;

        seg_buf.read_codeblock(cb_data, transport_block, i_cb);
        std::memcpy(in_bufs[i_cb].data(), cb_data.get_buffer().data(), src_bytes);
        if ((kp_bits & 7u) != 0u) {
          in_bufs[i_cb][src_bytes - 1u] &= static_cast<uint8_t>(0xFFu << (8u - (kp_bits & 7u)));
        }
        if (out_bufs[i_cb].size() < dst_bytes) {
          out_bufs[i_cb].resize(dst_bytes);
        }

        build_cb_encode_param(batch_params[i_cb], cb_meta, i_cb, rm_length, in_bufs[i_cb].data(), out_bufs[i_cb].data());
      }

      if (a10fec_encode_batch(dev, batch_params.data(), nof_cbs, batch_results.data()) == 0) {
        used_hw = true;
        batched_cbs += nof_cbs;
        unsigned offset = 0;
        for (unsigned i_cb = 0; i_cb != nof_cbs; ++i_cb) {
          const unsigned rm_length = seg_buf.get_rm_length(i_cb);
          ocudu_assert(offset + rm_length <= codeword.size(), "Wrong codeword length.");
          a10fec_unpack_msb_bits(codeword.data() + offset, out_bufs[i_cb].data(), 0u, rm_length);
          offset += rm_length;
        }
      }
    }

    if (!used_hw || verify_mode) {
      ldpc_encoder_a10_sw_bypass_guard sw_guard;
      std::vector<uint8_t>             sw_cw;
      span<uint8_t>                    target_cw = codeword;
      if (used_hw && verify_mode) {
        sw_cw.resize(codeword.size());
        target_cw = sw_cw;
      } else {
        ++fallback_tbs;
      }

      unsigned offset = 0;
      for (unsigned i_cb = 0; i_cb != nof_cbs; ++i_cb) {
        const codeblock_metadata cb_meta   = seg_buf.get_cb_metadata(i_cb);
        const unsigned           rm_length = seg_buf.get_rm_length(i_cb);
        seg_buf.read_codeblock(cb_data, transport_block, i_cb);

        ldpc_encoder::configuration ldpc_cfg = {.base_graph   = cb_meta.tb_common.base_graph,
                                                .lifting_size = cb_meta.tb_common.lifting_size,
                                                .Nref         = cb_meta.tb_common.Nref};
        const ldpc_encoder_buffer&  rm_buf   = encoder->encode(cb_data, ldpc_cfg);
        codeblock_packed.resize(rm_length);
        rate_matcher->rate_match(codeblock_packed, rm_buf, cb_meta);
        ocuduvec::bit_unpack(target_cw.subspan(offset, rm_length), codeblock_packed);
        offset += rm_length;
      }

      if (used_hw && verify_mode) {
        if (std::memcmp(codeword.data(), sw_cw.data(), codeword.size()) != 0) {
          ++compare_mismatch;
          std::memcpy(codeword.data(), sw_cw.data(), codeword.size());
        }
      }
    }
  }

private:
  static constexpr size_t max_cb_in_bytes = (22u * 384u) / 8u; // 1056 B

  std::unique_ptr<ldpc_segmenter_tx> segmenter;
  std::unique_ptr<ldpc_encoder>      encoder;
  std::unique_ptr<ldpc_rate_matcher> rate_matcher;

  static_bit_buffer<ldpc::MAX_CODEBLOCK_SIZE>                    cb_data;
  static_bit_buffer<pdsch_constants::CODEWORD_MAX_SIZE.value()>  codeblock_packed;
  std::vector<std::array<uint8_t, max_cb_in_bytes>>              in_bufs;
  std::vector<std::vector<uint8_t>>                              out_bufs;
  std::vector<a10fec_encode_params_t>                            batch_params;
  std::vector<a10fec_encode_result_t>                            batch_results;

  a10fec_dev_t* dev           = nullptr;
  bool          has_ext_enc   = false;
  uint32_t      staging_bytes = 131072u;
  bool          verify_mode   = false;

  uint64_t total_tbs        = 0;
  uint64_t total_cbs        = 0;
  uint64_t batched_cbs      = 0;
  uint64_t fallback_tbs     = 0;
  uint64_t compare_mismatch = 0;
};

// =============================================================================
// 2. CB-Batch-Level pdsch_block_processor Implementation (used by gNB flexible PDSCH)
// =============================================================================
class pdsch_block_processor_a10 final : public pdsch_block_processor,
                                        private resource_grid_mapper::symbol_buffer
{
public:
  pdsch_block_processor_a10(std::unique_ptr<ldpc_encoder>            encoder_,
                            std::unique_ptr<ldpc_rate_matcher>       rate_matcher_,
                            std::unique_ptr<pseudo_random_generator> scrambler_,
                            std::unique_ptr<modulation_mapper>       modulator_) :
    encoder(std::move(encoder_)),
    rate_matcher(std::move(rate_matcher_)),
    scrambler(std::move(scrambler_)),
    modulator(std::move(modulator_)),
    phase5a_enabled(env_flag_enabled("OCUDU_A10_PHASE5A", true)),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY", false))
  {
    ocudu_assert(encoder && rate_matcher && scrambler && modulator, "Invalid PDSCH block processor dependencies.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_ext_enc   = caps.has_ext_enc;
          has_phase5a   = caps.has_phase5a;
          staging_bytes = caps.staging_bytes;
          std::fprintf(stderr,
                       "A10 PDSCH block processor: device %s ext_enc=%u phase5a=%u(en=%u) staging=%u B verify=%u\n",
                       bdf,
                       has_ext_enc ? 1u : 0u,
                       has_phase5a ? 1u : 0u,
                       phase5a_enabled ? 1u : 0u,
                       staging_bytes,
                       verify_mode ? 1u : 0u);
        }
      } else {
        std::fprintf(stderr, "A10 PDSCH block processor: failed to open %s; falling back to SW\n", bdf);
      }
    }
  }

  ~pdsch_block_processor_a10() override
  {
    if (total_batches != 0 || total_cbs != 0 || fallback_batches != 0 || compare_mismatch != 0) {
      std::fprintf(stderr,
                   "A10_PDSCH_ENC_STATS (block_processor) total_batches=%llu total_cbs=%llu batched_cbs=%llu "
                   "fused_p5a_cbs=%llu fallback_batches=%llu compare_mismatch=%llu\n",
                   static_cast<unsigned long long>(total_batches),
                   static_cast<unsigned long long>(total_cbs),
                   static_cast<unsigned long long>(batched_cbs),
                   static_cast<unsigned long long>(fused_cbs),
                   static_cast<unsigned long long>(fallback_batches),
                   static_cast<unsigned long long>(compare_mismatch));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  resource_grid_mapper::symbol_buffer& configure_new_transmission(span<const uint8_t>          data,
                                                                  unsigned                     i_cw,
                                                                  const configuration&         config,
                                                                  const ldpc_segmenter_buffer& segment_buffer_,
                                                                  unsigned                     start_i_cb_,
                                                                  unsigned                     cb_batch_len) override
  {
    segment_buffer = &segment_buffer_;
    const uint32_t c_init = (static_cast<uint32_t>(config.rnti) << 15u) + (i_cw << 14u) + config.n_id;

    modulation        = config.modulation;
    cb_size           = segment_buffer->get_segment_length();
    start_i_cb        = start_i_cb_;
    next_i_cb         = start_i_cb_;
    last_i_cb         = start_i_cb_ + cb_batch_len - 1u;
    transport_block   = data;
    codeblock_symbols = {};

    ocudu_assert(last_i_cb < segment_buffer->get_nof_codeblocks(), "PDSCH batch index out of range.");

    ++total_batches;
    total_cbs += cb_batch_len;
    hw_batch_valid = false;
    hw_batch_fused = false;

    const uint8_t q_m = static_cast<uint8_t>(get_bits_per_symbol(modulation));
    bool          eligible = (dev != nullptr) && has_ext_enc && (cb_batch_len > 0u);
    bool          can_fuse = eligible && has_phase5a && phase5a_enabled &&
                             (q_m == 2u || q_m == 4u || q_m == 6u || q_m == 8u) &&
                             (c_init <= 0x7FFFFFFFu);

    if (eligible) {
      for (unsigned k = 0; k != cb_batch_len; ++k) {
        const unsigned           i_cb      = start_i_cb + k;
        const codeblock_metadata cb_meta   = segment_buffer->get_cb_metadata(i_cb);
        const unsigned           rm_length = segment_buffer->get_rm_length(i_cb);
        if (!is_cb_enc_eligible(cb_meta, rm_length, staging_bytes)) {
          eligible = false;
          can_fuse = false;
          break;
        }
        if (can_fuse) {
          const uint32_t kp_bits   = cb_size.value() - cb_meta.cb_specific.nof_filler_bits;
          const uint32_t src_bytes = (kp_bits + 7u) / 8u;
          const uint32_t ci8_bytes = 2u * (rm_length / q_m);
          if (cb_meta.cb_specific.cw_offset > 0x1FFFFFu || (src_bytes + ci8_bytes + 512u > staging_bytes)) {
            can_fuse = false;
          }
        }
      }
    }

    if (eligible) {
      if (in_bufs.size() < cb_batch_len) {
        in_bufs.resize(cb_batch_len);
      }
      if (out_bufs.size() < cb_batch_len) {
        out_bufs.resize(cb_batch_len);
      }
      batch_params.resize(cb_batch_len);
      batch_results.resize(cb_batch_len);

      cb_data_scratch.resize(cb_size.value());
      for (unsigned k = 0; k != cb_batch_len; ++k) {
        const unsigned           i_cb      = start_i_cb + k;
        const codeblock_metadata cb_meta   = segment_buffer->get_cb_metadata(i_cb);
        const unsigned           rm_length = segment_buffer->get_rm_length(i_cb);
        const unsigned           dst_bytes = can_fuse ? (2u * (rm_length / q_m)) : ((rm_length + 7u) / 8u);
        const unsigned           kp_bits   = cb_size.value() - cb_meta.cb_specific.nof_filler_bits;
        const unsigned           src_bytes = (kp_bits + 7u) / 8u;

        segment_buffer->read_codeblock(cb_data_scratch, transport_block, i_cb);
        std::memcpy(in_bufs[k].data(), cb_data_scratch.get_buffer().data(), src_bytes);
        if ((kp_bits & 7u) != 0u) {
          in_bufs[k][src_bytes - 1u] &= static_cast<uint8_t>(0xFFu << (8u - (kp_bits & 7u)));
        }
        if (out_bufs[k].size() < dst_bytes) {
          out_bufs[k].resize(dst_bytes);
        }

        build_cb_encode_param(batch_params[k], cb_meta, i_cb, rm_length, in_bufs[k].data(), out_bufs[k].data());
        if (can_fuse) {
          batch_params[k].dst_cap      = dst_bytes;
          batch_params[k].dl_scram_mod = true;
          batch_params[k].scram_c_init = c_init;
          batch_params[k].scram_offset = cb_meta.cb_specific.cw_offset;
        }
      }

      if (a10fec_encode_batch(dev, batch_params.data(), cb_batch_len, batch_results.data()) == 0) {
        hw_batch_valid = true;
        hw_batch_fused = can_fuse;
        batched_cbs += cb_batch_len;
        if (can_fuse) {
          fused_cbs += cb_batch_len;
        }
      }
    }

    // Only initialize SW Gold scrambler when needed (SW fallback, non-fused Phase 4, or verify mode).
    if (!hw_batch_valid || !hw_batch_fused || verify_mode) {
      scrambler->init(c_init);
      scrambler->advance(segment_buffer->get_cb_metadata(start_i_cb_).cb_specific.cw_offset);
    }

    if (!hw_batch_valid) {
      ++fallback_batches;
    }

    return *this;
  }

  unsigned get_max_block_size() const override
  {
    if (!codeblock_symbols.empty()) {
      return static_cast<unsigned>(codeblock_symbols.size());
    }
    if (next_i_cb != last_i_cb + 1u) {
      unsigned rm_length       = segment_buffer->get_rm_length(next_i_cb);
      unsigned bits_per_symbol = get_bits_per_symbol(modulation);
      return rm_length / bits_per_symbol;
    }
    return 0u;
  }

  bool empty() const override { return codeblock_symbols.empty() && (next_i_cb == last_i_cb + 1u); }

  span<const ci8_t> pop_symbols(unsigned block_size) override
  {
    if (codeblock_symbols.empty()) {
      new_codeblock();
    }
    ocudu_assert(block_size <= codeblock_symbols.size(), "Requested PDSCH symbol block exceeds available symbols.");
    span<ci8_t> symbols = codeblock_symbols.first(block_size);
    codeblock_symbols   = codeblock_symbols.last(codeblock_symbols.size() - block_size);
    return symbols;
  }

private:
  void new_codeblock()
  {
    const unsigned           cb_idx      = next_i_cb;
    const unsigned           rm_length   = segment_buffer->get_rm_length(cb_idx);
    const unsigned           nof_symbols = rm_length / get_bits_per_symbol(modulation);
    const unsigned           rm_bytes    = (rm_length + 7u) / 8u;
    const codeblock_metadata cb_meta     = segment_buffer->get_cb_metadata(cb_idx);

    if (hw_batch_valid && hw_batch_fused) {
      // Phase 5A fused path: FPGA already performed LDPC + RateMatch + Gold Scramble + QAM ci8_t Mod!
      const unsigned local_idx = cb_idx - start_i_cb;
      codeblock_symbols        = span<ci8_t>(temp_codeblock_symbols).first(nof_symbols);
      std::memcpy(static_cast<void*>(codeblock_symbols.data()), out_bufs[local_idx].data(), nof_symbols * sizeof(ci8_t));

      if (verify_mode) {
        ldpc_encoder_a10_sw_bypass_guard sw_guard;
        cb_data_scratch.resize(cb_size.value());
        segment_buffer->read_codeblock(cb_data_scratch, transport_block, cb_idx);
        ldpc_encoder::configuration enc_cfg = {.base_graph   = cb_meta.tb_common.base_graph,
                                               .lifting_size = cb_meta.tb_common.lifting_size,
                                               .Nref         = cb_meta.tb_common.Nref};
        const ldpc_encoder_buffer&  rm_buf  = encoder->encode(cb_data_scratch, enc_cfg);
        verify_codeblock.resize(rm_length);
        rate_matcher->rate_match(verify_codeblock, rm_buf, cb_meta);
        scrambler->apply_xor(verify_codeblock, verify_codeblock);
        span<ci8_t> sw_syms = span<ci8_t>(verify_symbols).first(nof_symbols);
        modulator->modulate(sw_syms, verify_codeblock, modulation);
        if (std::memcmp(codeblock_symbols.data(), sw_syms.data(), nof_symbols * sizeof(ci8_t)) != 0) {
          ++compare_mismatch;
          std::memcpy(static_cast<void*>(codeblock_symbols.data()),
                      static_cast<const void*>(sw_syms.data()),
                      nof_symbols * sizeof(ci8_t));
        }
      }

      ++next_i_cb;
      return;
    }

    temp_codeblock.resize(rm_length);

    if (hw_batch_valid) {
      const unsigned local_idx = cb_idx - start_i_cb;
      std::memcpy(temp_codeblock.get_buffer().data(), out_bufs[local_idx].data(), rm_bytes);
      if ((rm_length & 7u) != 0u) {
        temp_codeblock.get_buffer()[rm_bytes - 1u] &= static_cast<uint8_t>(0xFFu << (8u - (rm_length & 7u)));
      }

      if (verify_mode) {
        ldpc_encoder_a10_sw_bypass_guard sw_guard;
        cb_data_scratch.resize(cb_size.value());
        segment_buffer->read_codeblock(cb_data_scratch, transport_block, cb_idx);
        ldpc_encoder::configuration enc_cfg = {.base_graph   = cb_meta.tb_common.base_graph,
                                               .lifting_size = cb_meta.tb_common.lifting_size,
                                               .Nref         = cb_meta.tb_common.Nref};
        const ldpc_encoder_buffer&  rm_buf  = encoder->encode(cb_data_scratch, enc_cfg);
        verify_codeblock.resize(rm_length);
        rate_matcher->rate_match(verify_codeblock, rm_buf, cb_meta);
        if (temp_codeblock != verify_codeblock) {
          ++compare_mismatch;
          std::memcpy(temp_codeblock.get_buffer().data(), verify_codeblock.get_buffer().data(), rm_bytes);
        }
      }
    } else {
      ldpc_encoder_a10_sw_bypass_guard sw_guard;
      cb_data_scratch.resize(cb_size.value());
      segment_buffer->read_codeblock(cb_data_scratch, transport_block, cb_idx);
      ldpc_encoder::configuration enc_cfg = {.base_graph   = cb_meta.tb_common.base_graph,
                                             .lifting_size = cb_meta.tb_common.lifting_size,
                                             .Nref         = cb_meta.tb_common.Nref};
      const ldpc_encoder_buffer&  rm_buf  = encoder->encode(cb_data_scratch, enc_cfg);
      rate_matcher->rate_match(temp_codeblock, rm_buf, cb_meta);
    }

    scrambler->apply_xor(temp_codeblock, temp_codeblock);
    codeblock_symbols = span<ci8_t>(temp_codeblock_symbols).first(nof_symbols);
    modulator->modulate(codeblock_symbols, temp_codeblock, modulation);

    ++next_i_cb;
  }

  static constexpr size_t max_cb_in_bytes = (22u * 384u) / 8u; // 1056 B

  std::unique_ptr<ldpc_encoder>            encoder;
  std::unique_ptr<ldpc_rate_matcher>       rate_matcher;
  std::unique_ptr<pseudo_random_generator> scrambler;
  std::unique_ptr<modulation_mapper>       modulator;

  const ldpc_segmenter_buffer* segment_buffer = nullptr;
  modulation_scheme            modulation     = modulation_scheme::QPSK;
  unsigned                     start_i_cb     = 0u;
  unsigned                     next_i_cb      = 0u;
  unsigned                     last_i_cb      = 0u;
  span<ci8_t>                  codeblock_symbols;
  units::bits                  cb_size{0};
  span<const uint8_t>          transport_block;

  static_bit_buffer<ldpc::MAX_CODEBLOCK_SIZE>       cb_data_scratch;
  static_bit_buffer<ldpc::MAX_CODEBLOCK_RM_SIZE>    temp_codeblock;
  static_bit_buffer<ldpc::MAX_CODEBLOCK_RM_SIZE>    verify_codeblock;
  std::array<ci8_t, ldpc::MAX_CODEBLOCK_RM_SIZE>    temp_codeblock_symbols;
  std::array<ci8_t, ldpc::MAX_CODEBLOCK_RM_SIZE>    verify_symbols;

  std::vector<std::array<uint8_t, max_cb_in_bytes>> in_bufs;
  std::vector<std::vector<uint8_t>>                 out_bufs;
  std::vector<a10fec_encode_params_t>               batch_params;
  std::vector<a10fec_encode_result_t>               batch_results;

  a10fec_dev_t* dev             = nullptr;
  bool          has_ext_enc     = false;
  bool          has_phase5a     = false;
  bool          phase5a_enabled = true;
  uint32_t      staging_bytes   = 131072u;
  bool          verify_mode     = false;
  bool          hw_batch_valid  = false;
  bool          hw_batch_fused  = false;

  uint64_t total_batches    = 0;
  uint64_t total_cbs        = 0;
  uint64_t batched_cbs      = 0;
  uint64_t fused_cbs        = 0;
  uint64_t fallback_batches = 0;
  uint64_t compare_mismatch = 0;
};

} // namespace

std::unique_ptr<pdsch_encoder> ocudu::create_pdsch_encoder_a10(std::unique_ptr<ldpc_segmenter_tx> segmenter,
                                                               std::unique_ptr<ldpc_encoder>      encoder,
                                                               std::unique_ptr<ldpc_rate_matcher> rate_matcher)
{
  return std::make_unique<pdsch_encoder_a10>(std::move(segmenter), std::move(encoder), std::move(rate_matcher));
}

std::unique_ptr<pdsch_block_processor>
ocudu::create_pdsch_block_processor_a10(std::unique_ptr<ldpc_encoder>            encoder,
                                        std::unique_ptr<ldpc_rate_matcher>       rate_matcher,
                                        std::unique_ptr<pseudo_random_generator> scrambler,
                                        std::unique_ptr<modulation_mapper>       modulator)
{
  return std::make_unique<pdsch_block_processor_a10>(
      std::move(encoder), std::move(rate_matcher), std::move(scrambler), std::move(modulator));
}
