// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "ldpc_decoder_a10.h"
#include "liba10fec.h"
#include "ocudu/adt/bit_buffer.h"
#include "ocudu/support/ocudu_assert.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <type_traits>

using namespace ocudu;

static_assert(sizeof(log_likelihood_ratio) == sizeof(int8_t),
              "OCUDU log_likelihood_ratio must be 1-byte int8_t for zero-copy A10 DMA");
static_assert(std::is_trivially_copyable_v<log_likelihood_ratio>,
              "OCUDU log_likelihood_ratio must be trivially copyable");

namespace {

thread_local bool g_a10_dec_sw_bypass = false;

bool env_flag_enabled(const char* name)
{
  const char* val = std::getenv(name);
  return (val != nullptr) && (*val != '\0') && (std::atoi(val) != 0);
}

class ldpc_decoder_a10 final : public ldpc_decoder
{
public:
  ldpc_decoder_a10(std::unique_ptr<ldpc_decoder> fallback_, bool force_decoding_) :
    fallback(std::move(fallback_)),
    force_decoding(force_decoding_),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY"))
  {
    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_ext_dec = caps.has_ext_dec;
        }
        if (!has_ext_dec) {
          std::fprintf(stderr, "A10 LDPC decoder: device %s lacks ext_dec capability; falling back to SW\n", bdf);
        }
      } else {
        std::fprintf(stderr, "A10 LDPC decoder: failed to open device %s; falling back to SW\n", bdf);
      }
    }
  }

  ~ldpc_decoder_a10() override
  {
    if (hw_ok != 0 || unsupported_fallback != 0 || device_fallback != 0 || compare_mismatch != 0) {
      std::fprintf(stderr,
                   "A10_LDPC_DEC_STATS hw_ok=%llu unsupported_fallback=%llu device_fallback=%llu compare_mismatch=%llu\n",
                   static_cast<unsigned long long>(hw_ok),
                   static_cast<unsigned long long>(unsupported_fallback),
                   static_cast<unsigned long long>(device_fallback),
                   static_cast<unsigned long long>(compare_mismatch));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  std::optional<unsigned> decode(bit_buffer&                      output,
                                 span<const log_likelihood_ratio> input,
                                 crc_calculator*                  crc,
                                 const configuration&             cfg) override
  {
    if (g_a10_dec_sw_bypass) {
      return fallback->decode(output, input, crc, cfg);
    }

    if (dev == nullptr) {
      ++device_fallback;
      return fallback->decode(output, input, crc, cfg);
    }
    if (!has_ext_dec) {
      ++unsupported_fallback;
      return fallback->decode(output, input, crc, cfg);
    }

    const uint8_t  bg_num = (cfg.base_graph == ldpc_base_graph_type::BG1) ? 1u : 2u;
    const uint16_t z_val  = static_cast<uint16_t>(cfg.lifting_size);
    if (!a10fec_is_valid_z(z_val)) {
      ++unsupported_fallback;
      return fallback->decode(output, input, crc, cfg);
    }

    const uint32_t k_bits    = a10fec_k_bits(bg_num, z_val);
    const uint32_t n_short   = a10fec_n_short_bits(bg_num, z_val);
    const uint32_t dst_bytes = (k_bits + 7u) / 8u;

    if (output.size() != k_bits || input.empty() || input.size() > n_short || cfg.nof_filler_bits > k_bits) {
      ++unsupported_fallback;
      return fallback->decode(output, input, crc, cfg);
    }

    // Preserve OCUDU's exact all-zero / short non-zero LLR contract (ldpc_decoder.h):
    // if fewer than message_length LLRs are non-zero and force_decoding is false,
    // fail immediately and set output bits to 1 when CRC is checked externally.
    const log_likelihood_ratio* last_nz =
        std::find_if(input.rbegin(), input.rend(), [](const log_likelihood_ratio& llr) { return llr != 0; }).base();
    const unsigned effective_input_size = static_cast<unsigned>(std::distance(input.begin(), last_nz));
    if (effective_input_size < k_bits && !force_decoding) {
      if (crc == nullptr) {
        output.one();
      }
      ++hw_ok;
      return std::nullopt;
    }

    const unsigned nof_significant_bits = k_bits - cfg.nof_filler_bits;

    // OCUDU's ldpc_rate_dematcher has already dematched `input` into circular-buffer
    // order (starting after the 2*Z punctured systematic bits) AND populated filler
    // positions in place with +LLR_INFTY (+127). Therefore we pass rv=0, q_m=1,
    // e_bits=ncb=input.size(), and n_filler=0 so hardware preserves exact circular
    // buffer indexing without skipping filler slots.
    //
    // Sign convention verified identical: OCUDU +int8 = bit 0, -int8 = bit 1 == A10 RTL.
    const bool hw_crc24b =
        (crc != nullptr) && (crc->get_generator_poly() == crc_generator_poly::CRC24B) && (cfg.nof_filler_bits == 0u);

    a10fec_decode_params_t params{};
    params.bg              = bg_num;
    params.z               = z_val;
    params.rv              = 0u;
    params.q_m             = 1u;
    params.n_filler        = 0u;
    params.e_bits          = static_cast<uint32_t>(input.size());
    params.ncb             = static_cast<uint32_t>(input.size());
    params.crc_request     = hw_crc24b ? A10FEC_CRC_CHECK_24B : A10FEC_CRC_NONE;
    params.iteration_limit = static_cast<uint16_t>(std::min(cfg.max_iterations, 63u));
    params.early_stop      = 1u;
    params.flags           = 0u;
    params.cb_index        = 0u;
    params.absolute_cb_id  = 0ull;
    params.harq_id         = 0ull;
    params.llrs            = reinterpret_cast<const int8_t*>(input.data());
    params.dst             = hw_packed.data();
    params.dst_cap         = dst_bytes;

    a10fec_decode_result_t res{};
    if (a10fec_decode_cb(dev, &params, &res) != 0) {
      ++device_fallback;
      return fallback->decode(output, input, crc, cfg);
    }

    std::optional<unsigned> hw_ret = std::nullopt;
    if (res.converged && res.output_length == dst_bytes) {
      span<uint8_t> out_bytes = output.get_buffer();
      std::memcpy(out_bytes.data(), hw_packed.data(), dst_bytes);
      if ((k_bits & 7u) != 0u) {
        const uint8_t tail_mask = static_cast<uint8_t>(0xFFu << (8u - (k_bits & 7u)));
        out_bytes[dst_bytes - 1u] &= tail_mask;
      }

      bool ok = true;
      if (crc != nullptr) {
        ok = (crc->calculate(output.first(nof_significant_bits)) == 0u);
      }
      if (ok) {
        hw_ret = (res.actual_iters == 0u) ? 1u : static_cast<unsigned>(res.actual_iters);
      }
    }

    if (verify_mode) {
      dynamic_bit_buffer      sw_output(k_bits);
      std::optional<unsigned> sw_ret = fallback->decode(sw_output, input, crc, cfg);

      bool mismatch = false;
      if (hw_ret.has_value() && sw_ret.has_value()) {
        if (output.first(nof_significant_bits) != sw_output.first(nof_significant_bits)) {
          mismatch = true;
        }
      } else if (sw_ret.has_value() != hw_ret.has_value()) {
        mismatch = true;
      }

      if (mismatch) {
        ++compare_mismatch;
        std::memcpy(output.get_buffer().data(), sw_output.get_buffer().data(), dst_bytes);
        return sw_ret;
      }
    }

    ++hw_ok;
    return hw_ret;
  }

private:
  static constexpr size_t max_out_bytes = (22u * 384u) / 8u; // 1056 B

  std::unique_ptr<ldpc_decoder> fallback;
  a10fec_dev_t*                 dev            = nullptr;
  bool                          has_ext_dec    = false;
  bool                          force_decoding = false;
  bool                          verify_mode    = false;

  std::array<uint8_t, max_out_bytes> hw_packed{};

  uint64_t hw_ok                = 0;
  uint64_t unsupported_fallback = 0;
  uint64_t device_fallback      = 0;
  uint64_t compare_mismatch     = 0;
};

} // namespace

ocudu::ldpc_decoder_a10_sw_bypass_guard::ldpc_decoder_a10_sw_bypass_guard() : prev(g_a10_dec_sw_bypass)
{
  g_a10_dec_sw_bypass = true;
}

ocudu::ldpc_decoder_a10_sw_bypass_guard::~ldpc_decoder_a10_sw_bypass_guard()
{
  g_a10_dec_sw_bypass = prev;
}

std::unique_ptr<ldpc_decoder> ocudu::create_ldpc_decoder_a10(std::unique_ptr<ldpc_decoder> fallback,
                                                             bool                          force_decoding)
{
  return std::make_unique<ldpc_decoder_a10>(std::move(fallback), force_decoding);
}
