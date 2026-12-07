// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "ldpc_encoder_a10.h"
#include "liba10fec.h"
#include "ocudu/adt/bit_buffer.h"
#include "ocudu/support/ocudu_assert.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace ocudu;

namespace {

thread_local bool g_a10_enc_sw_bypass = false;

bool env_flag_enabled(const char* name)
{
  const char* val = std::getenv(name);
  return (val != nullptr) && (*val != '\0') && (std::atoi(val) != 0);
}

class ldpc_encoder_a10 final : public ldpc_encoder, private ldpc_encoder_buffer
{
public:
  explicit ldpc_encoder_a10(std::unique_ptr<ldpc_encoder> fallback_) :
    fallback(std::move(fallback_)), verify_mode(env_flag_enabled("OCUDU_A10_VERIFY"))
  {
    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_ext_enc = caps.has_ext_enc;
        }
        if (!has_ext_enc) {
          std::fprintf(stderr, "A10 LDPC encoder: device %s lacks ext_enc capability; falling back to SW\n", bdf);
        }
      } else {
        std::fprintf(stderr, "A10 LDPC encoder: failed to open device %s; falling back to SW\n", bdf);
      }
    }
  }

  ~ldpc_encoder_a10() override
  {
    if (hw_ok != 0 || unsupported_fallback != 0 || device_fallback != 0 || compare_mismatch != 0) {
      std::fprintf(stderr,
                   "A10_LDPC_ENC_STATS hw_ok=%llu unsupported_fallback=%llu device_fallback=%llu compare_mismatch=%llu\n",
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

  const ldpc_encoder_buffer& encode(const bit_buffer& in, const configuration& cfg) override
  {
    if (g_a10_enc_sw_bypass) {
      use_hardware = false;
      return fallback->encode(in, cfg);
    }

    const uint8_t  bg_num = (cfg.base_graph == ldpc_base_graph_type::BG1) ? 1u : 2u;
    const uint16_t z_val  = static_cast<uint16_t>(cfg.lifting_size);

    if (!a10fec_is_valid_z(z_val)) {
      ++unsupported_fallback;
      use_hardware = false;
      return fallback->encode(in, cfg);
    }

    const uint32_t k_bits      = a10fec_k_bits(bg_num, z_val);
    const uint32_t n_short     = a10fec_n_short_bits(bg_num, z_val);
    const uint32_t src_bytes   = (k_bits + 7u) / 8u;
    const uint32_t dst_bytes   = (n_short + 7u) / 8u;

    if (in.size() != k_bits) {
      ++unsupported_fallback;
      use_hardware = false;
      return fallback->encode(in, cfg);
    }

    if (dev == nullptr) {
      ++device_fallback;
      use_hardware = false;
      return fallback->encode(in, cfg);
    }
    if (!has_ext_enc) {
      ++unsupported_fallback;
      use_hardware = false;
      return fallback->encode(in, cfg);
    }

    // OCUDU bit_buffer::get_buffer() is already MSB-first within each byte, matching
    // A10 nr_ldpc_encode_chain (BIT_ORDER_MSB_IN_BYTE = 1) with zero bit-order swizzle.
    span<const uint8_t> in_bytes = in.get_buffer();
    const uint8_t*      src_ptr  = in_bytes.data();
    if ((k_bits & 7u) != 0u) {
      std::memcpy(in_scratch.data(), in_bytes.data(), src_bytes);
      const uint8_t tail_mask = static_cast<uint8_t>(0xFFu << (8u - (k_bits & 7u)));
      in_scratch[src_bytes - 1u] &= tail_mask;
      src_ptr = in_scratch.data();
    }

    // Raw LDPC encode (automatic zero-cost RM bypass in A10 hardware):
    // rv=0, q_m=1, n_filler=0, e=n_short*Z, ncb=n_short*Z, crc=NONE.
    a10fec_encode_params_t params{};
    params.bg          = bg_num;
    params.z           = z_val;
    params.rv          = 0u;
    params.q_m         = 1u;
    params.n_filler    = 0u;
    params.e_bits      = n_short;
    params.ncb         = n_short;
    params.crc_request = A10FEC_CRC_NONE;
    params.cb_index    = 0u;
    params.src         = src_ptr;
    params.src_len     = src_bytes;
    params.dst         = hw_packed.data();
    params.dst_cap     = dst_bytes;

    a10fec_encode_result_t res{};
    if (a10fec_encode_cb(dev, &params, &res) != 0 || res.status != A10FEC_COMP_OK || res.output_length != dst_bytes) {
      ++device_fallback;
      use_hardware = false;
      return fallback->encode(in, cfg);
    }

    hw_codeblock_len = n_short;

    if (verify_mode) {
      const ldpc_encoder_buffer& sw_buf = fallback->encode(in, cfg);
      const unsigned             sw_len = sw_buf.get_codeblock_length();
      sw_bits.resize(sw_len);
      hw_bits.resize(n_short);
      sw_buf.write_codeblock(sw_bits, 0u);
      a10fec_unpack_msb_bits(hw_bits.data(), hw_packed.data(), 0u, n_short);

      if (sw_len != n_short || std::memcmp(hw_bits.data(), sw_bits.data(), n_short) != 0) {
        ++compare_mismatch;
        use_hardware = false;
        return sw_buf;
      }
    }

    ++hw_ok;
    use_hardware = true;
    return *this;
  }

private:
  unsigned get_codeblock_length() const override { return hw_codeblock_len; }

  void write_codeblock(span<uint8_t> out, unsigned offset) const override
  {
    ocudu_assert(use_hardware && offset + out.size() <= hw_codeblock_len, "Invalid A10 LDPC codeblock read");
    a10fec_unpack_msb_bits(out.data(), hw_packed.data(), offset, static_cast<uint32_t>(out.size()));
  }

  static constexpr size_t max_in_bytes  = (22u * 384u) / 8u; // 1056 B
  static constexpr size_t max_out_bytes = (66u * 384u) / 8u; // 3168 B

  std::unique_ptr<ldpc_encoder> fallback;
  a10fec_dev_t*                 dev          = nullptr;
  bool                          has_ext_enc  = false;
  bool                          verify_mode  = false;
  bool                          use_hardware = false;
  unsigned                      hw_codeblock_len = 0u;

  std::array<uint8_t, max_in_bytes>  in_scratch{};
  std::array<uint8_t, max_out_bytes> hw_packed{};
  std::vector<uint8_t>               hw_bits;
  std::vector<uint8_t>               sw_bits;

  uint64_t hw_ok                = 0;
  uint64_t unsupported_fallback = 0;
  uint64_t device_fallback      = 0;
  uint64_t compare_mismatch     = 0;
};

} // namespace

ocudu::ldpc_encoder_a10_sw_bypass_guard::ldpc_encoder_a10_sw_bypass_guard() : prev(g_a10_enc_sw_bypass)
{
  g_a10_enc_sw_bypass = true;
}

ocudu::ldpc_encoder_a10_sw_bypass_guard::~ldpc_encoder_a10_sw_bypass_guard()
{
  g_a10_enc_sw_bypass = prev;
}

std::unique_ptr<ldpc_encoder> ocudu::create_ldpc_encoder_a10(std::unique_ptr<ldpc_encoder> fallback)
{
  return std::make_unique<ldpc_encoder_a10>(std::move(fallback));
}
