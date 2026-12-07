// SPDX-License-Identifier: BSD-3-Clause-Open-MPI

#include "channel_precoder_a10.h"
#include "../../upper/channel_coding/ldpc/liba10fec.h"
#include "ocudu/adt/complex.h"
#include "ocudu/phy/support/re_buffer.h"
#include "ocudu/support/ocudu_assert.h"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

unsigned env_uint_or(const char* name, unsigned default_val)
{
  const char* val = std::getenv(name);
  if (val == nullptr || *val == '\0') {
    return default_val;
  }
  const int v = std::atoi(val);
  return (v > 0) ? static_cast<unsigned>(v) : default_val;
}

class channel_precoder_a10 final : public channel_precoder
{
public:
  explicit channel_precoder_a10(std::unique_ptr<channel_precoder> sw_fallback_) :
    sw_fallback(std::move(sw_fallback_)),
    hw_enabled(env_flag_enabled("OCUDU_A10_PRECODER", false)),
    min_re(env_uint_or("OCUDU_A10_PRECODER_MIN_RE", 256u)),
    verify_mode(env_flag_enabled("OCUDU_A10_VERIFY", false))
  {
    ocudu_assert(sw_fallback, "Invalid channel precoder fallback.");

    const char* bdf = std::getenv("OCUDU_A10_BDF");
    if (hw_enabled && bdf != nullptr && *bdf != '\0') {
      dev = a10fec_acquire_default(bdf);
      if (dev != nullptr) {
        a10fec_caps_t caps{};
        if (a10fec_get_caps(dev, &caps) == 0) {
          has_phase5b = caps.has_phase5b;
          std::fprintf(stderr,
                       "A10 channel precoder: device %s phase5b=%u min_re=%u verify=%u\n",
                       bdf,
                       has_phase5b ? 1u : 0u,
                       min_re,
                       verify_mode ? 1u : 0u);
        }
      } else {
        std::fprintf(stderr, "A10 channel precoder: failed to open %s; falling back to SW\n", bdf);
      }
    }
  }

  ~channel_precoder_a10() override
  {
    const uint64_t calls = hw_calls.load(std::memory_order_relaxed);
    const uint64_t fb    = fallback_calls.load(std::memory_order_relaxed);
    const uint64_t mis   = verify_mismatch.load(std::memory_order_relaxed);
    if (calls != 0 || mis != 0) {
      std::fprintf(stderr,
                   "A10_PRECODER_STATS hw_calls=%llu hw_res=%llu fallback_calls=%llu verify_mismatch=%llu\n",
                   static_cast<unsigned long long>(calls),
                   static_cast<unsigned long long>(hw_res.load(std::memory_order_relaxed)),
                   static_cast<unsigned long long>(fb),
                   static_cast<unsigned long long>(mis));
    }
    if (dev != nullptr) {
      a10fec_release_default(dev);
      dev = nullptr;
    }
  }

  void apply_precoding(re_buffer_writer<cbf16_t>&     output,
                       const re_buffer_reader<>&      input,
                       const precoding_weight_matrix& precoding) const override
  {
    fallback_calls.fetch_add(1u, std::memory_order_relaxed);
    sw_fallback->apply_precoding(output, input, precoding);
  }

  void apply_layer_map_and_precoding(re_buffer_writer<cbf16_t>&     output,
                                     span<const ci8_t>              input,
                                     const precoding_weight_matrix& precoding) const override
  {
    const unsigned nof_re     = output.get_nof_re();
    const unsigned nof_layers = precoding.get_nof_layers();
    const unsigned nof_ports  = precoding.get_nof_ports();

    const bool layers_ok = (nof_layers == 1u) || (nof_layers == 2u);
    const bool ports_ok  = (nof_ports == 1u) || (nof_ports == 2u) || (nof_ports == 4u);

    if (dev == nullptr || !has_phase5b || !hw_enabled || !layers_ok || !ports_ok || nof_re < min_re ||
        nof_re > A10FEC_PHASE5_MAX_RE || input.size() != static_cast<size_t>(nof_re) * nof_layers) {
      fallback_calls.fetch_add(1u, std::memory_order_relaxed);
      sw_fallback->apply_layer_map_and_precoding(output, input, precoding);
      return;
    }

    std::vector<a10fec_cbf16_t> hw_out(static_cast<size_t>(nof_ports) * nof_re);

    a10fec_precode_params_t params{};
    params.nof_layers    = static_cast<uint8_t>(nof_layers);
    params.nof_ports     = static_cast<uint8_t>(nof_ports);
    params.nof_re        = nof_re;
    params.src_ci8       = reinterpret_cast<const int8_t*>(input.data());
    params.dst_cbf16     = hw_out.data();
    params.dst_cap_bytes = static_cast<uint32_t>(hw_out.size() * sizeof(a10fec_cbf16_t));

    for (unsigned p = 0u; p != nof_ports; ++p) {
      span<const cf_t> pw = precoding.get_port_coefficients(p);
      for (unsigned l = 0u; l != nof_layers; ++l) {
        params.weights[p][l].re = a10fec_float_to_bf16(pw[l].real());
        params.weights[p][l].im = a10fec_float_to_bf16(pw[l].imag());
      }
    }

    a10fec_precode_result_t res{};
    if (a10fec_pdsch_precode(dev, &params, &res) != 0) {
      fallback_calls.fetch_add(1u, std::memory_order_relaxed);
      sw_fallback->apply_layer_map_and_precoding(output, input, precoding);
      return;
    }

    hw_calls.fetch_add(1u, std::memory_order_relaxed);
    hw_res.fetch_add(nof_re, std::memory_order_relaxed);

    for (unsigned p = 0u; p != nof_ports; ++p) {
      span<cbf16_t> dst_slice = output.get_slice(p);
      std::memcpy(static_cast<void*>(dst_slice.data()),
                  static_cast<const void*>(hw_out.data() + static_cast<size_t>(p) * nof_re),
                  nof_re * sizeof(cbf16_t));
    }

    if (verify_mode) {
      dynamic_re_buffer<cbf16_t> sw_buf(nof_ports, nof_re);
      sw_fallback->apply_layer_map_and_precoding(sw_buf, input, precoding);
      bool mismatch = false;
      for (unsigned p = 0u; p != nof_ports && !mismatch; ++p) {
        span<const cbf16_t> hw_p = output.get_slice(p);
        span<const cbf16_t> sw_p = sw_buf.get_slice(p);
        for (unsigned i = 0u; i != nof_re; ++i) {
          const cf_t h = to_cf(hw_p[i]);
          const cf_t s = to_cf(sw_p[i]);
          if (std::abs(h.real() - s.real()) > 1e-2f || std::abs(h.imag() - s.imag()) > 1e-2f) {
            mismatch = true;
            break;
          }
        }
      }
      if (mismatch) {
        verify_mismatch.fetch_add(1u, std::memory_order_relaxed);
      }
    }
  }

private:
  std::unique_ptr<channel_precoder> sw_fallback;
  bool                              hw_enabled;
  unsigned                          min_re;
  bool                              verify_mode;

  a10fec_dev_t* dev         = nullptr;
  bool          has_phase5b = false;

  mutable std::atomic<uint64_t> hw_calls{0};
  mutable std::atomic<uint64_t> hw_res{0};
  mutable std::atomic<uint64_t> fallback_calls{0};
  mutable std::atomic<uint64_t> verify_mismatch{0};
};

} // namespace

std::unique_ptr<channel_precoder> ocudu::create_channel_precoder_a10(std::unique_ptr<channel_precoder> sw_fallback)
{
  return std::make_unique<channel_precoder_a10>(std::move(sw_fallback));
}
