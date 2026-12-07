// Dumps LDPC encoder and rate matcher vectors from the OCUDU software
// implementation so that the Python model in software/nr_ldpc.py can be
// compared against the implementation it has to interoperate with.
//
// Build against a configured OCUDU tree; see software/tools/README.md.
//
// Output is one record per line, in one of two forms:
//   enc bg <bg> z <z> k <K> n <N> in <hex> out <hex>
//   rm bg <bg> z <z> f <filler> rv <rv> qm <qm> nref <Nref> e <E> in <hex> out <hex>
// where the hex strings pack the bit sequence four bits per character, first
// bit in the most significant bit of the first character.

#include "ocudu/adt/bit_buffer.h"
#include "ocudu/phy/upper/channel_coding/channel_coding_factories.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_encoder.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_encoder_buffer.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_rate_matcher.h"
#include "ocudu/phy/upper/channel_coding/ldpc/ldpc_rate_dematcher.h"

#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace ocudu;

namespace {

const unsigned LIFTING_SIZES[] = {2,  3,  4,  5,  6,  7,  8,  9,  10,  11,  12,  13,  14,  15,  16,  18,  20,
                                  22, 24, 26, 28, 30, 32, 36, 40, 44,  48,  52,  56,  60,  64,  72,  80,  88,
                                  96, 104, 112, 120, 128, 144, 160, 176, 192, 208, 224, 240, 256, 288, 320, 352, 384};

// Rate matching is exercised on a subset of lifting sizes, but on every
// redundancy version and modulation order.
const unsigned RM_LIFTING_SIZES[]        = {2, 8, 64, 384};
const modulation_scheme RM_MODULATIONS[] = {modulation_scheme::QPSK,
                                            modulation_scheme::QAM16,
                                            modulation_scheme::QAM64,
                                            modulation_scheme::QAM256};

std::string to_hex(const std::vector<uint8_t>& bits)
{
  std::string result;
  result.reserve((bits.size() + 3) / 4);
  for (size_t index = 0; index < bits.size(); index += 4) {
    unsigned nibble = 0;
    for (unsigned offset = 0; offset != 4; ++offset) {
      nibble <<= 1;
      if (index + offset < bits.size()) {
        nibble |= bits[index + offset] & 1;
      }
    }
    result.push_back("0123456789abcdef"[nibble]);
  }
  return result;
}

std::string to_llr(const std::vector<log_likelihood_ratio>& values)
{
  std::string result;
  for (size_t i = 0; i != values.size(); ++i) {
    if (i) result += ',';
    result += std::to_string(values[i].to_int());
  }
  return result;
}

} // namespace

int main(int argc, char** argv)
{
  std::string encoder_type = (argc > 1) ? argv[1] : "generic";
  unsigned    seed         = (argc > 2) ? static_cast<unsigned>(std::stoul(argv[2])) : 20260831;

  std::shared_ptr<ldpc_encoder_factory> enc_factory = create_ldpc_encoder_factory_sw(encoder_type);
  if (!enc_factory) {
    std::fprintf(stderr, "no encoder factory for type '%s'\n", encoder_type.c_str());
    return 1;
  }
  std::unique_ptr<ldpc_encoder>      encoder     = enc_factory->create();
  std::unique_ptr<ldpc_rate_matcher> rate_matcher = create_ldpc_rate_matcher_factory_sw()->create();
  std::unique_ptr<ldpc_rate_dematcher> dematcher = create_ldpc_rate_dematcher_factory_sw("generic")->create();
  ldpc_decoder_factory::ldpc_decoder_factory_configuration dec_cfg{false, true};
  std::unique_ptr<ldpc_decoder> decoder = create_ldpc_decoder_factory_sw("generic", dec_cfg)->create();

  std::mt19937 rng(seed);

  for (unsigned bg = 1; bg <= 2; ++bg) {
    ldpc_base_graph_type base_graph = (bg == 1) ? ldpc_base_graph_type::BG1 : ldpc_base_graph_type::BG2;
    unsigned             columns    = (bg == 1) ? 22 : 10;

    for (unsigned z : LIFTING_SIZES) {
      unsigned message_length = columns * z;

      std::vector<uint8_t> message(message_length);
      dynamic_bit_buffer   input(message_length);
      for (unsigned index = 0; index != message_length; ++index) {
        message[index] = static_cast<uint8_t>(rng() & 1);
        input.insert(message[index], index, 1);
      }

      ldpc_encoder::configuration config;
      config.base_graph   = base_graph;
      config.lifting_size = static_cast<ldpc::lifting_size_t>(z);
      config.Nref         = 0;

      const ldpc_encoder_buffer& buffer = encoder->encode(input, config);

      std::vector<uint8_t> codeblock(buffer.get_codeblock_length());
      buffer.write_codeblock(codeblock, 0);

      std::printf("enc bg %u z %u k %u n %u in %s out %s\n",
                  bg,
                  z,
                  message_length,
                  static_cast<unsigned>(codeblock.size()),
                  to_hex(message).c_str(),
                   to_hex(codeblock).c_str());

      if (z == 2 || z == 8) {
        std::vector<log_likelihood_ratio> full(codeblock.size());
        for (unsigned i = 0; i != full.size(); ++i) {
          full[i] = codeblock[i] ? -127 : 127;
        }
        dynamic_bit_buffer decoded(message_length);
        ldpc_decoder::configuration dc;
        dc.base_graph = base_graph;
        dc.lifting_size = static_cast<ldpc::lifting_size_t>(z);
        dc.max_iterations = 10;
        auto iterations = decoder->decode(decoded, full, nullptr, dc);
        std::vector<uint8_t> decoded_bits(message_length);
        for (unsigned i = 0; i != message_length; ++i) decoded_bits[i] = decoded.extract<uint8_t>(i, 1);
        std::printf("dec bg %u z %u k %u n %u in %s out %s ok %u iter %u\n", bg, z, message_length,
                    static_cast<unsigned>(codeblock.size()), to_hex(codeblock).c_str(),
                    to_hex(decoded_bits).c_str(), iterations.has_value(),
                    iterations.value_or(0));
      }
    }

    for (unsigned z : RM_LIFTING_SIZES) {
      unsigned message_length = columns * z;
      unsigned block_length   = ((bg == 1) ? 66 : 50) * z;

      // The filler bits are the tail of the message and have to be zero.
      for (unsigned nof_filler : {0u, z}) {
        std::vector<uint8_t> message(message_length);
        dynamic_bit_buffer   input(message_length);
        for (unsigned index = 0; index != message_length; ++index) {
          message[index] = (index + nof_filler < message_length) ? static_cast<uint8_t>(rng() & 1) : 0;
          input.insert(message[index], index, 1);
        }

        ldpc_encoder::configuration config;
        config.base_graph          = base_graph;
        config.lifting_size        = static_cast<ldpc::lifting_size_t>(z);
        config.Nref                = 0;
        const ldpc_encoder_buffer& buffer = encoder->encode(input, config);

        for (modulation_scheme mod : RM_MODULATIONS) {
          unsigned qm = get_bits_per_symbol(mod);
          for (unsigned rv = 0; rv != 4; ++rv) {
            // A short length that fits in the buffer and a long one that
            // wraps around it, both multiples of the modulation order.
            for (unsigned target : {block_length / 2, block_length * 3 / 2}) {
              unsigned e = (target / qm) * qm;
              if (e == 0) {
                continue;
              }
              for (unsigned nref : {0u, block_length / 2}) {
                codeblock_metadata metadata;
                metadata.tb_common.base_graph      = base_graph;
                metadata.tb_common.lifting_size    = static_cast<ldpc::lifting_size_t>(z);
                metadata.tb_common.rv              = rv;
                metadata.tb_common.mod             = mod;
                metadata.tb_common.Nref            = nref;
                metadata.cb_specific.full_length   = block_length;
                metadata.cb_specific.rm_length     = e;
                metadata.cb_specific.nof_filler_bits = nof_filler;

                dynamic_bit_buffer output(e);
                rate_matcher->rate_match(output, buffer, metadata);

                std::vector<uint8_t> matched(e);
                for (unsigned index = 0; index != e; ++index) {
                  matched[index] = output.extract<uint8_t>(index, 1);
                }

                if (z == 2 || z == 8) {
                  std::vector<log_likelihood_ratio> input_llr(e);
                  for (unsigned i = 0; i != e; ++i) input_llr[i] = matched[i] ? -7 : 7;
                  std::vector<log_likelihood_ratio> recovered(block_length);
                  dematcher->rate_dematch(recovered, input_llr, true, metadata);
                  std::printf("dm bg %u z %u f %u rv %u qm %u nref %u e %u in %s out %s\n", bg, z,
                              nof_filler, rv, qm, nref, e, to_llr(input_llr).c_str(), to_llr(recovered).c_str());
                }

                std::printf("rm bg %u z %u f %u rv %u qm %u nref %u e %u in %s out %s\n",
                            bg,
                            z,
                            nof_filler,
                            rv,
                            qm,
                            nref,
                            e,
                            to_hex(message).c_str(),
                            to_hex(matched).c_str());
              }
            }
          }
        }

        if (z == 2 && nof_filler == z) {
          codeblock_metadata first = {};
          first.tb_common.base_graph = base_graph;
          first.tb_common.lifting_size = static_cast<ldpc::lifting_size_t>(z);
          first.tb_common.rv = 0;
          first.tb_common.mod = modulation_scheme::QPSK;
          first.tb_common.Nref = block_length;
          first.cb_specific.full_length = block_length;
          first.cb_specific.rm_length = block_length;
          first.cb_specific.nof_filler_bits = nof_filler;
          codeblock_metadata second = first;
          second.tb_common.rv = 0;
          std::vector<log_likelihood_ratio> a(first.cb_specific.rm_length);
          std::vector<log_likelihood_ratio> b(first.cb_specific.rm_length);
          for (unsigned i = 0; i != a.size(); ++i) {
            a[i] = (i < a.size() / 2) ? 80 : -80;
            b[i] = (i < b.size() / 2) ? 127 : -127;
          }
          std::vector<log_likelihood_ratio> out1(block_length);
          std::vector<log_likelihood_ratio> out2(block_length);
          dematcher->rate_dematch(out1, a, true, first);
          out2 = out1;
          dematcher->rate_dematch(out2, b, false, second);
          bool positive_combined = false;
          bool negative_combined = false;
          unsigned positive_count = 0;
          unsigned negative_count = 0;
          for (unsigned i = 0; i != out2.size(); ++i) {
            positive_combined |= out1[i].to_int() == 80 && out2[i].to_int() == 127 && out2[i] != out1[i];
            negative_combined |= out1[i].to_int() == -80 && out2[i].to_int() == -127 && out2[i] != out1[i];
            positive_count += positive_combined;
            negative_count += negative_combined;
          }
          if (!positive_combined || !negative_combined) {
            std::fprintf(stderr, "HARQ oracle failed: +%u -%u\n", positive_count, negative_count);
            return 1;
          }
          std::printf("harq bg %u z %u f %u qm 2 nref %u e %u seq 2 rv1 0 rv2 0 in1 %s in2 %s tx2 %s out1 %s out2 %s\n",
                      bg, z, nof_filler, block_length, first.cb_specific.rm_length, to_llr(a).c_str(),
                      to_llr(b).c_str(), to_llr(b).c_str(), to_llr(out1).c_str(), to_llr(out2).c_str());
        }
      }
    }
  }
  return 0;
}
