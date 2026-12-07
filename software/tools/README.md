# Tools

## `extract_ldpc_tables.py`

Generates `software/nr_ldpc_tables.py` from the OCUDU tree. Run it from this
directory after updating the OCUDU checkout:

```bash
python extract_ldpc_tables.py [--ocudu <path>] [--out <path>]
```

It fails rather than guessing if the source layout changed: the edge pattern
must be identical across all eight lifting sets, the adjacency matrix must
agree with the shift table, and the dimensions are read from the OCUDU header
instead of being hard-coded. The generated file records the source files and
their SHA-256.

## `ocudu_ldpc_vectors.cpp`

Dumps encoder, rate matcher, rate dematcher, and noiseless decoder vectors from
the OCUDU software implementation, which `check_against_ocudu.py` compares
against the Python models. It needs a configured and partially built OCUDU 26.04.0 tree on a Linux machine:

```bash
# 1. Configure. The feature switches are off because only the coding
#    libraries are needed.
cd <ocudu>/build
cmake -GNinja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DENABLE_UHD=OFF -DENABLE_ZEROMQ=OFF -DENABLE_DPDK=OFF -DENABLE_MKL=OFF \
      -DENABLE_FFTZ=OFF -DENABLE_ARMPL=OFF -DENABLE_SIDEKIQ=OFF \
      -DENABLE_BACKWARD=OFF -DENABLE_WERROR=OFF ..

# 2. Build the libraries the vector dumper pulls in. channel_coding drags in
#    polar, CRC and short block; the LDPC code needs ocuduvec and the LLR
#    library, and fmt comes from external/ rather than the distribution.
ninja ocudu_channel_coding ocudu_ldpc ocudu_polar ocudu_crc_calculator \
      ocudu_short_block ocuduvec log_likelihood_ratio fmt

# 3. Compile and link. --start-group is needed because the static libraries
#    are mutually dependent.
LIBS=$(find build/lib/phy build/lib/support build/lib/ocuduvec build/external/fmt -name '*.a' | tr '\n' ' ')
g++ -std=c++17 -O2 -march=native \
    -I include -I external/fmt/include -I build/include \
    ocudu_ldpc_vectors.cpp -o ocudu_ldpc_vectors \
    -Wl,--start-group $LIBS -Wl,--end-group

# 4. Dump and compare.
./ocudu_ldpc_vectors generic 20260831 > vectors.txt
python check_against_ocudu.py vectors.txt
```

Records `dm` contain signed LLRs after OCUDU rate dematching, including the
`Nref` limited-buffer cases. Records `dec` contain noiseless decoder output,
convergence, and iteration count. The checked-in subset is
`software/vectors/ocudu_decoder_reference.txt`.

The five record types are `enc`, `rm`, `dm`, `dec`, and `harq`. `harq` records
are ordered `new_data=true`/`new_data=false` dematcher calls and include both
the second transmission and the combined output.

Note that `fmt/base.h` only exists in the version bundled under
`external/fmt`; the distribution `libfmt-dev` on Debian 13 is too old, so
`-I external/fmt/include` is not optional.

## `check_against_ocudu.py`

Compares both record types in a dump against `nr_ldpc.py` and prints the
number of mismatches. `software/test_ocudu_vectors.py` runs the same
comparison over the checked-in subset in `software/vectors/`.
