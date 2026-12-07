# OCUDU 26.04.0 Hardware Offload Patch (`nicoBoost-FEC`)

This directory provides drop-in **OCUDU 26.04.0** Upper-PHY & FEC hardware offload wrappers backed by `liba10fec` (`../liba10fec.{h,c}`) for the **Microsoft 1768 Arria 10** PCIe Gen3 x4/x8 accelerator.

All C++ wrapper files in this directory are licensed under **`BSD-3-Clause-Open-MPI`** to match upstream OCUDU. See the repository root [LICENSE](../../../../LICENSE) for full licensing terms regarding `liba10fec` and combined binary distribution.

## Quick Usage

For full instructions, hook inventory, environment variables, and verification steps, see [docs/ocudu-integration.md](../../../../docs/ocudu-integration.md).

```bash
# Preview changes without modifying OCUDU
./apply_to_ocudu.sh --ocudu-dir /path/to/ocudu-26.04.0 --dry-run

# Apply patch and build gnb + unit tests + benchmarks
./apply_to_ocudu.sh --ocudu-dir /path/to/ocudu-26.04.0 --build

# Revert OCUDU back to clean originals
./apply_to_ocudu.sh --ocudu-dir /path/to/ocudu-26.04.0 --revert
```

## Runtime Enablement

```bash
echo 4 | sudo tee /proc/sys/vm/nr_hugepages

# Bit-exact verification against OCUDU software reference:
sudo OCUDU_A10_BDF=0002:01:00.0 OCUDU_A10_VERIFY=1 \
    /path/to/ocudu-26.04.0/build/tests/unittests/phy/upper/channel_processors/pusch/pusch_processor_unittest

# Run gNB with Arria 10 offload enabled (unset OCUDU_A10_BDF for pure software):
sudo OCUDU_A10_BDF=0002:01:00.0 /path/to/ocudu-26.04.0/build/apps/gnb/gnb -c gnb.yml
```
