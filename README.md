# MSDF Radix-2 Series-Series Dot Product

## Overview

. This repository integrates previously verified radix-2 MSDF building blocks into a complete digit-domain MAC and a K-term dot-product controller.
. The datapath is MSDF signed-digit (SD) online arithmetic with digit set {-1, 0, +1} and shared fixed-point scaling from `msdf_mul_pkg_r2_core`.
. The intent is an FPGA-friendly baseline with contract-driven verification suitable for thesis documentation.

## Scope and baseline

. Integrated blocks
. Radix-2 MSDF multiplier core + wrapper (digit-stream I/O, buffering, OTFC reconstruction)
. Radix-2 bounded online adder (δ=2) with SD normalizer and MAC-safe busy/done semantics
. Digit-domain MAC (multiply + normalize + bounded add + digit-bank accumulation)
. Dot-product controller over K terms using local operand memories

. Shared package
. `msdf_mul_pkg_r2_core` (radix-2, `sd_digit_t` in {-1,0,+1}, `ONLINE_DELAY_MUL=3`, `W_FRAC_BITS=12`, plus types/constants/helpers)

. Simulation environment used in regressions
. Vivado XSim (2024.x)
. Reset conventions are synchronous active-low as implemented in each module

## What is implemented

Multiplier wrapper chain (imported)
. `sfix_to_msdf2_stream_r2` fixed-point input to MSDF digit stream, pulse-safe valid/done
. `sd_digit_fifo_r2` synchronous SD digit FIFO with full+pop allows push rule
. `new_msdf_core_seq_r2_dbg_clean` sequential radix-2 online multiplier core with debug taps
. `sd_digit_fifo_r2` product digit FIFO
. `msdf_mul_otfc_recon_r2` on-the-fly reconstruction of MSDF stream to `w_fixed_t`
. `msdf_mul_wrapper_r2` start/ready/busy, digit stream output with `p_valid/p_ready`, sim-only pop-stream equivalence check

Bounded adder chain (imported)
. `msdf_sd_normalizer_r2` SD→SD online normalizer with 1-deep output buffer and in/out handshake
. `msdf_add_bounded_r2_v2` radix-2 bounded online adder, `ONLINE_DELAY=2`, MAC-safe busy/done waits for normalizer drain
. `NORM_DRAIN_G` is used in verification sweeps (0..6) to validate completion semantics under stalls

MAC block (new in this repository)
. `msdf_mac_digitacc_r2_v1`
. Uses `msdf_mul_wrapper_r2` to produce product digit stream
. Normalizes product digits via `msdf_sd_normalizer_r2`
. Adds product digits into accumulator via `msdf_add_bounded_r2_v2`
. Stores accumulator digits in dual banks (read bank / write bank) and swaps each op
. Reconstructs final accumulator digits to `w_fixed_t` and exports `acc_out_wide`
. Supports `acc_clear` to reset accumulator at dot-product start
. Includes sim-only invariants
. A stored product digits reconstruct to SW(x*y) within bound
. B read-bank digits reconstruct to acc_prev within bound
. C write-bank digits reconstruct to acc_prev + SW(x*y) within bound
. CE-stall safety
. Internal start strobes for submodules are combinational from FSM state
. FSM advances only when `ce=1`

Dot-product controller (new in this repository)
. `msdf_dotprod_ctrl_r2_v1`
. Local memories `mem_x` and `mem_w` written through `cfg_*` ports
. Sequences idx = 0..K-1
. Loads operands from mem
. Issues one MAC start when `mac_ready=1`
. Waits for `mac_acc_valid`
. Captures `mac_acc_out_wide` into `result_out`
. Optional saturating post-bias and optional ReLU
. Exports `dp_ready/dp_busy` and `result_valid`

## Key parameters

. MSDF radix 2
. Digit set {-1, 0, +1}
. Multiplier online delay `ONLINE_DELAY_MUL = 3`
. Adder online delay `ONLINE_DELAY = 2` (supported value for `msdf_add_bounded_r2_v2`)
. Fixed-point scaling `W_FRAC_BITS = 12` (Q12), plus `W_TOTAL_BITS` from `msdf_mul_pkg_r2_core`

## Top-level RTL in this repository

. `msdf_mac_digitacc_r2_v1.vhd`
. Digit-domain multiply-accumulate with dual-bank digit storage
. Uses multiplier wrapper, output normalizer, bounded adder
. Exports `acc_out` (narrow), `acc_out_wide` (wide), `acc_valid` pulse
. Supports `acc_clear` for dot-product reset
. Sim-only invariants A/B/C

. `msdf_dotprod_ctrl_r2_v1.vhd`
. K-term dot-product sequencer using `msdf_mac_digitacc_r2_v1`
. `cfg_*` writable operand memories
. Optional saturating bias and optional ReLU
. Exports `result_out` (wide), `result_valid`, `overflow_flag`, plus `dp_ready/dp_busy`

## Imported building blocks

. `msdf_mul_pkg_r2_core`
. `sfix_to_msdf2_stream_r2.vhd`
. `sd_digit_fifo_r2.vhd`
. `new_msdf_core_seq_r2_dbg_clean.vhd`
. `msdf_mul_otfc_recon_r2.vhd`
. `msdf_mul_wrapper_r2.vhd`
. `msdf_sd_normalizer_r2.vhd`
. `msdf_add_bounded_r2_v2.vhd`

## Verification strategy

. Contracts validated per block and integration
. Protocol and handshake correctness
. Stream integrity under stalls and backpressure (no drop, no duplicate, no reorder)
. Numeric correctness within conservative bounds
. Sim-only invariants and debug-tap consistency checks where applicable
. Long-run randomized stall stress with watchdogs to detect deadlocks

## New testbenches added in this repository

. `tb6b2_mac_stress_back2back_onlineadder_digitacc_r2.vhd`
. Integration stress of multiplier wrapper + link FIFO + bounded adder with digit-domain accumulator feedback
. Random `p_ready` and `out_ready` stalls (bounded streak), optional illegal start injection
. Checks digit counts, FIFO drain at term end, and numeric MAC relation within tolerance

. `tb_msdf_mac_digitacc_k1_sanity.vhd`
. Deterministic K=1 MAC sanity
. Verifies `acc_clear` + `start` same cycle and optional second accumulation without clear

. `tb_msdf_mac_digitacc_r2_v1_phase1_clean.vhd`
. Protocol-clean MAC regression
. Asserts `start` only when `ready=1` and as a clean 1-cycle pulse
. Expects exactly one `acc_valid` pulse per op
. Checks internal counters at `acc_valid` and compares to SW running sum with growing bound

. `tb_msdf_dotprod_ctrl_r2_v1_small_sanity.vhd`
. End-to-end dot-product controller sanity including cfg writes, sequencing, and back-to-back dot products
. Current limitation described below

## Verification summary and evidence status

. Multiplier wrapper (imported evidence)
. Final reconstructed product matches fixed-point reference within a small bound
. Stream integrity under backpressure validated with strict push vs pop digit consistency
. Wrapper returns ready only after output FIFO drained

. Bounded adder (imported evidence)
. Canonical stream numeric correctness validated via reconstruction bounds
. Digit-accurate golden stream comparisons (no stalls and bounded stalls)
. MAC-safe completion validated under stalls and drain sweep `NORM_DRAIN_G = 0..6` with long-run stress

. MAC block (evidence in this repository)
. Deterministic sanity plus long-run protocol-clean regression
. Integration stress TB validates stall robustness and numeric accumulation relation
. Sim-only invariants A/B/C provide internal consistency checking of stream and accumulation

. Dot-product controller (needs follow-up)
. Observed `result_out` is consistently 0 while SW reference is nonzero
. Current TB can still report PASS because the numeric bound is too loose and can mask stuck-at-zero outputs
. Treat current dot-product TB as a control/progress check, not numeric correctness evidence

## Important notes and known limitations

. Benign time-0 warning
. `msdf_mul_digit_select_r2` may warn about v_hat U/X at time 0 due to delta-settle
. Treat as benign only if it does not repeat after reset deassertion during real accepted steps

. Dot-product numeric visibility issue
. The current dot-product sanity TB is not strong enough and is masking a likely datapath issue
. Likely root cause indicated by the data
. `mac_acc_out_wide` may be undriven, miswired, or sampled at the wrong time relative to `mac_acc_valid`
. Immediate action
. Tighten the bound and add a nonzero assertion when |ref| exceeds a small threshold
. Verify `mac_acc_out_wide` wiring and sampling timing at `mac_acc_valid`

## How to run simulations (Vivado XSim)

. Open the Vivado project, set the desired TB as simulation top, and run simulation to completion
. Each TB is designed for run-all and prints PASS/FAIL in the transcript
. If using batch TCL flow, run the repository’s TB-specific TCL script used in your regression setup

## Status

. Locked with strong verification evidence
. Multiplier wrapper chain
. Bounded adder chain
. MAC block

. Under investigation
. Dot-product controller exported result path and numeric correctness visibility

## Next steps

. Strengthen dot-product numeric verification so stuck-at-zero cannot pass
. Check `acc_out_wide` wiring and timing relative to `mac_acc_valid`
. After dot-product is corrected, proceed to serial-parallel variants using the same modular structure and contract-based TB coverage