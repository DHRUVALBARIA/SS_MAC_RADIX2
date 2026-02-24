-- ===========================================================
-- tb_msdf_mac_digitacc_r2_v1_phase1_clean.vhd
--
-- Phase-1 TB for msdf_mac_digitacc_r2_v1 (Vivado-safe / CE=1)
--
-- Intent
--   Validate the end-to-end MAC datapath (mul wrapper + normalizer + bounded adder
--   + digit-bank accumulator + final recon) under a clean “start-only-when-ready”
--   protocol, with a deterministic handshake discipline that avoids ambiguous start
--   acceptance in VHDL simulation.
--
-- What this TB verifies
--   . Start protocol correctness
--     . `start` is asserted only when `ready=1`
--     . `start` is a 1-cycle pulse, prepared on the falling edge for setup
--     . SW reference is updated exactly once per accepted start (no double-count)
--
--   . Completion signaling
--     . Exactly one `acc_valid` pulse per op
--     . `acc_valid` is a 1-cycle pulse (not stuck-high)
--
--   . Internal progress counters at completion
--     . `dbg_add_in_cnt == N_DIGITS`
--     . `dbg_add_out_cnt == N_DIGITS`
--
--   . Numeric correctness (accumulation)
--     . `acc_out` (scaled integer, w_fixed) is compared against a SW accumulator
--       reference updated by `prod_ref := (x*y)/2^W_FRAC_BITS` per op
--     . Bound used here is intentionally conservative: `ops_done * TOL_PER_OP`
--
-- Key modeling choices (why this TB is “clean”)
--   . No “sampling ready after state update” ambiguity: start is asserted only when
--     ready is already high, and is driven ahead of the rising edge.
--   . No output backpressure or CE stalls in Phase-1: isolates functional correctness
--     of the datapath and counter alignment before adding stall stress.
--
-- Known benign warning
--   . A time-0 warning from msdf_mul_digit_select_r2 about v_hat containing U/X can
--     appear before reset/handshake settles. This TB does not treat it as failure
--     as long as post-reset operation is correct (it is not expected during active
--     accepted steps in a clean run).
--
-- Limitations (deliberate for Phase-1)
--   . Does not randomize CE stalls, output backpressure, or illegal-start injection
--   . Does not explicitly check dbg_prod_cnt in this version
--   . Does not explicitly exercise acc_clear (it assumes reset gives a clean start)
-- ===========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_mac_digitacc_r2_v1_phase1_clean is
end entity;

architecture sim of tb_msdf_mac_digitacc_r2_v1_phase1_clean is

  constant CLK_PERIOD : time := 10 ns;

  constant N_DIGITS_C      : integer := 24;
  constant FIFO_DEPTH_C    : integer := 32;
  constant MUL_CA_BITS_C   : integer := 28;
  constant ACC_CA_BITS_C   : integer := 28;
  constant ADD_DELAY_C     : integer := 2;

  constant NUM_OPS_C       : integer := 200;

  -- conservative per-op numeric tolerance in LSBs of w_fixed scaling
  constant TOL_PER_OP_C    : integer := 2;

  -- watchdog (cycles waiting for acc_valid after an accepted start)
  constant OP_WAIT_LIMIT_C : integer := 400000;

  -- Keep operands small so accumulator stays bounded in Phase-1
  constant MAX_TERM_SCALED : integer := (2**(W_FRAC_BITS-4)) - 1;  -- ~ 1/16
  constant MIN_TERM_SCALED : integer := -(2**(W_FRAC_BITS-4));

  constant ONE_I : integer := 2**W_FRAC_BITS;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  signal start : std_logic := '0';
  signal x_in  : w_fixed_t := W_ZERO;
  signal y_in  : w_fixed_t := W_ZERO;

  signal ready : std_logic;
  signal busy  : std_logic;

  signal acc_out   : w_fixed_t;
  signal acc_valid : std_logic;

  signal dbg_prod_cnt     : integer range 0 to N_DIGITS_C;
  signal dbg_add_in_cnt   : integer range 0 to N_DIGITS_C;
  signal dbg_add_out_cnt  : integer range 0 to N_DIGITS_C;

  -- PRNG helpers
  function lfsr32_next(x : std_logic_vector(31 downto 0)) return std_logic_vector is
    variable y  : std_logic_vector(31 downto 0);
    variable fb : std_logic;
  begin
    fb := x(31) xor x(21) xor x(1) xor x(0);
    y  := x(30 downto 0) & fb;
    return y;
  end function;

  function rand_range(u : std_logic_vector(31 downto 0); lo, hi : integer) return integer is
    variable span : integer := hi - lo + 1;
    variable v    : integer;
  begin
    v := to_integer(unsigned(u(15 downto 0)));
    return lo + (v mod span);
  end function;

  function iabs(x : integer) return integer is
  begin
    if x < 0 then return -x; else return x; end if;
  end function;

begin

  clk <= not clk after CLK_PERIOD/2;

  uut : entity work.msdf_mac_digitacc_r2_v1
    generic map (
      N_DIGITS_G          => N_DIGITS_C,
      FIFO_DEPTH_G        => FIFO_DEPTH_C,
      MUL_RECON_CA_BITS_G => MUL_CA_BITS_C,
      ACC_RECON_CA_BITS_G => ACC_CA_BITS_C,
      ADD_DELAY_G         => ADD_DELAY_C
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start => start,
      x_in  => x_in,
      y_in  => y_in,

      ready => ready,
      busy  => busy,

      acc_out   => acc_out,
      acc_valid => acc_valid,

      dbg_prod_cnt     => dbg_prod_cnt,
      dbg_add_in_cnt   => dbg_add_in_cnt,
      dbg_add_out_cnt  => dbg_add_out_cnt
    );

  p_stim : process
    variable rng : std_logic_vector(31 downto 0) := x"CAFE_BABE";

    variable x_s   : integer;
    variable y_s   : integer;
    variable prod_ref : integer;

    variable ref_acc  : integer := 0;
    variable hw_acc   : integer;
    variable diff_i   : integer;
    variable bound_i  : integer;

    variable ops_done : integer := 0;
    variable timeout  : integer;

    procedure tick_r is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure tick_f is
    begin
      wait until falling_edge(clk);
      wait for 1 ns;
    end procedure;

  begin
    report "==================================================" severity note;
    report "TB START: tb_msdf_mac_digitacc_r2_v1_phase1_clean" severity note;
    report "NUM_OPS=" & integer'image(NUM_OPS_C) &
           " N_DIGITS=" & integer'image(N_DIGITS_C) severity note;
    report "==================================================" severity note;

    -- reset
    rst_n <= '0';
    ce    <= '1';
    start <= '0';
    x_in  <= W_ZERO;
    y_in  <= W_ZERO;

    for i in 1 to 6 loop
      tick_r;
    end loop;
    rst_n <= '1';
    tick_r;

    -- wait for ready
    while ready /= '1' loop
      tick_r;
    end loop;

    ref_acc := 0;
    ops_done := 0;

    for op in 1 to NUM_OPS_C loop

      -- wait until ready high (no ambiguity)
      while ready /= '1' loop
        tick_r;
      end loop;

      -- choose operands
      rng := lfsr32_next(rng);
      x_s := rand_range(rng, MIN_TERM_SCALED, MAX_TERM_SCALED);
      rng := lfsr32_next(rng);
      y_s := rand_range(rng, MIN_TERM_SCALED, MAX_TERM_SCALED);

      -- drive stable BEFORE rising edge: use falling edge
      tick_f;
      x_in  <= to_signed(x_s, W_TOTAL_BITS);
      y_in  <= to_signed(y_s, W_TOTAL_BITS);
      start <= '1';

      -- pulse for 1 cycle
      tick_r;
      start <= '0';

      -- SW reference update (acceptance guaranteed because we only started at ready=1)
      prod_ref := (x_s * y_s) / ONE_I;
      ref_acc  := ref_acc + prod_ref;

      -- wait for acc_valid exactly once
      timeout := 0;
      loop
        tick_r;
        timeout := timeout + 1;
        if timeout > OP_WAIT_LIMIT_C then
          assert false report "TB ERROR: timeout waiting for acc_valid at op=" &
            integer'image(op) severity failure;
        end if;

        exit when acc_valid = '1';
      end loop;

      ops_done := ops_done + 1;

      -- counters should be complete at acc_valid
      assert dbg_add_in_cnt = N_DIGITS_C
        report "TB ERROR: dbg_add_in_cnt != N_DIGITS at acc_valid" severity failure;

      assert dbg_add_out_cnt = N_DIGITS_C
        report "TB ERROR: dbg_add_out_cnt != N_DIGITS at acc_valid" severity failure;

      -- numeric check
      hw_acc  := to_integer(acc_out);
      diff_i  := iabs(hw_acc - ref_acc);
      bound_i := ops_done * TOL_PER_OP_C;

      assert diff_i <= bound_i
        report "TB ERROR: ACC mismatch op=" & integer'image(op) &
               " hw=" & integer'image(hw_acc) &
               " ref=" & integer'image(ref_acc) &
               " diff=" & integer'image(diff_i) &
               " bound=" & integer'image(bound_i) &
               " x_s=" & integer'image(x_s) &
               " y_s=" & integer'image(y_s) &
               " prod_ref=" & integer'image(prod_ref)
        severity failure;

      if (op mod 20) = 0 then
        report "PROGRESS op=" & integer'image(op) &
               " hw=" & integer'image(hw_acc) &
               " ref=" & integer'image(ref_acc) &
               " diff=" & integer'image(diff_i)
          severity note;
      end if;

      -- ensure acc_valid is a pulse (not stuck high)
      tick_r;
      assert acc_valid = '0'
        report "TB ERROR: acc_valid not a 1-cycle pulse" severity failure;

    end loop;

    report "TB PASSED: tb_msdf_mac_digitacc_r2_v1_phase1_clean OK. ops=" &
           integer'image(ops_done) severity note;
    wait;
  end process;

end architecture;