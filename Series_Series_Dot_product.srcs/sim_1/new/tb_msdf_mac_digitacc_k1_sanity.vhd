-- ============================================================
-- tb_msdf_mac_digitacc_k1_sanity.vhd  (Vivado-safe)
--
-- TB0-A: Deterministic K=1 MAC sanity (tight numeric bound)
--
-- DUT:
--   msdf_mac_digitacc_r2_v1
--   - integrates msdf_mul_wrapper_r2 (product digit stream)
--   - msdf_sd_normalizer_r2 (product digit normalization)
--   - msdf_add_bounded_r2_v2 (online add, δ=2)
--   - digit-bank accumulator storage + final OTFC recon to w_fixed_t
--
-- Primary goal
--   Prove one multiply-accumulate step is correct when starting from a
--   cleared accumulator, using a deterministic operand pair.
--
-- Secondary goal (optional in same TB)
--   Prove accumulation works across back-to-back operations without clearing.
--
-- Deterministic test (Q12 / W_FRAC_BITS scaling)
--   x = 0.5  -> 2048
--   y = 0.5  -> 2048
--   product = 0.25 -> 1024
--   Check Step1: |acc_out - 1024| <= 2 LSB
--
-- Optional Step2 (no clear):
--   expected accumulated = 0.5 -> 2048
--   Check Step2: |acc_out - 2048| <= 4 LSB
--
-- Contracts exercised explicitly
--   - Wait for ready=1 before asserting start
--   - Assert acc_clear and start in the SAME cycle (IDLE-only clear contract)
--   - Wait for acc_valid pulse as completion indication
--
-- Known sim note
--   - You may see a time-0 warning from msdf_mul_digit_select_r2 about v_hat U/X.
--     This is typically delta-settle/reset related. Treat as benign only if it
--     never occurs after reset release + after accepted steps begin.
--
-- What this TB does NOT cover
--   - No randomized ce stalls
--   - No randomized backpressure patterns
--   - No long randomized operand regression
--   Those are covered by separate stress/regression TBs.
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_mac_digitacc_k1_sanity is
end entity;

architecture tb of tb_msdf_mac_digitacc_k1_sanity is

  constant CLK_PERIOD : time := 10 ns;

  -- Use your typical core settings (keep consistent with your build)
  constant N_DIGITS_C     : integer := 24;
  constant FIFO_DEPTH_C   : integer := 32;
  constant CA_BITS_C      : integer := 28;
  constant ADD_DELAY_C    : integer := 2;
  constant ACC_EXTRA_C    : integer := 16;  -- if your MAC exposes acc_out_wide

  constant ONE_I : integer := 2**W_FRAC_BITS;  -- Q scaling = 4096 for Q12

  -- Deterministic test operands in Q12
  constant X_Q12 : integer := ONE_I / 2;  -- 0.5  -> 2048
  constant Y_Q12 : integer := ONE_I / 2;  -- 0.5  -> 2048

  constant EXP1_Q12 : integer := (X_Q12 * Y_Q12) / ONE_I;  -- 1024
  constant EXP2_Q12 : integer := EXP1_Q12 + EXP1_Q12;      -- 2048 (optional 2nd step)

  constant TOL_LSB  : integer := 2;

  constant WAIT_LIMIT_C : integer := 5_000_000; -- watchdog cycles

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  signal start     : std_logic := '0';
  signal acc_clear : std_logic := '0';

  signal x_in  : w_fixed_t := W_ZERO;
  signal y_in  : w_fixed_t := W_ZERO;

  signal ready : std_logic;
  signal busy  : std_logic;

  signal acc_out      : w_fixed_t;
  -- If your MAC has NO acc_out_wide, comment the next line and the port map for it.
  signal acc_out_wide : signed(W_TOTAL_BITS+ACC_EXTRA_C-1 downto 0);

  signal acc_valid : std_logic;

  function abs_i(v : integer) return integer is
  begin
    if v < 0 then return -v; else return v; end if;
  end function;

  procedure tick is
  begin
    wait until rising_edge(clk);
    wait for 1 ns;
  end procedure;

  procedure wait_ready is
    variable w : integer := 0;
  begin
    while ready /= '1' loop
      tick;
      w := w + 1;
      if w > WAIT_LIMIT_C then
        assert false report "TB ERROR: timeout waiting for MAC ready=1" severity failure;
      end if;
    end loop;
  end procedure;

  procedure wait_acc_valid is
    variable w : integer := 0;
  begin
    while acc_valid /= '1' loop
      tick;
      w := w + 1;
      if w > WAIT_LIMIT_C then
        assert false report "TB ERROR: timeout waiting for acc_valid=1" severity failure;
      end if;
    end loop;
  end procedure;

begin

  clk <= not clk after CLK_PERIOD/2;

  -- ============================================================
  -- UUT: msdf_mac_digitacc_r2_v1
  -- NOTE: This assumes your MAC entity includes acc_out_wide.
  -- If your version does not, remove acc_out_wide generic/port lines.
  -- ============================================================
  uut : entity work.msdf_mac_digitacc_r2_v1
    generic map (
      N_DIGITS_G          => N_DIGITS_C,
      FIFO_DEPTH_G        => FIFO_DEPTH_C,
      MUL_RECON_CA_BITS_G => CA_BITS_C,
      ACC_RECON_CA_BITS_G => CA_BITS_C,
      ADD_DELAY_G         => ADD_DELAY_C,
      ACC_OUT_EXTRA_BITS_G => ACC_EXTRA_C
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start     => start,
      acc_clear => acc_clear,

      x_in => x_in,
      y_in => y_in,

      ready => ready,
      busy  => busy,

      acc_out      => acc_out,
      acc_out_wide => acc_out_wide,
      acc_valid    => acc_valid,

      dbg_prod_cnt    => open,
      dbg_add_in_cnt  => open,
      dbg_add_out_cnt => open
    );

  stim : process
    variable hw1_i  : integer;
    variable diff1  : integer;

    variable hw2_i  : integer;
    variable diff2  : integer;
  begin
    report "========================================" severity note;
    report "TB0-A START: MAC K=1 deterministic sanity" severity note;
    report "x=0.5(Q12=" & integer'image(X_Q12) & ") y=0.5(Q12=" & integer'image(Y_Q12) & ")" severity note;
    report "expect1=0.25(Q12=" & integer'image(EXP1_Q12) & ") tol=±" & integer'image(TOL_LSB) severity note;
    report "========================================" severity note;

    -- Reset
    rst_n <= '0';
    ce    <= '1';
    start <= '0';
    acc_clear <= '0';
    x_in  <= W_ZERO;
    y_in  <= W_ZERO;

    tick; tick; tick;
    rst_n <= '1';
    tick;

    -- Drive deterministic operands
    x_in <= to_signed(X_Q12, W_TOTAL_BITS);
    y_in <= to_signed(Y_Q12, W_TOTAL_BITS);

    -- Wait until MAC is ready (means internal mul_ready is high and state is IDLE)
    wait_ready;

    -- IMPORTANT: assert acc_clear + start same cycle (tests intended contract)
    acc_clear <= '1';
    start     <= '1';
    tick;
    acc_clear <= '0';
    start     <= '0';

    -- Wait for result
    wait_acc_valid;

    hw1_i := to_integer(acc_out);
    diff1 := abs_i(hw1_i - EXP1_Q12);

    assert diff1 <= TOL_LSB
      report "TB FAIL (STEP1): acc_out mismatch. hw=" & integer'image(hw1_i) &
             " exp=" & integer'image(EXP1_Q12) &
             " diff=" & integer'image(diff1)
      severity failure;

    report "TB PASS (STEP1): hw=" & integer'image(hw1_i) &
           " exp=" & integer'image(EXP1_Q12) &
           " diff=" & integer'image(diff1)
      severity note;

    -- Optional second accumulation step without clearing
    wait_ready;

    start <= '1';
    tick;
    start <= '0';

    wait_acc_valid;

    hw2_i := to_integer(acc_out);
    diff2 := abs_i(hw2_i - EXP2_Q12);

    assert diff2 <= (2*TOL_LSB)
      report "TB FAIL (STEP2): accumulation mismatch. hw=" & integer'image(hw2_i) &
             " exp=" & integer'image(EXP2_Q12) &
             " diff=" & integer'image(diff2)
      severity failure;

    report "TB PASS (STEP2): hw=" & integer'image(hw2_i) &
           " exp=" & integer'image(EXP2_Q12) &
           " diff=" & integer'image(diff2)
      severity note;

    report "========================================" severity note;
    report "TB0-A PASSED: MAC datapath sanity OK." severity note;
    report "========================================" severity note;

    wait;
  end process;

end architecture;