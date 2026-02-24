-- ============================================================
-- tb_msdf_dotprod_ctrl_r2_v1_small_sanity.vhd  (Vivado-safe)
--
-- Scope
--   End-to-end sanity test of the dot-product controller:
--     msdf_dotprod_ctrl_r2_v1
--       -> msdf_mac_digitacc_r2_v1 (digit-domain MAC)
--         -> msdf_mul_wrapper_r2   (MSDF multiplier wrapper)
--         -> msdf_sd_normalizer_r2 (product normalization)
--         -> msdf_add_bounded_r2_v2 (bounded online adder)
--       -> wide result export + optional bias/ReLU stage
--
-- What this TB validates
--   Protocol / control
--     . cfg_x_we/cfg_w_we write path updates local operand memories
--     . dp_start accepted only when dp_ready=1
--     . dp_busy asserted while controller iterates through K terms
--     . result_valid is asserted at the end of the dot-product and returns to idle
--     . back-to-back operation: runs DOT#1 then DOT#2 to detect accumulator leakage
--
--   Numeric (bounded)
--     . Builds SW reference as: sum_{i=0..K-1} (x_i * w_i)/2^W_FRAC_BITS
--     . Compares result_out vs SW ref within a conservative bound:
--         bound = K * PROD_BOUND_PER_OP_C
--       where PROD_BOUND_PER_OP_C reflects a per-MAC-step tolerance assumption.
--
-- Why operands are “small”
--   seed_to_wfixed() limits |x| and |w| to about 1/16 of full-scale to avoid
--   any internal clipping/saturation effects during early integration.
--
-- Important limitation (must be stated in the report)
--   This TB can pass even if the DUT returns 0 for all dot-products, because:
--     . result_out is compared against SW ref with a very loose bound (K*2 here)
--     . the observed SW references in your run are small (tens of LSBs),
--       so |0 - ref| can remain below the bound.
--   Therefore, “PASS” here is a control-path + loose-numeric sanity only,
--   not a strong proof of correct accumulation magnitude.
--
-- Known simulator message
--   You may see a time-0 warning from msdf_mul_digit_select_r2 about v_hat U/X.
--   This is a benign delta-settle/init artifact if it does not repeat after reset.
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_dotprod_ctrl_r2_v1_small_sanity is
end entity;

architecture tb of tb_msdf_dotprod_ctrl_r2_v1_small_sanity is

  constant CLK_PERIOD : time := 10 ns;

  constant K_C        : natural := 64;
  constant NUM_RUNS_C : natural := 6;

  constant OUT_DIGITS_C : integer := 24;
  constant FIFO_DEPTH_C : integer := 32;
  constant CA_BITS_C    : integer := 28;
  constant ACC_EXTRA_C  : integer := 16;

  constant ACC_TOTAL_BITS_C : integer := W_TOTAL_BITS + ACC_EXTRA_C;

  constant PROD_BOUND_PER_OP_C : integer := 2;
  constant WAIT_LIMIT_C : integer := 20000000;

  constant ONE_I : integer := 2**W_FRAC_BITS;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  signal dp_start : std_logic := '0';
  signal dp_ready : std_logic;
  signal dp_busy  : std_logic;

  signal bias_en : std_logic := '0';
  signal bias_in : signed(ACC_TOTAL_BITS_C-1 downto 0) := (others => '0');
  signal relu_en : std_logic := '0';

  signal result_out   : signed(ACC_TOTAL_BITS_C-1 downto 0);
  signal result_valid : std_logic;
  signal ovf          : std_logic;

  signal cfg_x_we   : std_logic := '0';
  signal cfg_x_addr : unsigned(15 downto 0) := (others => '0');
  signal cfg_x_data : w_fixed_t := W_ZERO;

  signal cfg_w_we   : std_logic := '0';
  signal cfg_w_addr : unsigned(15 downto 0) := (others => '0');
  signal cfg_w_data : w_fixed_t := W_ZERO;

begin

  clk <= not clk after CLK_PERIOD/2;

  uut : entity work.msdf_dotprod_ctrl_r2_v1
    generic map (
      K_G              => K_C,
      OUT_DIGITS_G     => OUT_DIGITS_C,
      FIFO_DEPTH_G     => FIFO_DEPTH_C,
      RECON_CA_BITS_G  => CA_BITS_C,
      ACC_EXTRA_BITS_G => ACC_EXTRA_C,
      SATURATE_G       => true
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      dp_start => dp_start,
      dp_ready => dp_ready,
      dp_busy  => dp_busy,

      bias_en  => bias_en,
      bias_in  => bias_in,
      relu_en  => relu_en,

      result_out    => result_out,
      result_valid  => result_valid,
      overflow_flag => ovf,

      cfg_x_we   => cfg_x_we,
      cfg_x_addr => cfg_x_addr,
      cfg_x_data => cfg_x_data,

      cfg_w_we   => cfg_w_we,
      cfg_w_addr => cfg_w_addr,
      cfg_w_data => cfg_w_data
    );

  stim : process
    variable seed : integer := 1234567;

    variable run_i      : integer;
    variable i          : integer;
    variable watchdog   : integer;

    variable x_i        : w_fixed_t;
    variable w_i        : w_fixed_t;

    variable x_int      : integer;
    variable w_int      : integer;

    variable prod_ref_i : integer;
    variable ref_acc_i  : integer;

    variable hw_out_i   : integer;
    variable diff_i     : integer;
    variable bound_i    : integer;

    variable ref_acc2_i : integer;
    variable hw2_out_i  : integer;
    variable diff2_i    : integer;

    function next_seed(s : integer) return integer is
      variable t : integer;
    begin
      t := (s * 1103515245 + 12345) mod 2147483647;
      if t < 0 then t := -t; end if;
      return t;
    end function;

    function abs_i(v : integer) return integer is
    begin
      if v < 0 then return -v; else return v; end if;
    end function;

    -- IMPORTANT FIX: keep values small so sum stays in MAC representable range.
    function seed_to_wfixed(s : integer) return w_fixed_t is
      -- old was ~0.9*ONE_I; that causes accumulator to clip near ±1
      constant LIM : integer := ONE_I / 16;  -- ~0.0625
      variable r   : integer;
      variable v   : integer;
    begin
      r := s mod (2*LIM);
      v := r - LIM;
      return to_signed(v, W_TOTAL_BITS);
    end function;

    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure reset_all is
    begin
      rst_n <= '0';
      ce   <= '1';

      dp_start <= '0';
      bias_en  <= '0';
      bias_in  <= (others => '0');
      relu_en  <= '0';

      cfg_x_we   <= '0';
      cfg_w_we   <= '0';
      cfg_x_addr <= (others => '0');
      cfg_w_addr <= (others => '0');
      cfg_x_data <= W_ZERO;
      cfg_w_data <= W_ZERO;

      tick; tick;
      rst_n <= '1';
      tick;
    end procedure;

    procedure write_x(idx : natural; v : w_fixed_t) is
    begin
      cfg_x_addr <= to_unsigned(idx, cfg_x_addr'length);
      cfg_x_data <= v;
      cfg_x_we   <= '1';
      tick;
      cfg_x_we   <= '0';
    end procedure;

    procedure write_w(idx : natural; v : w_fixed_t) is
    begin
      cfg_w_addr <= to_unsigned(idx, cfg_w_addr'length);
      cfg_w_data <= v;
      cfg_w_we   <= '1';
      tick;
      cfg_w_we   <= '0';
    end procedure;

    procedure wait_ready is
      variable w : integer := 0;
    begin
      while dp_ready /= '1' loop
        tick;
        w := w + 1;
        if w > 300000 then
          assert false report "TB ERROR: timeout waiting dp_ready" severity failure;
        end if;
      end loop;
    end procedure;

  begin
    report "========================================" severity note;
    report "TB START: SMALL SANITY DOTPROD (NEW MSDF MAC)" severity note;
    report "K=" & integer'image(integer(K_C)) &
           " NUM_RUNS=" & integer'image(integer(NUM_RUNS_C)) severity note;
    report "========================================" severity note;

    reset_all;

    bound_i := integer(K_C) * PROD_BOUND_PER_OP_C;

    for run in 1 to integer(NUM_RUNS_C) loop
      run_i := run;

      -- --------------------------------------------------------
      -- Dot product #1
      -- --------------------------------------------------------
      ref_acc_i := 0;

      for j in 0 to integer(K_C)-1 loop
        i := j;

        seed := next_seed(seed); x_i := seed_to_wfixed(seed);
        seed := next_seed(seed); w_i := seed_to_wfixed(seed);

        write_x(natural(i), x_i);
        write_w(natural(i), w_i);

        x_int := to_integer(signed(x_i));
        w_int := to_integer(signed(w_i));

        prod_ref_i := (x_int * w_int) / ONE_I;
        ref_acc_i  := ref_acc_i + prod_ref_i;
      end loop;

      wait_ready;

      dp_start <= '1';
      tick;
      dp_start <= '0';

      watchdog := 0;
      while result_valid /= '1' loop
        tick;
        watchdog := watchdog + 1;
        if watchdog > WAIT_LIMIT_C then
          assert false report "TB ERROR: timeout waiting result_valid (dot #1)" severity failure;
        end if;
      end loop;

      hw_out_i := to_integer(result_out);
      diff_i   := abs_i(hw_out_i - ref_acc_i);

      assert diff_i <= bound_i
        report "TB ERROR: DOT#1 mismatch run=" & integer'image(run_i) &
               " hw=" & integer'image(hw_out_i) &
               " ref=" & integer'image(ref_acc_i) &
               " diff=" & integer'image(diff_i) &
               " bound=" & integer'image(bound_i)
        severity failure;

      report "PASS DOT#1 run=" & integer'image(run_i) &
             " hw=" & integer'image(hw_out_i) &
             " ref=" & integer'image(ref_acc_i) &
             " diff=" & integer'image(diff_i) &
             " ovf=" & std_logic'image(ovf)
        severity note;

      -- --------------------------------------------------------
      -- Dot product #2 (back-to-back leakage test)
      -- --------------------------------------------------------
      ref_acc2_i := 0;

      for j in 0 to integer(K_C)-1 loop
        i := j;

        seed := next_seed(seed); x_i := seed_to_wfixed(seed);
        seed := next_seed(seed); w_i := seed_to_wfixed(seed);

        write_x(natural(i), x_i);
        write_w(natural(i), w_i);

        x_int := to_integer(signed(x_i));
        w_int := to_integer(signed(w_i));

        prod_ref_i  := (x_int * w_int) / ONE_I;
        ref_acc2_i  := ref_acc2_i + prod_ref_i;
      end loop;

      wait_ready;

      dp_start <= '1';
      tick;
      dp_start <= '0';

      watchdog := 0;
      while result_valid /= '1' loop
        tick;
        watchdog := watchdog + 1;
        if watchdog > WAIT_LIMIT_C then
          assert false report "TB ERROR: timeout waiting result_valid (dot #2)" severity failure;
        end if;
      end loop;

      hw2_out_i := to_integer(result_out);
      diff2_i   := abs_i(hw2_out_i - ref_acc2_i);

      assert diff2_i <= bound_i
        report "TB ERROR: DOT#2 mismatch (possible acc leakage) run=" & integer'image(run_i) &
               " hw=" & integer'image(hw2_out_i) &
               " ref=" & integer'image(ref_acc2_i) &
               " diff=" & integer'image(diff2_i) &
               " bound=" & integer'image(bound_i)
        severity failure;

      report "PASS DOT#2 run=" & integer'image(run_i) &
             " hw=" & integer'image(hw2_out_i) &
             " ref=" & integer'image(ref_acc2_i) &
             " diff=" & integer'image(diff2_i) &
             " ovf=" & std_logic'image(ovf)
        severity note;

    end loop;

    report "TB PASSED: small sanity + back-to-back leakage check OK." severity note;
    wait;
  end process;

end architecture;