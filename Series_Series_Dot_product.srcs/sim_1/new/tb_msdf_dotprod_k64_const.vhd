-- ============================================================
-- tb_msdf_dotprod_k64_const.vhd  (Vivado-safe)
--
-- TB0-B: Dot-product constant-vector test (tight, deterministic)
--
-- Role:
--   Prove the dot-product controller + MSDF MAC accumulates a real
--   non-zero sum. This test cannot "accidentally pass" as 0.
--
-- Test:
--   K=64
--   x[i]=0.25 (Q12=1024), w[i]=0.25 (Q12=1024)
--   product=0.0625 (Q12=256)
--   sum=64*256=16384 (Q12=4.0)
--
-- Checks:
--   1) result_valid must arrive
--   2) result_out must NOT be zero
--   3) |hw - ref| <= 16
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb_msdf_dotprod_k64_const is
end entity;

architecture tb of tb_msdf_dotprod_k64_const is

  constant CLK_PERIOD : time := 10 ns;

  constant K_C : natural := 64;

  constant OUT_DIGITS_C : integer := 24;
  constant FIFO_DEPTH_C : integer := 32;
  constant CA_BITS_C    : integer := 28;
  constant ACC_EXTRA_C  : integer := 16;

  constant ACC_TOTAL_BITS_C : integer := W_TOTAL_BITS + ACC_EXTRA_C;

  constant ONE_I : integer := 2**W_FRAC_BITS;

  -- constants in Q12
  constant X_Q12 : integer := ONE_I / 4; -- 0.25 -> 1024
  constant W_Q12 : integer := ONE_I / 4; -- 0.25 -> 1024

  constant PROD_Q12 : integer := (X_Q12 * W_Q12) / ONE_I; -- 256
  constant EXP_SUM  : integer := integer(K_C) * PROD_Q12; -- 16384

  constant TOL_LSB : integer := 16;

  constant WAIT_LIMIT_C : integer := 50_000_000;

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

  function abs_i(v : integer) return integer is
  begin
    if v < 0 then return -v; else return v; end if;
  end function;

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
    variable watchdog : integer;
    variable hw_i     : integer;
    variable diff_i   : integer;

    -- Put helper procedures INSIDE the process (Vivado-safe)
    procedure tick is
    begin
      wait until rising_edge(clk);
      wait for 1 ns;
    end procedure;

    procedure reset_all is
    begin
      rst_n <= '0';
      ce    <= '1';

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

      tick; tick; tick;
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
        if w > 2_000_000 then
          assert false report "TB ERROR: timeout waiting dp_ready" severity failure;
        end if;
      end loop;
    end procedure;

  begin
    report "========================================" severity note;
    report "TB0-B START: DOTPROD constant vectors K=64" severity note;
    report "x=0.25(Q12=" & integer'image(X_Q12) & ") w=0.25(Q12=" & integer'image(W_Q12) & ")" severity note;
    report "expected sum(Q12)=" & integer'image(EXP_SUM) & " (4.0)" severity note;
    report "tolerance ±" & integer'image(TOL_LSB) severity note;
    report "========================================" severity note;

    reset_all;

    -- Load constant vectors
    for i in 0 to integer(K_C)-1 loop
      write_x(natural(i), to_signed(X_Q12, W_TOTAL_BITS));
      write_w(natural(i), to_signed(W_Q12, W_TOTAL_BITS));
    end loop;

    wait_ready;

    -- Start dot-product
    dp_start <= '1';
    tick;
    dp_start <= '0';

    -- Wait for result_valid
    watchdog := 0;
    while result_valid /= '1' loop
      tick;
      watchdog := watchdog + 1;
      if watchdog > WAIT_LIMIT_C then
        assert false report "TB ERROR: timeout waiting result_valid" severity failure;
      end if;
    end loop;

    hw_i   := to_integer(result_out);
    diff_i := abs_i(hw_i - EXP_SUM);

    assert hw_i /= 0
      report "TB FAIL: result_out is ZERO but expected large (" &
             integer'image(EXP_SUM) & "). Accumulation likely broken."
      severity failure;

    assert diff_i <= TOL_LSB
      report "TB FAIL: DOTPROD mismatch. hw=" & integer'image(hw_i) &
             " exp=" & integer'image(EXP_SUM) &
             " diff=" & integer'image(diff_i)
      severity failure;

    report "TB PASS: hw=" & integer'image(hw_i) &
           " exp=" & integer'image(EXP_SUM) &
           " diff=" & integer'image(diff_i) &
           " ovf=" & std_logic'image(ovf)
      severity note;

    report "========================================" severity note;
    report "TB0-B PASSED: dot-product accumulation is real (not stuck at zero)." severity note;
    report "========================================" severity note;

    wait;
  end process;

end architecture;
