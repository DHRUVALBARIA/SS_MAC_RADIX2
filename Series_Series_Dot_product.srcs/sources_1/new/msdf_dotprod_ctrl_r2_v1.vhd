-- ============================================================
-- msdf_dotprod_ctrl_r2_v1.vhd  (Vivado-safe)
--
-- Dot-product controller using:
--   msdf_mac_digitacc_r2_v1  (pure digit-domain MAC)
-- with:
--   acc_clear  (start-of-dotproduct reset)
--   acc_out_wide (widened output bus for TB/result compatibility)
--
-- NOTE: Wide output does NOT remove internal MSDF clipping by itself.
-- It only widens the exported result and bias/relu stage.
--
-- ============================================================
-- REPORT-READY DESIGN SUMMARY (non-functional comments)
--
-- 1) Purpose
--    . Performs a dot-product of length K_G by issuing K_G sequential MAC steps.
--    . Each step uses operands x[k] and w[k] from local memories mem_x/mem_w.
--    . Accumulation happens inside msdf_mac_digitacc_r2_v1 in signed-digit (SD) domain.
--    . The final result is exported as a widened signed bus (acc_out_wide) and optionally
--      post-processed by bias and ReLU in this controller.
--
-- 2) Top-level contract
--    . dp_start: pulse to begin a new dot-product when dp_ready=1.
--    . dp_ready: high only in S_IDLE (controller-level idle). This does not guarantee
--      mac_ready is currently high; controller will wait in S_ISSUE until mac_ready=1.
--    . dp_busy: high in all non-IDLE states.
--    . result_valid: 1-cycle pulse when the dot-product completes and result_out is updated.
--    . cfg_x_we/cfg_w_we: allow TB or host to write mem_x/mem_w at runtime.
--
-- 3) Implementation notes
--    . Memory reads are synchronous via x_reg/y_reg registers:
--        S_LOAD: x_reg <= mem_x(idx); y_reg <= mem_w(idx);
--    . MAC is started only when mac_ready=1 (S_ISSUE).
--    . mac_acc_clear is asserted for 1 cycle at dp_start acceptance (S_IDLE).
--    . Completion occurs when mac_acc_valid is observed at idx = K_G-1, then the
--      wide accumulator is post-processed in S_DONE and published.
--
-- 4) Post-processing
--    . Optional bias add uses sat_add_proc (two’s complement overflow detect).
--    . overflow_flag currently reports only bias-stage overflow (and saturation event).
--    . Optional ReLU clamps negative results to zero (after bias).
--
-- 5) CE/reset behavior
--    . All state transitions and cfg writes occur only when ce='1'.
--    . dp_start is sampled only when ce='1' and st=S_IDLE.
--    . mac_start/mac_acc_clear/result_valid are generated as 1-cycle pulses.
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity msdf_dotprod_ctrl_r2_v1 is
  generic (
    K_G              : natural := 64;

    OUT_DIGITS_G     : integer := 24;
    FIFO_DEPTH_G     : integer := 32;
    RECON_CA_BITS_G  : integer := 28;

    ACC_EXTRA_BITS_G : integer := 16;
    SATURATE_G       : boolean := true
  );
  port (
    clk   : in  std_logic;
    rst_n : in  std_logic;
    ce    : in  std_logic;

    dp_start : in  std_logic;
    dp_ready : out std_logic;
    dp_busy  : out std_logic;

    bias_en  : in  std_logic := '0';
    bias_in  : in  signed(W_TOTAL_BITS+ACC_EXTRA_BITS_G-1 downto 0) := (others => '0');
    relu_en  : in  std_logic := '0';

    result_out    : out signed(W_TOTAL_BITS+ACC_EXTRA_BITS_G-1 downto 0);
    result_valid  : out std_logic;
    overflow_flag : out std_logic;

    cfg_x_we   : in  std_logic := '0';
    cfg_x_addr : in  unsigned(15 downto 0) := (others => '0');
    cfg_x_data : in  w_fixed_t := W_ZERO;

    cfg_w_we   : in  std_logic := '0';
    cfg_w_addr : in  unsigned(15 downto 0) := (others => '0');
    cfg_w_data : in  w_fixed_t := W_ZERO
  );
end entity;

architecture rtl of msdf_dotprod_ctrl_r2_v1 is

  constant ACC_TOTAL_BITS_C : integer := W_TOTAL_BITS + ACC_EXTRA_BITS_G;

  -- Make Vivado happy: define a named subtype for the wide accumulator/result
  subtype acc_wide_t is signed(ACC_TOTAL_BITS_C-1 downto 0);

  type mem_t is array (0 to K_G-1) of w_fixed_t;
  signal mem_x : mem_t := (others => W_ZERO);
  signal mem_w : mem_t := (others => W_ZERO);

  type state_t is (S_IDLE, S_LOAD, S_ISSUE, S_WAIT, S_DONE);
  signal st : state_t := S_IDLE;

  signal idx : natural range 0 to K_G-1 := 0;

  -- MAC interface
  signal mac_start     : std_logic := '0';
  signal mac_acc_clear : std_logic := '0';

  signal mac_ready     : std_logic;
  signal mac_busy      : std_logic;

  signal mac_acc_out_narrow : w_fixed_t := W_ZERO;
  signal mac_acc_out_wide   : acc_wide_t := (others => '0');
  signal mac_acc_valid      : std_logic;

  signal x_reg : w_fixed_t := W_ZERO;
  signal y_reg : w_fixed_t := W_ZERO;

  signal result_r       : acc_wide_t := (others => '0');
  signal result_valid_r : std_logic := '0';
  signal ovf_r          : std_logic := '0';

  -- saturating add for post-bias (unchanged logic)
  procedure sat_add_proc(
    a      : in  acc_wide_t;
    b      : in  acc_wide_t;
    sat_en : in  boolean;
    sum    : out acc_wide_t;
    ovf    : out std_logic
  ) is
    variable sum_ext : signed(ACC_TOTAL_BITS_C downto 0);
    variable s       : acc_wide_t;
    variable a_msb   : std_logic;
    variable b_msb   : std_logic;
    variable s_msb   : std_logic;
    variable ov      : std_logic := '0';
    variable maxv    : acc_wide_t;
    variable minv    : acc_wide_t;
  begin
    sum_ext := resize(a, ACC_TOTAL_BITS_C+1) + resize(b, ACC_TOTAL_BITS_C+1);
    s       := sum_ext(ACC_TOTAL_BITS_C-1 downto 0);

    a_msb := a(ACC_TOTAL_BITS_C-1);
    b_msb := b(ACC_TOTAL_BITS_C-1);
    s_msb := s(ACC_TOTAL_BITS_C-1);

    if (a_msb = b_msb) and (s_msb /= a_msb) then
      ov := '1';
    end if;

    if sat_en and (ov = '1') then
      maxv := (others => '1'); maxv(ACC_TOTAL_BITS_C-1) := '0';
      minv := (others => '0'); minv(ACC_TOTAL_BITS_C-1) := '1';

      if a_msb = '0' then
        sum := maxv;
      else
        sum := minv;
      end if;
      ovf := '1';
    else
      sum := s;
      ovf := ov;
    end if;
  end procedure;

begin

  -- ============================================================
  -- MAC instantiation (must match your MAC entity!)
  -- ============================================================
  u_mac : entity work.msdf_mac_digitacc_r2_v1
    generic map (
      N_DIGITS_G           => OUT_DIGITS_G,
      FIFO_DEPTH_G         => FIFO_DEPTH_G,
      MUL_RECON_CA_BITS_G  => RECON_CA_BITS_G,
      ACC_RECON_CA_BITS_G  => RECON_CA_BITS_G,
      ADD_DELAY_G          => 2,
      ACC_OUT_EXTRA_BITS_G => ACC_EXTRA_BITS_G
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start     => mac_start,
      acc_clear => mac_acc_clear,

      x_in => x_reg,
      y_in => y_reg,

      ready => mac_ready,
      busy  => mac_busy,

      acc_out      => mac_acc_out_narrow,
      acc_out_wide => mac_acc_out_wide,
      acc_valid    => mac_acc_valid,

      dbg_prod_cnt    => open,
      dbg_add_in_cnt  => open,
      dbg_add_out_cnt => open
    );

  dp_ready <= '1' when st = S_IDLE else '0';
  dp_busy  <= '0' when st = S_IDLE else '1';

  result_out    <= result_r;
  result_valid  <= result_valid_r;
  overflow_flag <= ovf_r;

  process(clk)
    variable xi : integer;
    variable wi : integer;

    variable tmp_sum : acc_wide_t;
    variable ov_bias : std_logic;
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        st <= S_IDLE;
        idx <= 0;

        x_reg <= W_ZERO;
        y_reg <= W_ZERO;

        mac_start     <= '0';
        mac_acc_clear <= '0';

        result_r       <= (others => '0');
        result_valid_r <= '0';
        ovf_r          <= '0';

      else
        -- defaults (one-cycle pulses)
        mac_start      <= '0';
        mac_acc_clear  <= '0';
        result_valid_r <= '0';

        if ce = '1' then

          -- TB/config writes
          if cfg_x_we = '1' then
            xi := to_integer(cfg_x_addr);
            if (xi >= 0) and (xi < integer(K_G)) then
              mem_x(xi) <= cfg_x_data;
            end if;
          end if;

          if cfg_w_we = '1' then
            wi := to_integer(cfg_w_addr);
            if (wi >= 0) and (wi < integer(K_G)) then
              mem_w(wi) <= cfg_w_data;
            end if;
          end if;

          case st is

            when S_IDLE =>
              ovf_r <= '0';
              if dp_start = '1' then
                idx <= 0;

                -- Real-life meaning: start a fresh dot-product sum
                mac_acc_clear <= '1';

                st <= S_LOAD;
              end if;

            when S_LOAD =>
              x_reg <= mem_x(idx);
              y_reg <= mem_w(idx);
              st <= S_ISSUE;

            when S_ISSUE =>
              if mac_ready = '1' then
                mac_start <= '1';
                st <= S_WAIT;
              end if;

            when S_WAIT =>
              if mac_acc_valid = '1' then
                if idx = K_G-1 then
                  st <= S_DONE;
                else
                  idx <= idx + 1;
                  st <= S_LOAD;
                end if;
              end if;

            when S_DONE =>
              -- Real-life meaning: dot-product finished, take final sum
              tmp_sum := mac_acc_out_wide;
              ov_bias := '0';

              if bias_en = '1' then
                sat_add_proc(tmp_sum, bias_in, SATURATE_G, tmp_sum, ov_bias);
                if ov_bias = '1' then
                  ovf_r <= '1';
                end if;
              end if;

              if relu_en = '1' then
                if tmp_sum(tmp_sum'high) = '1' then
                  tmp_sum := (others => '0');
                end if;
              end if;

              result_r       <= tmp_sum;
              result_valid_r <= '1';
              st <= S_IDLE;

            when others =>
              st <= S_IDLE;

          end case;
        end if;
      end if;
    end if;
  end process;

end architecture;