-- ============================================================
-- msdf_mac_digitacc_r2_v1.vhd  (Vivado-safe)
--
-- MSDF MAC step: acc_next = acc_prev + (x_in * y_in)
--   . Multiplies x_in and y_in using msdf_mul_wrapper_r2 (radix-2 MSDF).
--   . Normalizes the multiplier signed-digit stream (msdf_sd_normalizer_r2)
--     to ensure it is compatible with bounded online addition.
--   . Adds normalized product digits with the stored accumulator digit bank
--     using msdf_add_bounded_r2_v2 (ONLINE_DELAY=2), writing into the opposite bank.
--   . Reconstructs the updated accumulator digit bank back to w_fixed_t.
--
-- Intended use:
--   . Repeated "start" pulses perform repeated accumulate steps.
--   . Use acc_clear to reset accumulation between dot-products.
--
-- Top-level handshake:
--   . ready=1 iff (FSM is IDLE) AND (multiplier wrapper mul_ready=1).
--   . start is accepted only when ready=1 (IDLE and mul_ready=1).
--   . acc_valid pulses for 1 cycle when a MAC step completes (acc_out updated).
--
-- acc_clear behavior (dot-product friendly):
--   . Accepted only in IDLE when ce=1.
--   . If acc_clear and start are asserted together:
--       - clear occurs first (accumulator becomes zero)
--       - if mul_ready=1, start is accepted the same cycle using acc_prev=0
--   . If mul_ready=0, clear may occur without starting (deterministic).
--
-- Global CE stall safety (B3 fix):
--   . FSM advances only on ce='1'.
--   . mul_start / norm_start / add_start are combinationally derived from FSM state.
--     This prevents "missing" start pulses across ce=0 stalls.
--
-- Recon framing fix:
--   . recon_start is combinational from state S_RECON_START (not a registered pulse),
--     so the accumulator reconstructor is always framed to the correct cycle.
--
-- SIM-only invariant checks (recommended to keep enabled in verification):
--   Invariant A: stored product digits reconstruct to SW(x*y) within a small bound.
--   Invariant B: read-bank digits reconstruct to acc_prev_r within a small bound.
--   Invariant C: write-bank digits reconstruct to acc_prev_r + SW(x*y) within a bound.
--   Additional recon cross-check: stream recon equals local array recon (within bound).
--
-- Limits / assumptions:
--   . Invariants use integer math on to_integer(w_fixed_t). Safe for current W_TOTAL_BITS.
--     If W_TOTAL_BITS grows significantly, revisit overflow safety of SW multiply in TB/invariants.
--   . Normalizer exposes in_ready combinationally and is updated only when ce=1.
--     In this module, upstream mul_p_ready is gated with ce, so no acceptance occurs on ce=0.
-- ============================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity msdf_mac_digitacc_r2_v1 is
  generic (
    N_DIGITS_G          : integer := 24;
    FIFO_DEPTH_G        : integer := 32;
    MUL_RECON_CA_BITS_G : integer := 28;
    ACC_RECON_CA_BITS_G : integer := 28;
    ADD_DELAY_G         : integer := 2;
    ACC_OUT_EXTRA_BITS_G : integer := 16
  );
  port (
    clk   : in  std_logic;
    rst_n : in  std_logic;
    ce    : in  std_logic;

    -- Operation control
    start     : in  std_logic;   -- launch one MAC step when ready=1
    acc_clear : in  std_logic := '0';   -- clear accumulator (IDLE-only), dotprod-friendly

    x_in  : in  w_fixed_t;
    y_in  : in  w_fixed_t;

    ready : out std_logic;
    busy  : out std_logic;

    acc_out   : out w_fixed_t;
    acc_valid : out std_logic;
    acc_out_wide : out signed(W_TOTAL_BITS+ACC_OUT_EXTRA_BITS_G-1 downto 0);

    dbg_prod_cnt    : out integer range 0 to N_DIGITS_G;
    dbg_add_in_cnt  : out integer range 0 to N_DIGITS_G;
    dbg_add_out_cnt : out integer range 0 to N_DIGITS_G
  );
end entity;

architecture rtl of msdf_mac_digitacc_r2_v1 is

  constant N_DIGITS_C : integer := N_DIGITS_G;
  constant ONE_I      : integer := 2**W_FRAC_BITS;

  function iabs(x : integer) return integer is
  begin
    if x < 0 then return -x; else return x; end if;
  end function;

  -- ============================================================
  -- Local “array recon” helpers
  -- ============================================================

  -- Accumulator array recon
  subtype ca_hat_acc_t is signed(ACC_RECON_CA_BITS_G-1 downto 0);

  function hat_to_w_fixed_acc(hat : ca_hat_acc_t; len : integer) return w_fixed_t is
    variable scaled : ca_hat_acc_t;
    variable sh     : integer;
  begin
    if len <= 0 then
      return (others => '0');
    end if;

    if len <= W_FRAC_BITS then
      sh     := W_FRAC_BITS - len;
      scaled := shift_left(hat, sh);
    else
      sh     := len - W_FRAC_BITS;
      scaled := shift_right(hat, sh);
    end if;

    return resize(scaled, W_TOTAL_BITS);
  end function;

  type acc_mem_t is array (0 to N_DIGITS_C-1) of sd_digit_t;

  function recon_acc_array(a : acc_mem_t) return w_fixed_t is
    variable hat : ca_hat_acc_t := (others => '0');
    variable di  : integer;
  begin
    for i in 0 to N_DIGITS_C-1 loop
      di  := sd_to_integer(a(i));
      hat := shift_left(hat, 1) + to_signed(di, ACC_RECON_CA_BITS_G);
    end loop;
    return hat_to_w_fixed_acc(hat, N_DIGITS_C);
  end function;

  -- Product array recon
  subtype ca_hat_prod_t is signed(MUL_RECON_CA_BITS_G-1 downto 0);

  function hat_to_w_fixed_prod(hat : ca_hat_prod_t; len : integer) return w_fixed_t is
    variable scaled : ca_hat_prod_t;
    variable sh     : integer;
  begin
    if len <= 0 then
      return (others => '0');
    end if;

    if len <= W_FRAC_BITS then
      sh     := W_FRAC_BITS - len;
      scaled := shift_left(hat, sh);
    else
      sh     := len - W_FRAC_BITS;
      scaled := shift_right(hat, sh);
    end if;

    return resize(scaled, W_TOTAL_BITS);
  end function;

  type prod_mem_t is array (0 to N_DIGITS_C-1) of sd_digit_t;

  function recon_prod_array(p : prod_mem_t) return w_fixed_t is
    variable hat : ca_hat_prod_t := (others => '0');
    variable di  : integer;
  begin
    for i in 0 to N_DIGITS_C-1 loop
      di  := sd_to_integer(p(i));
      hat := shift_left(hat, 1) + to_signed(di, MUL_RECON_CA_BITS_G);
    end loop;
    return hat_to_w_fixed_prod(hat, N_DIGITS_C);
  end function;

  -- ============================================================
  -- Storage
  -- ============================================================
  signal accA : acc_mem_t := (others => SD_ZERO);
  signal accB : acc_mem_t := (others => SD_ZERO);

  signal prod_mem : prod_mem_t := (others => SD_ZERO);

  signal bank_sel : std_logic := '0'; -- 0 read A write B, 1 read B write A

  type state_t is (
    S_IDLE,
    S_MUL_START, S_MUL_COLLECT,
    S_ADD_START, S_ADD_RUN,
    S_SWAP_BANK,
    S_RECON_START, S_RECON_RUN,
    S_DONE_PULSE
  );
  signal st : state_t := S_IDLE;

  signal x_r : w_fixed_t := W_ZERO;
  signal y_r : w_fixed_t := W_ZERO;

  signal acc_prev_r : w_fixed_t := W_ZERO;
  signal op_cnt_r   : integer := 0;

  -- ============================================================
  -- Mult wrapper
  -- ============================================================
  signal mul_ready   : std_logic;
  signal mul_p_digit : sd_digit_t;
  signal mul_p_valid : std_logic;
  signal mul_p_ready : std_logic := '0';
  signal mul_p_fire  : std_logic := '0';

  signal mul_prod_out_s   : w_fixed_t := W_ZERO;
  signal mul_prod_valid_s : std_logic := '0';
  signal mul_prod_lat_r   : w_fixed_t := W_ZERO;
  signal mul_prod_lat_v   : std_logic := '0';

  signal mul_in_cnt_r : integer range 0 to N_DIGITS_C := 0;
  signal prod_cnt_r   : integer range 0 to N_DIGITS_C := 0;

  -- ============================================================
  -- Normalizer
  -- ============================================================
  signal norm_in_valid  : std_logic := '0';
  signal norm_in_ready  : std_logic;
  signal norm_out_valid : std_logic;
  signal norm_out_ready : std_logic := '1';
  signal norm_digit     : sd_digit_t := SD_ZERO;
  signal norm_out_fire  : std_logic := '0';

  signal prod_recon_out : w_fixed_t := W_ZERO; -- debug

  -- ============================================================
  -- Adder
  -- ============================================================
  signal add_x_digit   : sd_digit_t := SD_ZERO;
  signal add_y_digit   : sd_digit_t := SD_ZERO;
  signal add_in_valid  : std_logic := '0';
  signal add_in_ready  : std_logic;
  signal add_z_digit   : sd_digit_t;
  signal add_out_valid : std_logic;
  signal add_out_ready : std_logic := '1';
  signal add_done      : std_logic;

  signal add_in_cnt_r  : integer range 0 to N_DIGITS_C := 0;
  signal add_out_cnt_r : integer range 0 to N_DIGITS_C := 0;

  signal add_in_fire  : std_logic := '0';
  signal add_out_fire : std_logic := '0';

  signal acc_rd_idx  : integer range 0 to N_DIGITS_C-1 := 0;
  signal prod_rd_idx : integer range 0 to N_DIGITS_C-1 := 0;

  -- ============================================================
  -- Acc recon (stream-based)
  -- ============================================================
  signal recon_start_c : std_logic := '0';
  signal recon_valid   : std_logic := '0';
  signal recon_digit   : sd_digit_t := SD_ZERO;
  signal recon_idx_r   : integer range 0 to N_DIGITS_C := 0;

  signal acc_recon_out : w_fixed_t := W_ZERO;
  signal acc_recon_len : integer range 0 to 256 := 0;

  signal acc_out_r   : w_fixed_t := W_ZERO;
  signal acc_valid_r : std_logic := '0';

  -- ============================================================
  -- B3: CE-stall-safe "start" signals (combinational from state)
  -- ============================================================
  signal mul_start_c  : std_logic;
  signal norm_start_c : std_logic;
  signal add_start_c  : std_logic;

begin

  -- start-accept readiness is about the multiplier being ready + IDLE
  ready <= '1' when (rst_n = '1') and (st = S_IDLE) and (mul_ready = '1') else '0';
  busy  <= '0' when (st = S_IDLE) else '1';

  acc_out   <= acc_out_r;
  acc_valid <= acc_valid_r;

  dbg_prod_cnt    <= prod_cnt_r;
  dbg_add_in_cnt  <= add_in_cnt_r;
  dbg_add_out_cnt <= add_out_cnt_r;

  -- NOTE: acc_out_wide is currently not driven in this snippet; keep as reserved/unused or drive later.
  -- (No functional change applied here.)

  -- B3: combinational internal starts
  mul_start_c  <= '1' when (st = S_MUL_START) else '0';
  norm_start_c <= '1' when (st = S_MUL_START) else '0';
  add_start_c  <= '1' when (st = S_ADD_START) else '0';

  -- ============================================================
  -- Mult wrapper
  -- ============================================================
  u_mulw : entity work.msdf_mul_wrapper_r2
    generic map (
      OUT_DIGITS_G    => N_DIGITS_C,
      FIFO_DEPTH_G    => FIFO_DEPTH_G,
      RECON_CA_BITS_G => MUL_RECON_CA_BITS_G
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start => mul_start_c,
      x_in  => x_r,
      y_in  => y_r,

      ready => mul_ready,
      busy  => open,

      p_digit => mul_p_digit,
      p_valid => mul_p_valid,
      p_ready => mul_p_ready,

      prod_out   => mul_prod_out_s,
      prod_valid => mul_prod_valid_s,

      dbg_w_reg     => open,
      dbg_w_next    => open,
      dbg_h1_term   => open,
      dbg_v_term    => open,
      dbg_v_hat     => open,
      dbg_p_raw     => open,
      dbg_init_mode => open,

      err_start_while_busy => open
    );

  -- optional binary product latch (debug path)
  process(clk)
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        mul_prod_lat_r <= W_ZERO;
        mul_prod_lat_v <= '0';
      elsif ce = '1' then
        if mul_start_c = '1' then
          mul_prod_lat_v <= '0';
        end if;

        if mul_prod_valid_s = '1' then
          mul_prod_lat_r <= mul_prod_out_s;
          mul_prod_lat_v <= '1';
        end if;
      end if;
    end if;
  end process;

  -- ============================================================
  -- Normalizer handshake
  -- ============================================================
  norm_in_valid <= '1' when (st = S_MUL_COLLECT)
                        and (mul_in_cnt_r < N_DIGITS_C)
                        and (mul_p_valid = '1')
                   else '0';

  -- Gate mul_p_ready with ce so no acceptance occurs on stalled cycles.
  mul_p_ready <= '1' when (st = S_MUL_COLLECT)
                        and (ce = '1')
                        and (mul_in_cnt_r < N_DIGITS_C)
                        and (norm_in_ready = '1')
                 else '0';

  mul_p_fire <= '1' when (ce='1') and (norm_in_valid='1') and (mul_p_ready='1') else '0';

  u_norm : entity work.msdf_sd_normalizer_r2
    generic map ( N_DIGITS => N_DIGITS_C )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => norm_start_c,

      in_valid  => norm_in_valid,
      in_ready  => norm_in_ready,
      a_in      => mul_p_digit,

      out_valid => norm_out_valid,
      out_ready => norm_out_ready,
      d_out     => norm_digit,

      done      => open,
      busy      => open
    );

  norm_out_fire <= '1' when (ce='1') and (norm_out_valid='1') and (norm_out_ready='1') else '0';

  -- debug-only recon of product digits
  u_prod_recon : entity work.msdf_mul_otfc_recon_r2
    generic map ( CA_BITS => MUL_RECON_CA_BITS_G, MAX_DIGITS => 256 )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => ce,
      start       => norm_start_c,
      in_valid    => norm_out_fire,
      d_in        => norm_digit,
      recon_out   => prod_recon_out,
      out_valid   => open,
      digit_count => open
    );

  -- ============================================================
  -- Adder
  -- ============================================================
  u_add : entity work.msdf_add_bounded_r2_v2
    generic map (
      N_DIGITS     => N_DIGITS_C,
      ONLINE_DELAY => ADD_DELAY_G
    )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,

      start     => add_start_c,

      x_digit   => add_x_digit,
      y_digit   => add_y_digit,
      in_valid  => add_in_valid,
      in_ready  => add_in_ready,

      z_digit   => add_z_digit,
      out_valid => add_out_valid,
      out_ready => add_out_ready,

      busy      => open,
      done      => add_done
    );

  acc_rd_idx  <= add_in_cnt_r when (add_in_cnt_r < N_DIGITS_C) else (N_DIGITS_C-1);
  prod_rd_idx <= add_in_cnt_r when (add_in_cnt_r < N_DIGITS_C) else (N_DIGITS_C-1);

  add_x_digit <= accA(acc_rd_idx) when bank_sel = '0' else accB(acc_rd_idx);
  add_y_digit <= prod_mem(prod_rd_idx);

  add_in_valid <= '1' when (st = S_ADD_RUN) and (add_in_cnt_r < N_DIGITS_C) else '0';
  add_in_fire  <= '1' when (ce='1') and (st=S_ADD_RUN) and (add_in_valid='1') and (add_in_ready='1') else '0';
  add_out_fire <= '1' when (ce='1') and (st=S_ADD_RUN) and (add_out_valid='1') and (add_out_ready='1') else '0';

  -- ============================================================
  -- Recon start combinational + stream feed
  -- ============================================================
  recon_start_c <= '1' when (st = S_RECON_START) else '0';

  recon_valid <= '1' when (st = S_RECON_RUN) and (recon_idx_r < N_DIGITS_C) else '0';

  process(bank_sel, recon_idx_r, accA, accB)
  begin
    if recon_idx_r < N_DIGITS_C then
      if bank_sel = '0' then
        recon_digit <= accA(recon_idx_r);
      else
        recon_digit <= accB(recon_idx_r);
      end if;
    else
      recon_digit <= SD_ZERO;
    end if;
  end process;

  u_acc_recon : entity work.msdf_mul_otfc_recon_r2
    generic map ( CA_BITS => ACC_RECON_CA_BITS_G, MAX_DIGITS => 256 )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => ce,
      start       => recon_start_c,
      in_valid    => recon_valid,
      d_in        => recon_digit,
      recon_out   => acc_recon_out,
      out_valid   => open,
      digit_count => acc_recon_len
    );

  -- ============================================================
  -- FSM + Invariants A/B/C
  -- ============================================================
  process(clk)
    variable accept_start : std_logic;

    variable x_i, y_i     : integer;
    variable sw_prod_i    : integer;

    variable prod_store_i : integer;
    variable read_bank_i  : integer;
    variable write_bank_i : integer;

    variable exp_i  : integer;
    variable diff_i : integer;

    variable local_bank_i : integer;

    variable did_clear : boolean;
  begin
    if rising_edge(clk) then

      acc_valid_r <= '0';

      if rst_n = '0' then
        st <= S_IDLE;

        x_r <= W_ZERO;
        y_r <= W_ZERO;

        acc_prev_r <= W_ZERO;
        op_cnt_r   <= 0;

        bank_sel <= '0';
        accA <= (others => SD_ZERO);
        accB <= (others => SD_ZERO);
        prod_mem <= (others => SD_ZERO);

        mul_in_cnt_r  <= 0;
        prod_cnt_r    <= 0;
        add_in_cnt_r  <= 0;
        add_out_cnt_r <= 0;
        recon_idx_r   <= 0;

        acc_out_r <= W_ZERO;

      elsif ce = '1' then

        -- --------------------------------------------------------
        -- IDLE-only accumulator clear (dot-product start-of-sum)
        -- --------------------------------------------------------
        did_clear := false;
        if (st = S_IDLE) and (acc_clear = '1') then
          accA <= (others => SD_ZERO);
          accB <= (others => SD_ZERO);
          prod_mem <= (others => SD_ZERO);

          bank_sel  <= '0';
          acc_out_r <= W_ZERO;
          acc_prev_r <= W_ZERO;

          did_clear := true;
        end if;

        -- --------------------------------------------------------
        -- Start acceptance
        -- --------------------------------------------------------
        accept_start := '0';
        if (start='1') and (st=S_IDLE) and (mul_ready='1') then
          accept_start := '1';
        end if;

        case st is

          when S_IDLE =>
            if accept_start='1' then
              x_r <= x_in;
              y_r <= y_in;

              -- if we cleared this cycle, accumulator is zero
              if did_clear then
                acc_prev_r <= W_ZERO;
              else
                acc_prev_r <= acc_out_r;
              end if;

              op_cnt_r   <= op_cnt_r + 1;

              mul_in_cnt_r  <= 0;
              prod_cnt_r    <= 0;
              add_in_cnt_r  <= 0;
              add_out_cnt_r <= 0;

              st <= S_MUL_START;
            end if;

          when S_MUL_START =>
            -- mul_start_c/norm_start_c asserted combinationally in this state
            st <= S_MUL_COLLECT;

          when S_MUL_COLLECT =>
            if mul_p_fire='1' then
              if mul_in_cnt_r < N_DIGITS_C then
                mul_in_cnt_r <= mul_in_cnt_r + 1;
              end if;
            end if;

            if norm_out_fire='1' then
              if prod_cnt_r < N_DIGITS_C then
                prod_mem(prod_cnt_r) <= norm_digit;
              end if;

              if prod_cnt_r = (N_DIGITS_C-1) then
                prod_cnt_r <= prod_cnt_r + 1;
                st <= S_ADD_START;
              else
                prod_cnt_r <= prod_cnt_r + 1;
              end if;
            end if;

          when S_ADD_START =>

            -- ==========================
            -- Invariant A + B (SIM ONLY)
            -- ==========================
            -- synthesis translate_off
            assert (mul_in_cnt_r = N_DIGITS_C)
              report "INV(A/B) FAIL: mul_in_cnt_r != N at ADD_START. op=" & integer'image(op_cnt_r) &
                     " mul_in_cnt_r=" & integer'image(mul_in_cnt_r)
              severity failure;

            assert (prod_cnt_r = N_DIGITS_C)
              report "INV(A/B) FAIL: prod_cnt_r != N at ADD_START. op=" & integer'image(op_cnt_r) &
                     " prod_cnt_r=" & integer'image(prod_cnt_r)
              severity failure;

            x_i       := to_integer(x_r);
            y_i       := to_integer(y_r);
            sw_prod_i := (x_i * y_i) / ONE_I;

            prod_store_i := to_integer(recon_prod_array(prod_mem));
            diff_i := iabs(prod_store_i - sw_prod_i);

            assert diff_i <= 2
              report "INVARIANT A FAIL: stored_prod != SW(x*y). op=" & integer'image(op_cnt_r) &
                     " SW=" & integer'image(sw_prod_i) &
                     " stored=" & integer'image(prod_store_i) &
                     " diff=" & integer'image(diff_i) &
                     " x=" & integer'image(x_i) &
                     " y=" & integer'image(y_i)
              severity failure;

            if bank_sel='0' then
              read_bank_i := to_integer(recon_acc_array(accA));
            else
              read_bank_i := to_integer(recon_acc_array(accB));
            end if;

            diff_i := iabs(read_bank_i - to_integer(acc_prev_r));
            assert diff_i <= 2
              report "INVARIANT B FAIL: read-bank != acc_prev. op=" & integer'image(op_cnt_r) &
                     " readbank=" & integer'image(read_bank_i) &
                     " acc_prev=" & integer'image(to_integer(acc_prev_r)) &
                     " diff=" & integer'image(diff_i) &
                     " bank_sel=" & std_logic'image(bank_sel)
              severity failure;
            -- synthesis translate_on

            add_in_cnt_r  <= 0;
            add_out_cnt_r <= 0;

            st <= S_ADD_RUN;

          when S_ADD_RUN =>
            if add_in_fire='1' then
              add_in_cnt_r <= add_in_cnt_r + 1;
            end if;

            if add_out_fire='1' then
              if bank_sel='0' then
                accB(add_out_cnt_r) <= add_z_digit;
              else
                accA(add_out_cnt_r) <= add_z_digit;
              end if;
              add_out_cnt_r <= add_out_cnt_r + 1;
            end if;

            if add_done='1' then
              st <= S_SWAP_BANK;
            end if;

          when S_SWAP_BANK =>

            -- ==========================
            -- Invariant C (SIM ONLY)
            -- ==========================
            -- synthesis translate_off
            assert add_in_cnt_r = N_DIGITS_C
              report "INV(C) PRECHECK FAIL: add_in_cnt_r != N at add_done. op=" & integer'image(op_cnt_r) &
                     " add_in_cnt_r=" & integer'image(add_in_cnt_r)
              severity failure;

            assert add_out_cnt_r = N_DIGITS_C
              report "INV(C) PRECHECK FAIL: add_out_cnt_r != N at add_done. op=" & integer'image(op_cnt_r) &
                     " add_out_cnt_r=" & integer'image(add_out_cnt_r)
              severity failure;

            x_i       := to_integer(x_r);
            y_i       := to_integer(y_r);
            sw_prod_i := (x_i * y_i) / ONE_I;

            if bank_sel='0' then
              write_bank_i := to_integer(recon_acc_array(accB)); -- wrote B
            else
              write_bank_i := to_integer(recon_acc_array(accA)); -- wrote A
            end if;

            exp_i  := to_integer(acc_prev_r) + sw_prod_i;
            diff_i := iabs(write_bank_i - exp_i);

            assert diff_i <= 4
              report "INVARIANT C FAIL: write-bank != acc_prev + SWprod. op=" & integer'image(op_cnt_r) &
                     " writebank=" & integer'image(write_bank_i) &
                     " acc_prev=" & integer'image(to_integer(acc_prev_r)) &
                     " sw_prod=" & integer'image(sw_prod_i) &
                     " exp=" & integer'image(exp_i) &
                     " diff=" & integer'image(diff_i) &
                     " bank_sel(old)=" & std_logic'image(bank_sel)
              severity failure;
            -- synthesis translate_on

            bank_sel    <= not bank_sel;
            recon_idx_r <= 0;
            st <= S_RECON_START;

          when S_RECON_START =>
            recon_idx_r <= 0;
            st <= S_RECON_RUN;

          when S_RECON_RUN =>
            recon_idx_r <= recon_idx_r + 1;
            if recon_idx_r = (N_DIGITS_C-1) then
              st <= S_DONE_PULSE;
            end if;

          when S_DONE_PULSE =>

            -- synthesis translate_off
            assert acc_recon_len = N_DIGITS_C
              report "RECON LEN MISMATCH: op=" & integer'image(op_cnt_r) &
                     " acc_recon_len=" & integer'image(acc_recon_len) &
                     " expected=" & integer'image(N_DIGITS_C)
              severity failure;

            if bank_sel='0' then
              local_bank_i := to_integer(recon_acc_array(accA));
            else
              local_bank_i := to_integer(recon_acc_array(accB));
            end if;

            diff_i := iabs(local_bank_i - to_integer(acc_recon_out));
            assert diff_i <= 2
              report "RECON MISMATCH: local(bank) != stream_recon_out. op=" & integer'image(op_cnt_r) &
                     " local=" & integer'image(local_bank_i) &
                     " stream=" & integer'image(to_integer(acc_recon_out)) &
                     " diff=" & integer'image(diff_i)
              severity failure;
            -- synthesis translate_on

            acc_out_r   <= acc_recon_out;
            acc_valid_r <= '1';
            st <= S_IDLE;

          when others =>
            st <= S_IDLE;

        end case;
      end if;
    end if;
  end process;

end architecture;