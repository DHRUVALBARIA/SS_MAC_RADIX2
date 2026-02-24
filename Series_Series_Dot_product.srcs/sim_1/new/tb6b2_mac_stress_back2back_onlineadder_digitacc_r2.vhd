-- ============================================================================
-- TB: tb6b2_mac_stress_back2back_onlineadder_digitacc_r2
--
-- Integration level:
--   msdf_mul_wrapper_r2  ->  link FIFO  ->  msdf_add_bounded_r2_v2  ->  OTFC recon
--
-- Purpose
--   Stress a minimal “MAC term loop” built from:
--   . The locked serial-serial MSDF multiplier wrapper (digit-stream + buffering)
--   . The MAC-safe bounded online adder (δ=2) with output normalizer drain
--   . A digit-domain accumulator feedback path (feeds next term’s addend digits
--     as the previous term’s *z* digit stream)
--
-- Key idea (the fix this TB validates)
--   Accumulator feedback must be in the SAME domain as the adder input:
--   . Capture the accepted output digit stream z[0..N-1] of the adder
--   . Reuse those digits as the accumulator operand for the next term
--   This avoids “recon-to-fixed then re-encode” skew and preserves true online
--   behavior under stalls/backpressure.
--
-- What this TB checks (per term)
--   A) Stream integrity + completion
--   . Product stream delivers exactly N_DIGITS accepted digits (p_taken)
--   . Adder output stream delivers exactly N_DIGITS accepted digits (z_taken)
--   . OTFC recon counters match: p_cnt = N_DIGITS, z_cnt = N_DIGITS
--   . Link FIFO is empty at the end of each term (no stranded product digits)
--   . Multiplier wrapper returns to ready before the next term starts
--
--   B) Numeric MAC correctness (closed-loop)
--   Let acc_prev be the previous accumulator value (from z_recon).
--   For each term:
--     expected = acc_prev + p_recon
--     assert |z_recon - expected| <= TOL_ADD
--   where:
--   . p_recon is OTFC reconstruction of the accepted multiplier digits
--   . z_recon is OTFC reconstruction of the accepted adder output digits
--
--   C) Backpressure/stall robustness
--   . Random stalls on multiplier output consumption (p_ready), bounded by MAX_STALL
--   . Random stalls on adder output consumption (out_ready), bounded by MAX_STALL
--   . Link FIFO provides decoupling between multiplier and adder
--
--   D) Illegal-start behavior (optional)
--   If DO_ILLEGAL_STARTS=true:
--   . While mul_busy=1, inject a start pulse and require err_start_while_busy to assert
--   . Require err_start_while_busy cleared when mul_ready=1 again
--
-- Known non-failure warning
--   A time-0 warning may appear from msdf_mul_digit_select_r2:
--     "v_hat contains U/X ... Forcing p=0."
--   This is expected during initialization/delta-settle before reset is released.
--   This TB’s checks begin after reset and rely on post-reset behavior.
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

entity tb6b2_mac_stress_back2back_onlineadder_digitacc_r2 is
end entity;

architecture sim of tb6b2_mac_stress_back2back_onlineadder_digitacc_r2 is

  constant N_DIGITS       : integer := 24;
  constant FIFO_DEPTH_G   : integer := 32;
  constant RECON_CA_BITS  : integer := 28;

  constant CLK_PERIOD : time := 10 ns;

  constant VEC_LEN   : integer := 4;

  -- Start smaller; once green, set to 1000 like Step5
  constant N_TCS     : integer := 200;

  constant MAX_TERM_SCALED : integer := (2**(W_FRAC_BITS-3)) - 1;
  constant MIN_TERM_SCALED : integer := -(2**(W_FRAC_BITS-3));

  constant MAX_STALL : integer := 12;
  constant TOL_ADD   : integer := 2;

  constant P_LINK_DEPTH : integer := 8;

  constant GAP_TERM_MAX  : integer := 25;
  constant GAP_TC_MAX    : integer := 80;

  constant DO_ILLEGAL_STARTS : boolean := true;

  signal clk   : std_logic := '0';
  signal rst_n : std_logic := '0';
  signal ce    : std_logic := '1';

  ---------------------------------------------------------------------------
  -- Mult wrapper
  ---------------------------------------------------------------------------
  signal start_mul_term   : std_logic := '0';
  signal start_mul_inject : std_logic := '0';
  signal start_mul_raw    : std_logic := '0';

  signal x_in      : w_fixed_t := (others => '0');
  signal y_in      : w_fixed_t := (others => '0');

  signal mul_ready : std_logic;
  signal mul_busy  : std_logic;

  signal p_digit   : sd_digit_t;
  signal p_valid   : std_logic;
  signal p_ready   : std_logic := '1';

  signal err_start_while_busy : std_logic;

  ---------------------------------------------------------------------------
  -- Link FIFO
  ---------------------------------------------------------------------------
  signal pf_push    : std_logic := '0';
  signal pf_pop     : std_logic := '0';
  signal pf_din     : sd_digit_t := SD_ZERO;
  signal pf_dout    : sd_digit_t := SD_ZERO;
  signal pf_empty   : std_logic;
  signal pf_full    : std_logic;
  signal pf_count   : integer range 0 to P_LINK_DEPTH;
  signal pf_push_ok : std_logic;
  signal pf_pop_ok  : std_logic;

  ---------------------------------------------------------------------------
  -- Online adder (DUT)
  ---------------------------------------------------------------------------
  signal start_add_term : std_logic := '0';

  signal ax_digit   : sd_digit_t := SD_ZERO;
  signal ay_digit   : sd_digit_t := SD_ZERO;

  signal in_valid_s : std_logic  := '0';
  signal in_ready   : std_logic;

  signal z_digit    : sd_digit_t := SD_ZERO;
  signal out_valid  : std_logic;
  signal out_ready  : std_logic := '1';

  signal add_busy   : std_logic;
  signal add_done   : std_logic;

  ---------------------------------------------------------------------------
  -- Recon (product + accumulator output)
  ---------------------------------------------------------------------------
  signal p_recon : w_fixed_t := (others => '0');
  signal p_cnt   : integer range 0 to 256 := 0;

  signal z_recon : w_fixed_t := (others => '0');
  signal z_cnt   : integer range 0 to 256 := 0;

  ---------------------------------------------------------------------------
  -- Fire events
  ---------------------------------------------------------------------------
  signal p_fire : std_logic := '0';
  signal z_fire : std_logic := '0';
  signal a_fire : std_logic := '0';

  ---------------------------------------------------------------------------
  -- Digit-domain accumulator storage (THIS is the fix)
  ---------------------------------------------------------------------------
  type sd_vec_t is array (0 to N_DIGITS-1) of sd_digit_t;
  signal acc_buf_s : sd_vec_t := (others => SD_ZERO);
  signal idx_in_q  : integer range 0 to N_DIGITS := 0;

  ---------------------------------------------------------------------------
  -- helpers
  ---------------------------------------------------------------------------
  function iabs(x : integer) return integer is
  begin
    if x < 0 then return -x; else return x; end if;
  end function;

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

begin

  clk <= not clk after CLK_PERIOD/2;

  start_mul_raw <= start_mul_term or start_mul_inject;

  p_fire <= p_valid and p_ready and ce;
  z_fire <= out_valid and out_ready and ce;
  a_fire <= in_valid_s and in_ready and ce;

  ---------------------------------------------------------------------------
  -- Mult wrapper DUT
  ---------------------------------------------------------------------------
  u_mulw : entity work.msdf_mul_wrapper_r2
    generic map (
      OUT_DIGITS_G    => N_DIGITS,
      FIFO_DEPTH_G    => FIFO_DEPTH_G,
      RECON_CA_BITS_G => RECON_CA_BITS
    )
    port map (
      clk   => clk,
      rst_n => rst_n,
      ce    => ce,

      start => start_mul_raw,
      x_in  => x_in,
      y_in  => y_in,

      ready => mul_ready,
      busy  => mul_busy,

      p_digit => p_digit,
      p_valid => p_valid,
      p_ready => p_ready,

      prod_out   => open,
      prod_valid => open,

      dbg_w_reg     => open,
      dbg_w_next    => open,
      dbg_h1_term   => open,
      dbg_v_term    => open,
      dbg_v_hat     => open,
      dbg_p_raw     => open,
      dbg_init_mode => open,

      err_start_while_busy => err_start_while_busy
    );

  u_recon_p : entity work.msdf_mul_otfc_recon_r2
    generic map ( CA_BITS => RECON_CA_BITS, MAX_DIGITS => 256 )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => ce,
      start       => start_mul_term,
      in_valid    => p_fire,
      d_in        => p_digit,
      recon_out   => p_recon,
      out_valid   => open,
      digit_count => p_cnt
    );

  ---------------------------------------------------------------------------
  -- Link FIFO
  ---------------------------------------------------------------------------
  pf_din  <= p_digit;
  pf_push <= p_fire;

  u_pfifo : entity work.sd_digit_fifo_r2
    generic map ( DEPTH => P_LINK_DEPTH )
    port map (
      clk     => clk,
      rst_n   => rst_n,
      ce      => ce,
      push    => pf_push,
      din     => pf_din,
      pop     => pf_pop,
      dout    => pf_dout,
      empty   => pf_empty,
      full    => pf_full,
      count   => pf_count,
      push_ok => pf_push_ok,
      pop_ok  => pf_pop_ok
    );

  ---------------------------------------------------------------------------
  -- True online adder
  ---------------------------------------------------------------------------
  u_add : entity work.msdf_add_bounded_r2_v2
    generic map (
      N_DIGITS     => N_DIGITS,
      ONLINE_DELAY => 2
    )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => start_add_term,

      x_digit   => ax_digit,
      y_digit   => ay_digit,
      in_valid  => in_valid_s,
      in_ready  => in_ready,

      z_digit   => z_digit,
      out_valid => out_valid,
      out_ready => out_ready,

      busy      => add_busy,
      done      => add_done
    );

  u_recon_z : entity work.msdf_mul_otfc_recon_r2
    generic map ( CA_BITS => RECON_CA_BITS, MAX_DIGITS => 256 )
    port map (
      clk         => clk,
      rst_n       => rst_n,
      ce          => ce,
      start       => start_add_term,
      in_valid    => z_fire,
      d_in        => z_digit,
      recon_out   => z_recon,
      out_valid   => open,
      digit_count => z_cnt
    );

  ---------------------------------------------------------------------------
  -- Streaming coupling
  ---------------------------------------------------------------------------
  ax_digit <= pf_dout;
  ay_digit <= acc_buf_s(idx_in_q) when (idx_in_q < N_DIGITS) else SD_ZERO;

  in_valid_s <= '1' when (add_busy = '1') and (pf_empty = '0') and (idx_in_q < N_DIGITS)
               else '0';

  pf_pop <= a_fire;

  p_idx : process(clk)
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        idx_in_q <= 0;
      elsif ce = '1' then
        if start_add_term = '1' then
          idx_in_q <= 0;
        elsif (a_fire = '1') and (idx_in_q < N_DIGITS) then
          idx_in_q <= idx_in_q + 1;
        end if;
      end if;
    end if;
  end process;

  ---------------------------------------------------------------------------
  -- Stimulus
  ---------------------------------------------------------------------------
  p_stim : process
    variable rng : std_logic_vector(31 downto 0) := x"CAFE_BABE";

    variable x_s, w_s : integer;

    variable acc_prev_int : integer;
    variable expected_int : integer;
    variable prod_int     : integer;

    variable p_taken   : integer;
    variable z_taken   : integer;

    variable stall_p   : integer;
    variable stall_out : integer;

    variable timeout : integer;
    variable gap : integer;

    variable injected_illegal_start : boolean;
    variable saw_err_this_term      : boolean;

    variable acc_digits_v : sd_vec_t := (others => SD_ZERO);
    variable z_digits_v   : sd_vec_t := (others => SD_ZERO);

  begin
    rst_n <= '0';
    start_mul_term   <= '0';
    start_mul_inject <= '0';
    start_add_term   <= '0';
    p_ready   <= '1';
    out_ready <= '1';
    acc_buf_s <= (others => SD_ZERO);

    wait for 5*CLK_PERIOD;
    wait until rising_edge(clk);
    rst_n <= '1';

    for tc in 1 to N_TCS loop

      -- reset accumulator digit-state per testcase
      acc_digits_v := (others => SD_ZERO);
      acc_buf_s    <= (others => SD_ZERO);
      acc_prev_int := 0;

      rng := lfsr32_next(rng);
      gap := rand_range(rng, 0, GAP_TC_MAX);
      for g in 1 to gap loop
        p_ready   <= '1';
        out_ready <= '1';
        wait until rising_edge(clk);
      end loop;

      for k in 0 to VEC_LEN-1 loop

        -- Ensure clean term boundary
        while pf_empty = '0' loop
          p_ready   <= '1';
          out_ready <= '1';
          wait until rising_edge(clk);
        end loop;

        while mul_ready = '0' loop
          p_ready   <= '1';
          out_ready <= '1';
          wait until rising_edge(clk);
        end loop;

        assert err_start_while_busy = '0'
          report "STEP6B2: err_start_while_busy not cleared at ready" severity failure;

        -- choose term
        rng := lfsr32_next(rng);
        x_s := rand_range(rng, MIN_TERM_SCALED, MAX_TERM_SCALED);
        rng := lfsr32_next(rng);
        w_s := rand_range(rng, MIN_TERM_SCALED, MAX_TERM_SCALED);

        x_in <= to_signed(x_s, W_TOTAL_BITS);
        y_in <= to_signed(w_s, W_TOTAL_BITS);

        -- drive accumulator digits for THIS term (digit-domain feedback)
        acc_buf_s <= acc_digits_v;

        -- reset capture
        z_digits_v := (others => SD_ZERO);

        p_taken   := 0;
        z_taken   := 0;
        stall_p   := 0;
        stall_out := 0;

        injected_illegal_start := false;
        saw_err_this_term      := false;

        -- start term
        wait until rising_edge(clk);
        start_mul_term <= '1';
        start_add_term <= '1';
        wait until rising_edge(clk);
        start_mul_term <= '0';
        start_add_term <= '0';

        timeout := 0;
        while add_done = '0' loop
          timeout := timeout + 1;
          if timeout > 3000000 then
            assert false report "STEP6B2 timeout in term loop" severity failure;
          end if;

          -- optional illegal start poke while clearly busy
          if DO_ILLEGAL_STARTS and (not injected_illegal_start) and (mul_busy = '1') and (mul_ready = '0') and (p_taken < N_DIGITS-4) then
            rng := lfsr32_next(rng);
            if rng(2) = '1' then
              injected_illegal_start := true;
              wait until rising_edge(clk);
              start_mul_inject <= '1';
              wait until rising_edge(clk);
              start_mul_inject <= '0';
            end if;
          end if;

          wait until falling_edge(clk);

          -- multiplier backpressure
          if pf_full = '1' then
            p_ready <= '0';
          elsif p_valid = '1' then
            if stall_p >= MAX_STALL then
              p_ready <= '1';
            else
              rng := lfsr32_next(rng);
              p_ready <= rng(0);
            end if;
          else
            p_ready <= '1';
          end if;

          if p_taken >= N_DIGITS-2 then
            p_ready <= '1';
          end if;

          -- adder output backpressure
          if out_valid = '1' then
            if stall_out >= MAX_STALL then
              out_ready <= '1';
            else
              rng := lfsr32_next(rng);
              out_ready <= rng(1);
            end if;
          else
            out_ready <= '1';
          end if;

          if z_taken >= N_DIGITS-2 then
            out_ready <= '1';
          end if;

          wait until rising_edge(clk);
          wait for 0 ns;

          if err_start_while_busy = '1' then
            saw_err_this_term := true;
          end if;

          if (p_valid = '1') and (p_ready = '0') then
            stall_p := stall_p + 1;
          else
            stall_p := 0;
          end if;

          if (out_valid = '1') and (out_ready = '0') then
            stall_out := stall_out + 1;
          else
            stall_out := 0;
          end if;

          if p_fire = '1' then
            p_taken := p_taken + 1;
          end if;

          if z_fire = '1' then
            if z_taken < N_DIGITS then
              z_digits_v(z_taken) := z_digit;
            end if;
            z_taken := z_taken + 1;
          end if;

        end loop;

        -- wait for multiplier to return ready (term fully complete)
        while mul_ready = '0' loop
          p_ready   <= '1';
          out_ready <= '1';
          wait until rising_edge(clk);
        end loop;

        p_ready   <= '1';
        out_ready <= '1';

        if injected_illegal_start then
          assert saw_err_this_term
            report "STEP6B2: injected illegal start but err_start_while_busy never asserted" severity failure;
        end if;

        assert p_taken = N_DIGITS report "STEP6B2: product digit count mismatch" severity failure;
        assert z_taken = N_DIGITS report "STEP6B2: sum digit count mismatch" severity failure;

        assert p_cnt = N_DIGITS report "STEP6B2: p_cnt mismatch" severity failure;
        assert z_cnt = N_DIGITS report "STEP6B2: z_cnt mismatch" severity failure;

        assert pf_empty = '1' report "STEP6B2: link FIFO not empty at end of term" severity failure;

        -- Numeric check (closed-loop in digit domain)
        prod_int     := to_integer(p_recon);
        expected_int := acc_prev_int + prod_int;

        assert iabs(to_integer(z_recon) - expected_int) <= TOL_ADD
          report "STEP6B2 MAC mismatch tc=" & integer'image(tc) &
                 " k=" & integer'image(k) &
                 " got=" & integer'image(to_integer(z_recon)) &
                 " expected=" & integer'image(expected_int) &
                 " acc_prev=" & integer'image(acc_prev_int) &
                 " prod=" & integer'image(prod_int)
          severity failure;

        -- Feed back accumulator digits for next term (the key fix)
        acc_digits_v := z_digits_v;
        acc_prev_int := to_integer(z_recon);

        -- random idle gap between terms
        rng := lfsr32_next(rng);
        gap := rand_range(rng, 0, GAP_TERM_MAX);
        for g in 1 to gap loop
          p_ready   <= '1';
          out_ready <= '1';
          wait until rising_edge(clk);
        end loop;

      end loop;
    end loop;

    report "STEP6B2 PASS: MAC stays numerically correct with true online adder + digit-domain accumulator feedback" severity note;
    wait;
  end process;

end architecture;