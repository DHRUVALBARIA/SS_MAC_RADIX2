library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================
-- msdf_add_bounded_r2_v2.vhd
--
-- Radix-2 MSDF bounded online adder (MAC-friendly), ONLINE_DELAY = 2 only.
--
-- Pipeline intent
--   . Core online adder (δ=2) consumes (x_digit,y_digit) signed digits.
--   . Produces an intermediate signed-digit stream into a 1-deep buffer (z_buf).
--   . Feeds z_buf into an OUTPUT normalizer (msdf_sd_normalizer_r2) to enforce
--     a canonical-ish / bounded stream for downstream MAC accumulation.
--
-- Output normalization and MAC-safe completion
--   The output normalizer is itself online; it may still need additional cycles
--   after the N_DIGITS “visible” outputs have been delivered, especially because
--   we intentionally feed “drain zeros” to let the normalizer settle.
--
--   This version makes busy/done safe for back-to-back MAC scheduling:
--     busy stays HIGH until BOTH:
--       . External consumer has accepted N_DIGITS visible outputs
--       . The normalizer has produced (N_DIGITS + NORM_DRAIN_G) total outputs
--         (visible + hidden drain outputs)
--
-- Handshake model
--   . Input digit pair is accepted on (in_valid=1 and in_ready=1).
--   . Output digit stream is offered via (out_valid/out_ready).
--   . After N_DIGITS visible outputs have been consumed externally, this block
--     forces the normalizer output ready HIGH internally to drain/discard any
--     remaining “hidden” digits, preventing a stuck busy.
--
-- VHDL compatibility note
--   Keep logic VHDL-2002 compatible inside processes (avoid conditional signal
--   assignment forms that require VHDL-2008).
--
-- Theory alignment (what is “standard” vs “design choice”)
--   . The δ=2 recurrence and digit selection thresholds in this file implement a
--     known style of online addition for radix 2 with redundant digits.
--   . The use of an explicit SD normalizer is a design choice to meet boundedness
--     expectations of “bounded” online adders/MAC chains; formal proof of the
--     resulting prefix bounds depends on the normalization theory (covered in your
--     thesis PDFs) and on the chosen drain policy (NORM_DRAIN_G).
-- ============================================================

entity msdf_add_bounded_r2_v2 is
  generic (
    N_DIGITS     : integer := 16;
    ONLINE_DELAY : integer := 2;

    -- Output normalizer drain length (hidden digits).
    -- After N_DIGITS real digits are sent into the output normalizer, we feed
    -- NORM_DRAIN_G additional zeros so the normalizer can finish internal settling.
    NORM_DRAIN_G : integer := 2
  );
  port (
    clk      : in  std_logic;
    rst_n    : in  std_logic;
    ce       : in  std_logic;

    start    : in  std_logic;

    x_digit  : in  sd_digit_t;
    y_digit  : in  sd_digit_t;
    in_valid : in  std_logic;
    in_ready : out std_logic;

    z_digit   : out sd_digit_t;
    out_valid : out std_logic;
    out_ready : in  std_logic;

    busy     : out std_logic;
    done     : out std_logic
  );
end entity;

architecture rtl of msdf_add_bounded_r2_v2 is

  -- Clamp any accidental illegal encodings to {-1,0,+1} in integer domain.
  -- (In synthesis, this is a robustness measure; correctness assumes legal digits.)
  function sd_to_int_legal(d : sd_digit_t) return integer is
    variable i : integer;
  begin
    i := to_integer(d);
    if i > 1 then i := 1; end if;
    if i < -1 then i := -1; end if;
    return i;
  end function;

  function int_to_sd_legal(i : integer) return sd_digit_t is
  begin
    if i >= 1 then
      return SD_POS1;
    elsif i <= -1 then
      return SD_NEG1;
    else
      return SD_ZERO;
    end if;
  end function;

  type state_t is (IDLE, RUN, DRAIN);
  signal state : state_t := IDLE;

  -- ============================================================
  -- Core 1-deep output buffer (feeds output normalizer)
  -- ============================================================
  signal z_buf       : sd_digit_t := SD_ZERO;
  signal z_buf_valid : std_logic  := '0';

  -- counters (core)
  signal in_cnt      : integer range 0 to N_DIGITS := 0;
  signal step_cnt    : integer range 0 to (N_DIGITS + ONLINE_DELAY + 8) := 0;
  signal out_gen_cnt : integer range 0 to N_DIGITS := 0;
  signal drain_cnt   : integer range 0 to ONLINE_DELAY := 0;

  -- op control (end-to-end)
  signal op_active_r : std_logic := '0';
  signal done_r      : std_logic := '0';

  -- external output-consumed count (ONLY the first N_DIGITS)
  signal out_cons_cnt_r : integer range 0 to N_DIGITS := 0;

  signal in_ready_i : std_logic := '0';

  -- ONLINE ADD internal state for δ=2
  -- sum1_r holds first-step partial sum; p_r is the internal carry-like state.
  signal sum1_r : integer range -4 to 4 := 0;
  signal p_r    : integer range -64 to 63 := 0;

  -- ============================================================
  -- Output normalizer wiring
  -- ============================================================
  constant NORM_DELAY_C     : integer := NORM_DRAIN_G;
  constant N_NORM_DIGITS_C  : integer := N_DIGITS + NORM_DELAY_C;

  signal nstart     : std_logic := '0';

  -- normalizer input (we feed real digits then drain zeros)
  signal n_in_valid : std_logic := '0';
  signal n_in_ready : std_logic;
  signal n_a_in     : sd_digit_t := SD_ZERO;

  -- normalizer output
  signal n_out_valid : std_logic;
  signal n_out_ready : std_logic;
  signal n_d_out     : sd_digit_t := SD_ZERO;

  -- counts how many digits SENT into output normalizer
  signal norm_in_sent_r : integer range 0 to N_NORM_DIGITS_C := 0;

  -- counts how many digits EXITED normalizer (visible+hidden)
  signal norm_out_seen_r : integer range 0 to N_NORM_DIGITS_C := 0;

  -- external visibility gate
  signal ext_out_valid : std_logic := '0';
  signal ext_out_fire  : std_logic := '0';
  signal n_out_ready_i : std_logic := '0';

  -- normalizer output transfer pulse (counts visible+hidden drains)
  signal norm_out_fire : std_logic := '0';

begin

  -- ============================================================
  -- External outputs are normalized stream (but only first N_DIGITS visible)
  -- ============================================================
  z_digit   <= n_d_out;
  out_valid <= ext_out_valid;

  done <= done_r;
  busy <= op_active_r;

  -- Internal ready for normalizer output:
  --   . while we still owe external digits: follow out_ready
  --   . after N_DIGITS consumed: force ready high to drain/discard extras
  n_out_ready_i <= out_ready when (out_cons_cnt_r < N_DIGITS) else '1';
  n_out_ready   <= n_out_ready_i;

  -- external out_valid only while < N_DIGITS have been consumed
  ext_out_valid <= n_out_valid when (out_cons_cnt_r < N_DIGITS) else '0';

  -- external fire pulse (only counts visible digits)
  ext_out_fire <= '1' when (ce='1') and (ext_out_valid='1') and (out_ready='1') else '0';

  -- fire pulse for ALL normalizer output transfers (visible + hidden drain)
  norm_out_fire <= '1' when (ce='1') and (n_out_valid='1') and (n_out_ready_i='1') else '0';

  -- ============================================================
  -- Output normalizer instance (allow drain)
  -- ============================================================
  u_norm_out : entity work.msdf_sd_normalizer_r2
    generic map ( N_DIGITS => N_NORM_DIGITS_C )
    port map (
      clk       => clk,
      rst_n     => rst_n,
      ce        => ce,
      start     => nstart,

      in_valid  => n_in_valid,
      in_ready  => n_in_ready,
      a_in      => n_a_in,

      out_valid => n_out_valid,
      out_ready => n_out_ready,
      d_out     => n_d_out,

      done      => open,
      busy      => open
    );

  -- ============================================================
  -- Normalizer input mux:
  --   . first N_DIGITS transfers: send core digit (z_buf)
  --   . then send NORM_DELAY_C zeros to drain the normalizer
  -- ============================================================
  n_in_valid <= z_buf_valid when (norm_in_sent_r < N_DIGITS) else
                '1'        when (norm_in_sent_r < N_NORM_DIGITS_C) else
                '0';

  n_a_in <= z_buf when (norm_in_sent_r < N_DIGITS) else SD_ZERO;

  -- ============================================================
  -- Core in_ready depends on:
  --   . RUN state
  --   . still need inputs
  --   . output buffer not blocking (empty OR can push to normalizer)
  --     Only the “real digit” phase (< N_DIGITS) can backpressure the core.
  -- ============================================================
  in_ready_i <= '1' when (state = RUN)
                        and (in_cnt < N_DIGITS)
                        and (
                              (z_buf_valid = '0')
                              or ((norm_in_sent_r < N_DIGITS) and (n_in_ready = '1'))
                            )
                else '0';
  in_ready <= in_ready_i;

  process(clk)
    variable take_out        : boolean;
    variable can_step        : boolean;
    variable do_step         : boolean;
    variable will_gen_out    : boolean;
    variable buf_empty_after : boolean;

    variable xi, yi : integer;
    variable sxy    : integer;

    variable s      : integer;
    variable z_int  : integer;
    variable z_new  : sd_digit_t;

    variable out_gen_cnt_n : integer;
    variable drain_cnt_n   : integer;
    variable in_cnt_n      : integer;

    variable norm_in_sent_n  : integer;
    variable norm_out_seen_n : integer;
  begin
    if rising_edge(clk) then
      done_r <= '0';

      if rst_n = '0' then
        state       <= IDLE;

        z_buf       <= SD_ZERO;
        z_buf_valid <= '0';

        in_cnt      <= 0;
        step_cnt    <= 0;
        out_gen_cnt <= 0;
        drain_cnt   <= 0;

        sum1_r      <= 0;
        p_r         <= 0;

        op_active_r     <= '0';
        out_cons_cnt_r  <= 0;

        nstart          <= '0';
        norm_in_sent_r  <= 0;
        norm_out_seen_r <= 0;

      elsif ce = '1' then

        -- defaults
        nstart <= '0';

        -- ======================================================
        -- START: accept only when not active
        -- ======================================================
        if (start = '1') and (op_active_r = '0') then
          state       <= RUN;

          z_buf       <= SD_ZERO;
          z_buf_valid <= '0';

          in_cnt      <= 0;
          step_cnt    <= 0;
          out_gen_cnt <= 0;
          drain_cnt   <= 0;

          sum1_r      <= 0;
          p_r         <= 0;

          op_active_r     <= '1';
          out_cons_cnt_r  <= 0;

          norm_in_sent_r  <= 0;
          norm_out_seen_r <= 0;

          nstart          <= '1';  -- reset the output normalizer

        else
          -- ======================================================
          -- Count external consumed digits (visible only)
          -- ======================================================
          if ext_out_fire = '1' then
            if out_cons_cnt_r < N_DIGITS then
              out_cons_cnt_r <= out_cons_cnt_r + 1;
            end if;
          end if;

          -- ======================================================
          -- Count transfers into output normalizer
          -- ======================================================
          norm_in_sent_n := norm_in_sent_r;
          if (n_in_valid = '1') and (n_in_ready = '1') then
            if norm_in_sent_r < N_NORM_DIGITS_C then
              norm_in_sent_n := norm_in_sent_r + 1;
              norm_in_sent_r <= norm_in_sent_n;
            end if;
          end if;

          -- ======================================================
          -- Count ALL normalizer output transfers (visible + hidden)
          -- ======================================================
          norm_out_seen_n := norm_out_seen_r;
          if norm_out_fire = '1' then
            if norm_out_seen_r < N_NORM_DIGITS_C then
              norm_out_seen_n := norm_out_seen_r + 1;
              norm_out_seen_r <= norm_out_seen_n;
            end if;
          end if;

          -- ======================================================
          -- CORE step control (stalls if core output can't move into normalizer)
          -- Only relevant while we are still sending real digits (< N_DIGITS)
          -- ======================================================
          out_gen_cnt_n := out_gen_cnt;
          drain_cnt_n   := drain_cnt;
          in_cnt_n      := in_cnt;

          take_out := (z_buf_valid = '1') and (n_in_ready = '1') and (norm_in_sent_r < N_DIGITS);
          can_step := (z_buf_valid = '0') or ((n_in_ready = '1') and (norm_in_sent_r < N_DIGITS));

          do_step := false;
          if can_step then
            case state is
              when RUN =>
                if (in_valid = '1') and (in_ready_i = '1') then
                  do_step := true;
                end if;

              when DRAIN =>
                if (drain_cnt < ONLINE_DELAY) then
                  do_step := true;
                end if;

              when others =>
                do_step := false;
            end case;
          end if;

          -- Output digits start after ONLINE_DELAY steps and stop after N_DIGITS outputs.
          will_gen_out := do_step and (step_cnt >= ONLINE_DELAY) and (out_gen_cnt < N_DIGITS);

          -- Used to decide when it is safe for the core FSM to go idle.
          buf_empty_after := (z_buf_valid = '0') or (take_out and (not will_gen_out));

          if take_out and (not will_gen_out) then
            z_buf_valid <= '0';
          end if;

          if do_step then
            -- choose digits for this step
            if state = RUN then
              xi  := sd_to_int_legal(x_digit);
              yi  := sd_to_int_legal(y_digit);
            else
              -- DRAIN feeds 0+0
              xi := 0;
              yi := 0;
            end if;

            sxy := xi + yi;
            z_int := 0;

            -- δ=2 warm-up and recurrence:
            -- step 0 captures sum1
            -- step 1 initializes p
            -- step ≥2 generates z based on s=(2*p)+sxy and updates p
            if step_cnt = 0 then
              sum1_r <= sxy;

            elsif step_cnt = 1 then
              p_r <= (2 * sum1_r) + sxy;

            else
              s := (2 * p_r) + sxy;

              if s >= 3 then
                z_int := 1;
              elsif s <= -3 then
                z_int := -1;
              else
                z_int := 0;
              end if;

              p_r <= s - (4 * z_int);
            end if;

            if will_gen_out then
              z_new := int_to_sd_legal(z_int);

              z_buf       <= z_new;
              z_buf_valid <= '1';

              out_gen_cnt_n := out_gen_cnt + 1;
              out_gen_cnt   <= out_gen_cnt_n;
            end if;

            step_cnt <= step_cnt + 1;

            if state = RUN then
              in_cnt_n := in_cnt + 1;
              in_cnt   <= in_cnt_n;

              if (in_cnt_n >= N_DIGITS) then
                state       <= DRAIN;
                drain_cnt   <= 0;
                drain_cnt_n := 0;
              end if;

            else
              if drain_cnt < ONLINE_DELAY then
                drain_cnt_n := drain_cnt + 1;
                drain_cnt   <= drain_cnt_n;
              end if;
            end if;
          end if;

          -- Core can go idle when finished generating N digits into its buffer/normalizer.
          -- Note: op_active_r may remain high until the normalizer is fully drained.
          if (state = DRAIN)
             and (drain_cnt_n >= ONLINE_DELAY)
             and (out_gen_cnt_n = N_DIGITS)
             and buf_empty_after then
            state <= IDLE;
          end if;

          -- ======================================================
          -- TRUE end-to-end completion (MAC-safe):
          --   . external consumed N digits
          --   . normalizer fully output N + NORM_DRAIN digits
          -- ======================================================
          if (op_active_r = '1')
             and (out_cons_cnt_r = N_DIGITS)
             and (norm_out_seen_r = N_NORM_DIGITS_C) then
            done_r      <= '1';
            op_active_r <= '0';
          end if;

        end if; -- start accepted
      end if; -- ce
    end if; -- rising
  end process;

  -- ============================================================
  -- Static configuration checks (fail fast in sim)
  -- ============================================================
  assert N_DIGITS >= 2
    report "msdf_add_bounded_r2_v2: N_DIGITS must be >= 2"
    severity failure;

  assert ONLINE_DELAY = 2
    report "msdf_add_bounded_r2_v2: supports ONLINE_DELAY=2 only"
    severity failure;

  assert NORM_DRAIN_G >= 0
    report "msdf_add_bounded_r2_v2: NORM_DRAIN_G must be >= 0"
    severity failure;

end architecture;