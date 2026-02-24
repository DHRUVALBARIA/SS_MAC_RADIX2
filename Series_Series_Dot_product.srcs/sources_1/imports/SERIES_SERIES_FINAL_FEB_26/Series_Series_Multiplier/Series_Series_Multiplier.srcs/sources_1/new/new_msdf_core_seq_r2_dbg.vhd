library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Entity: new_msdf_core_seq_r2_dbg_clean
--  Role:
--    Top-level sequential “core” for the radix-2 MSDF online multiplier.
--    This is the block that turns incoming signed digits (x_k, y_k) into an
--    outgoing signed product digit stream p_k, with the online delay δ.
--
--  Theory mapping (online arithmetic / Milos lecture):
--    The online multiplication iteration maintains a residual/state w[j].
--    For radix r=2 and online delay δ:
--      . E[j]     = H1(j)  (cross-term built from prefixes and delayed digits)
--      . v[j]     = 2*w[j] + E[j]          (V-step)
--      . p[j+1]   = SELM( \hat{v}[j] )     (digit selection from truncated estimate)
--      . w[j+1]   = v[j] - p[j+1]          (residual update)
--
--    The delay δ manifests as a warm-up region where output digits are not
--    emitted yet. In this implementation, the first ONLINE_DELAY_MUL valid
--    steps force init_mode=1 and suppress out_valid.
--
--  Implementation structure:
--    . u_h1    : msdf_mul_careg_h1_r2     -> computes E_term = E[j]
--    . u_state : msdf_mul_state_update_r2 -> computes:
--         V_term_s, v_hat_s, p_raw, and W_next = w[j+1]
--    . W_reg register updates only on a valid “step” (ce & in_valid).
--    . Output digit p_digit_out is registered (p_out_reg) and asserted with
--      out_valid only after init is complete (init_mode_i='0').
--
--  Handshake semantics:
--    . This core uses ce and in_valid as step gating.
--      If (ce='0' or in_valid='0'), the core holds its state and emits no output.
--    . This is a “streaming digit stepper”, not a fully decoupled ready/valid
--      interface. Higher-level wrappers must ensure proper upstream timing.
--
--  Debug taps:
--    The dbg_* outputs are pure observation; they do not feed back into the
--    computation. They are valuable for waveform-level verification and for
--    demonstrating theory-to-hardware mapping in your thesis/defense.
--    In a resource-optimized final accelerator, these ports are typically:
--      . removed entirely, OR
--      . protected under a generic (e.g., DEBUG_G) and compiled out, OR
--      . routed to an ILA only during bring-up builds.
-- ============================================================================

entity new_msdf_core_seq_r2_dbg_clean is
  port (
    clk        : in  std_logic;
    rst_n      : in  std_logic;  -- active-low synchronous reset
    ce         : in  std_logic;

    x_digit_in : in  sd_digit_t;
    y_digit_in : in  sd_digit_t;
    in_valid   : in  std_logic;

    p_digit_out : out sd_digit_t; -- output product digit stream p[k]
    out_valid   : out std_logic;  -- qualifies p_digit_out

    -- debug taps (pure observation; can be removed/gated in final build)
    dbg_w_reg     : out w_fixed_t;
    dbg_w_next    : out w_fixed_t;
    dbg_h1_term   : out w_fixed_t;
    dbg_v_term    : out v_fixed_t;
    dbg_v_hat     : out v_hat_t;
    dbg_p_raw     : out sd_digit_t;
    dbg_init_mode : out std_logic
  );
end entity;

architecture rtl of new_msdf_core_seq_r2_dbg_clean is

  -- Residual/state register w[j]
  signal W_reg  : w_fixed_t := W_ZERO;
  signal W_next : w_fixed_t := W_ZERO;

  -- H1/E term used by V-step: v = 2*w + E
  signal E_term : w_fixed_t := W_ZERO;

  -- Local init counter to implement the online warm-up delay δ.
  -- This counter is step-counted (advances only on valid steps).
  signal init_cnt_q  : integer range 0 to ONLINE_DELAY_MUL := 0;
  signal init_mode_i : std_logic;

  -- Selected digit (combinational from u_state) and registered output.
  signal p_raw         : sd_digit_t := SD_ZERO;
  signal p_out_reg     : sd_digit_t := SD_ZERO;
  signal out_valid_reg : std_logic  := '0';

  -- Observability taps from u_state
  signal V_term_s : v_fixed_t := (others => '0');
  signal v_hat_s  : v_hat_t   := (others => '0');

begin

  --------------------------------------------------------------------------
  -- init_mode_i is asserted during the first δ valid steps.
  -- NOTE: This is a “step counter” definition. If the system stalls (ce/in_valid
  -- deasserted), init_mode_i holds its value until enough valid steps occur.
  --------------------------------------------------------------------------
  init_mode_i <= '1' when (init_cnt_q < ONLINE_DELAY_MUL) else '0';

  --------------------------------------------------------------------------
  -- H1 / E-term generation (prefix CA registers + shift by 2^{-δ}).
  -- The init_mode output of this block is NOT used here, because this core
  -- centrally controls init via init_cnt_q to guarantee consistent behavior.
  --
  -- IMPORTANT:
  --   x_digit_in/y_digit_in must meet the indexing contract expected by u_h1:
  --   they are interpreted as x_{j+δ+1}, y_{j+δ+1}. For δ=3 => x_{j+4}, y_{j+4}.
  --------------------------------------------------------------------------
  u_h1 : entity work.msdf_mul_careg_h1_r2
    port map (
      clk        => clk,
      rst_n      => rst_n,
      ce         => ce,
      in_valid   => in_valid,
      x_digit_in => x_digit_in,
      y_digit_in => y_digit_in,
      init_mode  => open,
      E_out      => E_term
    );

  --------------------------------------------------------------------------
  -- State update block:
  --   . Computes v = 2*w + E and v_hat = trunc(v)
  --   . Selects digit p via SELM(v_hat)
  --   . Updates residual w_next = v - p   (or w_next=v when init_mode=1)
  --------------------------------------------------------------------------
  u_state : entity work.msdf_mul_state_update_r2
    port map (
      W_in      => W_reg,
      E_in      => E_term,
      init_mode => init_mode_i,
      W_out     => W_next,
      V_out     => V_term_s,
      v_hat     => v_hat_s,
      p_digit   => p_raw
    );

  --------------------------------------------------------------------------
  -- Sequential state and output digit register.
  -- Output protocol:
  --   . During init_mode_i='1' (warm-up), suppress output (out_valid=0).
  --   . After warm-up (init_mode_i='0'), emit one digit per valid step.
  --
  -- Note:
  --   This design uses init_mode_i computed from init_cnt_q (previous state).
  --   That means the first cycle where init_cnt_q reaches δ will still have
  --   init_mode_i evaluated as '0' (because init_cnt_q already equals δ at
  --   the start of the cycle). This is correct for step-counted warm-up as long
  --   as init_cnt_q is incremented on each valid step.
  --------------------------------------------------------------------------
  process(clk)
    variable step_en : boolean;
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        W_reg         <= W_ZERO;
        init_cnt_q    <= 0;
        p_out_reg     <= SD_ZERO;
        out_valid_reg <= '0';
      else
        -- Default: no output unless a valid step occurs.
        out_valid_reg <= '0';

        step_en := (ce = '1') and (in_valid = '1');

        if step_en then
          -- Advance residual state.
          W_reg <= W_next;

          -- Step-count the warm-up region.
          if init_cnt_q < ONLINE_DELAY_MUL then
            init_cnt_q <= init_cnt_q + 1;
          end if;

          -- Emit output digit only after warm-up completed.
          if init_mode_i = '0' then
            p_out_reg     <= p_raw;
            out_valid_reg <= '1';
          end if;
        end if;
      end if;
    end if;
  end process;

  -- Output ports
  p_digit_out <= p_out_reg;
  out_valid   <= out_valid_reg;

  --------------------------------------------------------------------------
  -- Debug taps (no feedback into datapath)
  --------------------------------------------------------------------------
  dbg_w_reg     <= W_reg;
  dbg_w_next    <= W_next;
  dbg_h1_term   <= E_term;
  dbg_v_term    <= V_term_s;
  dbg_v_hat     <= v_hat_s;
  dbg_p_raw     <= p_raw;
  dbg_init_mode <= init_mode_i;

end architecture;