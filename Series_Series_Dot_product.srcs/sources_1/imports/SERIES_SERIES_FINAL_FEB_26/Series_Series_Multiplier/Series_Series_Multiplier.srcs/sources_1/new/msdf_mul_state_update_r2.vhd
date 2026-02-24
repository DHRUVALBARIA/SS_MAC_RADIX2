library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Entity: msdf_mul_state_update_r2
--  Role:
--    Implements one full online-digit iteration of the radix-2 MSDF multiplier
--    core state update around the residual variable w[j].
--
--  Theory mapping (online arithmetic / Milos slides):
--    Online multiplication uses an internal residual/state w[j] and an
--    intermediate v[j]. In the canonical form:
--      . v[j]     = r*w[j] + H1(j)        (V-step)
--      . p[j+1]   = SELM( \hat{v}[j] )    (digit selection from truncated estimate)
--      . w[j+1]   = v[j] - p[j+1]         (residual update, often written w=v-H2(p))
--    with radix r = 2.
--
--    In this implementation:
--      . W_in      = w[j]
--      . E_in      = E[j]  (the H1(j) contribution, already scaled to w_fixed_t)
--      . v_int     = v[j]  = 2*w[j] + E[j]
--      . v_hat_int = \hat{v}[j]  (truncated v used by SELM, t=V_HAT_FRAC_BITS=2)
--      . p_raw     = p[j+1] from the SELM block (sd_digit_t ∈ {-1,0,+1})
--      . W_out     = w[j+1] = v[j] - p[j+1] (with p mapped to fixed-point ±1.0/0)
--
--  Initialization phase (init_mode):
--    Online algorithms have an initial latency phase of δ cycles where no
--    output digit is produced (or equivalently p[j]=0). To support that,
--    init_mode forces:
--      . p_digit = 0
--      . w_next  = v
--    so the residual evolves without subtracting a digit during init.
--
--  Hardware intent:
--    . Purely combinational state-update block:
--      residual (2*w + E) -> v_hat -> SELM -> subtract digit -> next w
--    . Any clocking, pipelining, or δ-cycle sequencing is handled by the
--      surrounding controller / register stage.
--
--  Debug / risk notes:
--    . Correctness relies on upstream providing properly scaled E_in.
--    . Overflow/wrap in v or w can violate theoretical bounds and break SELM.
--    . init_mode must be driven correctly (δ alignment); wrong init_mode timing
--      will shift product digits and break end-to-end correctness.
-- ============================================================================

entity msdf_mul_state_update_r2 is
  port (
    W_in      : in  w_fixed_t;    -- w[j]
    E_in      : in  w_fixed_t;    -- E[j] (H1 term), same scaling as w[j]

    init_mode : in  std_logic;   -- force p=0 during initialization (δ warm-up)

    W_out     : out w_fixed_t;    -- w[j+1]

    -- Observability taps (useful in TB/debug)
    V_out     : out v_fixed_t;    -- v[j]
    v_hat     : out v_hat_t;      -- \hat{v}[j]
    p_digit   : out sd_digit_t    -- p[j+1] ∈ {-1,0,+1}
  );
end entity;

architecture rtl of msdf_mul_state_update_r2 is
  signal v_int     : v_fixed_t;
  signal v_hat_int : v_hat_t;
  signal p_raw     : sd_digit_t;
begin

  --------------------------------------------------------------------------
  -- V-step + v_hat extraction:
  --   v[j] = 2*w[j] + E[j]
  --   \hat{v}[j] = trunc(v[j]) keeping sign + integer bits + top t fractional bits
  --------------------------------------------------------------------------
  u_residual : entity work.msdf_mul_residual_r2
    port map (
      W_in  => W_in,
      E_in  => E_in,
      V_out => v_int,
      v_hat => v_hat_int
    );

  --------------------------------------------------------------------------
  -- SELM digit selection:
  --   p[j+1] = SELM(\hat{v}[j]) ∈ {-1,0,+1}
  --------------------------------------------------------------------------
  u_digit_select : entity work.msdf_mul_digit_select_r2
    port map (
      v_hat   => v_hat_int,
      p_digit => p_raw
    );

  --------------------------------------------------------------------------
  -- Residual update:
  --   init_mode = 1: p=0, w_next = v
  --   init_mode = 0: w_next = v - p
  --
  -- Where "p" is mapped to fixed-point:
  --   -1 -> -1.0, 0 -> 0.0, +1 -> +1.0 (scaled by 2^W_FRAC_BITS)
  --------------------------------------------------------------------------
  comb : process(v_int, v_hat_int, p_raw, init_mode)
    variable p_use  : sd_digit_t;
    variable p_fx   : w_fixed_t;
    variable w_next : w_fixed_t;
  begin
    -- Always export intermediate values for visibility in TB/waveforms.
    V_out <= v_int;
    v_hat <= v_hat_int;

    if init_mode = '1' then
      -- Initialization/warm-up: suppress digit emission and subtraction.
      p_use  := SD_ZERO;
      w_next := w_fixed_t(v_int);
    else
      -- Defensive clamp: only accept {-1,0,+1}. Any illegal digit collapses to 0.
      -- Note: true correctness should ensure p_raw is always legal; this clamp
      -- avoids catastrophic behavior during bring-up.
      if is_valid_sd_digit(p_raw) then
        p_use := p_raw;
      else
        p_use := SD_ZERO;
      end if;

      -- Convert signed digit to fixed-point ±1.0/0.0 (in w_fixed_t units).
      p_fx   := sd_to_w_fixed(p_use);

      -- Residual update.
      w_next := w_fixed_t(v_int - p_fx);
    end if;

    p_digit <= p_use;
    W_out   <= w_next;

    -- synthesis translate_off
    -- In simulation, insist that the output digit is always legal after clamping.
    assert is_valid_sd_digit(p_use)
      report "msdf_mul_state_update_r2: illegal p_digit (should be -1/0/+1)"
      severity failure;
    -- synthesis translate_on
  end process;

end architecture;