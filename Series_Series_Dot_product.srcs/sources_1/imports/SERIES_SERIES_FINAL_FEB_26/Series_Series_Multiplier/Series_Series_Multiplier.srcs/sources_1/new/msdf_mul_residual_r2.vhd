library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Entity: msdf_mul_residual_r2
--  Role:
--    Implements the "V-step" (residual/intermediate formation) for radix-2 MSDF
--    online multiplication.
--
--  Theory mapping (lecture/PDF notation):
--    . v[j] = r*w[j] + H1(j)     with radix r = 2
--    . Here:
--        W_in  = w[j]    (scaled fixed-point residual/state)
--        E_in  = E[j]    (the H1 term; sometimes denoted as E[j] in notes)
--        V_out = v[j]
--        v_hat = \hat{v}[j]  (truncated estimate used by the selection function)
--
--  Fixed-point / scaling contract:
--    . W_in and E_in are w_fixed_t with the SAME binary point:
--        real_value = signed_integer / 2^W_FRAC_BITS
--    . This block does not rescale E_in. Upstream logic must provide E_in
--      already aligned to the w_fixed_t scaling expected by the core.
--
--  Output contract:
--    . V_out is the full-precision v[j] in w_fixed_t format.
--    . v_hat is derived by truncating v[j] to keep:
--        sign + W_INT_BITS + top V_HAT_FRAC_BITS fractional bits
--      (see v_to_vhat() in msdf_mul_pkg_r2_core).
--
--  Hardware intent:
--    . Pure combinational datapath: one shift-left-by-1 and one signed add.
--    . No state, no clock, no reset. Any valid/ready gating is external.
--
--  Debug / risk notes (do not ignore in later phases):
--    . Overflow is not prevented: shift-left and addition wrap in two's complement.
--      Correctness relies on theoretical residual bounds and chosen bit-widths.
--    . Because this is combinational, any upstream X/U (meta) on W_in/E_in will
--      propagate into V_out/v_hat; TB should avoid sampling during init and should
--      gate checks with valid timing (online delay alignment).
-- ============================================================================

entity msdf_mul_residual_r2 is
  port (
    W_in  : in  w_fixed_t;  -- w[j]
    E_in  : in  w_fixed_t;  -- E[j] (H1 term), same scaling as W_in
    V_out : out v_fixed_t;  -- v[j]
    v_hat : out v_hat_t     -- \hat{v}[j] used by SELM (truncated v)
  );
end entity msdf_mul_residual_r2;

architecture rtl of msdf_mul_residual_r2 is
begin
  --------------------------------------------------------------------------
  -- Combinational V-step:
  --   v[j] = 2*w[j] + E[j]
  --
  -- Implementation detail:
  --   w_shift_left_1() is defined in the core package as shift_left(x,1),
  --   which corresponds to multiplying by radix r=2 in fixed-point encoding.
  --------------------------------------------------------------------------
  comb : process(W_in, E_in)
    variable vcalc : v_fixed_t;
  begin
    vcalc := w_shift_left_1(W_in) + E_in;

    -- Full-precision v[j]
    V_out <= vcalc;

    -- Truncated estimate \hat{v}[j] for digit selection (SELM)
    v_hat <= v_to_vhat(vcalc);
  end process;
end architecture rtl;