library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Package: msdf_mul_pkg_r2_tb
--  Scope:
--    Testbench-only helpers for the radix-2 MSDF multiplier project.
--
--  Why this package exists:
--    . Keep non-synthesizable utilities out of the synthesizable core package.
--    . Provide strict legality checks and convenient fixed-point conversions
--      for assertions, scoreboards, and debug prints.
--
--  Design rule:
--    . This package may use assert/report with severity failure.
--    . This package may use integer math and truncating division.
--    . No RTL module should depend on this package.
--
--  Debug pitfall:
--    . numeric_std conversions (to_integer) may warn/assert if inputs contain
--      meta values (X/U). Use these functions only on stable, valid signals
--      (or ensure TB avoids calling them at time 0 before delta-settle).
-- ============================================================================

package msdf_mul_pkg_r2_tb is
  --------------------------------------------------------------------
  -- 3-way sign classification used in TB checks.
  --------------------------------------------------------------------
  type sign3_t is (NEGATIVE, ZERO, POSITIVE);

  --------------------------------------------------------------------
  -- Convert an integer in {-1,0,+1} to the project sd_digit encoding.
  -- TB contract:
  --   . Any value outside [-1,1] is a hard failure.
  --------------------------------------------------------------------
  function to_sd_digit(i : integer) return sd_digit_t;

  --------------------------------------------------------------------
  -- Convert sd_digit_t to integer, with a strict legality check.
  -- TB contract:
  --   . Fails if digit encoding is illegal (e.g. "10" = -2) or if the
  --     conversion yields something outside {-1,0,+1}.
  --
  -- Debug note:
  --   . If d contains meta values (X/U), to_integer(d) can trigger tool
  --     warnings or assertions. Call only when d is known stable.
  --------------------------------------------------------------------
  function sd_to_integer_checked(d : sd_digit_t) return integer;

  --------------------------------------------------------------------
  -- Return the sign class of a signed-digit value.
  -- Implementation uses sd_to_integer_checked(), so it inherits the same
  -- legality / meta-value assumptions.
  --------------------------------------------------------------------
  function digit_sign(d : sd_digit_t) return sign3_t;

  --------------------------------------------------------------------
  -- Positive integer subtype used to prevent division-by-zero in TB-only
  -- fractional conversion.
  --------------------------------------------------------------------
  subtype pos_int_t is integer range 1 to integer'high;

  --------------------------------------------------------------------
  -- Convert an integer i to fixed-point w_fixed_t (i.0 in Q format).
  -- Computes: i * 2^W_FRAC_BITS.
  --
  -- Debug note:
  --   . integer multiplication can overflow if i is huge. TBs should keep
  --     i within a safe magnitude (project test vectors typically are).
  --------------------------------------------------------------------
  function int_to_w_fixed(i : integer) return w_fixed_t;

  --------------------------------------------------------------------
  -- Convert a rational num/den to fixed-point w_fixed_t using truncating
  -- integer division.
  -- Computes: floor_toward_zero((num * 2^W_FRAC_BITS) / den).
  --
  -- TB-only by design:
  --   . Division is not intended for synthesis in this project flow.
  --------------------------------------------------------------------
  function frac_to_w_fixed(num : integer; den : pos_int_t) return w_fixed_t;

  --------------------------------------------------------------------
  -- Interpret v_hat_t as a scaled integer for selection checks.
  --
  -- Rationale:
  --   . In msdf_mul_pkg_r2_core, v_hat_t is a signed slice of v_fixed_t
  --     that retains V_HAT_FRAC_BITS (= t) fractional bits.
  --   . Therefore, to_integer(vh) corresponds to (v_hat_real * 2^t).
  --------------------------------------------------------------------
  function vhat_to_scaled_int(vh : v_hat_t) return integer;
end package;

package body msdf_mul_pkg_r2_tb is
  function to_sd_digit(i : integer) return sd_digit_t is
  begin
    case i is
      when -1 => return SD_NEG1;
      when  0 => return SD_ZERO;
      when  1 => return SD_POS1;
      when others =>
        assert false
          report "to_sd_digit: out of range [-1,1], got " & integer'image(i)
          severity failure;
        return SD_ZERO; -- required to satisfy VHDL function return rules
    end case;
  end function;

  function sd_to_integer_checked(d : sd_digit_t) return integer is
    variable i : integer;
  begin
    -- Note: this conversion assumes d has no meta values.
    i := to_integer(d);

    -- Enforce the project digit set {-1,0,+1}.
    assert (i = -1) or (i = 0) or (i = 1)
      report "sd_to_integer_checked: illegal sd digit encoding, value=" & integer'image(i)
      severity failure;

    return i;
  end function;

  function digit_sign(d : sd_digit_t) return sign3_t is
    variable i : integer;
  begin
    i := sd_to_integer_checked(d);

    if i < 0 then
      return NEGATIVE;
    elsif i > 0 then
      return POSITIVE;
    else
      return ZERO;
    end if;
  end function;

  function int_to_w_fixed(i : integer) return w_fixed_t is
    variable scaled : integer;
  begin
    scaled := i * W_SCALE;
    return to_signed(scaled, W_TOTAL_BITS);
  end function;

  function frac_to_w_fixed(num : integer; den : pos_int_t) return w_fixed_t is
    variable scaled : integer;
  begin
    -- TB-only: truncating integer division (toward zero).
    scaled := (num * W_SCALE) / den;
    return to_signed(scaled, W_TOTAL_BITS);
  end function;

  function vhat_to_scaled_int(vh : v_hat_t) return integer is
  begin
    -- v_hat_t already represents v_hat_real * 2^t when interpreted as signed integer.
    return to_integer(vh);
  end function;
end package body;