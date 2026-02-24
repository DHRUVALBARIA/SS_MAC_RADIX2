library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Entity: msdf_mul_digit_select_r2
--  Role:
--    Implements the selection function (SELM) for radix-2 MSDF online
--    multiplication: choose the next product digit p[j+1] ∈ {-1,0,+1}
--    based on a truncated estimate v_hat = \hat{v}[j].
--
--  Theory alignment (Milos / online arithmetic slides):
--    . The online multiplier forms v[j] = r*w[j] + H1(j) with r=2.
--    . The selector uses only an estimate \hat{v}[j] with limited precision
--      (keep sign + integer + top t fractional bits).
--    . For the radix-2 example with δ=3 and t=2, the selection intervals are:
--        p = +1  if   1/2 ≤ \hat{v} ≤ 7/4
--        p =  0  if  -1/2 ≤ \hat{v} ≤ 1/4
--        p = -1  if   -2 ≤ \hat{v} ≤ -3/4
--
--    This implementation uses the "scaled-integer" representation:
--      Let t = V_HAT_FRAC_BITS = 2. Define vhat_scaled = \hat{v} * 2^t.
--      Then the above thresholds become integer ranges:
--        p = +1  if   2 ≤ vhat_scaled ≤  7
--        p =  0  if  -2 ≤ vhat_scaled ≤  1
--        p = -1  if  -8 ≤ vhat_scaled ≤ -3
--
--  Numeric contract:
--    . v_hat_t is a signed vector that encodes \hat{v} with t fractional bits.
--      Therefore: to_integer(v_hat) == vhat_scaled.
--    . The constants SELM_*_S in msdf_mul_pkg_r2_core are already expressed
--      in these scaled units.
--
--  Hardware intent:
--    . Pure combinational compare-and-decode.
--    . Unknown/meta handling is simulation-only and should not cost logic in
--      synthesis (see translate_off usage).
--
--  Debug / risk notes:
--    . If upstream violates residual bounds (overflow/wrap in v), v_hat can fall
--      outside the intended theoretical window and digit correctness is not
--      guaranteed.
--    . Time-0 meta values are common in simulation; TBs should gate checks by
--      valid timing. This module clamps to 0 and warns (sim-only) when meta is
--      detected to avoid noisy failures during init.
-- ============================================================================

entity msdf_mul_digit_select_r2 is
  port (
    v_hat   : in  v_hat_t;     -- \hat{v}[j] with t fractional bits (integer view == scaled by 2^t)
    p_digit : out sd_digit_t    -- selected digit p[j+1] ∈ {-1,0,+1}
  );
end entity;

architecture rtl of msdf_mul_digit_select_r2 is

  -- Return true if any bit is not '0' or '1' (i.e., U/X/Z/etc.).
  -- Simulation utility only; should not contribute to synthesized logic.
  function has_unknown(s : std_logic_vector) return boolean is
  begin
    for i in s'range loop
      if (s(i) /= '0') and (s(i) /= '1') then
        return true;
      end if;
    end loop;
    return false;
  end function;

  -- Precompute scaled threshold constants in the same width as v_hat.
  constant POS_MIN_SV  : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_POS_MIN_S,  TOP_V_BITS);
  constant POS_MAX_SV  : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_POS_MAX_S,  TOP_V_BITS);
  constant ZERO_MIN_SV : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_ZERO_MIN_S, TOP_V_BITS);
  constant ZERO_MAX_SV : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_ZERO_MAX_S, TOP_V_BITS);
  constant NEG_MIN_SV  : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_NEG_MIN_S,  TOP_V_BITS);
  constant NEG_MAX_SV  : signed(TOP_V_BITS-1 downto 0) := to_signed(SELM_NEG_MAX_S,  TOP_V_BITS);

begin

  -- synthesis translate_off
  -- Configuration sanity for the Milos radix-2 example (δ=3, t=2).
  -- TOP_V_BITS = W_INT_BITS + V_HAT_FRAC_BITS = 2 + 2 = 4.
  assert TOP_V_BITS = 4
    report "msdf_mul_digit_select_r2: expected TOP_V_BITS=4 for radix-2, δ=3, t=2."
    severity failure;
  -- synthesis translate_on

  comb : process(v_hat)
    variable vh_s      : signed(TOP_V_BITS-1 downto 0);
    variable vh_has_x  : boolean;
  begin
    -- Default safe output.
    p_digit <= SD_ZERO;

    -- Treat v_hat bit-pattern as a signed integer in "scaled units".
    vh_s := signed(v_hat);

    -- Simulation-only meta detection. In synthesis, vh_has_x is constant false,
    -- and the tool should optimize the meta path away.
    vh_has_x := false;
    -- synthesis translate_off
    vh_has_x := has_unknown(std_logic_vector(v_hat));
    if vh_has_x then
      assert false
        report "msdf_mul_digit_select_r2: v_hat contains U/X at init or due to upstream issue. Forcing p=0."
        severity warning;
    end if;
    -- synthesis translate_on

    if vh_has_x then
      -- Keep p_digit at default SD_ZERO.
      null;
    else
      -- SELM windows in scaled-integer units (t=2).
      if (vh_s >= POS_MIN_SV) and (vh_s <= POS_MAX_SV) then
        p_digit <= SD_POS1;

      elsif (vh_s >= ZERO_MIN_SV) and (vh_s <= ZERO_MAX_SV) then
        p_digit <= SD_ZERO;

      elsif (vh_s >= NEG_MIN_SV) and (vh_s <= NEG_MAX_SV) then
        p_digit <= SD_NEG1;

      else
        -- With TOP_V_BITS=4 and the current constants, the three windows cover
        -- the entire representable range [-8 .. +7]. This clause is therefore
        -- unreachable unless parameters change or upstream violates assumptions.
        -- synthesis translate_off
        assert false
          report "msdf_mul_digit_select_r2: v_hat outside SELM windows. Check scaling/overflow assumptions. Forcing p=0."
          severity warning;
        -- synthesis translate_on
        p_digit <= SD_ZERO;
      end if;
    end if;
  end process;

end architecture;