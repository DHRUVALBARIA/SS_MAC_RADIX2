library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
--  Entity: msdf_mul_careg_h1_r2
--  Role:
--    Generates the H1 contribution term E[j] for the radix-2 MSDF online
--    multiplier using finite-length “prefix” (CA) registers for x and y.
--
--  Theory mapping (online arithmetic / Milos lecture material):
--    The online multiplier recurrence (radix r=2, online delay δ) can be
--    written in the common form:
--      . v[j]   = 2*w[j] + E[j]                       (V-step uses E[j])
--      . p[j+1] = SELM( \hat{v}[j] )                  (digit selection)
--      . w[j+1] = v[j] - p[j+1]                       (residual update)
--
--    In the radix-2 multiplier derivations, E[j] (often denoted H1(j)) is a
--    cross-term built from operand prefixes and the “future” digits aligned
--    by the online delay δ. For δ=3:
--      E[j] = ( x[j] * y_{j+δ+1} + y[j+1] * x_{j+δ+1} ) * 2^{-δ}
--           = ( x[j] * y_{j+4}   + y[j+1] * x_{j+4}   ) * 2^{-3}
--
--    This entity assumes the upstream digit streams are already aligned so:
--      x_digit_in == x_{j+4},  y_digit_in == y_{j+4}   when in_valid='1'
--
--  Numeric contract:
--    . E_out is delivered in the same fixed-point scaling as w_fixed_t
--      (integer code represents real_value * 2^W_FRAC_BITS).
--    . Therefore msdf_mul_residual_r2 can safely compute v = 2*w + E using
--      identical scaling domains.
--
--  Prefix representation (CA registers):
--    . x_hat_r stores an integer-coded prefix accumulator; x_len_r is its length.
--    . The prefix value x[j] is approximated as:
--        x[j] ≈ x_hat_r / 2^{x_len_r}
--      and converted into w_fixed_t via:
--        x_pref_fixed = (x_hat_r / 2^{len}) * 2^{W_FRAC_BITS}
--                     = x_hat_r * 2^{W_FRAC_BITS - len}
--
--    . Similarly for y. The term y[j+1] uses the UPDATED y prefix that appends
--      the current digit y_{j+4} before conversion (see y_hat_n / y_len_n).
--
--  Control / handshake contract:
--    . Prefix registers advance only when (ce='1' and in_valid='1').
--    . E_out is meaningful only when (ce='1' and in_valid='1'); otherwise 0.
--    . init_mode is asserted for the first ONLINE_DELAY_MUL valid steps
--      (step-counted, not cycle-counted).
--
--  Critical design limitation (must be documented):
--    . Prefix length is clamped to CA_LEN_EFF = min(CA_MAX_LEN, CA_BITS-2).
--      If the algorithm/run requires more effective prefix bits than CA_LEN_EFF,
--      E_out becomes an approximation that may violate theoretical error bounds.
--      You must size CA_BITS/CA_MAX_LEN to the intended N_DIGITS and theory.
-- ============================================================================

entity msdf_mul_careg_h1_r2 is
  generic (
    CA_BITS    : integer := 24; -- internal accumulator width for prefixes
    CA_MAX_LEN : integer := 64  -- requested clamp for prefix length
  );
  port (
    clk        : in  std_logic;
    rst_n      : in  std_logic; -- active-low synchronous reset (applies on clk edge)
    ce         : in  std_logic;

    in_valid   : in  std_logic;  -- step enable for online digit index j
    x_digit_in : in  sd_digit_t; -- interpreted as x_{j+δ+1} (δ=3 -> x_{j+4})
    y_digit_in : in  sd_digit_t; -- interpreted as y_{j+δ+1} (δ=3 -> y_{j+4})

    init_mode  : out std_logic;  -- '1' for first δ valid steps (warm-up)
    E_out      : out w_fixed_t   -- H1 term E[j] in w_fixed_t domain
  );
end entity;

architecture rtl of msdf_mul_careg_h1_r2 is

  subtype ca_hat_t is signed(CA_BITS-1 downto 0);

  -- Prefix accumulators (integer-coded, MSDF digits appended LSB-side by shift/add).
  signal x_hat_r : ca_hat_t := (others => '0');
  signal y_hat_r : ca_hat_t := (others => '0');

  -- Small helper to clamp generics safely.
  function imin(a : integer; b : integer) return integer is
  begin
    if a < b then return a; else return b; end if;
  end function;

  -- Effective maximum prefix length:
  --   . CA_BITS-2 leaves sign + headroom (reduces overflow risk on shift-left).
  --   . CA_MAX_LEN allows a user-requested bound.
  constant CA_LEN_SAFE : integer := CA_BITS - 2;
  constant CA_LEN_EFF  : integer := imin(CA_MAX_LEN, CA_LEN_SAFE);

  signal x_len_r    : integer range 0 to CA_LEN_EFF := 0;
  signal y_len_r    : integer range 0 to CA_LEN_EFF := 0;
  signal init_cnt_r : integer range 0 to ONLINE_DELAY_MUL := 0;

  --------------------------------------------------------------------
  -- Convert (hat / 2^len) into the w_fixed_t scaling domain.
  -- fixed_code = (hat / 2^len) * 2^W_FRAC_BITS
  --           = hat * 2^(W_FRAC_BITS - len)
  --
  -- Notes:
  --   . This is a truncating shift when right-shifting (len > W_FRAC_BITS).
  --   . len=0 is treated as “no prefix yet” -> return 0 (safe).
  --------------------------------------------------------------------
  function hat_to_w_fixed(hat : ca_hat_t; len : integer) return w_fixed_t is
    variable scaled : signed(CA_BITS-1 downto 0);
    variable res    : w_fixed_t;
    variable sh     : integer;
  begin
    if len <= 0 then
      return (others => '0');
    end if;

    if len <= W_FRAC_BITS then
      sh := W_FRAC_BITS - len;
      scaled := shift_left(hat, sh);
    else
      sh := len - W_FRAC_BITS;
      scaled := shift_right(hat, sh); -- arithmetic shift-right (truncates toward -inf in 2's complement)
    end if;

    res := resize(scaled, W_TOTAL_BITS);
    return res;
  end function;

  --------------------------------------------------------------------
  -- Multiply fixed-point by digit d ∈ {-1,0,+1}.
  -- This avoids a full multiplier: sign/zero selection only.
  --------------------------------------------------------------------
  function mul_by_digit(a : w_fixed_t; d : integer) return w_fixed_t is
  begin
    if d = 1 then
      return a;
    elsif d = -1 then
      return -a;
    else
      return (others => '0');
    end if;
  end function;

  --------------------------------------------------------------------
  -- Defensive digit decode:
  --   . If digit encoding is illegal OR contains meta (U/X/etc.), treat as 0.
  --   . Report warning in simulation only.
  --
  -- Important:
  --   . This function is meta-safe because sd_to_integer() is called only when
  --     is_valid_sd_digit() is true. Any meta bits make the comparison false.
  --------------------------------------------------------------------
  function sd_to_int_safe(d : sd_digit_t; name : string) return integer is
  begin
    if is_valid_sd_digit(d) then
      return sd_to_integer(d);
    else
      -- synthesis translate_off
      report "msdf_mul_careg_h1_r2: invalid " & name &
             " (U/X or illegal encoding). Treating as 0."
        severity warning;
      -- synthesis translate_on
      return 0;
    end if;
  end function;

begin

  -- init_mode is asserted for the first δ VALID steps (not cycles).
  init_mode <= '1' when init_cnt_r < ONLINE_DELAY_MUL else '0';

  --------------------------------------------------------------------------
  -- Combinational H1 generation.
  --
  -- Contract:
  --   . E_out is nonzero only when (ce='1' and in_valid='1').
  --   . Else it is forced to 0 to simplify downstream gating.
  --
  -- Ordering detail (matches the theoretical term y[j+1]*x_{j+4}):
  --   . y[j+1] must include the current input digit y_{j+4},
  --     so we form y_hat_n/y_len_n = updated prefix before converting.
  --   . x[j] uses the CURRENT prefix (does not include x_{j+4}).
  --------------------------------------------------------------------------
  comb_h1 : process(rst_n, x_hat_r, y_hat_r, x_len_r, y_len_r, x_digit_in, y_digit_in, ce, in_valid)
    variable xj4_i    : integer;
    variable yj4_i    : integer;
    variable y_hat_n  : ca_hat_t;
    variable y_len_n  : integer;
    variable x_pref   : w_fixed_t;
    variable y_pref_n : w_fixed_t;
    variable t1       : w_fixed_t;
    variable t2       : w_fixed_t;

    -- Wider intermediates for safety in add/shift stages.
    variable sum_wide : signed(W_TOTAL_BITS+3-1 downto 0);
    variable h1_wide  : signed(W_TOTAL_BITS+3-1 downto 0);
    variable h1_fixed : w_fixed_t;
  begin
    E_out <= (others => '0');

    -- Keep E_out quiet during reset. Note: reset is synchronous for registers,
    -- but forcing combinational E_out to 0 during rst_n='0' is harmless and
    -- avoids X-prop in TBs that assert reset cleanly at clock edges.
    if rst_n = '0' then
      E_out <= (others => '0');

    elsif (ce = '1') and (in_valid = '1') then
      xj4_i := sd_to_int_safe(x_digit_in, "x_digit_in");
      yj4_i := sd_to_int_safe(y_digit_in, "y_digit_in");

      -- Build NEXT y prefix (append y_{j+4}) for y[j+1].
      y_hat_n := y_hat_r;
      y_len_n := y_len_r;
      if y_len_r < CA_LEN_EFF then
        y_hat_n := shift_left(y_hat_r, 1) + to_signed(yj4_i, CA_BITS);
        y_len_n := y_len_r + 1;
      end if;

      -- Convert prefixes into w_fixed_t domain.
      x_pref   := hat_to_w_fixed(x_hat_r, x_len_r);   -- x[j]
      y_pref_n := hat_to_w_fixed(y_hat_n, y_len_n);   -- y[j+1]

      -- H1 numerator in w_fixed_t domain:
      --   x[j]*y_{j+4} + y[j+1]*x_{j+4}
      t1 := mul_by_digit(x_pref,   yj4_i);
      t2 := mul_by_digit(y_pref_n, xj4_i);

      sum_wide := resize(t1, sum_wide'length) + resize(t2, sum_wide'length);

      -- Apply 2^{-δ} (δ=ONLINE_DELAY_MUL=3): arithmetic shift right.
      h1_wide  := shift_right(sum_wide, ONLINE_DELAY_MUL);

      -- Back to w_fixed_t width.
      h1_fixed := resize(h1_wide, W_TOTAL_BITS);
      E_out <= h1_fixed;
    end if;
  end process;

  --------------------------------------------------------------------------
  -- Sequential CA prefix updates (advance only on ce=1 and in_valid=1).
  --
  -- Update rule:
  --   hat_next = 2*hat + digit
  -- This appends the current signed digit at the “least significant end” of
  -- the prefix accumulator representation.
  --------------------------------------------------------------------------
  seq_regs : process(clk)
    variable xj4_i : integer;
    variable yj4_i : integer;
  begin
    if rising_edge(clk) then
      if rst_n = '0' then
        x_hat_r    <= (others => '0');
        y_hat_r    <= (others => '0');
        x_len_r    <= 0;
        y_len_r    <= 0;
        init_cnt_r <= 0;

      elsif ce = '1' then
        if in_valid = '1' then
          xj4_i := sd_to_int_safe(x_digit_in, "x_digit_in");
          yj4_i := sd_to_int_safe(y_digit_in, "y_digit_in");

          if x_len_r < CA_LEN_EFF then
            x_hat_r <= shift_left(x_hat_r, 1) + to_signed(xj4_i, CA_BITS);
            x_len_r <= x_len_r + 1;
          end if;

          if y_len_r < CA_LEN_EFF then
            y_hat_r <= shift_left(y_hat_r, 1) + to_signed(yj4_i, CA_BITS);
            y_len_r <= y_len_r + 1;
          end if;

          -- Step-counted init warm-up for δ valid steps.
          if init_cnt_r < ONLINE_DELAY_MUL then
            init_cnt_r <= init_cnt_r + 1;
          end if;
        end if;
      end if;
    end if;
  end process;

  -- synthesis translate_off
  -- Basic configuration sanity checks (simulation-only).
  assert CA_BITS >= 8
    report "msdf_mul_careg_h1_r2: CA_BITS unusually small; prefix overflow likely."
    severity warning;

  assert CA_LEN_EFF > 0
    report "msdf_mul_careg_h1_r2: CA_LEN_EFF=0 => prefixes never accumulate; E_out will be near-zero."
    severity warning;
  -- synthesis translate_on

end architecture;