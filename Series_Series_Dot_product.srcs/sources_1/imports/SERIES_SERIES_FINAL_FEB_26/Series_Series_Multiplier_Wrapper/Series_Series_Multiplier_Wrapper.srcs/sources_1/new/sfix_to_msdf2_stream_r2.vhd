library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ------------------------------------------------------------
-- sfix_to_msdf2_stream_r2 (wrapper project: fixed-point -> MSDF digit stream)
--
-- What this block is (scope)
--   • This is an INPUT RECODER / DIGIT GENERATOR, not an online-arithmetic operator.
--   • It converts a *stored* fixed-point value x_in (w_fixed_t, scaled by 2^W_FRAC_BITS)
--     into a radix-2 MSDF digit stream d_k ∈ {-1,0,+1} emitted MSDF-first.
--
-- Theoretical alignment to the reference PDFs
--   • MSDF signal model (radix-2):  x = Σ_{k>=1} d_k * 2^{-k}      (Ch9: MSDF serial signal form)
--   • Online arithmetic theory typically assumes inputs are already provided as MSDF digits.
--     This module implements a practical “front-end” to produce such digits from fixed-point.
--
-- Algorithm (remainder-doubling signed-digit expansion)
--   • Maintain a residual rem (same fixed-point scaling as x_in).
--   • On each accepted advance:
--       rem2 = 2*rem
--       choose d ∈ {-1,0,+1} using thresholds ±0.5:
--         if rem2 >= +0.5 → d=+1, rem := rem2 - 1.0
--         if rem2 <= -0.5 → d=-1, rem := rem2 + 1.0
--         else            → d= 0, rem := rem2
--     This satisfies the exact identity:
--       x = Σ_{i=1..k} d_i * 2^{-i} + rem_k * 2^{-k}
--     so the emitted digits are a valid MSDF representation of x (up to the remaining tail term).
--
-- Normalization / clamping (IMPORTANT SYSTEM ASSUMPTION)
--   • The digit-expansion above is cleanest when |x| < 1.
--   • This block CLAMPS x_in into (-1, +1) (one LSB inside the endpoints) before expansion:
--       CLAMP_LO = -1 + 1 LSB,  CLAMP_HI = +1 - 1 LSB
--   • This clamp is a *system-level safety choice* (prevents runaway residual / overflow),
--     but it means values outside (-1,+1) are saturated (not “mathematically exact” anymore).
--
-- Handshake / integration contract (wrapper-level correctness)
--   • start   : pulse to load x_in and begin RUN (also re-loads if asserted during RUN).
--   • advance : MUST be asserted only when the downstream sink actually accepts the digit.
--              Example: FIFO push success. If downstream stalls, keep advance=0.
--   • valid   : 1-cycle pulse when digit_out updates (only on ce=1 and advance=1 in RUN).
--   • done    : 1-cycle pulse aligned with the LAST digit.
--   • busy    : 1 while RUN (even if advance=0); returns to 0 after last digit.
--
-- Pulse safety vs ce stalls (your “IMPORTANT FIX”)
--   • valid/done are cleared EVERY rising edge, independent of ce.
--   • This prevents pulses from “sticking high” across ce=0 stalls (common integration bug).
--
-- Practical note
--   • digit_out is only meaningful when valid=1. When valid=0, downstream must ignore it.
-- ------------------------------------------------------------
entity sfix_to_msdf2_stream_r2 is
  generic (
    N_DIGITS : integer := 16
  );
  port (
    clk     : in  std_logic;
    rst_n   : in  std_logic;  -- active-low synchronous reset
    ce      : in  std_logic;  -- clock enable

    start   : in  std_logic;  -- pulse: load x_in and go RUN
    advance : in  std_logic;  -- step the digit generator when '1'

    x_in    : in  w_fixed_t;

    digit_out : out sd_digit_t;
    valid     : out std_logic; -- 1-cycle pulse when digit_out updates
    done      : out std_logic; -- 1-cycle pulse with the last digit
    busy      : out std_logic  -- high while RUN (even if advance=0)
  );
end entity;

architecture rtl of sfix_to_msdf2_stream_r2 is
  -- Internal residual width:
  --   • +2 headroom bits to reduce overflow risk during 2*rem and ±1.0 corrections.
  --   • Still relies on the clamp to keep rem bounded.
  constant EXT_W : integer := W_TOTAL_BITS + 2;
  subtype  ext_s is signed(EXT_W-1 downto 0);

  -- 2^k in ext_s (k>=0)
  function pow2_s(k : natural) return ext_s is
    variable v : ext_s := (others => '0');
  begin
    v(0) := '1';
    return shift_left(v, integer(k));
  end function;

  -- Constants in the same integer scaling as x_in (2^W_FRAC_BITS)
  constant ONE_C  : ext_s := pow2_s(natural(W_FRAC_BITS));      -- 1.0
  constant HALF_C : ext_s := pow2_s(natural(W_FRAC_BITS - 1));  -- 0.5
  constant LSB_C  : ext_s := pow2_s(0);                         -- 1 LSB

  -- Saturate x into (-1, +1) to satisfy the intended normalization regime.
  constant CLAMP_LO : ext_s := -ONE_C + LSB_C;
  constant CLAMP_HI : ext_s :=  ONE_C - LSB_C;

  function clamp_s(x, lo, hi : ext_s) return ext_s is
  begin
    if x < lo then return lo;
    elsif x > hi then return hi;
    else return x;
    end if;
  end function;

  -- Map integer {-1,0,+1} to your package digit encoding.
  function i_to_sd(i : integer) return sd_digit_t is
  begin
    case i is
      when -1 => return SD_NEG1;
      when  0 => return SD_ZERO;
      when  1 => return SD_POS1;
      when others => return SD_ZERO; -- defensive default
    end case;
  end function;

  type state_t is (IDLE, RUN);
  signal state   : state_t := IDLE;

  -- rem_r : residual in ext_s scaling (2^W_FRAC_BITS)
  -- cnt_r : number of digits already produced (0..N_DIGITS)
  signal rem_r   : ext_s := (others => '0');
  signal cnt_r   : integer range 0 to N_DIGITS := 0;

  -- Registered outputs
  signal digit_r : sd_digit_t := SD_ZERO;
  signal valid_r : std_logic  := '0';
  signal done_r  : std_logic  := '0';
  signal busy_r  : std_logic  := '0';

begin
  digit_out <= digit_r;
  valid     <= valid_r;
  done      <= done_r;
  busy      <= busy_r;

  -- These asserts are “configuration sanity”. In your current core package,
  -- W_FRAC_BITS=12 so they are always satisfied.
  assert W_FRAC_BITS >= 1
    report "sfix_to_msdf2_stream_r2: W_FRAC_BITS must be >= 1"
    severity failure;
  assert N_DIGITS >= 1
    report "sfix_to_msdf2_stream_r2: N_DIGITS must be >= 1"
    severity failure;

  process(clk)
    variable rem2  : ext_s;
    variable rem_n : ext_s;
    variable d_int : integer;
    variable xin_e : ext_s;
  begin
    if rising_edge(clk) then

      if rst_n = '0' then
        -- Synchronous reset
        valid_r <= '0';
        done_r  <= '0';
        state   <= IDLE;
        rem_r   <= (others => '0');
        cnt_r   <= 0;
        digit_r <= SD_ZERO;
        busy_r  <= '0';

      else
        -- Pulse-safe behavior:
        --   Clear valid/done every cycle, even when ce=0.
        --   This prevents “sticky” pulses across clock-enable stalls.
        valid_r <= '0';
        done_r  <= '0';

        if ce = '1' then
          case state is

            when IDLE =>
              -- In IDLE, the only semantically meaningful outputs are:
              --   busy=0, valid=0, done=0. digit_out should be ignored unless valid=1.
              busy_r  <= '0';
              digit_r <= SD_ZERO;

              if start = '1' then
                -- Load and clamp x into (-1,+1), then enter RUN.
                xin_e := resize(x_in, EXT_W);
                rem_r <= clamp_s(xin_e, CLAMP_LO, CLAMP_HI);
                cnt_r <= 0;
                state <= RUN;
                busy_r <= '1';
              end if;

            when RUN =>
              -- RUN means we are “armed” to produce digits, but we only advance on advance=1.
              busy_r <= '1';

              if start = '1' then
                -- Restart semantics: re-load x and reset digit count.
                xin_e := resize(x_in, EXT_W);
                rem_r <= clamp_s(xin_e, CLAMP_LO, CLAMP_HI);
                cnt_r <= 0;
                digit_r <= SD_ZERO;

              elsif advance = '1' then
                -- One MSDF digit step (only when downstream accepts a digit)
                rem2 := shift_left(rem_r, 1);

                -- Signed-digit selection using ±0.5 thresholds:
                --   This is the key step that keeps the residual bounded.
                if rem2 >= HALF_C then
                  d_int :=  1;
                  rem_n := rem2 - ONE_C;
                elsif rem2 <= -HALF_C then
                  d_int := -1;
                  rem_n := rem2 + ONE_C;
                else
                  d_int :=  0;
                  rem_n := rem2;
                end if;

                digit_r <= i_to_sd(d_int);
                valid_r <= '1';
                rem_r   <= rem_n;

                -- Termination after N_DIGITS outputs
                if cnt_r = N_DIGITS-1 then
                  done_r <= '1';
                  state  <= IDLE;
                  busy_r <= '0';
                else
                  cnt_r <= cnt_r + 1;
                end if;
              end if;

          end case;
        end if; -- ce
      end if; -- rst
    end if; -- rising_edge
  end process;

end architecture;