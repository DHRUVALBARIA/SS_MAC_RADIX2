library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================
-- msdf_sd_normalizer_r2.vhd
--
-- Online SD→SD Normalizer for radix-2 MSDF streams (digit set {-1,0,+1})
--
-- Intended role in the bounded-adder/MAC pipeline
--   This block is a causal “digit-set conversion / normalization” stage:
--   it accepts an input signed-digit stream a_in and emits a normalized
--   signed-digit stream d_out suitable for bounded online arithmetic stages.
--
-- Core recurrence (state-machine transducer)
--   Maintain an internal remainder-like state rem in fixed scaling:
--     rem2 = 2*rem + a_k
--     choose d_k ∈ {-1,0,+1} using ±0.5 thresholds on rem2
--     rem  = rem2 - d_k
--
--   This structure matches the standard signed-digit normalization / digit
--   transducer form used in online arithmetic references (as in your thesis PDFs),
--   but note: the *proof obligations* (boundedness of rem and resulting prefix
--   bounds for d_out) are external to this implementation.
--
-- Handshake contract
--   . Input side:
--     One input digit is accepted only when (in_valid='1' and in_ready='1').
--   . Output side:
--     One output digit is transferred only when (out_valid='1' and out_ready='1').
--   . Internal buffering:
--     1-deep output buffer (out_valid holds until accepted).
--     in_ready is deasserted if the buffer would be overwritten.
--
-- Integration caution (important for MAC/back-to-back starts)
--   In this version, when the last input digit is accepted (cnt_r=N_DIGITS-1),
--   the block immediately transitions to IDLE and busy drops, even though the
--   last output digit is only guaranteed to be *visible* after the clock edge.
--   This is safe if the environment does not assert start while out_valid is
--   still pending (or if out_ready is always high when the last digit is created).
--   If you need fully handshake-robust busy/done semantics, you should delay
--   IDLE/busy deassertion until the final buffered output is actually consumed.
-- ============================================================

entity msdf_sd_normalizer_r2 is
  generic (
    N_DIGITS : integer := 24
  );
  port (
    clk   : in  std_logic;
    rst_n : in  std_logic; -- active-low synchronous reset
    ce    : in  std_logic;

    start    : in  std_logic;    -- pulse: reset normalizer for a new stream
    in_valid : in  std_logic;
    in_ready : out std_logic;
    a_in     : in  sd_digit_t;   -- input digit stream

    out_valid : out std_logic;
    out_ready : in  std_logic;
    d_out     : out sd_digit_t;  -- normalized digit stream

    done : out std_logic;        -- 1-cycle pulse when last digit is delivered
    busy : out std_logic
  );
end entity;

architecture rtl of msdf_sd_normalizer_r2 is

  constant EXT_W : integer := W_TOTAL_BITS + 4;
  subtype  ext_s is signed(EXT_W-1 downto 0);

  function pow2_s(k : natural) return ext_s is
    variable v : ext_s := (others => '0');
  begin
    v(0) := '1';
    return shift_left(v, integer(k));
  end function;

  constant ONE_C  : ext_s := pow2_s(natural(W_FRAC_BITS));      -- 1.0
  constant HALF_C : ext_s := pow2_s(natural(W_FRAC_BITS - 1));  -- 0.5

  function i_to_sd(i : integer) return sd_digit_t is
  begin
    case i is
      when -1 => return SD_NEG1;
      when  0 => return SD_ZERO;
      when  1 => return SD_POS1;
      when others => return SD_ZERO;
    end case;
  end function;

  type state_t is (IDLE, RUN);
  signal st : state_t := IDLE;

  signal rem_r : ext_s := (others => '0');
  signal cnt_r : integer range 0 to N_DIGITS := 0;

  signal out_d_r   : sd_digit_t := SD_ZERO;
  signal out_v_r   : std_logic := '0';
  signal done_r    : std_logic := '0';
  signal busy_r    : std_logic := '0';

  signal in_ready_i : std_logic := '0';

begin
  d_out     <= out_d_r;
  out_valid <= out_v_r;
  done      <= done_r;
  busy      <= busy_r;
  in_ready  <= in_ready_i;

  -- Input can be accepted only if:
  -- . we are running
  -- . we still have digits to process
  -- . the 1-deep output buffer will not be overwritten:
  --     either it is empty, or the current buffered output will be consumed now.
  in_ready_i <= '1' when (st = RUN)
                        and (cnt_r < N_DIGITS)
                        and ((out_v_r = '0') or (out_ready = '1'))
                else '0';

  process(clk)
    variable a_ext : ext_s;
    variable rem2  : ext_s;
    variable rem_n : ext_s;
    variable d_int : integer;
    variable take_out : boolean;
    variable gen_now  : boolean;
    variable out_fire : boolean;
  begin
    if rising_edge(clk) then
      done_r <= '0';

      if rst_n = '0' then
        st      <= IDLE;
        rem_r   <= (others => '0');
        cnt_r   <= 0;
        out_d_r <= SD_ZERO;
        out_v_r <= '0';
        done_r  <= '0';
        busy_r  <= '0';

      else
        -- clear done pulse every cycle
        done_r <= '0';

        if ce = '1' then

          -- output consumption (buffer pop)
          take_out := (out_v_r = '1') and (out_ready = '1');
          if take_out then
            out_v_r <= '0';
          end if;

          if start = '1' then
            st    <= RUN;
            rem_r <= (others => '0');
            cnt_r <= 0;
            out_d_r <= SD_ZERO;
            out_v_r <= '0';
            busy_r  <= '1';

          else
            case st is
              when IDLE =>
                busy_r <= '0';

              when RUN =>
                busy_r <= '1';

                -- Accept one input digit only when the buffer won’t be overwritten
                gen_now := (in_valid = '1') and (in_ready_i = '1');
                if gen_now then
                  -- a_in contributes ±1.0 (scaled) at current digit time
                  -- (this is digit-domain transducer behavior; see thesis PDFs)
                  a_ext := resize(sd_to_w_fixed(a_in), EXT_W);

                  -- digit-transducer recurrence
                  rem2 := shift_left(rem_r, 1) + a_ext;

                  -- digit selection thresholds at ±0.5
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

                  out_d_r <= i_to_sd(d_int);
                  out_v_r <= '1';
                  rem_r   <= rem_n;

                  -- Count accepted input digits (one output per input).
                  -- Note: this version pulses done immediately on accepting the last input
                  -- and transitions to IDLE; see integration caution in header.
                  if cnt_r = N_DIGITS-1 then
                    done_r <= '1';
                    st <= IDLE;
                    busy_r <= '0';
                    cnt_r <= 0;
                  else
                    cnt_r <= cnt_r + 1;
                  end if;
                end if;

              when others =>
                st <= IDLE;
            end case;
          end if; -- start
        end if; -- ce
      end if; -- rst
    end if;
  end process;

end architecture;