library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ------------------------------------------------------------
-- msdf_mul_otfc_recon_r2  (radix-2 MSDF, on-the-fly reconstruction)
--
-- What this block does
--   Reconstructs the numeric value of a radix-2 MSDF *fractional* signed-digit
--   stream d_k ∈ {-1,0,+1} (MSD-first) into the fixed-point domain:
--     x_hat(n) = sum_{k=1..n} d_k * 2^(-k)
--     recon_out = x_hat(n) * 2^W_FRAC_BITS    (w_fixed_t scaling)
--
-- Core recurrence (standard MSDF prefix accumulator)
--   hat_0 = 0
--   hat_n = 2*hat_{n-1} + d_n
--   Then: x_hat(n) = hat_n / 2^n
--   So:   recon_out(n) = (hat_n / 2^n) * 2^W_FRAC_BITS
--                      = hat_n * 2^(W_FRAC_BITS - n)
--
-- Interface / handshake contract
--   . State updates only when (ce='1').
--   . start='1' (when ce='1') clears internal state for a new digit stream.
--   . in_valid='1' (when ce='1' and start='0') accepts one digit and updates:
--       hat_r, len_r, recon_out, out_valid
--   . out_valid is a 1-cycle pulse that is cleared every clock edge,
--     even when ce='0' (prevents “stuck pulses” during stalls).
--
-- Important implementation limits (must be understood in wrapper integration)
--   . CA_BITS limits prefix accumulator precision. For long streams, hat_r can
--     overflow/truncate (wrap), which corrupts recon_out. Choose CA_BITS and/or
--     MAX_DIGITS so this is acceptable for your verification intent.
--   . For len > W_FRAC_BITS the design uses arithmetic shift-right, which is
--     floor-like for negative values (not truncation-to-zero). If your SW golden
--     uses trunc0/round, you must align the reference or explicitly bound the
--     expected bias/error.
--   . The sd-digit legality check is simulation-only (translate_off). Hardware
--     will not protect against illegal encodings; upstream must guarantee
--     {-1,0,+1} coding.
--   . start is ignored when ce='0' (because start is handled inside ce='1').
--     Integration rule: assert start only when ce is high (or hold start until
--     a ce-high cycle).
-- ------------------------------------------------------------
entity msdf_mul_otfc_recon_r2 is
    generic (
        CA_BITS    : integer := 28;
        MAX_DIGITS : integer := 256
    );
    port (
        clk         : in  std_logic;
        rst_n       : in  std_logic;   -- active-low synchronous reset
        ce          : in  std_logic;

        start       : in  std_logic;   -- pulse to clear reconstructor for a new stream

        in_valid    : in  std_logic;   -- accept digit when '1'
        d_in        : in  sd_digit_t;  -- {-1,0,+1} digit stream (MSD-first, fractional)

        recon_out   : out w_fixed_t;   -- scaled by 2^W_FRAC_BITS
        out_valid   : out std_logic;   -- 1-cycle pulse when recon_out updates
        digit_count : out integer range 0 to MAX_DIGITS
    );
end entity;

architecture rtl of msdf_mul_otfc_recon_r2 is

    subtype ca_hat_t is signed(CA_BITS-1 downto 0);

    -- hat_r holds the MSDF prefix accumulator in "integer-like" form:
    --   hat_n = sum_{k=1..n} d_k * 2^(n-k)
    signal hat_r   : ca_hat_t := (others => '0');

    -- len_r is the number of accepted digits so far (n).
    signal len_r   : integer range 0 to MAX_DIGITS := 0;

    -- Registered outputs:
    signal recon_r : w_fixed_t := (others => '0');
    signal vld_r   : std_logic := '0';

    -- recon = (hat / 2^len) * 2^W_FRAC_BITS = hat * 2^(W_FRAC_BITS - len)
    --
    -- Note on arithmetic:
    --   . len <= W_FRAC_BITS  : left shift (exact scaling, if no overflow in CA_BITS)
    --   . len >  W_FRAC_BITS  : arithmetic right shift (truncates toward -inf)
    function hat_to_w_fixed(hat : ca_hat_t; len : integer) return w_fixed_t is
        variable scaled : ca_hat_t;
        variable sh     : integer;
    begin
        if len <= 0 then
            return (others => '0');
        end if;

        if len <= W_FRAC_BITS then
            sh     := W_FRAC_BITS - len;
            scaled := shift_left(hat, sh);
        else
            sh     := len - W_FRAC_BITS;
            scaled := shift_right(hat, sh);
        end if;

        return resize(scaled, W_TOTAL_BITS);
    end function;

begin

    recon_out   <= recon_r;
    out_valid   <= vld_r;
    digit_count <= len_r;

    process(clk)
        variable di    : integer;
        variable hat_n : ca_hat_t;
        variable len_n : integer;
    begin
        if rising_edge(clk) then

            -- Pulse discipline: clear every cycle regardless of ce.
            -- This guarantees out_valid never "sticks" when ce=0.
            vld_r <= '0';

            if rst_n = '0' then
                hat_r   <= (others => '0');
                len_r   <= 0;
                recon_r <= (others => '0');
                vld_r   <= '0';

            elsif ce = '1' then

                -- start has priority over in_valid (stream restart).
                if start = '1' then
                    hat_r   <= (others => '0');
                    len_r   <= 0;
                    recon_r <= (others => '0');
                    vld_r   <= '0';

                -- Accept exactly one digit per cycle when enabled.
                elsif in_valid = '1' then

                    -- Simulation-only safety net. Hardware assumes legal digits.
                    -- synthesis translate_off
                    assert is_valid_sd_digit(d_in)
                        report "msdf_mul_otfc_recon_r2: illegal sd digit encoding"
                        severity failure;
                    -- synthesis translate_on

                    -- Hard cap: ignore digits beyond MAX_DIGITS (no updates/pulse).
                    if len_r < MAX_DIGITS then
                        di    := sd_to_integer(d_in);  -- {-1,0,+1}
                        hat_n := shift_left(hat_r, 1) + to_signed(di, CA_BITS);
                        len_n := len_r + 1;

                        hat_r   <= hat_n;
                        len_r   <= len_n;
                        recon_r <= hat_to_w_fixed(hat_n, len_n);
                        vld_r   <= '1';
                    end if;

                end if;
            end if;
        end if;
    end process;

end architecture;