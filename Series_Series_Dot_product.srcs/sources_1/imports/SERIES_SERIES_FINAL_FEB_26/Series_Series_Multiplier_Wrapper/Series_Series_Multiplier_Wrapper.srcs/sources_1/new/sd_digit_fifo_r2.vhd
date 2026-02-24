library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.msdf_mul_pkg_r2_core.all;

-- ============================================================================
-- sd_digit_fifo_r2
--
-- Role (system integration)
--   Small synchronous FIFO for MSDF signed digits (sd_digit_t).
--   Used to decouple backpressure between:
--     . digit producer (e.g., online multiplier core output stream)
--     . digit consumer (e.g., OTFC reconstruction / downstream sink)
--
-- Important semantic choices (must match wrapper expectations)
--   . push / pop are REQUESTS sampled on rising edge when ce='1'
--   . push_ok / pop_ok are REGISTERED pulses that ACK acceptance
--       - they are visible AFTER the accepting clock edge
--       - they do not reflect combinational same-cycle acceptance
--   . dout is a REGISTERED "peek" of the front element (not a read-data beat)
--       - when empty, dout is forced to SD_ZERO
--       - when non-empty, dout shows the current front after state update
--
-- Throughput behavior
--   . Allows simultaneous pop and push in the same clock when ce='1'
--   . Allows push while full only if a pop is also accepted in same edge
--   . Pointer update order: POP first, then PUSH (variables), commit together
--
-- Online-arithmetic relevance
--   Theoretical MSDF/online arithmetic requires in-order digit delivery and
--   tolerance to stalls; this FIFO provides that ordering + elasticity.
--   The FIFO itself is conventional synchronous design (not a math proof).
-- ============================================================================

entity sd_digit_fifo_r2 is
  generic (
    DEPTH : integer := 16
  );
  port (
    clk   : in  std_logic;
    rst_n : in  std_logic; -- active-low synchronous reset
    ce    : in  std_logic;

    push  : in  std_logic;     -- request: enqueue din when accepted
    din   : in  sd_digit_t;

    pop   : in  std_logic;     -- request: dequeue (consume) front when accepted
    dout  : out sd_digit_t;    -- registered peek of the current front

    empty : out std_logic;     -- combinational from cnt_r
    full  : out std_logic;     -- combinational from cnt_r
    count : out integer range 0 to DEPTH;

    push_ok : out std_logic;   -- registered 1-cycle ack pulse: push accepted
    pop_ok  : out std_logic    -- registered 1-cycle ack pulse: pop accepted
  );
end entity;

architecture rtl of sd_digit_fifo_r2 is

  -- Storage is an array of sd_digit_t. With small DEPTH this typically infers
  -- registers; for larger DEPTH, inference depends on tool heuristics.
  type mem_t is array(0 to DEPTH-1) of sd_digit_t;
  signal mem : mem_t := (others => SD_ZERO);

  -- Circular buffer pointers + occupancy count.
  signal rd_ptr  : integer range 0 to DEPTH-1 := 0;
  signal wr_ptr  : integer range 0 to DEPTH-1 := 0;
  signal cnt_r   : integer range 0 to DEPTH   := 0;

  -- Registered peek output + registered ack pulses.
  signal dout_r    : sd_digit_t := SD_ZERO;
  signal push_ok_r : std_logic := '0';
  signal pop_ok_r  : std_logic := '0';

  -- Pointer increment with wrap.
  function inc_ptr(p : integer) return integer is
  begin
    if p = (DEPTH-1) then
      return 0;
    else
      return p + 1;
    end if;
  end function;

begin

  dout    <= dout_r;
  count   <= cnt_r;

  -- empty/full are purely occupancy-derived flags (no lookahead).
  empty <= '1' when cnt_r = 0     else '0';
  full  <= '1' when cnt_r = DEPTH else '0';

  push_ok <= push_ok_r;
  pop_ok  <= pop_ok_r;

  process(clk)
    -- Use variables for "next state" calculation in one clocked process.
    variable pop_ok_v  : std_logic;
    variable push_ok_v : std_logic;

    variable rd_n   : integer;
    variable wr_n   : integer;
    variable cnt_n  : integer;

    -- Used to handle the special case where a push writes the new front element.
    -- This avoids reading mem(rd_n) when the write happens in the same edge.
    variable wr_addr_used : integer;
    variable wrote_front  : boolean;
  begin
    if rising_edge(clk) then

      -- Pulse outputs are cleared every rising edge so they never "stick".
      -- NOTE: Because these are registered, they acknowledge last edge’s action.
      push_ok_r <= '0';
      pop_ok_r  <= '0';

      if rst_n = '0' then
        -- Synchronous reset: clear state and present empty peek.
        rd_ptr <= 0;
        wr_ptr <= 0;
        cnt_r  <= 0;
        dout_r <= SD_ZERO;

      else
        if ce = '1' then

          -- POP acceptance depends on CURRENT occupancy.
          -- pop_ok_v is a *combinational decision* used only inside this edge.
          if (pop = '1') and (cnt_r > 0) then
            pop_ok_v := '1';
          else
            pop_ok_v := '0';
          end if;

          -- PUSH acceptance:
          --   . accepted if not full
          --   . OR accepted if full but also popping (net occupancy unchanged)
          if (push = '1') and ((cnt_r < DEPTH) or (pop_ok_v = '1')) then
            push_ok_v := '1';
          else
            push_ok_v := '0';
          end if;

          -- Initialize next-state variables.
          rd_n  := rd_ptr;
          wr_n  := wr_ptr;
          cnt_n := cnt_r;

          wrote_front := false;
          wr_addr_used := wr_n;

          -- Update order is POP then PUSH (important for full+pop+push).
          -- POP first: advance rd pointer and decrement count.
          if pop_ok_v = '1' then
            rd_n  := inc_ptr(rd_n);
            cnt_n := cnt_n - 1;
          end if;

          -- PUSH second: write at current wr pointer, advance wr, increment count.
          if push_ok_v = '1' then
            mem(wr_n) <= din;       -- signal write; becomes effective after process
            wr_addr_used := wr_n;
            wr_n  := inc_ptr(wr_n);
            cnt_n := cnt_n + 1;

            -- If the push wrote exactly the location that is NOW the front
            -- (e.g., pushing into empty after a pop), then the new front is din.
            if wr_addr_used = rd_n then
              wrote_front := true;
            end if;
          end if;

          -- Commit state updates.
          rd_ptr <= rd_n;
          wr_ptr <= wr_n;
          cnt_r  <= cnt_n;

          -- Commit registered ack pulses (visible after this clock edge).
          push_ok_r <= push_ok_v;
          pop_ok_r  <= pop_ok_v;

          -- Update registered peek output.
          -- Semantics:
          --   . if empty after update -> SD_ZERO
          --   . else -> front element at rd_n, unless we just wrote it (wrote_front)
          if cnt_n = 0 then
            dout_r <= SD_ZERO;
          else
            if wrote_front then
              dout_r <= din;        -- avoid read-during-write ambiguity
            else
              dout_r <= mem(rd_n);  -- peek of front after state update
            end if;
          end if;

        end if; -- ce
      end if; -- rst
    end if; -- rising edge
  end process;

end architecture;