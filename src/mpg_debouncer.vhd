--------------------------------------------------------------------------------
-- Module:      mpg_debouncer
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: Two-flip-flop synchronizer + counter-based debouncer producing
--              a single-clock-cycle rising-edge enable pulse on button press.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity mpg_debouncer is
    generic (
        G_DEBOUNCE_LIMIT : positive := 1_000_000  -- 10 ms @ 100 MHz
    );
    port (
        clk       : in  std_logic;
        rst       : in  std_logic;
        btn_in    : in  std_logic;
        btn_pulse : out std_logic
    );
end entity mpg_debouncer;

architecture rtl of mpg_debouncer is
    signal sync_ff1  : std_logic := '0';
    signal sync_ff2  : std_logic := '0';
    signal stable    : std_logic := '0';
    signal stable_d  : std_logic := '0';
    signal cnt       : natural range 0 to G_DEBOUNCE_LIMIT - 1 := 0;
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                sync_ff1  <= '0';
                sync_ff2  <= '0';
                stable    <= '0';
                stable_d  <= '0';
                cnt       <= 0;
                btn_pulse <= '0';
            else
                -- Synchronize asynchronous external button input
                sync_ff1 <= btn_in;
                sync_ff2 <= sync_ff1;

                -- Debounce filter
                if sync_ff2 /= stable then
                    if cnt = G_DEBOUNCE_LIMIT - 1 then
                        stable <= sync_ff2;
                        cnt    <= 0;
                    else
                        cnt <= cnt + 1;
                    end if;
                else
                    cnt <= 0;
                end if;

                -- Single-cycle rising-edge detector
                stable_d <= stable;
                if stable = '1' and stable_d = '0' then
                    btn_pulse <= '1';
                else
                    btn_pulse <= '0';
                end if;
            end if;
        end if;
    end process;
end architecture rtl;
