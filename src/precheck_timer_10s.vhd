--------------------------------------------------------------------------------
-- Module:      precheck_timer_10s
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: 32-bit synchronous hardware counter generating a precise 10 s
--              pre-check delay (1,000,000,000 clock cycles @ 100 MHz).
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity precheck_timer_10s is
    generic (
        G_TARGET_CYCLES : positive := 1_000_000_000  -- 10 s @ 100 MHz
    );
    port (
        clk          : in  std_logic;
        rst          : in  std_logic;
        enable       : in  std_logic;
        timp_expirat : out std_logic;
        sec_rem      : out unsigned(3 downto 0)
    );
end entity precheck_timer_10s;

architecture rtl of precheck_timer_10s is
    constant C_ONE_SEC : positive := G_TARGET_CYCLES / 10;
    signal cycle_cnt   : unsigned(31 downto 0) := (others => '0');
    signal sec_cnt     : natural range 0 to 10 := 0;
    signal sub_cnt     : natural range 0 to C_ONE_SEC - 1 := 0;
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' or enable = '0' then
                cycle_cnt    <= (others => '0');
                sub_cnt      <= 0;
                sec_cnt      <= 0;
                timp_expirat <= '0';
            else
                if cycle_cnt >= to_unsigned(G_TARGET_CYCLES - 1, 32) then
                    timp_expirat <= '1';
                else
                    cycle_cnt    <= cycle_cnt + 1;
                    timp_expirat <= '0';

                    -- Track whole seconds elapsed for 7-segment countdown
                    if sub_cnt = C_ONE_SEC - 1 then
                        sub_cnt <= 0;
                        if sec_cnt < 10 then
                            sec_cnt <= sec_cnt + 1;
                        end if;
                    else
                        sub_cnt <= sub_cnt + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;

    sec_rem <= to_unsigned(10 - sec_cnt, 4) when sec_cnt <= 10 else (others => '0');
end architecture rtl;
