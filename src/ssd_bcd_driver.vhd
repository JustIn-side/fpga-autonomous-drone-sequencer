--------------------------------------------------------------------------------
-- Module:      ssd_bcd_driver
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: Multiplexed 8-digit active-low 7-segment display controller.
--              Digit 0 displays the active mission glyph ('0','C','2'..'6','E');
--              Digits 2..1 show the pre-check 10 s countdown when in SC;
--              Digit 7 displays the BRAM history glyph when hist_mode = '1'.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ssd_bcd_driver is
    port (
        clk          : in  std_logic;
        rst          : in  std_logic;
        active_glyph : in  std_logic_vector(3 downto 0);
        hist_glyph   : in  std_logic_vector(3 downto 0);
        hist_mode    : in  std_logic;
        in_precheck  : in  std_logic;
        sec_rem      : in  unsigned(3 downto 0);
        seg          : out std_logic_vector(6 downto 0);  -- g..a active-low
        an           : out std_logic_vector(7 downto 0)   -- active-low
    );
end entity ssd_bcd_driver;

architecture rtl of ssd_bcd_driver is
    signal refresh_cnt : unsigned(19 downto 0) := (others => '0');
    signal digit_sel   : unsigned(2 downto 0);
    signal cur_glyph   : std_logic_vector(3 downto 0);
    signal digit_blank : std_logic;

    -- 7-segment active-low decoder (bits 6..0 = g,f,e,d,c,b,a)
    function decode_glyph(g : std_logic_vector(3 downto 0)) return std_logic_vector is
    begin
        case g is
            when x"0"   => return "1000000"; -- 0
            when x"1"   => return "1111001"; -- 1
            when x"2"   => return "0100100"; -- 2
            when x"3"   => return "0110000"; -- 3
            when x"4"   => return "0011001"; -- 4
            when x"5"   => return "0010010"; -- 5
            when x"6"   => return "0000010"; -- 6
            when x"7"   => return "1111000"; -- 7
            when x"8"   => return "0000000"; -- 8
            when x"9"   => return "0010000"; -- 9
            when x"C"   => return "1000110"; -- C (Pre-Check)
            when x"E"   => return "0000110"; -- E (Emergency)
            when others => return "1111111"; -- blank
        end case;
    end function;
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                refresh_cnt <= (others => '0');
            else
                refresh_cnt <= refresh_cnt + 1;
            end if;
        end if;
    end process;

    digit_sel <= refresh_cnt(19 downto 17);  -- ~760 Hz refresh across 8 digits

    process (digit_sel, active_glyph, hist_glyph, hist_mode, in_precheck, sec_rem)
        variable sec_tens : unsigned(3 downto 0);
        variable sec_ones : unsigned(3 downto 0);
    begin
        cur_glyph   <= x"F";
        digit_blank <= '1';
        an          <= (others => '1');

        if sec_rem >= 10 then
            sec_tens := to_unsigned(1, 4);
            sec_ones := to_unsigned(0, 4);
        else
            sec_tens := to_unsigned(0, 4);
            sec_ones := sec_rem;
        end if;

        case to_integer(digit_sel) is
            when 0 =>
                an(0)       <= '0';
                cur_glyph   <= active_glyph;
                digit_blank <= '0';

            when 1 =>
                if in_precheck = '1' then
                    an(1)       <= '0';
                    cur_glyph   <= std_logic_vector(sec_ones);
                    digit_blank <= '0';
                end if;

            when 2 =>
                if in_precheck = '1' then
                    an(2)       <= '0';
                    cur_glyph   <= std_logic_vector(sec_tens);
                    digit_blank <= '0';
                end if;

            when 7 =>
                if hist_mode = '1' then
                    an(7)       <= '0';
                    cur_glyph   <= hist_glyph;
                    digit_blank <= '0';
                end if;

            when others =>
                null;
        end case;
    end process;

    seg <= "1111111" when digit_blank = '1' else decode_glyph(cur_glyph);
end architecture rtl;
