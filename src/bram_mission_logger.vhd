--------------------------------------------------------------------------------
-- Module:      bram_mission_logger
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: 16x4-bit synchronous memory logging traversed mission state
--              glyphs on each state_we strobe for post-flight inspection via
--              board switches SW[14:11].
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity bram_mission_logger is
    port (
        clk         : in  std_logic;
        rst         : in  std_logic;
        write_en    : in  std_logic;
        state_glyph : in  std_logic_vector(3 downto 0);
        read_addr   : in  std_logic_vector(3 downto 0);
        hist_glyph  : out std_logic_vector(3 downto 0);
        entry_count : out std_logic_vector(3 downto 0)
    );
end entity bram_mission_logger;

architecture rtl of bram_mission_logger is
    type ram_t is array (0 to 15) of std_logic_vector(3 downto 0);
    signal ram     : ram_t := (others => (others => '0'));
    signal wr_ptr  : unsigned(3 downto 0) := (others => '0');
    signal cnt_reg : unsigned(3 downto 0) := (others => '0');

    attribute ram_style : string;
    attribute ram_style of ram : signal is "block";
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                wr_ptr     <= (others => '0');
                cnt_reg    <= (others => '0');
                hist_glyph <= (others => '0');
            else
                if write_en = '1' then
                    ram(to_integer(wr_ptr)) <= state_glyph;
                    wr_ptr <= wr_ptr + 1;
                    if cnt_reg < 15 then
                        cnt_reg <= cnt_reg + 1;
                    end if;
                end if;
                hist_glyph <= ram(to_integer(unsigned(read_addr)));
            end if;
        end if;
    end process;

    entry_count <= std_logic_vector(cnt_reg);
end architecture rtl;
