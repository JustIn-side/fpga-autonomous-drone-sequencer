--------------------------------------------------------------------------------
-- Module:      top_drone_sequencer
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: Top-level integration connecting debouncer, 10 s pre-check
--              timer, 8-state hybrid Mealy-Moore FSM, 25 kHz PWM driver on
--              Pmod JA[1], BRAM mission logger, and 7-segment display driver.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity top_drone_sequencer is
    generic (
        G_DEBOUNCE_LIMIT : positive := 1_000_000;
        G_TARGET_CYCLES  : positive := 1_000_000_000
    );
    port (
        clk_100mhz : in  std_logic;
        rst_n      : in  std_logic;  -- Nexys A7 CPU_RESETN (active-low)
        btnu       : in  std_logic;
        sw         : in  std_logic_vector(15 downto 0);
        led        : out std_logic_vector(15 downto 0);
        seg        : out std_logic_vector(6 downto 0);
        an         : out std_logic_vector(7 downto 0);
        ja_pwm     : out std_logic
    );
end entity top_drone_sequencer;

architecture structural of top_drone_sequencer is
    signal rst          : std_logic;
    signal btnu_pulse   : std_logic;
    signal timer_en     : std_logic;
    signal timp_expirat : std_logic;
    signal sec_rem      : unsigned(3 downto 0);
    signal motor_en     : std_logic;
    signal duty_pct     : unsigned(6 downto 0);
    signal fsm_leds     : std_logic_vector(3 downto 0);
    signal active_glyph : std_logic_vector(3 downto 0);
    signal hist_glyph   : std_logic_vector(3 downto 0);
    signal entry_count  : std_logic_vector(3 downto 0);
    signal state_we     : std_logic;
    signal in_precheck  : std_logic;
    signal in_emergency : std_logic;
    signal pwm_sig      : std_logic;
begin
    rst <= not rst_n;

    u_mpg : entity work.mpg_debouncer
        generic map (
            G_DEBOUNCE_LIMIT => G_DEBOUNCE_LIMIT
        )
        port map (
            clk       => clk_100mhz,
            rst       => rst,
            btn_in    => btnu,
            btn_pulse => btnu_pulse
        );

    u_timer : entity work.precheck_timer_10s
        generic map (
            G_TARGET_CYCLES => G_TARGET_CYCLES
        )
        port map (
            clk          => clk_100mhz,
            rst          => rst,
            enable       => timer_en,
            timp_expirat => timp_expirat,
            sec_rem      => sec_rem
        );

    u_fsm : entity work.mission_fsm
        port map (
            clk                => clk_100mhz,
            rst                => rst,
            btnu_pulse         => btnu_pulse,
            timp_expirat       => timp_expirat,
            sw0_low_batt       => sw(0),
            sw1_obstacle       => sw(1),
            sw2_gps_lost       => sw(2),
            sw3_rth            => sw(3),
            sw4_ground_confirm => sw(4),
            timer_en           => timer_en,
            motor_en           => motor_en,
            motor_duty_pct     => duty_pct,
            led_out            => fsm_leds,
            glyph_code         => active_glyph,
            state_we           => state_we,
            in_precheck        => in_precheck,
            in_emergency       => in_emergency
        );

    u_pwm : entity work.pwm_motor_driver
        port map (
            clk       => clk_100mhz,
            rst       => rst,
            motor_en  => motor_en,
            emergency => in_emergency,
            duty_pct  => duty_pct,
            pwm_out   => pwm_sig
        );

    u_bram : entity work.bram_mission_logger
        port map (
            clk         => clk_100mhz,
            rst         => rst,
            write_en    => state_we,
            state_glyph => active_glyph,
            read_addr   => sw(14 downto 11),
            hist_glyph  => hist_glyph,
            entry_count => entry_count
        );

    u_ssd : entity work.ssd_bcd_driver
        port map (
            clk          => clk_100mhz,
            rst          => rst,
            active_glyph => active_glyph,
            hist_glyph   => hist_glyph,
            hist_mode    => sw(15),
            in_precheck  => in_precheck,
            sec_rem      => sec_rem,
            seg          => seg,
            an           => an
        );

    ja_pwm           <= pwm_sig;
    led(3 downto 0)  <= fsm_leds;
    led(7 downto 4)  <= entry_count;
    led(14 downto 8) <= (others => '0');
    led(15)          <= pwm_sig;
end architecture structural;
