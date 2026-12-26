--------------------------------------------------------------------------------
-- Module:      mission_fsm
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: 8-state hybrid Mealy-Moore control unit managing autonomous
--              drone mission sequencing with global asynchronous emergency
--              override (SW0: low battery, SW2: GPS loss), obstacle wait (SW1),
--              return-home skip (SW3), ground-contact landing interlock (SW4),
--              and BRAM state-transition write strobe.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity mission_fsm is
    port (
        clk                : in  std_logic;
        rst                : in  std_logic;
        btnu_pulse         : in  std_logic;
        timp_expirat       : in  std_logic;
        sw0_low_batt       : in  std_logic;
        sw1_obstacle       : in  std_logic;
        sw2_gps_lost       : in  std_logic;
        sw3_rth            : in  std_logic;
        sw4_ground_confirm : in  std_logic;
        timer_en           : out std_logic;
        motor_en           : out std_logic;
        motor_duty_pct     : out unsigned(6 downto 0);
        led_out            : out std_logic_vector(3 downto 0);
        glyph_code         : out std_logic_vector(3 downto 0);
        state_we           : out std_logic;
        in_precheck        : out std_logic;
        in_emergency       : out std_logic
    );
end entity mission_fsm;

architecture rtl of mission_fsm is
    type state_t is (
        S0_IDLE,
        SC_PRECHECK,
        S2_TAKEOFF,
        S3_NAV,
        S4_DELIVERY,
        S5_RETURN,
        S6_LANDING,
        SE_EMERGENCY
    );

    -- 4-bit glyph encodings for ssd_bcd_driver & BRAM logger
    constant C_GLYPH_0 : std_logic_vector(3 downto 0) := x"0";
    constant C_GLYPH_2 : std_logic_vector(3 downto 0) := x"2";
    constant C_GLYPH_3 : std_logic_vector(3 downto 0) := x"3";
    constant C_GLYPH_4 : std_logic_vector(3 downto 0) := x"4";
    constant C_GLYPH_5 : std_logic_vector(3 downto 0) := x"5";
    constant C_GLYPH_6 : std_logic_vector(3 downto 0) := x"6";
    constant C_GLYPH_C : std_logic_vector(3 downto 0) := x"C";
    constant C_GLYPH_E : std_logic_vector(3 downto 0) := x"E";

    signal state_reg  : state_t := S0_IDLE;
    signal state_next : state_t := S0_IDLE;
    signal fault_any  : std_logic;
    signal prev_state : state_t := S0_IDLE;
begin
    -- Asynchronous critical fault detection (battery or GPS loss)
    fault_any <= sw0_low_batt or sw2_gps_lost;

    -- State register with global asynchronous emergency override
    process (clk, rst, fault_any)
    begin
        if rst = '1' then
            state_reg  <= S0_IDLE;
            prev_state <= S0_IDLE;
        elsif fault_any = '1' and (state_reg = S2_TAKEOFF or state_reg = S3_NAV or
                                   state_reg = S4_DELIVERY or state_reg = S5_RETURN or
                                   state_reg = S6_LANDING or state_reg = SE_EMERGENCY) then
            prev_state <= state_reg;
            state_reg  <= SE_EMERGENCY;
        elsif rising_edge(clk) then
            prev_state <= state_reg;
            state_reg  <= state_next;
        end if;
    end process;

    -- Next-state logic
    process (state_reg, btnu_pulse, timp_expirat, sw1_obstacle, sw3_rth, sw4_ground_confirm, fault_any)
    begin
        state_next <= state_reg;

        case state_reg is
            when S0_IDLE =>
                if btnu_pulse = '1' then
                    state_next <= SC_PRECHECK;
                end if;

            when SC_PRECHECK =>
                if timp_expirat = '1' then
                    state_next <= S2_TAKEOFF;
                end if;

            when S2_TAKEOFF =>
                if fault_any = '1' then
                    state_next <= SE_EMERGENCY;
                elsif btnu_pulse = '1' then
                    state_next <= S3_NAV;
                end if;

            when S3_NAV =>
                if fault_any = '1' then
                    state_next <= SE_EMERGENCY;
                elsif sw3_rth = '1' then
                    state_next <= S5_RETURN;      -- Return-Home override skips delivery
                elsif sw1_obstacle = '1' then
                    state_next <= S3_NAV;         -- Obstacle hold
                elsif btnu_pulse = '1' then
                    state_next <= S4_DELIVERY;
                end if;

            when S4_DELIVERY =>
                if fault_any = '1' then
                    state_next <= SE_EMERGENCY;
                elsif btnu_pulse = '1' then
                    state_next <= S5_RETURN;
                end if;

            when S5_RETURN =>
                if fault_any = '1' then
                    state_next <= SE_EMERGENCY;
                elsif btnu_pulse = '1' then
                    state_next <= S6_LANDING;
                end if;

            when S6_LANDING =>
                if fault_any = '1' then
                    state_next <= SE_EMERGENCY;
                elsif sw4_ground_confirm = '1' then
                    state_next <= S0_IDLE;        -- Ground-contact interlock
                end if;

            when SE_EMERGENCY =>
                -- Latched in Emergency until hardware reset
                state_next <= SE_EMERGENCY;
        end case;
    end process;

    -- BRAM transition strobe (asserted for 1 cycle on state change)
    state_we <= '1' when state_reg /= prev_state else '0';

    -- Hybrid Moore/Mealy outputs
    process (state_reg, fault_any, sw3_rth)
    begin
        timer_en       <= '0';
        motor_en       <= '0';
        motor_duty_pct <= to_unsigned(0, 7);
        led_out        <= "0000";
        glyph_code     <= C_GLYPH_0;
        in_precheck    <= '0';
        in_emergency   <= '0';

        case state_reg is
            when S0_IDLE =>
                glyph_code <= C_GLYPH_0;
                led_out    <= "0000";

            when SC_PRECHECK =>
                timer_en    <= '1';
                in_precheck <= '1';
                glyph_code  <= C_GLYPH_C;
                led_out     <= "0000";

            when S2_TAKEOFF =>
                motor_en       <= not fault_any;
                motor_duty_pct <= to_unsigned(85, 7);
                glyph_code     <= C_GLYPH_2;
                led_out        <= "0000";

            when S3_NAV =>
                motor_en       <= not fault_any;
                motor_duty_pct <= to_unsigned(70, 7);
                glyph_code     <= C_GLYPH_3;
                if sw3_rth = '1' then
                    -- Highlight simultaneous RTH override per PSN truth table
                    led_out <= "0101";
                else
                    led_out <= "0001";  -- LED 0: Navigation
                end if;

            when S4_DELIVERY =>
                motor_en       <= not fault_any;
                motor_duty_pct <= to_unsigned(60, 7);
                glyph_code     <= C_GLYPH_4;
                led_out        <= "0010";  -- LED 1: Payload delivery

            when S5_RETURN =>
                motor_en       <= not fault_any;
                motor_duty_pct <= to_unsigned(70, 7);
                glyph_code     <= C_GLYPH_5;
                led_out        <= "0100";  -- LED 2: Return

            when S6_LANDING =>
                motor_en       <= not fault_any;
                motor_duty_pct <= to_unsigned(40, 7);
                glyph_code     <= C_GLYPH_6;
                led_out        <= "0000";

            when SE_EMERGENCY =>
                motor_en       <= '0';
                motor_duty_pct <= to_unsigned(0, 7);
                in_emergency   <= '1';
                glyph_code     <= C_GLYPH_E;
                led_out        <= "1000";  -- LED 3: Emergency (continuous)
        end case;
    end process;
end architecture rtl;
