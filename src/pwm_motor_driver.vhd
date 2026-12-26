--------------------------------------------------------------------------------
-- Module:      pwm_motor_driver
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: 25 kHz PWM generator (4,000 cycles @ 100 MHz) with phase-based
--              duty cycle and immediate combinational emergency cutoff.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pwm_motor_driver is
    generic (
        G_PWM_PERIOD_CYCLES : positive := 4_000  -- 25 kHz @ 100 MHz
    );
    port (
        clk        : in  std_logic;
        rst        : in  std_logic;
        motor_en   : in  std_logic;
        emergency  : in  std_logic;
        duty_pct   : in  unsigned(6 downto 0);  -- 0..100
        pwm_out    : out std_logic
    );
end entity pwm_motor_driver;

architecture rtl of pwm_motor_driver is
    signal cnt       : natural range 0 to G_PWM_PERIOD_CYCLES - 1 := 0;
    signal pwm_reg   : std_logic := '0';
    signal threshold : natural range 0 to G_PWM_PERIOD_CYCLES := 0;
begin
    threshold <= (to_integer(duty_pct) * G_PWM_PERIOD_CYCLES) / 100 when duty_pct <= 100 else G_PWM_PERIOD_CYCLES;

    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' or motor_en = '0' or emergency = '1' then
                cnt     <= 0;
                pwm_reg <= '0';
            else
                if cnt = G_PWM_PERIOD_CYCLES - 1 then
                    cnt <= 0;
                else
                    cnt <= cnt + 1;
                end if;

                if cnt < threshold then
                    pwm_reg <= '1';
                else
                    pwm_reg <= '0';
                end if;
            end if;
        end if;
    end process;

    -- Combinational gate guarantees zero-latency PWM cutoff on emergency
    pwm_out <= pwm_reg and motor_en and (not emergency);
end architecture rtl;
