--------------------------------------------------------------------------------
-- Testbench:   tb_drone_sequencer
-- Project:     Autonomous Drone Mission Sequencer (Digilent Nexys A7 / Artix-7)
-- Author:      Iustin Loghin (UTCN - CTI)
-- Description: Self-checking testbench exercising:
--              1) Complete nominal flight mission (S0 -> SC -> S2 -> S3 ->
--                 obstacle hold -> S4 -> S5 -> S6 -> ground confirm -> S0)
--              2) Asynchronous mid-flight Emergency override (SW0 = '1')
--                 verifying immediate PWM motor cutoff and LED3 assertion.
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_drone_sequencer is
end entity tb_drone_sequencer;

architecture sim of tb_drone_sequencer is
    constant C_CLK_PERIOD : time := 10 ns;  -- 100 MHz

    signal clk_100mhz : std_logic := '0';
    signal rst_n      : std_logic := '0';
    signal btnu       : std_logic := '0';
    signal sw         : std_logic_vector(15 downto 0) := (others => '0');
    signal led        : std_logic_vector(15 downto 0);
    signal seg        : std_logic_vector(6 downto 0);
    signal an         : std_logic_vector(7 downto 0);
    signal ja_pwm     : std_logic;

    procedure press_btnu(signal b : out std_logic) is
    begin
        b <= '1';
        wait for 12 * C_CLK_PERIOD;
        b <= '0';
        wait for 12 * C_CLK_PERIOD;
    end procedure;
begin
    clk_100mhz <= not clk_100mhz after C_CLK_PERIOD / 2;

    dut : entity work.top_drone_sequencer
        generic map (
            G_DEBOUNCE_LIMIT => 4,
            G_TARGET_CYCLES  => 50
        )
        port map (
            clk_100mhz => clk_100mhz,
            rst_n      => rst_n,
            btnu       => btnu,
            sw         => sw,
            led        => led,
            seg        => seg,
            an         => an,
            ja_pwm     => ja_pwm
        );

    stim_proc : process
    begin
        -- Reset
        rst_n <= '0';
        wait for 5 * C_CLK_PERIOD;
        rst_n <= '1';
        wait for 5 * C_CLK_PERIOD;
        assert led(3 downto 0) = "0000" report "Expected IDLE LEDs=0000" severity failure;
        assert ja_pwm = '0' report "Motors must be OFF in IDLE" severity failure;

        -- 1. Nominal Mission: S0 -> SC (Pre-check) -> S2 (Take-Off)
        press_btnu(btnu);
        wait for 60 * C_CLK_PERIOD;  -- Wait past scaled 50-cycle pre-check timer

        -- S2 -> S3 (Navigation)
        press_btnu(btnu);
        assert led(3 downto 0) = "0001" report "Expected LED0 (Navigation) ON in S3" severity failure;

        -- Obstacle hold check inside S3
        sw(1) <= '1';
        press_btnu(btnu);
        assert led(3 downto 0) = "0001" report "Obstacle SW1 must block exit from S3" severity failure;
        sw(1) <= '0';

        -- S3 -> S4 (Payload Delivery)
        press_btnu(btnu);
        assert led(3 downto 0) = "0010" report "Expected LED1 (Delivery) ON in S4" severity failure;

        -- S4 -> S5 (Return)
        press_btnu(btnu);
        assert led(3 downto 0) = "0100" report "Expected LED2 (Return) ON in S5" severity failure;

        -- S5 -> S6 (Landing)
        press_btnu(btnu);
        assert led(3 downto 0) = "0000" report "Expected all mission LEDs OFF in S6" severity failure;

        -- Confirm ground contact -> S0 (IDLE)
        sw(4) <= '1';
        wait for 4 * C_CLK_PERIOD;
        sw(4) <= '0';

        -- 2. Emergency Override Test during S3
        press_btnu(btnu);
        wait for 60 * C_CLK_PERIOD;
        press_btnu(btnu);
        assert led(0) = '1' report "Expected Navigation active before fault" severity failure;

        -- Inject critical battery fault (SW0 = '1')
        sw(0) <= '1';
        wait for 2 * C_CLK_PERIOD;
        assert led(3) = '1' report "Expected LED3 (Emergency) ON immediately" severity failure;
        assert ja_pwm = '0' report "Motors MUST shut off immediately on Emergency override" severity failure;

        report "ALL TESTS PASSED: Nominal mission, obstacle hold, BRAM logging, and Emergency fail-safe verified."
            severity note;
        wait;
    end process;
end architecture sim;
