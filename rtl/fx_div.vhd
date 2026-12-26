-- fx_div.vhd : restoring divider, quo = floor(num / den), NB iterations (den >= 1)
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity fx_div is
  generic (NB : natural := 48);
  port (
    clk, rst, start : in  std_logic;
    num             : in  unsigned(NB-1 downto 0);
    den             : in  unsigned(31 downto 0);
    busy, done      : out std_logic;
    quo             : out unsigned(NB-1 downto 0)
  );
end entity;

architecture rtl of fx_div is
  signal nreg  : unsigned(NB-1 downto 0) := (others => '0');
  signal q     : unsigned(NB-1 downto 0) := (others => '0');
  signal rem_r, d34 : unsigned(33 downto 0) := (others => '0');
  signal cnt   : natural range 0 to NB := 0;
  signal run, done_r : std_logic := '0';
begin
  busy <= run;
  done <= done_r;
  quo  <= q;
  process (clk)
    variable t : unsigned(33 downto 0);
  begin
    if rising_edge(clk) then
      done_r <= '0';
      if rst = '1' then
        run <= '0';
      elsif start = '1' and run = '0' then
        nreg <= num;
        d34 <= resize(den, 34);
        rem_r <= (others => '0');
        q <= (others => '0');
        cnt <= 0;
        run <= '1';
      elsif run = '1' then
        t := shift_left(rem_r, 1);
        t(0) := nreg(NB-1);
        nreg <= shift_left(nreg, 1);
        if t >= d34 then
          rem_r <= t - d34;
          q <= shift_left(q, 1) + 1;
        else
          rem_r <= t;
          q <= shift_left(q, 1);
        end if;
        if cnt = NB-1 then
          run <= '0';
          done_r <= '1';
        else
          cnt <= cnt + 1;
        end if;
      end if;
    end if;
  end process;
end architecture;
