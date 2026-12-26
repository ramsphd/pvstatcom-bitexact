-- fx_isqrt.vhd : bit-serial restoring integer square root, floor(sqrt(x)), x < 2**64, 32 iterations
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity fx_isqrt is
  port (
    clk, rst, start : in  std_logic;
    x               : in  unsigned(63 downto 0);
    busy, done      : out std_logic;
    root            : out unsigned(31 downto 0)
  );
end entity;

architecture rtl of fx_isqrt is
  signal num, res, bit_r : unsigned(63 downto 0) := (others => '0');
  signal cnt   : natural range 0 to 32 := 0;
  signal run   : std_logic := '0';
  signal done_r: std_logic := '0';
begin
  busy <= run;
  done <= done_r;
  root <= res(31 downto 0);
  process (clk)
  begin
    if rising_edge(clk) then
      done_r <= '0';
      if rst = '1' then
        run <= '0';
      elsif start = '1' and run = '0' then
        num <= x;
        res <= (others => '0');
        bit_r <= (62 => '1', others => '0');
        cnt <= 0;
        run <= '1';
      elsif run = '1' then
        if num >= res + bit_r then
          num <= num - (res + bit_r);
          res <= shift_right(res, 1) + bit_r;
        else
          res <= shift_right(res, 1);
        end if;
        bit_r <= shift_right(bit_r, 2);
        if cnt = 31 then
          run <= '0';
          done_r <= '1';
        else
          cnt <= cnt + 1;
        end if;
      end if;
    end if;
  end process;
end architecture;
