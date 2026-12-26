-- park.vhd : abc (a,b given, c = -a-b) -> alpha/beta -> dq, amplitude invariant, 4-stage pipeline
--   alpha = a ; beta = (a+2b)/sqrt3 ; d = alpha*cos + beta*sin ; q = beta*cos - alpha*sin
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity park is
  port (
    clk, in_valid : in  std_logic;
    a, b          : in  fx_t;
    sn, cs        : in  signed(17 downto 0);
    d, q          : out fx_t;
    out_valid     : out std_logic
  );
end entity;

architecture rtl of park is
  signal al0, al, be : fx_t := (others => '0');
  signal ab_r : signed(33 downto 0) := (others => '0');
  signal p1, p2, p3, p4 : signed(33 downto 0) := (others => '0');
  signal v0, v1, v2 : std_logic := '0';
begin
  process (clk)
    variable m  : signed(51 downto 0);
  begin
    if rising_edge(clk) then
      v0 <= in_valid;
      v1 <= v0;
      v2 <= v1;
      out_valid <= v2;
      -- stage 0: a + 2b (registered before the multiplier for timing)
      if in_valid = '1' then
        ab_r <= resize(a, 34) + shift_left(resize(b, 34), 1);
        al0 <= a;
      end if;
      -- stage 1: beta = (a+2b)/sqrt3
      if v0 = '1' then
        m  := ab_r * to_signed(K3, 18);
        be <= resize(shift_right(m, 16), 32);
        al <= al0;
      end if;
      -- stage 2: products
      if v1 = '1' then
        p1 <= resize(shift_right(al * cs, 16), 34);
        p2 <= resize(shift_right(be * sn, 16), 34);
        p3 <= resize(shift_right(be * cs, 16), 34);
        p4 <= resize(shift_right(al * sn, 16), 34);
      end if;
      -- stage 3: sums
      if v2 = '1' then
        d <= resize(p1 + p2, 32);
        q <= resize(p3 - p4, 32);
      end if;
    end if;
  end process;
end architecture;
