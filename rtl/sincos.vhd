-- sincos.vhd : sine/cosine of a 24-bit phase word, quarter-wave ROM (257 x Q16) + linear interpolation
-- latency 3 clocks, outputs Q16 (+/-65536)
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.sincos_pkg.all;

entity sincos is
  port (
    clk, in_valid : in  std_logic;
    phase         : in  unsigned(23 downto 0);
    sn, cs        : out signed(17 downto 0);
    out_valid     : out std_logic
  );
end entity;

architecture rtl of sincos is
  type ss_t is record
    y0, y1 : integer range 0 to 65536;
    fr     : integer range 0 to 16383;
    neg    : std_logic;
  end record;
  function ss1(ph : unsigned(23 downto 0)) return ss_t is
    variable r : ss_t;
    variable idx, a, b : integer range 0 to 256;
  begin
    idx := to_integer(ph(21 downto 14));
    if ph(22) = '0' then a := idx;       b := idx + 1;
    else                 a := 256 - idx; b := 255 - idx; end if;
    r.y0 := SIN_ROM(a);
    r.y1 := SIN_ROM(b);
    r.fr := to_integer(ph(13 downto 0));
    r.neg := ph(23);
    return r;
  end function;
  -- stage 2: interpolation product (registered), stage 3: add base value and apply sign (registered)
  type mp_t is record
    y0   : integer range 0 to 65536;
    prod : signed(32 downto 0);
    neg  : std_logic;
  end record;
  function ss2(r : ss_t) return mp_t is
    variable m : mp_t;
  begin
    m.y0 := r.y0; m.neg := r.neg;
    m.prod := to_signed(r.y1 - r.y0, 18) * to_signed(r.fr, 15);
    return m;
  end function;
  function ss3(m : mp_t) return signed is
    variable y : signed(17 downto 0);
  begin
    y := to_signed(m.y0, 18) + resize(shift_right(m.prod, 14), 18);
    if m.neg = '1' then return -y; else return y; end if;
  end function;
  signal s1, c1 : ss_t;
  signal s2, c2 : mp_t;
  signal v1, v2 : std_logic := '0';
begin
  process (clk)
  begin
    if rising_edge(clk) then
      v1 <= in_valid;
      v2 <= v1;
      out_valid <= v2;
      if in_valid = '1' then
        s1 <= ss1(phase);
        c1 <= ss1(phase + to_unsigned(2**22, 24));
      end if;
      if v1 = '1' then
        s2 <= ss2(s1);
        c2 <= ss2(c1);
      end if;
      if v2 = '1' then
        sn <= ss3(s2);
        cs <= ss3(c2);
      end if;
    end if;
  end process;
end architecture;
