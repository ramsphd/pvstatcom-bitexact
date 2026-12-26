-- invpark_duty.vhd : dq -> alpha/beta -> abc, min/max zero-sequence injection, duty counts (center-aligned PWM)
--   d_x = 1/2 + (v_x + vz)/Vdc ,  vz = -(max+min)/2 , clamped to [0, HALF] counts
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity invpark_duty is
  generic (HALF : natural := 5000);
  port (
    clk, rst, start : in  std_logic;
    vcd, vcq        : in  fx_t;
    sn, cs          : in  signed(17 downto 0);
    vdc             : in  fx_t;
    da, db, dc      : out duty_t;
    done            : out std_logic
  );
end entity;

architecture rtl of invpark_duty is
  subtype s64 is signed(63 downto 0);
  type st_t is (S_IDLE, S1, S2, S3, S4, S5, S6, S6A, S6B, S_DVW, S7, S7B, S8, S9, S9B, S10);
  signal st : st_t := S_IDLE;
  signal r_d, r_q, r_vdc : fx_t := (others => '0');
  signal p1, p2, p3, p4 : s64 := (others => '0');
  signal al, be, b2, vA, vB, vC : s64 := (others => '0');
  signal vz, mx, mn, mx1, mn1 : signed(39 downto 0) := (others => '0');
  signal kinv : s64 := (others => '0');
  signal tA, tB, tC : s64 := (others => '0');
  signal qA, qB, qC : s64 := (others => '0');
  signal pA, pB, pC : s64 := (others => '0');   -- v3: registered products (timing)
  signal dv_start, dv_done : std_logic := '0';
  signal dv_num : unsigned(47 downto 0) := (others => '0');
  signal dv_den : unsigned(31 downto 0) := (others => '0');
  signal dv_quo : unsigned(47 downto 0);
  signal da_r, db_r, dc_r : duty_t := (others => '0');
  signal done_r : std_logic := '0';
  constant HALF_S : signed(31 downto 0) := to_signed(HALF, 32);
  function clampc(x : s64) return duty_t is
  begin
    if x < 0 then return to_unsigned(0, 16);
    elsif x > to_signed(HALF, 64) then return to_unsigned(HALF, 16);
    else return unsigned(resize(x, 16)); end if;
  end function;
begin
  u_dv : entity work.fx_div generic map (NB => 48)
         port map (clk => clk, rst => rst, start => dv_start, num => dv_num, den => dv_den,
                   busy => open, done => dv_done, quo => dv_quo);
  da <= da_r; db <= db_r; dc <= dc_r; done <= done_r;

  process (clk)
  begin
    if rising_edge(clk) then
      dv_start <= '0'; done_r <= '0';
      if rst = '1' then
        st <= S_IDLE;
      else
        case st is
          when S_IDLE =>
            if start = '1' then r_d <= vcd; r_q <= vcq; r_vdc <= vdc; st <= S1; end if;
          when S1 =>
            p1 <= resize(shift_right(r_d * cs, 16), 64);
            p2 <= resize(shift_right(r_q * sn, 16), 64);
            p3 <= resize(shift_right(r_d * sn, 16), 64);
            p4 <= resize(shift_right(r_q * cs, 16), 64);
            st <= S2;
          when S2 =>
            al <= p1 - p2;
            be <= p3 + p4;
            st <= S3;
          when S3 =>
            b2 <= resize(shift_right(be(31 downto 0) * to_signed(K3H, 32), 16), 64);
            st <= S4;
          when S4 =>
            vA <= al;
            vB <= b2 - shift_right(al, 1);
            st <= S5;
          when S5 =>
            vC <= -vA - vB;
            st <= S6;
          when S6 =>
            -- pairwise max/min of (vA, vB) ; third phase compared in S6A (short compare chains for timing)
            if vA >= vB then mx1 <= resize(vA, 40); mn1 <= resize(vB, 40);
            else             mx1 <= resize(vB, 40); mn1 <= resize(vA, 40); end if;
            st <= S6A;
          when S6A =>
            if resize(vC, 40) > mx1 then mx <= resize(vC, 40); else mx <= mx1; end if;
            if resize(vC, 40) < mn1 then mn <= resize(vC, 40); else mn <= mn1; end if;
            st <= S6B;
          when S6B =>
            vz <= -shift_right(mx + mn, 1);
            -- kinv = 2^(2F) / max(Vdc, 0.5 pu)
            if r_vdc < to_signed(2**(F-1), 32) then dv_den <= to_unsigned(2**(F-1), 32);
            else dv_den <= unsigned(r_vdc); end if;
            dv_num <= (2*F => '1', others => '0');
            dv_start <= '1';
            st <= S_DVW;
          when S_DVW =>
            if dv_done = '1' then
              kinv <= signed(resize(dv_quo, 64));
              tA <= vA + resize(vz, 64); tB <= vB + resize(vz, 64); tC <= vC + resize(vz, 64);
              st <= S7;
            end if;
          when S7 =>
            pA <= tA(31 downto 0) * kinv(31 downto 0);
            pB <= tB(31 downto 0) * kinv(31 downto 0);
            pC <= tC(31 downto 0) * kinv(31 downto 0);
            st <= S7B;
          when S7B =>
            qA <= shift_right(pA, F);
            qB <= shift_right(pB, F);
            qC <= shift_right(pC, F);
            st <= S8;
          when S8 =>
            qA <= to_signed(2**(F-1), 64) + qA;
            qB <= to_signed(2**(F-1), 64) + qB;
            qC <= to_signed(2**(F-1), 64) + qC;
            st <= S9;
          when S9 =>
            pA <= qA(31 downto 0) * HALF_S;
            pB <= qB(31 downto 0) * HALF_S;
            pC <= qC(31 downto 0) * HALF_S;
            st <= S9B;
          when S9B =>
            tA <= shift_right(pA, F);
            tB <= shift_right(pB, F);
            tC <= shift_right(pC, F);
            st <= S10;
          when S10 =>
            da_r <= clampc(tA); db_r <= clampc(tB); dc_r <= clampc(tC);
            done_r <= '1';
            st <= S_IDLE;
        end case;
      end if;
    end if;
  end process;
end architecture;
