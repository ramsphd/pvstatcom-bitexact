-- cc_fast32.vhd : dq current controller (PI + back-calculation anti-windup + decoupling + feed-forward
-- + circular voltage limiter). Synthesis-oriented refactor of the verified cc_fast.vhd:
--   * ONE shared 32x32 signed multiplier (3 clocks per product: operand register, product register, capture)
--   * sqrt and division in separate sequential units (fx_isqrt, fx_div)
--   * 32-bit ports, 64-bit internal state; sticky overflow flag if a value leaves the 32-bit range
-- v2: product pipelined by one extra register (pm) -> +1 clock per product, arithmetic unchanged.
-- Constant latency (no data-dependent early exit). Arithmetic is identical to CCFixed in model/cc_model.py.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity cc_fast32 is
  port (
    clk, rst, start : in  std_logic;
    id_m, iq_m, id_r, iq_r, vd_m, vq_m, vmax : in fx_t;
    kp, kits, wl    : in  fx_t;
    id0, iq0        : in  fx_t;
    busy, done      : out std_logic;
    vcd, vcq        : out fx_t;
    ist_d, ist_q    : out fx_t;
    lim, ovf        : out std_logic
  );
end entity;

architecture rtl of cc_fast32 is
  subtype s64 is signed(63 downto 0);
  type st_t is (S_IDLE, S_E, S_MUL, S_A1, S_A2, S_SQW, S_DVW, S_SEL, S_A3, S_DONE);
  signal st  : st_t := S_IDLE;
  signal mi  : natural range 0 to 10 := 0;
  signal mph : natural range 0 to 3 := 0;
  signal r_idm, r_iqm, r_idr, r_iqr, r_vd, r_vq, r_vmax, r_kp, r_kits, r_wl : fx_t := (others => '0');
  signal ed, eq, pd, pq, wd, wq, rd, rq, sqd, sqq, m2, vm2, kid, kiq, ld, lq, od, oq, sfac : s64 := (others => '0');
  signal Id, Iq : s64 := (others => '0');
  signal ma, mb : fx_t := (others => '0');
  signal pr     : s64 := (others => '0');
  signal pm     : s64 := (others => '0');   -- extra product pipeline register (timing)
  signal sq_start, sq_done, dv_start, dv_done : std_logic := '0';
  signal sq_x     : unsigned(63 downto 0) := (others => '0');
  signal sq_root  : unsigned(31 downto 0);
  signal dv_num   : unsigned(47 downto 0) := (others => '0');
  signal dv_den   : unsigned(31 downto 0) := (others => '0');
  signal dv_quo   : unsigned(47 downto 0);
  signal lim_r, ovf_r, done_r, busy_r : std_logic := '0';

  function fits32(x : s64) return boolean is
  begin
    return x = resize(resize(x, 32), 64);
  end function;
begin
  u_sq : entity work.fx_isqrt port map (clk => clk, rst => rst, start => sq_start, x => sq_x,
                                        busy => open, done => sq_done, root => sq_root);
  u_dv : entity work.fx_div generic map (NB => 48)
         port map (clk => clk, rst => rst, start => dv_start, num => dv_num, den => dv_den,
                   busy => open, done => dv_done, quo => dv_quo);

  busy  <= '0' when (st = S_IDLE or st = S_DONE) else '1';
  done  <= '1' when st = S_DONE else '0';
  vcd   <= resize(od, 32);
  vcq   <= resize(oq, 32);
  ist_d <= resize(Id, 32);
  ist_q <= resize(Iq, 32);
  lim   <= lim_r;
  ovf   <= ovf_r;

  process (clk)
    variable nxt : boolean;
  begin
    if rising_edge(clk) then
      sq_start <= '0'; dv_start <= '0';
      if rst = '1' then
        st <= S_IDLE; Id <= resize(id0, 64); Iq <= resize(iq0, 64);
        lim_r <= '0'; ovf_r <= '0'; od <= (others => '0'); oq <= (others => '0');
      else
        case st is
          when S_IDLE | S_DONE =>
            if start = '1' then
              r_idm <= id_m; r_iqm <= iq_m; r_idr <= id_r; r_iqr <= iq_r;
              r_vd <= vd_m; r_vq <= vq_m; r_vmax <= vmax;
              r_kp <= kp; r_kits <= kits; r_wl <= wl;
              st <= S_E;
            else
              st <= S_IDLE;
            end if;
          when S_E =>
            ed <= resize(r_idr, 64) - resize(r_idm, 64);
            eq <= resize(r_iqr, 64) - resize(r_iqm, 64);
            mi <= 0; mph <= 0; st <= S_MUL;
          when S_MUL =>
            case mph is
              when 0 =>
                case mi is
                  when 0  => ma <= r_kp;   mb <= resize(ed, 32);
                  when 1  => ma <= r_kp;   mb <= resize(eq, 32);
                  when 2  => ma <= r_wl;   mb <= r_iqm;
                  when 3  => ma <= r_wl;   mb <= r_idm;
                  when 4  => ma <= resize(rd, 32); mb <= resize(rd, 32);
                  when 5  => ma <= resize(rq, 32); mb <= resize(rq, 32);
                  when 6  => ma <= r_vmax; mb <= r_vmax;
                  when 7  => ma <= r_kits; mb <= resize(ed, 32);
                  when 8  => ma <= r_kits; mb <= resize(eq, 32);
                  when 9  => ma <= resize(rd, 32); mb <= resize(sfac, 32);
                  when 10 => ma <= resize(rq, 32); mb <= resize(sfac, 32);
                end case;
                mph <= 1;
              when 1 =>
                pm <= ma * mb;
                mph <= 2;
              when 2 =>
                pr <= pm;
                mph <= 3;
              when 3 =>
                case mi is
                  when 0  => pd  <= shift_right(pr, F);
                  when 1  => pq  <= shift_right(pr, F);
                  when 2  => wd  <= shift_right(pr, F);
                  when 3  => wq  <= shift_right(pr, F);
                  when 4  => sqd <= pr;
                  when 5  => sqq <= pr;
                  when 6  => vm2 <= pr;
                  when 7  => kid <= shift_right(pr, F);
                  when 8  => kiq <= shift_right(pr, F);
                  when 9  => ld  <= shift_right(pr, F);
                  when 10 => lq  <= shift_right(pr, F);
                end case;
                mph <= 0;
                case mi is
                  when 3  => st <= S_A1;
                  when 8  => st <= S_A2;
                  when 10 => st <= S_SEL;
                  when others => mi <= mi + 1;
                end case;
            end case;
          when S_A1 =>
            rd <= pd + Id + resize(r_vd, 64) - wd;
            rq <= pq + Iq + resize(r_vq, 64) + wq;
            mi <= 4; mph <= 0; st <= S_MUL;
          when S_A2 =>
            m2 <= sqd + sqq;
            if (sqd + sqq) > vm2 then lim_r <= '1'; else lim_r <= '0'; end if;
            sq_x <= unsigned(sqd + sqq);
            sq_start <= '1';
            st <= S_SQW;
          when S_SQW =>
            if sq_done = '1' then
              if sq_root = 0 then dv_den <= to_unsigned(1, 32); else dv_den <= sq_root; end if;
              dv_num <= shift_left(resize(unsigned(r_vmax), 48), F);
              dv_start <= '1';
              st <= S_DVW;
            end if;
          when S_DVW =>
            if dv_done = '1' then
              sfac <= signed(resize(dv_quo, 64));
              mi <= 9; mph <= 0; st <= S_MUL;
            end if;
          when S_SEL =>
            if lim_r = '1' then od <= ld; oq <= lq; else od <= rd; oq <= rq; end if;
            st <= S_A3;
          when S_A3 =>
            Id <= Id + kid + (od - rd);
            Iq <= Iq + kiq + (oq - rq);
            if not (fits32(rd) and fits32(rq) and fits32(ed) and fits32(eq) and
                    fits32(Id + kid + (od - rd)) and fits32(Iq + kiq + (oq - rq))) then
              ovf_r <= '1';
            end if;
            st <= S_DONE;
        end case;
      end if;
    end if;
  end process;
end architecture;
