-- ctrl_core.vhd : sequencer of one control tick (started by the PWM valley pulse)
--   trig -> ADC capture -> sin/cos(theta) -> Park(i), Park(v) -> { PLL step || current controller }
--        -> sin/cos(theta + adv) -> inverse Park + min/max injection + duty counts -> duty shadow load
--        -> theta += nominal increment * (1 + dw)
-- Duties are loaded into the PWM shadow register and become active at the NEXT valley, i.e. the
-- computation-to-actuation latency is exactly one carrier period (T_lat = Ts).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity ctrl_core is
  generic (HALF : natural := 5000);
  port (
    clk, rst, trig : in  std_logic;
    cfg            : in  cfg_t;
    th0            : in  ph_t := (others => '0');   -- warm-start phase, loaded on reset
    id0_i, iq0_i   : in  fx_t := (others => '0');   -- warm-start current-loop integrators, loaded on reset
    adc_cap        : out std_logic;
    a_ia, a_ib, a_va, a_vb, a_vdc : in fx_t;
    a_valid        : in  std_logic;
    duty_a, duty_b, duty_c : out duty_t;
    duty_load, tick_done, overrun : out std_logic;
    stat           : out core_stat_t
  );
end entity;

architecture rtl of ctrl_core is
  type st_t is (C_IDLE, C_ADC, C_SC1, C_PK, C_CTRL, C_SC2, C_IP, C_FIN0, C_FIN);
  signal st : st_t := C_IDLE;
  signal theta : ph_t := (others => '0');
  signal sc_in, sc_ov : std_logic := '0';
  signal sc_ph : ph_t := (others => '0');
  signal sn, cs : signed(17 downto 0);
  signal pk_start, pk_ov, pv_ov : std_logic := '0';
  signal pk_d, pk_q, pv_d, pv_q : fx_t;
  signal id_m, iq_m, vd, vq, vmax_r : fx_t := (others => '0');
  signal pll_start, pll_done, pll_fz, cc_start, cc_done, cc_busy, cc_lim, cc_ovf : std_logic := '0';
  signal pll_fin, cc_fin, en_r, cc_rst : std_logic := '0';
  signal dw, dw_r, vcd, vcq, ist_d, ist_q : fx_t;
  signal ip_start, ip_done : std_logic := '0';
  signal da, db, dc : duty_t;
  signal lat_cnt, lat_r : unsigned(15 downto 0) := (others => '0');
  signal ticks : unsigned(31 downto 0) := (others => '0');
  signal lim_r, ovf_r, fz_r : std_logic := '0';
  signal dl, td, ov : std_logic := '0';
  signal vdc_r : fx_t := (others => '0');
  signal ccd_prev, cc_pulse : std_logic := '0';
  signal inc_r : signed(23 downto 0) := (others => '0');   -- v2: registered phase increment (timing)
begin
  u_sc : entity work.sincos port map (clk => clk, in_valid => sc_in, phase => sc_ph, sn => sn, cs => cs, out_valid => sc_ov);
  u_pi : entity work.park port map (clk => clk, in_valid => pk_start, a => a_ia, b => a_ib, sn => sn, cs => cs,
                                    d => pk_d, q => pk_q, out_valid => pk_ov);
  u_pv : entity work.park port map (clk => clk, in_valid => pk_start, a => a_va, b => a_vb, sn => sn, cs => cs,
                                    d => pv_d, q => pv_q, out_valid => pv_ov);
  u_pll : entity work.pll_srf port map (clk => clk, rst => rst, start => pll_start, vd => vd, vq => vq,
                                        kp => cfg.pkp, kits => cfg.pkits, lo => cfg.plo, hi => cfg.phi,
                                        done => pll_done, dw => dw, frozen => pll_fz);
  cc_rst <= rst or (not en_r);
  u_cc : entity work.cc_fast32 port map (clk => clk, rst => cc_rst, start => cc_start,
                                         id_m => id_m, iq_m => iq_m, id_r => cfg.id_ref, iq_r => cfg.iq_ref,
                                         vd_m => vd, vq_m => vq, vmax => vmax_r,
                                         kp => cfg.kp, kits => cfg.kits, wl => cfg.wl,
                                         id0 => id0_i, iq0 => iq0_i,
                                         busy => cc_busy, done => cc_done, vcd => vcd, vcq => vcq,
                                         ist_d => ist_d, ist_q => ist_q, lim => cc_lim, ovf => cc_ovf);
  u_ip : entity work.invpark_duty generic map (HALF => HALF)
         port map (clk => clk, rst => rst, start => ip_start, vcd => vcd, vcq => vcq, sn => sn, cs => cs,
                   vdc => vdc_r, da => da, db => db, dc => dc, done => ip_done);

  cc_pulse <= cc_done and (not ccd_prev);
  duty_a <= da; duty_b <= db; duty_c <= dc;
  duty_load <= dl; tick_done <= td; overrun <= ov;
  stat.id_m <= id_m; stat.iq_m <= iq_m; stat.vd <= vd; stat.vq <= vq; stat.vdc <= vdc_r;
  stat.vcd <= vcd; stat.vcq <= vcq; stat.ist_d <= ist_d; stat.ist_q <= ist_q; stat.dw <= dw_r;
  stat.theta <= theta; stat.lat <= lat_r; stat.ticks <= ticks;
  stat.lim <= lim_r; stat.frozen <= fz_r; stat.ovf <= ovf_r;

  process (clk)
    variable inc : signed(23 downto 0);
    variable pm  : signed(56 downto 0);
    variable vm  : signed(49 downto 0);
  begin
    if rising_edge(clk) then
      ccd_prev <= cc_done;
      adc_cap <= '0'; sc_in <= '0'; pk_start <= '0'; pll_start <= '0'; cc_start <= '0';
      ip_start <= '0'; dl <= '0'; td <= '0'; ov <= '0';
      if rst = '1' then
        st <= C_IDLE; theta <= th0; ticks <= (others => '0'); ovf_r <= '0';
      else
        if st /= C_IDLE and st /= C_FIN then lat_cnt <= lat_cnt + 1; end if;
        if trig = '1' and st /= C_IDLE then ov <= '1'; end if;
        case st is
          when C_IDLE =>
            if trig = '1' then
              en_r <= cfg.ctrl_en;
              lat_cnt <= to_unsigned(1, 16);
              adc_cap <= '1';
              st <= C_ADC;
            end if;
          when C_ADC =>
            if a_valid = '1' then
              vdc_r <= a_vdc;
              sc_ph <= theta; sc_in <= '1';
              st <= C_SC1;
            end if;
          when C_SC1 =>
            if sc_ov = '1' then pk_start <= '1'; st <= C_PK; end if;
          when C_PK =>
            if pk_ov = '1' then
              id_m <= pk_d; iq_m <= pk_q; vd <= pv_d; vq <= pv_q;
              vm := vdc_r * to_signed(K3, 18);
              vmax_r <= resize(shift_right(vm, 16), 32);
              pll_start <= '1'; pll_fin <= '0';
              if en_r = '1' then cc_start <= '1'; cc_fin <= '0'; else cc_fin <= '1'; end if;
              st <= C_CTRL;
            end if;
          when C_CTRL =>
            if pll_done = '1' then pll_fin <= '1'; dw_r <= dw; fz_r <= pll_fz; end if;
            if cc_pulse = '1' then cc_fin <= '1'; lim_r <= cc_lim; ovf_r <= ovf_r or cc_ovf; end if;
            if pll_fin = '1' and cc_fin = '1' then
              if en_r = '0' then lim_r <= '0'; end if;
              sc_ph <= theta + cfg.adv; sc_in <= '1';
              st <= C_SC2;
            end if;
          when C_SC2 =>
            if sc_ov = '1' then ip_start <= '1'; st <= C_IP; end if;
          when C_IP =>
            if ip_done = '1' then dl <= '1'; st <= C_FIN0; end if;
          when C_FIN0 =>
            pm := dw_r * signed('0' & cfg.nom_inc);
            inc_r <= resize(shift_right(pm, F), 24);
            st <= C_FIN;
          when C_FIN =>
            inc := inc_r;
            theta <= theta + cfg.nom_inc + unsigned(inc);
            ticks <= ticks + 1;
            lat_r <= lat_cnt;
            td <= '1';
            st <= C_IDLE;
        end case;
      end if;
    end if;
  end process;
end architecture;
