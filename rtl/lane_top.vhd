-- lane_top.vhd : ONE controller lane for out-of-context synthesis / emulation.
--   Wraps ctrl_core (sincos, 2x park, pll_srf, cc_fast32, invpark_duty, fx_isqrt, fx_div) with flat ports
--   (Vivado does not allow record ports on a top level). PWM, ADC interface, protection and AXI registers
--   are NOT part of the lane: the emulator supplies the converted per-unit samples directly.
--   a_valid is generated here exactly as adc_if does it: adc_cap delayed by two clocks.
--   cfg fields that ctrl_core does not use (itrip, vdc_ov, dt, offsets, gains) keep their defaults.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity lane_top is
  generic (HALF : natural := 5000);
  port (
    clk, rst, trig          : in  std_logic;
    -- per-scenario configuration (Q20 unless stated)
    c_enable, c_ctrl_en     : in  std_logic;
    c_id_ref, c_iq_ref      : in  std_logic_vector(31 downto 0);
    c_kp, c_kits, c_wl      : in  std_logic_vector(31 downto 0);
    c_pkp, c_pkits, c_plo, c_phi : in std_logic_vector(31 downto 0);
    c_nom_inc, c_adv        : in  std_logic_vector(23 downto 0);
    c_th0                   : in  std_logic_vector(23 downto 0) := (others => '0');
    c_id0, c_iq0            : in  std_logic_vector(31 downto 0) := (others => '0');
    -- converted per-unit samples from the plant (Q20)
    a_ia, a_ib, a_va, a_vb, a_vdc : in std_logic_vector(31 downto 0);
    -- outputs
    duty_a, duty_b, duty_c  : out std_logic_vector(15 downto 0);
    duty_load, tick_done, overrun, adc_cap : out std_logic;
    s_id_m, s_iq_m, s_vd, s_vq, s_vdc, s_vcd, s_vcq, s_ist_d, s_ist_q, s_dw : out std_logic_vector(31 downto 0);
    s_theta                 : out std_logic_vector(23 downto 0);
    s_lat                   : out std_logic_vector(15 downto 0);
    s_ticks                 : out std_logic_vector(31 downto 0);
    s_lim, s_frozen, s_ovf  : out std_logic
  );
end entity;

architecture rtl of lane_top is
  signal cfg   : cfg_t;
  signal stat  : core_stat_t;
  signal cap_i : std_logic;
  signal v1, v2 : std_logic := '0';
  signal da, db, dc : duty_t;
begin
  process (all)
    variable c : cfg_t;
  begin
    c := cfg_default;
    c.enable  := c_enable;  c.ctrl_en := c_ctrl_en;
    c.id_ref  := signed(c_id_ref);  c.iq_ref := signed(c_iq_ref);
    c.kp := signed(c_kp); c.kits := signed(c_kits); c.wl := signed(c_wl);
    c.pkp := signed(c_pkp); c.pkits := signed(c_pkits); c.plo := signed(c_plo); c.phi := signed(c_phi);
    c.nom_inc := unsigned(c_nom_inc); c.adv := unsigned(c_adv);
    cfg <= c;
  end process;

  process (clk)
  begin
    if rising_edge(clk) then
      v1 <= cap_i;
      v2 <= v1;
    end if;
  end process;

  u_core : entity work.ctrl_core generic map (HALF => HALF) port map (
    clk => clk, rst => rst, trig => trig, cfg => cfg,
    th0 => unsigned(c_th0), id0_i => signed(c_id0), iq0_i => signed(c_iq0),
    adc_cap => cap_i,
    a_ia => signed(a_ia), a_ib => signed(a_ib), a_va => signed(a_va), a_vb => signed(a_vb), a_vdc => signed(a_vdc),
    a_valid => v2, duty_a => da, duty_b => db, duty_c => dc,
    duty_load => duty_load, tick_done => tick_done, overrun => overrun, stat => stat);

  adc_cap <= cap_i;
  duty_a <= std_logic_vector(da); duty_b <= std_logic_vector(db); duty_c <= std_logic_vector(dc);
  s_id_m <= std_logic_vector(stat.id_m); s_iq_m <= std_logic_vector(stat.iq_m);
  s_vd <= std_logic_vector(stat.vd); s_vq <= std_logic_vector(stat.vq); s_vdc <= std_logic_vector(stat.vdc);
  s_vcd <= std_logic_vector(stat.vcd); s_vcq <= std_logic_vector(stat.vcq);
  s_ist_d <= std_logic_vector(stat.ist_d); s_ist_q <= std_logic_vector(stat.ist_q); s_dw <= std_logic_vector(stat.dw);
  s_theta <= std_logic_vector(stat.theta); s_lat <= std_logic_vector(stat.lat); s_ticks <= std_logic_vector(stat.ticks);
  s_lim <= stat.lim; s_frozen <= stat.frozen; s_ovf <= stat.ovf;
end architecture;
