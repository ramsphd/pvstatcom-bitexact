-- lane_eng.vhd : one scenario lane = microcoded engine (plant, supervisor, monitors) + the bit-exact controller core.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.eng_pkg.all;

entity lane_eng is
  generic (MUL_LAT : natural := 2);
  port (
    clk, rst, start : in  std_logic;
    ld_we   : in  std_logic;
    ld_addr : in  std_logic_vector(7 downto 0);
    ld_data : in  std_logic_vector(63 downto 0);
    rd_addr : in  std_logic_vector(7 downto 0);
    rd_data : out std_logic_vector(63 downto 0);
    done, ovf : out std_logic;
    cycles  : out std_logic_vector(63 downto 0);
    nticks  : out std_logic_vector(31 downto 0)
  );
end entity;

architecture rtl of lane_eng is
  signal core_rst, core_trig, tick_done : std_logic;
  signal cfg : w32_arr(0 to 11);
  signal ci  : w32_arr(0 to 6);
  signal co  : w32_arr(0 to 6);
  signal da, db, dc : std_logic_vector(15 downto 0);
  signal s_id, s_iq, s_vd, s_vq : std_logic_vector(31 downto 0);
begin
  u_eng : entity work.eng_vm generic map (MUL_LAT => MUL_LAT) port map (
    clk => clk, rst => rst, start => start, ld_we => ld_we, ld_addr => ld_addr, ld_data => ld_data,
    rd_addr => rd_addr, rd_data => rd_data, done => done, ovf => ovf, cycles => cycles, nticks => nticks,
    core_rst => core_rst, core_trig => core_trig, core_done => tick_done, cfg_o => cfg, ci_o => ci, co_i => co);

  u_lane : entity work.lane_top port map (
    clk => clk, rst => core_rst, trig => core_trig,
    c_enable => '1', c_ctrl_en => '1', c_id_ref => ci(5), c_iq_ref => ci(6),
    c_kp => cfg(0), c_kits => cfg(1), c_wl => cfg(2), c_pkp => cfg(3), c_pkits => cfg(4), c_plo => cfg(5), c_phi => cfg(6),
    c_nom_inc => cfg(7)(23 downto 0), c_adv => cfg(8)(23 downto 0),
    c_th0 => cfg(9)(23 downto 0), c_id0 => cfg(10), c_iq0 => cfg(11),
    a_ia => ci(0), a_ib => ci(1), a_va => ci(2), a_vb => ci(3), a_vdc => ci(4),
    duty_a => da, duty_b => db, duty_c => dc, tick_done => tick_done,
    s_id_m => s_id, s_iq_m => s_iq, s_vd => s_vd, s_vq => s_vq);

  co(0) <= s_id; co(1) <= s_iq; co(2) <= s_vd; co(3) <= s_vq;
  co(4) <= x"0000" & da; co(5) <= x"0000" & db; co(6) <= x"0000" & dc;
end architecture;
