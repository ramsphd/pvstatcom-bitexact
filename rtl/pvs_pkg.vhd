-- pvs_pkg.vhd : common types, constants and default (placeholder) configuration
-- All numeric defaults are PLACEHOLDERS derived from the simulation study (per-unit, Ts = 100 us, 50 Hz);
-- they must be re-derived for the actual hardware (filter, sensors, ADC scaling, base values).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package pvs_pkg is
  constant F    : natural := 20;        -- fractional bits of data words (Q12.20)
  constant PHW  : natural := 24;        -- NCO phase width (2^24 = 2*pi)
  constant K3   : natural := 37837;     -- 1/sqrt(3)   in Q16
  constant K3H  : natural := 56756;     -- sqrt(3)/2   in Q16
  subtype fx_t   is signed(31 downto 0);
  subtype ph_t   is unsigned(23 downto 0);
  subtype duty_t is unsigned(15 downto 0);

  type cfg_t is record
    enable, ctrl_en                     : std_logic;
    id_ref, iq_ref                      : fx_t;
    kp, kits, wl                        : fx_t;   -- current loop: Kp, Ki*Ts, omega*Lf  (Q20)
    pkp, pkits, plo, phi                : fx_t;   -- PLL: Kp, Ki*Ts, freeze threshold, release threshold (Q20)
    nom_inc, adv                        : ph_t;   -- nominal phase increment per tick, angle advance for output
    itrip, vdc_ov                       : fx_t;   -- trip thresholds in ADC codes
    dt                                  : fx_t;   -- dead time in clock cycles
    off_ia, off_ib, off_va, off_vb      : fx_t;   -- ADC offsets (codes)
    gain_i, gain_v, gain_vdc            : fx_t;   -- Q20 per-unit per ADC code
  end record;

  type core_stat_t is record
    id_m, iq_m, vd, vq, vdc, vcd, vcq   : fx_t;
    ist_d, ist_q, dw                    : fx_t;
    theta                               : ph_t;
    lat                                 : unsigned(15 downto 0);
    ticks                               : unsigned(31 downto 0);
    lim, frozen, ovf                    : std_logic;
  end record;

  function cfg_default return cfg_t;
end package;

package body pvs_pkg is
  function cfg_default return cfg_t is
    variable c : cfg_t;
  begin
    c.enable := '0';  c.ctrl_en := '0';
    c.id_ref := to_signed(0, 32);  c.iq_ref := to_signed(0, 32);
    c.kp   := to_signed(1258291, 32);   -- 1.2    = alpha_c*Lf  (alpha_c = 2*pi*600, Lf = 0.1/(100*pi))
    c.kits := to_signed(1977, 32);      -- 1.885e-3 = alpha_c*Rf*Ts
    c.wl   := to_signed(104858, 32);    -- 0.1 pu
    c.pkp  := to_signed(880804, 32);    -- 0.84
    c.pkits:= to_signed(11859, 32);     -- 0.01131
    c.plo  := to_signed(157286, 32);    -- 0.15 pu
    c.phi  := to_signed(262144, 32);    -- 0.25 pu
    c.nom_inc := to_unsigned(83886, 24);  -- 50 Hz * 100 us * 2^24
    c.adv     := to_unsigned(125829, 24); -- 1.5 * nom_inc
    c.itrip   := to_signed(1775, 32);   -- 1.3 pu at 768 Q20/code
    c.vdc_ov  := to_signed(3277, 32);   -- 2.4 pu at 768 Q20/code
    c.dt      := to_signed(20, 32);     -- 200 ns at 100 MHz (placeholder: set from gate-driver/device data)
    c.off_ia := to_signed(0, 32); c.off_ib := to_signed(0, 32);
    c.off_va := to_signed(0, 32); c.off_vb := to_signed(0, 32);
    c.gain_i := to_signed(768, 32); c.gain_v := to_signed(768, 32); c.gain_vdc := to_signed(768, 32);
    return c;
  end function;
end package body;
