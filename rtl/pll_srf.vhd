-- pll_srf.vhd : SRF-PLL controller step (one update per control tick)
--   mag = |v_dq| ; freeze with hysteresis (lo/hi) ; vqn = vq/mag ; Ip += Ki*Ts*vqn ; dw = Kp*vqn + Ip
--   dw is the relative frequency deviation (Q20, fraction of nominal). While frozen: Ip = 0, dw = 0 (free-run at nominal).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.pvs_pkg.all;

entity pll_srf is
  port (
    clk, rst, start : in  std_logic;
    vd, vq          : in  fx_t;
    kp, kits, lo, hi: in  fx_t;
    done            : out std_logic;
    dw              : out fx_t;
    frozen          : out std_logic
  );
end entity;

architecture rtl of pll_srf is
  type st_t is (S_IDLE, S_SQR, S_SUM, S_SQW, S_DEC, S_DVW, S_M, S_OUT);
  signal st : st_t := S_IDLE;
  signal r_vd, r_vq, r_kp, r_kits, r_lo, r_hi : fx_t := (others => '0');
  signal sd, sq : signed(63 downto 0) := (others => '0');
  signal sq_start, sq_done, dv_start, dv_done : std_logic := '0';
  signal sq_root : unsigned(31 downto 0);
  signal dv_quo  : unsigned(47 downto 0);
  signal dv_num  : unsigned(47 downto 0) := (others => '0');
  signal dv_den  : unsigned(31 downto 0) := (others => '0');
  signal sq_x    : unsigned(63 downto 0) := (others => '0');
  signal mag     : unsigned(31 downto 0) := (others => '0');
  signal vqn     : signed(63 downto 0) := (others => '0');
  signal Ip      : signed(63 downto 0) := (others => '0');
  signal fz      : std_logic := '0';
  signal pi_i, pk_p : signed(63 downto 0) := (others => '0');
  signal dw_r    : fx_t := (others => '0');
  signal done_r  : std_logic := '0';
begin
  u_sq : entity work.fx_isqrt port map (clk => clk, rst => rst, start => sq_start, x => sq_x,
                                        busy => open, done => sq_done, root => sq_root);
  u_dv : entity work.fx_div generic map (NB => 48)
         port map (clk => clk, rst => rst, start => dv_start, num => dv_num, den => dv_den,
                   busy => open, done => dv_done, quo => dv_quo);
  dw <= dw_r;
  frozen <= fz;
  done <= done_r;

  process (clk)
    variable av : unsigned(47 downto 0);
    variable t  : signed(63 downto 0);
  begin
    if rising_edge(clk) then
      sq_start <= '0'; dv_start <= '0'; done_r <= '0';
      if rst = '1' then
        st <= S_IDLE; Ip <= (others => '0'); fz <= '0'; dw_r <= (others => '0');
      else
        case st is
          when S_IDLE =>
            if start = '1' then
              r_vd <= vd; r_vq <= vq; r_kp <= kp; r_kits <= kits; r_lo <= lo; r_hi <= hi;
              st <= S_SQR;
            end if;
          when S_SQR =>
            sd <= r_vd * r_vd;
            sq <= r_vq * r_vq;
            st <= S_SUM;
          when S_SUM =>
            sq_x <= unsigned(sd + sq);
            sq_start <= '1';
            st <= S_SQW;
          when S_SQW =>
            if sq_done = '1' then
              if sq_root = 0 then mag <= to_unsigned(1, 32); else mag <= sq_root; end if;
              st <= S_DEC;
            end if;
          when S_DEC =>
            -- hysteresis on |v| (compare the un-clamped root, as in the model; mag>=1 differs only at |v|=0 < lo)
            if fz = '1' then
              if signed(mag) > r_hi then fz <= '0'; end if;
            elsif signed(mag) < r_lo then
              fz <= '1';
            end if;
            st <= S_DVW;  -- decision of next state taken below using the updated flag one clock later
            dv_num <= shift_left(resize(unsigned(abs(r_vq)), 48), F);
            dv_den <= mag;
            dv_start <= '1';
          when S_DVW =>
            if fz = '1' then
              Ip <= (others => '0');
              dw_r <= (others => '0');
              done_r <= '1';
              st <= S_IDLE;
            elsif dv_done = '1' then
              if r_vq >= 0 then vqn <= signed(resize(dv_quo, 64));
              else vqn <= -signed(resize(dv_quo, 64)); end if;
              st <= S_M;
            end if;
          when S_M =>
            pi_i <= shift_right(r_kits * vqn(31 downto 0), F);
            pk_p <= shift_right(r_kp * vqn(31 downto 0), F);
            st <= S_OUT;
          when S_OUT =>
            Ip <= Ip + pi_i;
            dw_r <= resize(pk_p + Ip + pi_i, 32);
            done_r <= '1';
            st <= S_IDLE;
        end case;
      end if;
    end if;
  end process;
end architecture;
