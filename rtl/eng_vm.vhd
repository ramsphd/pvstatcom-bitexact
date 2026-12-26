-- eng_vm.vhd : microcoded scenario engine.  64-bit signed registers, single-issue in-order pipeline F-D-X.
--   Bit-exact with engine/vm.py (the Python interpreter).  Multi-cycle ops (MULR/MULF, ISQRT, UDIV, ROM, CORE, COREI) block X.
--   Register file: 3 identical distributed-RAM copies (read ports A, B, C), one write port.
--   Pinned registers (see vm.py PINNED): 0..6 controller inputs, 7..13 controller outputs, 14..25 controller configuration.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.prog_pkg.all;

package eng_pkg is
  type w32_arr is array (natural range <>) of std_logic_vector(31 downto 0);
  constant OP_LI    : natural := 0;  constant OP_MOV  : natural := 1;  constant OP_ADD  : natural := 2;
  constant OP_SUB   : natural := 3;  constant OP_ADDI : natural := 4;  constant OP_NEG  : natural := 5;
  constant OP_NOT   : natural := 6;  constant OP_SHL  : natural := 7;  constant OP_SRA  : natural := 8;
  constant OP_MASK  : natural := 9;  constant OP_MIN  : natural := 10; constant OP_MAX  : natural := 11;
  constant OP_SLT   : natural := 12; constant OP_SLE  : natural := 13; constant OP_SEL  : natural := 14;
  constant OP_MULR  : natural := 15; constant OP_MULF : natural := 16; constant OP_ISQRT: natural := 17;
  constant OP_UDIV  : natural := 18; constant OP_ROM  : natural := 19; constant OP_AND  : natural := 20;
  constant OP_OR    : natural := 21; constant OP_JMP  : natural := 22; constant OP_JNZ  : natural := 23;
  constant OP_JZ    : natural := 24; constant OP_CORE : natural := 25; constant OP_HALT : natural := 26;
  constant OP_COREI : natural := 27;
end package;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.prog_pkg.all;
use work.eng_pkg.all;

entity eng_vm is
  generic (MUL_LAT : natural := 2);
  port (
    clk, rst      : in  std_logic;
    start         : in  std_logic;                       -- pulse: begin execution at pc 0 (registers keep their loaded values)
    ld_we         : in  std_logic;                       -- register loader (only while not running)
    ld_addr       : in  std_logic_vector(7 downto 0);
    ld_data       : in  std_logic_vector(63 downto 0);
    rd_addr       : in  std_logic_vector(7 downto 0);    -- result read (combinational), valid any time the engine is not running
    rd_data       : out std_logic_vector(63 downto 0);
    done          : out std_logic;
    ovf           : out std_logic;                       -- sticky: multiplier operand/result range, UDIV domain, ROM index
    cycles        : out std_logic_vector(63 downto 0);
    nticks        : out std_logic_vector(31 downto 0);
    -- controller interface
    core_rst      : out std_logic;
    core_trig     : out std_logic;
    core_done     : in  std_logic;
    cfg_o         : out w32_arr(0 to 11);                -- kp kits wl pkp pkits plo phi nom adv theta Id Iq
    ci_o          : out w32_arr(0 to 6);                 -- ia ib va vb vdc idr iqr
    co_i          : in  w32_arr(0 to 6)                  -- id iq vd vq duty_a duty_b duty_c   (sampled in the core_done cycle)
  );
end entity;

architecture rtl of eng_vm is
  type rf_t is array (0 to 255) of std_logic_vector(63 downto 0);
  signal rf_a, rf_b, rf_c : rf_t := (others => (others => '0'));
  attribute ram_style : string;
  attribute ram_style of rf_a : signal is "distributed";
  attribute ram_style of rf_b : signal is "distributed";
  attribute ram_style of rf_c : signal is "distributed";

  signal running, halted : std_logic := '0';
  signal pc : unsigned(11 downto 0) := (others => '0');
  signal d_valid : std_logic := '0';
  signal d_ir : std_logic_vector(99 downto 0) := (others => '0');

  -- X stage registers
  signal x_valid : std_logic := '0';
  signal x_op    : natural range 0 to 31 := 0;
  signal x_dst   : unsigned(7 downto 0) := (others => '0');
  signal x_sh    : unsigned(6 downto 0) := (others => '0');
  signal x_imm   : signed(63 downto 0) := (others => '0');
  signal x_a, x_b, x_c : signed(63 downto 0) := (others => '0');
  signal x_cnt   : unsigned(7 downto 0) := (others => '0');

  signal ra, rb, rc   : std_logic_vector(63 downto 0);
  signal a_addr       : unsigned(7 downto 0);
  signal d_op         : natural range 0 to 31;
  signal d_a_i, d_b_i, d_c_i : unsigned(7 downto 0);
  signal opa, opb, opc : signed(63 downto 0);

  signal alu_res, x_res, u_res : signed(63 downto 0);
  signal x_done, x_we, x_mc, advance, taken : std_logic;

  -- multiplier unit
  type prod_arr is array (0 to MUL_LAT) of signed(92 downto 0);
  signal pp : prod_arr := (others => (others => '0'));
  signal mres : signed(63 downto 0) := (others => '0');
  signal mres_ok : std_logic := '1';
  signal mul_bad : std_logic;

  -- rom unit
  signal rom_q : std_logic_vector(31 downto 0) := (others => '0');

  -- isqrt unit
  signal sq_num, sq_res, sq_bit : unsigned(63 downto 0) := (others => '0');
  -- udiv unit
  signal dv_q : unsigned(63 downto 0) := (others => '0');
  signal dv_r : unsigned(64 downto 0) := (others => '0');
  signal dv_b : unsigned(63 downto 0) := (others => '0');

  -- core sequencer
  type seq_t is (Q_IDLE, Q_RD, Q_TRIG, Q_WAIT, Q_WR, Q_FIN, Q_RST, Q_END);
  signal qs : seq_t := Q_IDLE;
  signal q_cnt : unsigned(4 downto 0) := (others => '0');
  signal q_rd_en, q_wr_en : std_logic := '0';
  signal q_addr : unsigned(7 downto 0) := (others => '0');
  signal q_wdata : std_logic_vector(63 downto 0) := (others => '0');
  signal cfg_r : w32_arr(0 to 11) := (others => (others => '0'));
  signal ci_r  : w32_arr(0 to 6) := (others => (others => '0'));
  signal co_r  : w32_arr(0 to 6) := (others => (others => '0'));
  signal q_done : std_logic := '0';
  signal core_rst_r, core_trig_r : std_logic := '0';
  signal nt : unsigned(31 downto 0) := (others => '0');
  signal cyc : unsigned(63 downto 0) := (others => '0');
  signal ovf_r : std_logic := '0';

  -- register-file write mux
  signal w_en : std_logic;
  signal w_addr : unsigned(7 downto 0);
  signal w_data : std_logic_vector(63 downto 0);

  function fit_s(v : signed; n : natural) return boolean is   -- v fits in n-bit signed
    variable ok : boolean := true;
  begin
    for i in n-1 to v'high loop
      if v(i) /= v(n-1) then ok := false; end if;
    end loop;
    return ok;
  end function;
begin
  d_op  <= to_integer(unsigned(d_ir(99 downto 95)));
  d_a_i <= unsigned(d_ir(86 downto 79));
  d_b_i <= unsigned(d_ir(78 downto 71));
  d_c_i <= unsigned(d_ir(7 downto 0));

  -- port A address: sequencer > external read when idle > decode
  a_addr <= q_addr when (q_rd_en = '1') else
            unsigned(rd_addr) when running = '0' else d_a_i;
  ra <= rf_a(to_integer(a_addr));
  rb <= rf_b(to_integer(d_b_i));
  rc <= rf_c(to_integer(d_c_i));
  rd_data <= ra;

  -- bypass from the X stage result
  opa <= x_res when (x_valid = '1' and x_we = '1' and x_done = '1' and x_dst = d_a_i) else signed(ra);
  opb <= x_res when (x_valid = '1' and x_we = '1' and x_done = '1' and x_dst = d_b_i) else signed(rb);
  opc <= x_res when (x_valid = '1' and x_we = '1' and x_done = '1' and x_dst = d_c_i) else signed(rc);

  x_mc <= '1' when (x_op = OP_MULR or x_op = OP_MULF or x_op = OP_ISQRT or x_op = OP_UDIV or x_op = OP_ROM
                    or x_op = OP_CORE or x_op = OP_COREI) else '0';
  x_we <= '0' when (x_op = OP_JMP or x_op = OP_JNZ or x_op = OP_JZ or x_op = OP_CORE or x_op = OP_COREI or x_op = OP_HALT) else '1';

  -- ALU (single-cycle ops)
  process (all)
    variable sh : integer;
    variable m  : signed(63 downto 0);
  begin
    sh := to_integer(x_sh);
    if sh > 63 then sh := 63; end if;
    m := (others => '0');
    alu_res <= (others => '0');
    case x_op is
      when OP_LI   => alu_res <= x_imm;
      when OP_MOV  => alu_res <= x_a;
      when OP_ADD  => alu_res <= x_a + x_b;
      when OP_SUB  => alu_res <= x_a - x_b;
      when OP_ADDI => alu_res <= x_a + x_imm;
      when OP_NEG  => alu_res <= -x_a;
      when OP_NOT  => alu_res <= not x_a;
      when OP_SHL  => alu_res <= shift_left(x_a, sh);
      when OP_SRA  => alu_res <= shift_right(x_a, sh);
      when OP_MASK =>
        m := shift_left(to_signed(-1, 64), sh);
        alu_res <= x_a and (not m);
      when OP_MIN  => if x_a < x_b then alu_res <= x_a; else alu_res <= x_b; end if;
      when OP_MAX  => if x_a > x_b then alu_res <= x_a; else alu_res <= x_b; end if;
      when OP_SLT  => if x_a < x_b then alu_res <= to_signed(1, 64); end if;
      when OP_SLE  => if x_a <= x_b then alu_res <= to_signed(1, 64); end if;
      when OP_SEL  => if x_c /= 0 then alu_res <= x_a; else alu_res <= x_b; end if;
      when OP_AND  => alu_res <= x_a and x_b;
      when OP_OR   => alu_res <= x_a or x_b;
      when others  => null;
    end case;
  end process;

  -- unit results / completion
  process (all)
  begin
    u_res <= (others => '0');
    x_done <= '0';
    if x_valid = '1' then
      if x_mc = '0' then
        x_done <= '1';
      else
        case x_op is
          when OP_MULR | OP_MULF =>
            u_res <= mres;
            if x_cnt = to_unsigned(MUL_LAT + 2, 8) then x_done <= '1'; end if;
          when OP_ROM =>
            u_res <= resize(signed(rom_q), 64);
            if x_cnt = 1 then x_done <= '1'; end if;
          when OP_ISQRT =>
            u_res <= signed(sq_res);
            if x_cnt = 33 then x_done <= '1'; end if;
          when OP_UDIV =>
            u_res <= signed(dv_q);
            if x_cnt = 65 then x_done <= '1'; end if;
          when OP_CORE | OP_COREI =>
            if q_done = '1' then x_done <= '1'; end if;
          when others => null;
        end case;
      end if;
    end if;
  end process;
  x_res <= alu_res when x_mc = '0' else u_res;

  advance <= '1' when (x_valid = '0' or x_done = '1') else '0';
  taken <= '1' when (x_valid = '1' and x_done = '1' and
                     (x_op = OP_JMP or (x_op = OP_JNZ and x_a /= 0) or (x_op = OP_JZ and x_a = 0))) else '0';

  -- register-file write port
  w_en   <= '1' when (running = '0' and ld_we = '1') else
            '1' when (q_wr_en = '1') else
            '1' when (x_valid = '1' and x_done = '1' and x_we = '1') else '0';
  w_addr <= unsigned(ld_addr) when running = '0' else
            q_addr when q_wr_en = '1' else x_dst;
  w_data <= ld_data when running = '0' else
            q_wdata when q_wr_en = '1' else std_logic_vector(x_res);

  process (clk)
  begin
    if rising_edge(clk) then
      if w_en = '1' then
        rf_a(to_integer(w_addr)) <= w_data;
        rf_b(to_integer(w_addr)) <= w_data;
        rf_c(to_integer(w_addr)) <= w_data;
      end if;
    end if;
  end process;

  -- main pipeline control
  process (clk)
  begin
    if rising_edge(clk) then
      if rst = '1' then
        running <= '0'; halted <= '0'; d_valid <= '0'; x_valid <= '0'; pc <= (others => '0'); x_cnt <= (others => '0');
        ovf_r <= '0'; nt <= (others => '0'); cyc <= (others => '0');
      else
        if running = '0' then
          if start = '1' then
            running <= '1'; halted <= '0'; pc <= (others => '0'); d_valid <= '0'; x_valid <= '0'; x_cnt <= (others => '0');
            ovf_r <= '0'; nt <= (others => '0'); cyc <= (others => '0');
          end if;
        elsif halted = '0' then
          cyc <= cyc + 1;
          if x_valid = '1' and x_mc = '1' and x_done = '0' then x_cnt <= x_cnt + 1; end if;
          if mul_bad = '1' then ovf_r <= '1'; end if;
          if advance = '1' then
            x_cnt <= (others => '0');
            if x_valid = '1' and x_op = OP_CORE then nt <= nt + 1; end if;
            if x_valid = '1' and x_op = OP_HALT then
              halted <= '1'; running <= '0'; x_valid <= '0'; d_valid <= '0';
            elsif taken = '1' then
              pc <= resize(unsigned(x_imm(11 downto 0)), 12);
              d_valid <= '0'; x_valid <= '0';
            else
              x_valid <= d_valid;
              x_op  <= d_op; x_dst <= unsigned(d_ir(94 downto 87)); x_sh <= unsigned(d_ir(70 downto 64));
              x_imm <= signed(d_ir(63 downto 0));
              x_a <= opa; x_b <= opb; x_c <= opc;
              if to_integer(pc) < PROG_LEN then d_ir <= PROG(to_integer(pc)); else d_ir <= (others => '0'); end if;
              d_valid <= '1';
              pc <= pc + 1;
            end if;
          end if;
        end if;
      end if;
    end if;
  end process;
  done <= halted;
  ovf <= ovf_r;
  cycles <= std_logic_vector(cyc);
  nticks <= std_logic_vector(nt);

  -- multiplier: free-running pipeline fed from the X operand registers
  process (clk)
    variable t    : signed(92 downto 0);
    variable rnd  : signed(92 downto 0);
    variable sh   : integer;
  begin
    if rising_edge(clk) then
      pp(0) <= x_a(39 downto 0) * x_b(52 downto 0);
      for i in 1 to MUL_LAT loop
        pp(i) <= pp(i-1);
      end loop;
      sh := to_integer(x_sh);
      rnd := (others => '0');
      if x_op = OP_MULR and sh > 0 then rnd(sh - 1) := '1'; end if;
      t := pp(MUL_LAT) + rnd;
      t := shift_right(t, sh);
      mres <= t(63 downto 0);
      if fit_s(t, 64) then mres_ok <= '1'; else mres_ok <= '0'; end if;
    end if;
  end process;
  mul_bad <= '1' when (x_valid = '1' and (x_op = OP_MULR or x_op = OP_MULF) and x_done = '1' and
                       (not fit_s(x_a, 40) or not fit_s(x_b, 53) or mres_ok = '0')) else '0';

  -- ROM unit
  process (clk)
    variable ix : integer;
  begin
    if rising_edge(clk) then
      ix := to_integer(unsigned(x_a(12 downto 0)));
      if ix > 4096 then ix := 4096; end if;
      rom_q <= SINE(ix);
    end if;
  end process;

  -- ISQRT unit: restoring digit-by-digit, one bit per cycle
  process (clk)
    variable tt : unsigned(63 downto 0);
  begin
    if rising_edge(clk) then
      if x_cnt = 0 then
        if x_a(63) = '1' then sq_num <= (others => '0'); else sq_num <= unsigned(x_a); end if;
        sq_res <= (others => '0');
        sq_bit <= (62 => '1', others => '0');
      else
        tt := sq_res + sq_bit;
        if sq_num >= tt then
          sq_num <= sq_num - tt;
          sq_res <= shift_right(sq_res, 1) + sq_bit;
        else
          sq_res <= shift_right(sq_res, 1);
        end if;
        sq_bit <= shift_right(sq_bit, 2);
      end if;
    end if;
  end process;

  -- UDIV unit: restoring division, one bit per cycle
  process (clk)
    variable r : unsigned(64 downto 0);
  begin
    if rising_edge(clk) then
      if x_cnt = 0 then
        dv_q <= unsigned(x_a); dv_r <= (others => '0'); dv_b <= unsigned(x_b);
      else
        r := dv_r(63 downto 0) & dv_q(63);
        if r >= ('0' & dv_b) then
          r := r - ('0' & dv_b);
          dv_q <= dv_q(62 downto 0) & '1';
        else
          dv_q <= dv_q(62 downto 0) & '0';
        end if;
        dv_r <= r;
      end if;
    end if;
  end process;

  -- controller sequencer (CORE: load inputs, trigger, wait, store outputs;  COREI: load config, reset the core)
  core_rst <= core_rst_r; core_trig <= core_trig_r;
  cfg_o <= cfg_r; ci_o <= ci_r;
  process (clk)
    variable v : signed(63 downto 0);
  begin
    if rising_edge(clk) then
      q_done <= '0'; core_trig_r <= '0';
      case qs is
        when Q_IDLE =>
          q_rd_en <= '0'; q_wr_en <= '0'; core_rst_r <= '0';
          if x_valid = '1' and x_op = OP_CORE and x_cnt = 0 and q_done = '0' then
            qs <= Q_RD; q_cnt <= (others => '0'); q_addr <= (others => '0'); q_rd_en <= '1';
          elsif x_valid = '1' and x_op = OP_COREI and x_cnt = 0 and q_done = '0' then
            qs <= Q_RST; q_cnt <= (others => '0'); q_addr <= to_unsigned(14, 8); q_rd_en <= '1';
          end if;
        when Q_RD =>                                  -- read regs 0..6 (combinational port A) into the input registers
          ci_r(to_integer(q_cnt)) <= ra(31 downto 0);
          if q_cnt = 6 then
            q_rd_en <= '0'; qs <= Q_TRIG;
          else
            q_cnt <= q_cnt + 1; q_addr <= q_addr + 1;
          end if;
        when Q_TRIG =>
          core_trig_r <= '1'; qs <= Q_WAIT;
        when Q_WAIT =>
          if core_done = '1' then
            co_r <= co_i; qs <= Q_WR; q_cnt <= (others => '0'); q_addr <= to_unsigned(7, 8); q_wr_en <= '1';
            v := resize(signed(co_i(0)), 64); q_wdata <= std_logic_vector(v);
          end if;
        when Q_WR =>                                  -- write regs 7..13
          if q_cnt = 6 then
            q_wr_en <= '0'; qs <= Q_END; q_done <= '1';
          else
            q_cnt <= q_cnt + 1; q_addr <= q_addr + 1;
            if q_cnt >= 3 then v := signed(resize(unsigned(co_r(to_integer(q_cnt) + 1)(15 downto 0)), 64));
            else v := resize(signed(co_r(to_integer(q_cnt) + 1)), 64); end if;
            q_wdata <= std_logic_vector(v);
          end if;
        when Q_RST =>                                  -- COREI: read regs 14..25 into cfg, then pulse core_rst
          cfg_r(to_integer(q_cnt)) <= ra(31 downto 0);
          if q_cnt = 11 then
            q_rd_en <= '0'; core_rst_r <= '1'; qs <= Q_FIN; q_cnt <= (others => '0');
          else
            q_cnt <= q_cnt + 1; q_addr <= q_addr + 1;
          end if;
        when Q_FIN =>
          q_cnt <= q_cnt + 1;
          if q_cnt = 5 then core_rst_r <= '0'; end if;
          if q_cnt = 8 then qs <= Q_END; q_done <= '1'; end if;
        when Q_END =>                                 -- X advances this cycle (x_done was high in the q_done cycle)
          qs <= Q_IDLE; q_rd_en <= '0'; q_wr_en <= '0';
      end case;
    end if;
  end process;
end architecture;
