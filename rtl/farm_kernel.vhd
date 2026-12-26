-- farm_kernel.vhd : L engine lanes (microcoded plant/supervisor/monitors + bit-exact controller core) behind one job controller.
--   s_axi_control : AXI4-Lite, ap_ctrl_hs.  0x00 CTRL (bit0 start, bit1 done (clear on read), bit2 idle, bit3 ready)
--                   0x04 GIE 0x08 IER 0x0C ISR   0x10/0x14 jobs pointer   0x1C/0x20 results pointer   0x28 n_jobs
--   m_axi_gmem    : AXI4 master, 32-bit, single-beat (bandwidth need is about 1 MB/s for 100 lanes).
--   jobs buffer   : per scenario 256 words: word0 = n entries (<=85); then entries (reg index, value lo, value hi).
--   results buffer: per scenario 20 words: 8 result registers x (lo,hi), engine cycles (lo,hi), ovf, ticks (CORE count).
--   The controller hands scenarios to free lanes in order of availability (dynamic queue); a lane's register file is zero-filled,
--   loaded with the entries, started, and drained when its engine halts.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.eng_pkg.all;
use work.prog_pkg.all;

entity farm_kernel is
  generic (L : natural := 24; MUL_LAT : natural := 2);
  port (
    ap_clk, ap_rst_n : in std_logic;
    interrupt        : out std_logic;
    s_axi_control_awvalid : in  std_logic;
    s_axi_control_awready : out std_logic;
    s_axi_control_awaddr  : in  std_logic_vector(11 downto 0);
    s_axi_control_wvalid  : in  std_logic;
    s_axi_control_wready  : out std_logic;
    s_axi_control_wdata   : in  std_logic_vector(31 downto 0);
    s_axi_control_wstrb   : in  std_logic_vector(3 downto 0);
    s_axi_control_arvalid : in  std_logic;
    s_axi_control_arready : out std_logic;
    s_axi_control_araddr  : in  std_logic_vector(11 downto 0);
    s_axi_control_rvalid  : out std_logic;
    s_axi_control_rready  : in  std_logic;
    s_axi_control_rdata   : out std_logic_vector(31 downto 0);
    s_axi_control_rresp   : out std_logic_vector(1 downto 0);
    s_axi_control_bvalid  : out std_logic;
    s_axi_control_bready  : in  std_logic;
    s_axi_control_bresp   : out std_logic_vector(1 downto 0);
    m_axi_gmem_awvalid : out std_logic;
    m_axi_gmem_awready : in  std_logic;
    m_axi_gmem_awaddr  : out std_logic_vector(63 downto 0);
    m_axi_gmem_awlen   : out std_logic_vector(7 downto 0);
    m_axi_gmem_awsize  : out std_logic_vector(2 downto 0);
    m_axi_gmem_awburst : out std_logic_vector(1 downto 0);
    m_axi_gmem_awlock  : out std_logic_vector(0 downto 0);
    m_axi_gmem_awcache : out std_logic_vector(3 downto 0);
    m_axi_gmem_awprot  : out std_logic_vector(2 downto 0);
    m_axi_gmem_awqos   : out std_logic_vector(3 downto 0);
    m_axi_gmem_awregion: out std_logic_vector(3 downto 0);
    m_axi_gmem_wvalid  : out std_logic;
    m_axi_gmem_wready  : in  std_logic;
    m_axi_gmem_wdata   : out std_logic_vector(31 downto 0);
    m_axi_gmem_wstrb   : out std_logic_vector(3 downto 0);
    m_axi_gmem_wlast   : out std_logic;
    m_axi_gmem_bvalid  : in  std_logic;
    m_axi_gmem_bready  : out std_logic;
    m_axi_gmem_bresp   : in  std_logic_vector(1 downto 0);
    m_axi_gmem_arvalid : out std_logic;
    m_axi_gmem_arready : in  std_logic;
    m_axi_gmem_araddr  : out std_logic_vector(63 downto 0);
    m_axi_gmem_arlen   : out std_logic_vector(7 downto 0);
    m_axi_gmem_arsize  : out std_logic_vector(2 downto 0);
    m_axi_gmem_arburst : out std_logic_vector(1 downto 0);
    m_axi_gmem_arlock  : out std_logic_vector(0 downto 0);
    m_axi_gmem_arcache : out std_logic_vector(3 downto 0);
    m_axi_gmem_arprot  : out std_logic_vector(2 downto 0);
    m_axi_gmem_arqos   : out std_logic_vector(3 downto 0);
    m_axi_gmem_arregion: out std_logic_vector(3 downto 0);
    m_axi_gmem_rvalid  : in  std_logic;
    m_axi_gmem_rready  : out std_logic;
    m_axi_gmem_rdata   : in  std_logic_vector(31 downto 0);
    m_axi_gmem_rresp   : in  std_logic_vector(1 downto 0);
    m_axi_gmem_rlast   : in  std_logic
  );
end entity;
architecture rtl of farm_kernel is
  type st_t is (S_IDLE, S_SCAN, S_ZF, S_H_REQ, S_H_WAIT, S_E_REQ, S_E_WAIT, S_LDW, S_START, S_START2, S_DR_SET, S_DR_WAIT, S_DR_CAP, S_W_REQ, S_W_WAIT, S_FIN);
  signal st : st_t := S_IDLE;
  signal start_r, done_r, ready_r, gie, ier0, isr0 : std_logic := '0';
  signal jobs_lo, jobs_hi, res_lo, res_hi, nj_r : std_logic_vector(31 downto 0) := (others => '0');
  signal awready_r, wready_r, bvalid_r, arready_r, rvalid_r, aw_got, w_got : std_logic := '0';
  signal waddr, raddr : std_logic_vector(11 downto 0) := (others => '0');
  signal wdat, rdata_r : std_logic_vector(31 downto 0) := (others => '0');
  signal wstb : std_logic_vector(3 downto 0) := (others => '0');
  -- master sub-FSM
  type mst_t is (M_IDLE, M_AR, M_R, M_AW, M_B);
  signal mst : mst_t := M_IDLE;
  signal req_rd, req_wr, m_done : std_logic := '0';
  signal req_addr : unsigned(63 downto 0) := (others => '0');
  signal req_wdata, m_rdat : std_logic_vector(31 downto 0) := (others => '0');
  signal awvalid_r, wvalid_r, bready_r, arvalid_r, rready_r, aw_acc, w_acc : std_logic := '0';
  signal maddr : unsigned(63 downto 0) := (others => '0');
  signal mdata : std_logic_vector(31 downto 0) := (others => '0');
  -- lanes
  type slv64_arr is array (0 to L-1) of std_logic_vector(63 downto 0);
  type slv32_arr is array (0 to L-1) of std_logic_vector(31 downto 0);
  signal ld_we_c, start_c : std_logic := '0';
  signal ld_addr : std_logic_vector(7 downto 0) := (others => '0');
  signal ld_data : std_logic_vector(63 downto 0) := (others => '0');
  signal rd_addr : std_logic_vector(7 downto 0) := (others => '0');
  signal ld_we_v, start_v, done_v, ovf_v : std_logic_vector(0 to L-1);
  signal rd_data_v, rd_r, cyc_v : slv64_arr;
  signal nt_v : slv32_arr;
  signal rdmux_r : std_logic_vector(63 downto 0) := (others => '0');
  signal cyc_r : std_logic_vector(63 downto 0) := (others => '0');
  signal ovf_c : std_logic := '0';
  signal nt_c : std_logic_vector(31 downto 0) := (others => '0');
  signal li : natural range 0 to L-1 := 0;
  signal lrun : std_logic_vector(0 to L-1) := (others => '0');
  signal jid : slv32_arr := (others => (others => '0'));
  signal next_job, completed, n_jobs : unsigned(31 downto 0) := (others => '0');
  signal jobs_p, res_p : unsigned(63 downto 0) := (others => '0');
  signal zc : unsigned(8 downto 0) := (others => '0');
  signal widx, ecnt, nent : unsigned(31 downto 0) := (others => '0');
  signal ecol : natural range 0 to 2 := 0;
  signal e_idx : std_logic_vector(31 downto 0) := (others => '0');
  signal e_lo : std_logic_vector(31 downto 0) := (others => '0');
  signal rsel : natural range 0 to 8 := 0;
  signal wcnt : natural range 0 to 20 := 0;
  signal wcnt_n : natural range 0 to 20 := 0;
  signal dwait : natural range 0 to 7 := 0;
  type res_arr is array (0 to 7) of std_logic_vector(63 downto 0);
  signal resv : res_arr := (others => (others => '0'));
  signal rst_i, idle_b : std_logic;
  signal cur_jid : unsigned(31 downto 0);
begin
  rst_i <= not ap_rst_n;
  idle_b <= '1' when (st = S_IDLE and start_r = '0') else '0';

  gl : for i in 0 to L-1 generate
    ld_we_v(i) <= ld_we_c when li = i else '0';
    start_v(i) <= start_c when li = i else '0';
    u : entity work.lane_eng generic map (MUL_LAT => MUL_LAT) port map (
      clk => ap_clk, rst => rst_i, start => start_v(i), ld_we => ld_we_v(i), ld_addr => ld_addr, ld_data => ld_data,
      rd_addr => rd_addr, rd_data => rd_data_v(i), done => done_v(i), ovf => ovf_v(i), cycles => cyc_v(i), nticks => nt_v(i));
    process (ap_clk) begin
      if rising_edge(ap_clk) then rd_r(i) <= rd_data_v(i); end if;
    end process;
  end generate;

  cur_jid <= unsigned(jid(li));

  s_axi_control_awready <= awready_r; s_axi_control_wready <= wready_r;
  s_axi_control_bvalid <= bvalid_r; s_axi_control_bresp <= "00";
  s_axi_control_arready <= arready_r; s_axi_control_rvalid <= rvalid_r;
  s_axi_control_rdata <= rdata_r; s_axi_control_rresp <= "00";
  interrupt <= gie and (ier0 and isr0);
  m_axi_gmem_awvalid <= awvalid_r; m_axi_gmem_awaddr <= std_logic_vector(maddr);
  m_axi_gmem_awlen <= x"00"; m_axi_gmem_awsize <= "010"; m_axi_gmem_awburst <= "01"; m_axi_gmem_awlock <= "0";
  m_axi_gmem_awcache <= "0011"; m_axi_gmem_awprot <= "000"; m_axi_gmem_awqos <= x"0"; m_axi_gmem_awregion <= x"0";
  m_axi_gmem_wvalid <= wvalid_r; m_axi_gmem_wdata <= mdata; m_axi_gmem_wstrb <= "1111"; m_axi_gmem_wlast <= '1';
  m_axi_gmem_bready <= bready_r;
  m_axi_gmem_arvalid <= arvalid_r; m_axi_gmem_araddr <= std_logic_vector(maddr);
  m_axi_gmem_arlen <= x"00"; m_axi_gmem_arsize <= "010"; m_axi_gmem_arburst <= "01"; m_axi_gmem_arlock <= "0";
  m_axi_gmem_arcache <= "0011"; m_axi_gmem_arprot <= "000"; m_axi_gmem_arqos <= x"0"; m_axi_gmem_arregion <= x"0";
  m_axi_gmem_rready <= rready_r;

  process (ap_clk)
    variable v64 : unsigned(63 downto 0);
    variable wv  : std_logic_vector(31 downto 0);
  begin
    if rising_edge(ap_clk) then
      m_done <= '0';
      if rst_i = '1' then
        st <= S_IDLE; mst <= M_IDLE;
        start_r <= '0'; done_r <= '0'; ready_r <= '0'; gie <= '0'; ier0 <= '0'; isr0 <= '0';
        awready_r <= '0'; wready_r <= '0'; bvalid_r <= '0'; arready_r <= '0'; rvalid_r <= '0'; aw_got <= '0'; w_got <= '0';
        awvalid_r <= '0'; wvalid_r <= '0'; bready_r <= '0'; arvalid_r <= '0'; rready_r <= '0';
        req_rd <= '0'; req_wr <= '0'; ld_we_c <= '0'; start_c <= '0'; lrun <= (others => '0');
      else
        ------------------------------------------------ AXI-lite slave
        awready_r <= '0'; wready_r <= '0'; arready_r <= '0';
        if s_axi_control_awvalid = '1' and awready_r = '0' and aw_got = '0' then
          awready_r <= '1'; aw_got <= '1'; waddr <= s_axi_control_awaddr;
        end if;
        if s_axi_control_wvalid = '1' and wready_r = '0' and w_got = '0' then
          wready_r <= '1'; w_got <= '1'; wdat <= s_axi_control_wdata; wstb <= s_axi_control_wstrb;
        end if;
        if aw_got = '1' and w_got = '1' and bvalid_r = '0' and awready_r = '0' and wready_r = '0' then
          bvalid_r <= '1'; aw_got <= '0'; w_got <= '0';
          case to_integer(unsigned(waddr(5 downto 2))) is
            when 0 => if wstb(0) = '1' and wdat(0) = '1' then start_r <= '1'; end if;
            when 1 => gie <= wdat(0);
            when 2 => ier0 <= wdat(0);
            when 3 => if wdat(0) = '1' then isr0 <= not isr0; end if;
            when 4 => jobs_lo <= wdat;
            when 5 => jobs_hi <= wdat;
            when 7 => res_lo <= wdat;
            when 8 => res_hi <= wdat;
            when 10 => nj_r <= wdat;
            when others => null;
          end case;
        end if;
        if bvalid_r = '1' and s_axi_control_bready = '1' then bvalid_r <= '0'; end if;
        if arready_r = '1' then
          rvalid_r <= '1';
          case to_integer(unsigned(raddr(5 downto 2))) is
            when 0 => rdata_r <= (31 downto 4 => '0') & ready_r & idle_b & done_r & start_r;
                      done_r <= '0'; ready_r <= '0';
            when 1 => rdata_r <= (31 downto 1 => '0') & gie;
            when 2 => rdata_r <= (31 downto 1 => '0') & ier0;
            when 3 => rdata_r <= (31 downto 1 => '0') & isr0;
            when 4 => rdata_r <= jobs_lo;
            when 5 => rdata_r <= jobs_hi;
            when 7 => rdata_r <= res_lo;
            when 8 => rdata_r <= res_hi;
            when 10 => rdata_r <= nj_r;
            when 11 => rdata_r <= std_logic_vector(completed);
            when others => rdata_r <= (others => '0');
          end case;
        elsif s_axi_control_arvalid = '1' and rvalid_r = '0' then
          arready_r <= '1'; raddr <= s_axi_control_araddr;
        end if;
        if rvalid_r = '1' and s_axi_control_rready = '1' then rvalid_r <= '0'; end if;

        ------------------------------------------------ AXI master sub-FSM (single beat, 32 bit)
        case mst is
          when M_IDLE =>
            if req_rd = '1' then maddr <= req_addr; arvalid_r <= '1'; mst <= M_AR;
            elsif req_wr = '1' then maddr <= req_addr; mdata <= req_wdata; awvalid_r <= '1'; wvalid_r <= '1'; aw_acc <= '0'; w_acc <= '0'; mst <= M_AW; end if;
          when M_AR =>
            if m_axi_gmem_arready = '1' then arvalid_r <= '0'; rready_r <= '1'; mst <= M_R; end if;
          when M_R =>
            if m_axi_gmem_rvalid = '1' then rready_r <= '0'; m_rdat <= m_axi_gmem_rdata; m_done <= '1'; mst <= M_IDLE; end if;
          when M_AW =>
            if awvalid_r = '1' and m_axi_gmem_awready = '1' then awvalid_r <= '0'; aw_acc <= '1'; end if;
            if wvalid_r = '1' and m_axi_gmem_wready = '1' then wvalid_r <= '0'; w_acc <= '1'; end if;
            if (aw_acc = '1' or (awvalid_r = '1' and m_axi_gmem_awready = '1')) and
               (w_acc = '1' or (wvalid_r = '1' and m_axi_gmem_wready = '1')) then
              bready_r <= '1'; mst <= M_B;
            end if;
          when M_B =>
            if m_axi_gmem_bvalid = '1' then bready_r <= '0'; m_done <= '1'; mst <= M_IDLE; end if;
        end case;

        ------------------------------------------------ job controller
        req_rd <= '0'; req_wr <= '0'; ld_we_c <= '0'; start_c <= '0';
        rdmux_r <= rd_r(li);
        case st is
          when S_IDLE =>
            if start_r = '1' then
              start_r <= '0'; ready_r <= '1';
              jobs_p <= unsigned(jobs_hi) & unsigned(jobs_lo); res_p <= unsigned(res_hi) & unsigned(res_lo);
              n_jobs <= unsigned(nj_r); next_job <= (others => '0'); completed <= (others => '0');
              lrun <= (others => '0'); li <= 0; st <= S_SCAN;
            end if;
          when S_SCAN =>
            if completed = n_jobs then
              done_r <= '1'; isr0 <= '1'; st <= S_IDLE;
            elsif lrun(li) = '1' then
              if done_v(li) = '1' then rsel <= 0; dwait <= 0; st <= S_DR_SET;
              else li <= (li + 1) mod L; end if;
            elsif next_job < n_jobs then
              jid(li) <= std_logic_vector(next_job); next_job <= next_job + 1; zc <= (others => '0'); st <= S_ZF;
            else
              li <= (li + 1) mod L;
            end if;
          when S_ZF =>                                     -- zero the register file of lane li
            ld_we_c <= '1'; ld_addr <= std_logic_vector(zc(7 downto 0)); ld_data <= (others => '0');
            zc <= zc + 1;
            if zc = 255 then st <= S_H_REQ; end if;
          when S_H_REQ =>
            req_rd <= '1'; req_addr <= jobs_p + shift_left(resize(cur_jid, 64), 10); st <= S_H_WAIT;
          when S_H_WAIT =>
            if m_done = '1' then
              nent <= unsigned(m_rdat); ecnt <= (others => '0'); widx <= to_unsigned(1, 32); ecol <= 0;
              if unsigned(m_rdat) = 0 then st <= S_START; else st <= S_E_REQ; end if;
            end if;
          when S_E_REQ =>
            req_rd <= '1'; req_addr <= jobs_p + shift_left(resize(cur_jid, 64), 10) + shift_left(resize(widx, 64), 2); st <= S_E_WAIT;
          when S_E_WAIT =>
            if m_done = '1' then
              widx <= widx + 1;
              case ecol is
                when 0 => e_idx <= m_rdat; ecol <= 1; st <= S_E_REQ;
                when 1 => e_lo <= m_rdat; ecol <= 2; st <= S_E_REQ;
                when others =>
                  ld_addr <= e_idx(7 downto 0); ld_data <= m_rdat & e_lo; ld_we_c <= '1'; ecol <= 0; ecnt <= ecnt + 1;
                  if ecnt + 1 = nent then st <= S_START; else st <= S_E_REQ; end if;
              end case;
            end if;
          when S_LDW => null;
          when S_START =>
            start_c <= '1'; lrun(li) <= '1'; st <= S_START2;
          when S_START2 =>                                    -- let the engine leave 'halted' before the scan looks at this lane again
            li <= (li + 1) mod L; st <= S_SCAN;
          when S_DR_SET =>                                  -- result register rsel of lane li
            rd_addr <= std_logic_vector(to_unsigned(RES_REGS(rsel), 8)); dwait <= 0; st <= S_DR_WAIT;
          when S_DR_WAIT =>
            if dwait = 5 then st <= S_DR_CAP; else dwait <= dwait + 1; end if;
          when S_DR_CAP =>
            resv(rsel) <= rdmux_r;
            if rsel = 7 then
              cyc_r <= cyc_v(li); ovf_c <= ovf_v(li); nt_c <= nt_v(li); wcnt <= 0; st <= S_W_REQ;
            else rsel <= rsel + 1; st <= S_DR_SET; end if;
          when S_W_REQ =>
            case wcnt is
              when 0 | 2 | 4 | 6 | 8 | 10 | 12 | 14 => wv := resv(wcnt / 2)(31 downto 0);
              when 1 | 3 | 5 | 7 | 9 | 11 | 13 | 15 => wv := resv(wcnt / 2)(63 downto 32);
              when 16 => wv := cyc_r(31 downto 0);
              when 17 => wv := cyc_r(63 downto 32);
              when 18 => wv := (31 downto 1 => '0') & ovf_c;
              when others => wv := nt_c;
            end case;
            v64 := res_p + shift_left(resize(cur_jid, 64), 6) + shift_left(resize(cur_jid, 64), 4) + to_unsigned(wcnt * 4, 64);
            req_wr <= '1'; req_addr <= v64; req_wdata <= wv; st <= S_W_WAIT;
          when S_W_WAIT =>
            if m_done = '1' then
              if wcnt = 19 then st <= S_FIN; else wcnt <= wcnt + 1; st <= S_W_REQ; end if;
            end if;
          when S_FIN =>
            lrun(li) <= '0'; completed <= completed + 1; li <= (li + 1) mod L; st <= S_SCAN;
        end case;
      end if;
    end if;
  end process;
end architecture;
