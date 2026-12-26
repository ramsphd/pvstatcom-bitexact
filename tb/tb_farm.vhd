-- tb_farm.vhd : drives lane_kernel exactly like the host would (AXI-Lite register writes, polling), serves its AXI master from a
-- memory model with random wait states, and dumps the result words (17 per tick) as text.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.textio.all;
use ieee.std_logic_textio.all;

entity tb_farm is
  generic (JOBS : string := "sim/j3.words"; OUTF : string := "sim/farm_out.txt"; NJ : natural := 3; LANES : natural := 2);
end entity;

architecture sim of tb_farm is
  type mem_t is array (0 to 262143) of integer;
  type mem_pt is protected
    procedure wr (i : natural; d : integer);
    impure function rd (i : natural) return integer;
  end protected;
  type mem_pt is protected body
    variable m : mem_t := (others => 0);
    procedure wr (i : natural; d : integer) is begin m(i) := d; end procedure;
    impure function rd (i : natural) return integer is begin return m(i); end function;
  end protected body;
  shared variable mem : mem_pt;

  signal clk : std_logic := '0';
  signal rstn : std_logic := '0';
  signal interrupt : std_logic;
  signal awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready : std_logic := '0';
  signal awaddr, araddr : std_logic_vector(11 downto 0) := (others => '0');
  signal wdata, rdata : std_logic_vector(31 downto 0) := (others => '0');
  signal wstrb : std_logic_vector(3 downto 0) := "1111";
  signal rresp, bresp : std_logic_vector(1 downto 0);
  -- master side
  signal m_awvalid, m_awready, m_wvalid, m_wready, m_wlast, m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready, m_rlast : std_logic := '0';
  signal m_awaddr, m_araddr : std_logic_vector(63 downto 0);
  signal m_awlen, m_arlen : std_logic_vector(7 downto 0);
  signal m_awsize, m_arsize, m_awprot, m_arprot : std_logic_vector(2 downto 0);
  signal m_awburst, m_arburst, m_bresp, m_rresp : std_logic_vector(1 downto 0) := "00";
  signal m_awlock, m_arlock : std_logic_vector(0 downto 0);
  signal m_awcache, m_awqos, m_awregion, m_arcache, m_arqos, m_arregion, m_wstrb : std_logic_vector(3 downto 0);
  signal m_wdata, m_rdata : std_logic_vector(31 downto 0) := (others => '0');
  signal finished : boolean := false;
  signal seed_s : natural := 12345;
  constant BASE_HI : std_logic_vector(31 downto 0) := x"00000001";
begin
  clk <= not clk after 2 ns;   -- 250 MHz

  dut : entity work.farm_kernel generic map (L => LANES) port map (
    ap_clk => clk, ap_rst_n => rstn, interrupt => interrupt,
    s_axi_control_awvalid => awvalid, s_axi_control_awready => awready, s_axi_control_awaddr => awaddr,
    s_axi_control_wvalid => wvalid, s_axi_control_wready => wready, s_axi_control_wdata => wdata, s_axi_control_wstrb => wstrb,
    s_axi_control_arvalid => arvalid, s_axi_control_arready => arready, s_axi_control_araddr => araddr,
    s_axi_control_rvalid => rvalid, s_axi_control_rready => rready, s_axi_control_rdata => rdata, s_axi_control_rresp => rresp,
    s_axi_control_bvalid => bvalid, s_axi_control_bready => bready, s_axi_control_bresp => bresp,
    m_axi_gmem_awvalid => m_awvalid, m_axi_gmem_awready => m_awready, m_axi_gmem_awaddr => m_awaddr, m_axi_gmem_awlen => m_awlen,
    m_axi_gmem_awsize => m_awsize, m_axi_gmem_awburst => m_awburst, m_axi_gmem_awlock => m_awlock, m_axi_gmem_awcache => m_awcache,
    m_axi_gmem_awprot => m_awprot, m_axi_gmem_awqos => m_awqos, m_axi_gmem_awregion => m_awregion,
    m_axi_gmem_wvalid => m_wvalid, m_axi_gmem_wready => m_wready, m_axi_gmem_wdata => m_wdata, m_axi_gmem_wstrb => m_wstrb,
    m_axi_gmem_wlast => m_wlast, m_axi_gmem_bvalid => m_bvalid, m_axi_gmem_bready => m_bready, m_axi_gmem_bresp => m_bresp,
    m_axi_gmem_arvalid => m_arvalid, m_axi_gmem_arready => m_arready, m_axi_gmem_araddr => m_araddr, m_axi_gmem_arlen => m_arlen,
    m_axi_gmem_arsize => m_arsize, m_axi_gmem_arburst => m_arburst, m_axi_gmem_arlock => m_arlock, m_axi_gmem_arcache => m_arcache,
    m_axi_gmem_arprot => m_arprot, m_axi_gmem_arqos => m_arqos, m_axi_gmem_arregion => m_arregion,
    m_axi_gmem_rvalid => m_rvalid, m_axi_gmem_rready => m_rready, m_axi_gmem_rdata => m_rdata, m_axi_gmem_rresp => m_rresp,
    m_axi_gmem_rlast => m_rlast);

  ---------------------------------------------------------------- memory model: reads
  rd_p : process
    variable s : natural := 777;
    variable idx : natural;
    procedure waitr (n : natural) is begin for i in 1 to n loop wait until rising_edge(clk); end loop; end procedure;
    impure function rnd (m : natural) return natural is begin s := (s * 75 + 74) mod 65537; return s mod m; end function;
  begin
    m_arready <= '0'; m_rvalid <= '0'; m_rlast <= '0';
    loop
      wait until rising_edge(clk) and m_arvalid = '1';
      waitr(rnd(4));
      m_arready <= '1'; wait until rising_edge(clk);
      assert m_araddr(63 downto 32) = BASE_HI report "read address outside buffer" severity failure;
      assert m_arlen = x"00" and m_arsize = "010" report "unexpected read burst" severity failure;
      idx := to_integer(unsigned(m_araddr(19 downto 2)));
      m_arready <= '0';
      waitr(rnd(6));
      m_rdata <= std_logic_vector(to_signed(mem.rd(idx), 32)); m_rvalid <= '1'; m_rlast <= '1';
      wait until rising_edge(clk) and m_rready = '1';
      m_rvalid <= '0'; m_rlast <= '0';
    end loop;
  end process;

  ---------------------------------------------------------------- memory model: writes
  wr_p : process
    variable s : natural := 4242;
    variable idx : natural := 0;
    variable got_aw, got_w : boolean;
    variable wd : integer := 0;
    procedure waitr (n : natural) is begin for i in 1 to n loop wait until rising_edge(clk); end loop; end procedure;
    impure function rnd (m : natural) return natural is begin s := (s * 75 + 74) mod 65537; return s mod m; end function;
  begin
    m_awready <= '0'; m_wready <= '0'; m_bvalid <= '0';
    loop
      got_aw := false; got_w := false;
      while not (got_aw and got_w) loop
        wait until rising_edge(clk);
        m_awready <= '0'; m_wready <= '0';
        if m_awvalid = '1' and not got_aw and rnd(3) = 0 then m_awready <= '1'; end if;
        if m_wvalid = '1' and not got_w and rnd(3) = 0 then m_wready <= '1'; end if;
        -- a handshake happens at the edge where both valid and ready are high: sample after the edge
        wait for 1 ns;
        if m_awvalid = '1' and m_awready = '1' and not got_aw then
          got_aw := true; assert m_awaddr(63 downto 32) = BASE_HI report "write address outside buffer" severity failure;
          assert m_awlen = x"00" report "unexpected write burst" severity failure;
          idx := to_integer(unsigned(m_awaddr(19 downto 2)));
        end if;
        if m_wvalid = '1' and m_wready = '1' and not got_w then
          got_w := true; wd := to_integer(signed(m_wdata));
        end if;
      end loop;
      mem.wr(idx, wd);
      wait until rising_edge(clk); m_awready <= '0'; m_wready <= '0';
      waitr(rnd(4));
      m_bvalid <= '1'; wait until rising_edge(clk) and m_bready = '1';
      m_bvalid <= '0';
    end loop;
  end process;

  ---------------------------------------------------------------- host: AXI-lite master
  host : process
    file f : text open read_mode is JOBS;
    file g : text open write_mode is OUTF;
    variable l : line;
    variable v : std_logic_vector(31 downto 0);
    variable d : std_logic_vector(31 downto 0);
    variable cyc : natural := 0;
    constant RES_BASE : natural := 16#8000#;       -- word index of the results buffer (byte 0x20000)
    procedure wlite (a : natural; dat : std_logic_vector(31 downto 0)) is
    begin
      wait until rising_edge(clk);
      awaddr <= std_logic_vector(to_unsigned(a, 12)); awvalid <= '1'; wdata <= dat; wvalid <= '1'; bready <= '1';
      loop wait until rising_edge(clk); exit when awready = '1'; end loop;
      awvalid <= '0'; wvalid <= '0';
      loop wait until rising_edge(clk); exit when bvalid = '1'; end loop;
      wait until rising_edge(clk); bready <= '0';
    end procedure;
    procedure rlite (a : natural; dat : out std_logic_vector(31 downto 0)) is
    begin
      wait until rising_edge(clk);
      araddr <= std_logic_vector(to_unsigned(a, 12)); arvalid <= '1'; rready <= '1';
      loop wait until rising_edge(clk); exit when arready = '1'; end loop;
      arvalid <= '0';
      loop wait until rising_edge(clk); exit when rvalid = '1'; end loop;
      dat := rdata;
      wait until rising_edge(clk); rready <= '0';
    end procedure;
  begin
    for k in 0 to NJ * 256 - 1 loop
      readline(f, l); hread(l, v); mem.wr(k, to_integer(signed(v)));
    end loop;
    rstn <= '0'; for i in 1 to 20 loop wait until rising_edge(clk); end loop; rstn <= '1';
    for i in 1 to 10 loop wait until rising_edge(clk); end loop;
    wlite(16#10#, x"00000000"); wlite(16#14#, x"00000001");
    wlite(16#1C#, x"00020000"); wlite(16#20#, x"00000001");
    wlite(16#28#, std_logic_vector(to_unsigned(NJ, 32)));
    wlite(16#00#, x"00000001");
    cyc := 0;
    loop
      for i in 1 to 2000 loop wait until rising_edge(clk); end loop;
      rlite(0, d); cyc := cyc + 1;
      exit when d(1) = '1';
      assert cyc < 2000000 report "timeout waiting for done" severity failure;
    end loop;
    report "done after " & integer'image(cyc) & " polls";
    for k in 0 to NJ - 1 loop
      write(l, mem.rd(RES_BASE + k * 20));
      for j in 1 to 19 loop write(l, string'(" ")); write(l, mem.rd(RES_BASE + k * 20 + j)); end loop;
      writeline(g, l);
    end loop;
    finished <= true;
    report "tb_farm finished";
    std.env.stop;
  end process;
end architecture;
