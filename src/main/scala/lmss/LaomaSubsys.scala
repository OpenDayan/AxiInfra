package lmss

import chisel3._
import chisel3.experimental.noPrefix
import lmss.axi._
import lmss.mem.MemoryBank
import lmss.param.LmssParamsKey
import org.chipsalliance.cde.config.Parameters
import org.chipsalliance.diplomacy.lazymodule.LazyModule
import lmss.param.PortParams

class LaomaXbar(mstParams:Seq[AxiParams], slvMatchers:Seq[UInt => Bool], memParams: Seq[PortParams], connMatrix: Seq[Seq[Boolean]] = Nil) extends BaseAxiXbar(mstParams, memParams, connMatrix) {
  override val slvMatchersSeq = slvMatchers
  require(slvMatchersSeq.size == memParams.size)
  initialize()
}

class LaomaSubsys(implicit p:Parameters) extends RawModule with ImplicitClock with ImplicitReset {
  private val lmssP = p(LmssParamsKey)
  val clock = IO(Input(Clock()))
  val reset = IO(Input(AsyncReset()))

  override val implicitClock = clock
  override val implicitReset = reset
  require(lmssP.slvp.nonEmpty, "slave ports should not be empty!")
  require((lmssP.mstp ++ lmssP.memp).nonEmpty, "master and memory ports should not be empty!")

  val slvs = for((sp, i) <- lmssP.slvp.zipWithIndex) yield noPrefix {
    val sfx = if(sp.name != "") sp.name else s"$i"   // 端口名后缀，有名字用名字否则用序号
    val s_axi = IO(Flipped(new ExtAxiBundle(sp.axip))) // 外部 AXI 接口 IO，Flipped 表示 master 方向输入
    val s_clk = sp.async.map(_ => IO(Input(Clock())))  // 异步端口才创建独立时钟 IO，否则 None
    val s_rst = sp.async.map(_ => IO(Input(AsyncReset()))) // 同上，独立复位 IO
    val adpt = Module(new AxiInPortAdapter(sp))         // 输入适配器，处理 CDC 和位宽转换
    adpt.s_clk := s_clk.getOrElse(clock) // 输入侧时钟：有独立时钟用独立的，否则用全局 clock
    adpt.s_rst := s_rst.getOrElse(reset)
    adpt.m_clk := clock  // 输出侧固定用全局时钟，xbar 统一时钟域
    adpt.m_rst := reset
    adpt.s_axi <> s_axi  // 外部 IO 连到适配器输入
    s_axi.suggestName(s"s_axi_$sfx")               // 给 Verilog 端口命名，如 s_axi_pc_0
    s_clk.foreach(_.suggestName(s"s_aclk_$sfx"))   // Option 有值才执行命名
    s_rst.foreach(_.suggestName(s"s_arst_$sfx"))
    (adpt.m_axi, s_axi, s_clk, s_rst)  // 返回元组，_._1 取 m_axi 传给 xbar 上游
  }

  private val xbar = Module(new LaomaXbar(slvs.map(_._1.params), (lmssP.mstp ++ lmssP.memp).map(_.addr.test), (lmssP.mstp ++ lmssP.memp), lmssP.connMatrix))
  xbar.io.upstream.zip(slvs.map(_._1)).foreach({ case(a, b) => a <> b })

  private val mstPs = xbar.io.downstream.take(lmssP.mstp.size)
  private val memPs =  xbar.io.downstream.drop(lmssP.mstp.size)

  private val mems = for(((pp, mp), i) <- lmssP.memp.zip(memPs).zipWithIndex) yield noPrefix {
    val sfx = if(pp.name != "") pp.name else s"$i"
    val mem_axi = IO(new ExtAxiBundle(mp.params))
    mem_axi.suggestName(s"mem_$sfx")
    mp <> mem_axi
  }

  val msts = for(((pp, a), i) <- lmssP.mstp.zip(mstPs).zipWithIndex) yield noPrefix {
    val sfx = if(pp.name != "") pp.name else s"$i"
    val adpt = Module(new AxiOutPortAdapter(a.params, pp))
    val m_axi = IO(new ExtAxiBundle(adpt.m_axi.params))
    val m_clk = pp.async.map(_ => IO(Input(Clock())))
    val m_rst = pp.async.map(_ => IO(Input(AsyncReset())))
    adpt.s_clk := clock
    adpt.s_rst := reset
    adpt.m_clk := m_clk.getOrElse(clock)
    adpt.m_rst := m_rst.getOrElse(reset)
    adpt.s_axi <> a
    m_axi <> adpt.m_axi
    m_axi.suggestName(s"m_axi_$sfx")
    m_clk.foreach(_.suggestName(s"m_aclk_$sfx"))
    m_rst.foreach(_.suggestName(s"m_arst_$sfx"))
    (m_axi, m_clk, m_rst)
  }
}
