package lmss

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.{AsyncBundle, AsyncQueueParams}

package object axi {
  case class AxiParams(
    addrBits: Int = 48,   // 地址总线宽度，对应 AWADDR(AW通道) / ARADDR(AR通道)
    idBits: Int = 12,     // 事务ID宽度，对应 AWID/ARID(AW/AR通道发出) / BID(B通道返回) / RID(R通道返回)；Xbar中高位存master编号
    userBits: Int = 0,    // 用户自定义扩展信号宽度，默认0表示不用；五个通道均有对应USER信号，Xbar透传
    dataBits: Int = 256,  // 数据总线宽度，对应 WDATA(W通道) / RDATA(R通道)
    attr: String = "",    // 非AXI协议字段，Chisel代码给这组参数贴的标签，用于调试和RTL命名
    lenBits: Int = 8,     // burst长度字段宽度，对应 AWLEN/ARLEN(AW/AR通道)；实际传输拍数 = 值+1，8位最多256拍
    sizeBits: Int = 3,    // 每拍有效字节数编码宽度，对应 AWSIZE/ARSIZE(AW/AR通道)；实际字节数 = 2^值（0→1B, 5→32B）
    burstBits: Int = 2,   // burst类型字段宽度，对应 AWBURST/ARBURST(AW/AR通道)；00=FIXED 01=INCR 10=WRAP，Xbar透传
    cacheBits: Int = 4,   // 缓存属性字段宽度，对应 AWCACHE/ARCACHE(AW/AR通道)；描述事务是否可缓存/缓冲，Xbar透传
    lockBits: Int = 1,    // 原子操作标志宽度，对应 AWLOCK/ARLOCK(AW/AR通道)；1=独占访问（用于mutex/LR-SC），Xbar透传
    qosBits: Int = 4,     // 服务质量优先级宽度，对应 AWQOS/ARQOS(AW/AR通道)；0-15值越大优先级越高，Xbar透传
    regionBits: Int = 4,  // 地址区域标识宽度，对应 AWREGION/ARREGION(AW/AR通道)；同一地址空间划分最多16个逻辑区域，Xbar透传
    lastBits: Int = 1,    // burst结束标志宽度，对应 WLAST(W通道) / RLAST(R通道)；为1表示当前拍是burst最后一拍；0=AXI-Lite无此信号
    atomicBits: Int = 6   // AXI5新增：原子操作类型字段宽度，对应 AWATOP(AW通道)；6位编码原子操作类型，Xbar透传
  )

  def AxiSlvParamsCalc(in: Seq[AxiParams]): AxiParams = {
    AxiParams(
      addrBits = in.map(_.addrBits).max,
      idBits = in.map(_.idBits).max + log2Ceil(in.length),
      userBits = in.map(_.userBits).max,
      dataBits = in.map(_.dataBits).max,
      lenBits = in.map(_.lenBits).max,
      sizeBits = in.map(_.sizeBits).max,
      burstBits = in.map(_.burstBits).max,
      cacheBits = in.map(_.cacheBits).max,
      lockBits = in.map(_.lockBits).max,
      qosBits = in.map(_.qosBits).max,
      regionBits = in.map(_.regionBits).max,
      atomicBits = in.map(_.atomicBits).max,
    )
  }

  class AxiLiteParams(addrBits: Int, dataBits: Int, attr: String = "") extends AxiParams(
    addrBits = addrBits,
    idBits = 0,
    userBits = 0,
    dataBits = dataBits,
    lenBits = 0,
    sizeBits = 0,
    burstBits = 0,
    cacheBits = 0,
    lockBits = 0,
    qosBits = 0,
    regionBits = 0,
    lastBits = 0
  )

  class AXFlit(params: AxiParams) extends Bundle {
    val id = UInt(params.idBits.W)
    val addr = UInt(params.addrBits.W)
    val len = UInt(params.lenBits.W)
    val size = UInt(params.sizeBits.W)
    val burst = UInt(params.burstBits.W)
    val lock = UInt(params.lockBits.W)
    val cache = UInt(params.cacheBits.W)
    val prot = UInt(3.W)
    val qos = UInt(params.qosBits.W)
    val region = UInt(params.regionBits.W)
    val user = UInt(params.userBits.W)
  }

  class AWFlit(params: AxiParams) extends AXFlit(params) {
    val atop = UInt(params.atomicBits.W)
  }

  class ARFlit(params: AxiParams) extends AXFlit(params)

  class WFlit(params: AxiParams) extends Bundle {
    val data = UInt(params.dataBits.W)
    val strb = UInt((params.dataBits / 8).W)
    val last = UInt(params.lastBits.W)
    val user = UInt(params.userBits.W)
    def _last:Bool = if(params.lastBits > 0 ) last(0) else true.B
  }

  class RFlit(params: AxiParams) extends Bundle {
    val id = UInt(params.idBits.W)
    val data = UInt(params.dataBits.W)
    val resp = UInt(2.W)
    val last = UInt(params.lastBits.W)
    val user = UInt(params.userBits.W)
    def _last:Bool = if(params.lastBits > 0 ) last(0) else true.B
  }

  class BFlit(params: AxiParams) extends Bundle {
    val id = UInt(params.idBits.W)
    val resp = UInt(2.W)
    val user = UInt(params.userBits.W)
  }

  object AxiUtils {
    def extConn(extnl: ExtAxiBundle, intnl: AxiBundle): Unit = {
      for ((chn, bd) <- intnl.elements) {
        val dcp = bd.asInstanceOf[DecoupledIO[Bundle]]
        extnl.elements(s"${chn}valid") <> dcp.valid
        extnl.elements(s"${chn}ready") <> dcp.ready
        for ((field, sig) <- dcp.bits.elements) {
          extnl.elements(s"$chn$field") <> sig
        }
      }
    }

    def getExtnl(intnl: AxiBundle): ExtAxiBundle = {
      val extnl = Wire(new ExtAxiBundle(intnl.params))
      extnl <> intnl
      extnl
    }

    def getIntnl(extnl: ExtAxiBundle): AxiBundle = {
      val intnl = Wire(new AxiBundle(extnl.params))
      intnl <> extnl
      intnl
    }
  }

  class AxiBundle(val params: AxiParams) extends Bundle {
    val aw = Decoupled(new AWFlit(params))
    val ar = Decoupled(new ARFlit(params))
    val w = Decoupled(new WFlit(params))
    val b = Flipped(Decoupled(new BFlit(params)))
    val r = Flipped(Decoupled(new RFlit(params)))

    def <>(that: ExtAxiBundle): Unit = AxiUtils.extConn(that, this)
  }

  class AsyncAxiBundle(val axiP: AxiParams, val asyncP:AsyncQueueParams) extends Bundle {
    val aw = new AsyncBundle(UInt(new AWFlit(axiP).getWidth.W), asyncP)
    val ar = new AsyncBundle(UInt(new ARFlit(axiP).getWidth.W), asyncP)
    val w = new AsyncBundle(UInt(new WFlit(axiP).getWidth.W), asyncP)
    val b = Flipped(new AsyncBundle(UInt(new BFlit(axiP).getWidth.W), asyncP))
    val r = Flipped(new AsyncBundle(UInt(new RFlit(axiP).getWidth.W), asyncP))
  }

  class ExtAxiBundle(val params: AxiParams) extends Bundle {
    val awvalid = Output(Bool())
    val awready = Input(Bool())
    val awid = Output(UInt(params.idBits.W))
    val awaddr = Output(UInt(params.addrBits.W))
    val awlen = Output(UInt(params.lenBits.W))
    val awsize = Output(UInt(params.sizeBits.W))
    val awburst = Output(UInt(params.burstBits.W))
    val awlock = Output(UInt(params.lockBits.W))
    val awcache = Output(UInt(params.cacheBits.W))
    val awprot = Output(UInt(3.W))
    val awqos = Output(UInt(params.qosBits.W))
    val awregion = Output(UInt(params.regionBits.W))
    val awuser = Output(UInt(params.userBits.W))

    val arvalid = Output(Bool())
    val arready = Input(Bool())
    val arid = Output(UInt(params.idBits.W))
    val araddr = Output(UInt(params.addrBits.W))
    val arlen = Output(UInt(params.lenBits.W))
    val arsize = Output(UInt(params.sizeBits.W))
    val arburst = Output(UInt(params.burstBits.W))
    val arlock = Output(UInt(params.lockBits.W))
    val arcache = Output(UInt(params.cacheBits.W))
    val arprot = Output(UInt(3.W))
    val arqos = Output(UInt(params.qosBits.W))
    val arregion = Output(UInt(params.regionBits.W))
    val aruser = Output(UInt(params.userBits.W))

    val wvalid = Output(Bool())
    val wready = Input(Bool())
    val wdata = Output(UInt(params.dataBits.W))
    val wstrb = Output(UInt((params.dataBits / 8).W))
    val wlast = Output(UInt(params.lastBits.W))
    val wuser = Output(UInt(params.userBits.W))

    val bvalid = Input(Bool())
    val bready = Output(Bool())
    val bid = Input(UInt(params.idBits.W))
    val bresp = Input(UInt(2.W))
    val buser = Input(UInt(params.userBits.W))

    val rvalid = Input(Bool())
    val rready = Output(Bool())
    val rid = Input(UInt(params.idBits.W))
    val rdata = Input(UInt(params.dataBits.W))
    val rresp = Input(UInt(2.W))
    val rlast = Input(UInt(params.lastBits.W))
    val ruser = Input(UInt(params.userBits.W))

    def <>(that: AxiBundle): Unit = AxiUtils.extConn(this, that)
  }
  object AxiComputeFunction {
    def FIX   = "b00".U
    def INCR  = "b01".U
    def WRAP  = "b10".U
    def RSV   = "b11".U

    def isFix(burst: UInt): Bool = {
      !(burst.orR)
    }

    def isIncr(burst: UInt): Bool = {
      burst(0).asBool
    }

    def isWrap(burst: UInt): Bool = {
      burst(1).asBool
    }

    def getMask(len:UInt, size:UInt) = {
      val maxShift = 1 << 3
      val tail = ((BigInt(1) << maxShift) - 1).U
      (Cat(len, tail) << size) >> maxShift
    }
    def getNext(addr: UInt, size: UInt, byteMask: UInt): UInt = {
      (~byteMask & addr | (addr + (1.U(6.W) << size)) & byteMask)
    }
    def greaterAllones(comparand: UInt, constant: Int): Bool = {
      require((constant & (constant + 1)) == 0)
      val width = log2Ceil(constant + 1)
      require(comparand.getWidth > width)
      comparand(comparand.getWidth - 1, width).orR
    }
  }
}
