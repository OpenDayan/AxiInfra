// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._
import xs.utils.ResetRRArbiter
import xs.utils.queue.FastQueue

abstract class BaseAxiXbar(
  mstParams: Seq[AxiParams],
  connectivity: Seq[Seq[Boolean]] = Seq.empty
) extends Module {
  def slvMatchersSeq: Seq[AXFlit => Bool]

  /** A default slave is selected when no connected non-default matcher hits.
    * Every master must be connected to it.
    */
  def defaultSlave: Option[Int] = None

  def axMatchSlvs(ax: AXFlit): UInt = {
    val hits: Vec[Bool] = VecInit(slvMatchersSeq.map { slv =>
      slv(ax)
    })
    hits.asUInt
  }

  private lazy val _slvP          = AxiSlvParamsCalc(mstParams)
  private lazy val dataBits       = _slvP.dataBits
  private lazy val mstMaxIdBits   = mstParams.map(_.idBits).max
  private lazy val extraIdBits    = log2Ceil(mstParams.length)
  private lazy val slvIdBits      = mstMaxIdBits + extraIdBits
  private lazy val slvParams      = Seq.fill(slvMatchersSeq.length)(_slvP.copy())
  private lazy val extraBitsRange = (slvIdBits - 1, mstMaxIdBits)
  private lazy val mstSize        = mstParams.length
  private lazy val slvSize        = slvParams.length

  private lazy val routeConnectivity = {
    val routes = if (connectivity.isEmpty) Seq.fill(mstSize, slvSize)(true) else connectivity
    require(routes.size == mstSize, s"AXI connectivity needs $mstSize master rows, got ${routes.size}")
    routes.zipWithIndex.foreach { case (row, master) =>
      require(row.size == slvSize, s"AXI connectivity row $master needs $slvSize slaves, got ${row.size}")
      require(row.contains(true), s"AXI master $master has no slave")
    }
    for (slave <- 0 until slvSize) {
      require(routes.exists(_(slave)), s"AXI slave $slave has no master")
    }
    defaultSlave.foreach { slave =>
      require(slave >= 0 && slave < slvSize, s"AXI default slave $slave is out of range")
      routes.zipWithIndex.foreach { case (row, master) =>
        require(row(slave), s"AXI master $master cannot reach default slave $slave")
      }
    }
    routes
  }

  private lazy val connectedMastersBySlave = slvParams.indices.map { slave =>
    mstParams.indices.filter(master => routeConnectivity(master)(slave))
  }
  private lazy val connectedSlavesByMaster = mstParams.indices.map { master =>
    slvParams.indices.filter(slave => routeConnectivity(master)(slave))
  }

  private def routeMatches(master: Int, slave: Int, ax: AXFlit): Bool =
    defaultSlave match {
      case Some(default) if slave == default =>
        !connectedSlavesByMaster(master)
          .filterNot(_ == default)
          .map(slvMatchersSeq(_)(ax))
          .foldLeft(false.B)(_ || _)
      case _ => slvMatchersSeq(slave)(ax)
    }

  private def axSelFunc(self: AXFlit, other: AXFlit): Bool = self.qos.andR || !other.qos.andR

  lazy val io = IO(new Bundle {
    val upstream   = MixedVec(mstParams.map(params => Flipped(new AxiBundle(params))))
    val downstream = MixedVec(slvParams.map(params => new AxiBundle(params)))
  })

  private def writeReqConn(): Unit = {
    val awDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    val wDnStrmRdyMat  = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    awDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    wDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    val wSlvOrderVec = mstParams.indices.map { master =>
      Module(new FastQueue(UInt(connectedSlavesByMaster(master).size.W), 8))
    }
    dontTouch(awDnStrmRdyMat)
    dontTouch(wDnStrmRdyMat)
    awDnStrmRdyMat.suggestName("awDnStrmRdyMat")
    wDnStrmRdyMat.suggestName("wDnStrmRdyMat")

    for (sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val recordQueue       = Module(new FastQueue(UInt(connectedMasters.size.W), size = 16))
      val awQueue           = Module(new FastQueue(new AWFlit(slvParams(sidx)), size = 2))
      val wQueue            = Module(new FastQueue(new WFlit(slvParams(sidx)), size = 2))
      val arb = Module(new OneStageConditionArbiter(new AWFlit(slvParams(sidx)), connectedMasters.size, axSelFunc))
      recordQueue.suggestName(s"aw_rq_$sidx")
      arb.suggestName(s"aw_arb_$sidx")
      awQueue.suggestName(s"aw_q_$sidx")
      wQueue.suggestName(s"w_q_$sidx")
      io.downstream(sidx).aw <> awQueue.io.deq
      io.downstream(sidx).w  <> wQueue.io.deq

      arb.io.out.ready         := awQueue.io.enq.ready && recordQueue.io.enq.ready
      recordQueue.io.enq.valid := arb.io.out.valid && awQueue.io.enq.ready
      awQueue.io.enq.valid     := arb.io.out.valid && recordQueue.io.enq.ready

      val record = if (mstSize > 1) {
        val source = arb.io.out.bits.id(extraBitsRange._1, extraBitsRange._2)
        VecInit(connectedMasters.map(master => source === master.U)).asUInt
      } else {
        1.U(1.W)
      }
      recordQueue.io.enq.bits := record
      awQueue.io.enq.bits     := arb.io.out.bits

      val wSelV = WireInit(Mux1H(recordQueue.io.deq.bits, connectedMasters.map(io.upstream(_).w.valid)))
      wSelV.suggestName(s"w_sel_vld_$sidx")
      dontTouch(wSelV)
      val selectedWriteReady = Mux1H(
        recordQueue.io.deq.bits,
        connectedMasters.map(wDnStrmRdyMat(_)(sidx))
      )
      wQueue.io.enq.valid := recordQueue.io.deq.valid && wSelV && selectedWriteReady
      wQueue.io.enq.bits  := Mux1H(recordQueue.io.deq.bits, connectedMasters.map(io.upstream(_).w.bits))
      wQueue.io.enq.bits.last := Mux1H(
        recordQueue.io.deq.bits,
        connectedMasters.map { master =>
          val last = io.upstream(master).w.bits.last
          if (last.getWidth == 0) 1.U else last
        }
      )
      recordQueue.io.deq.ready := wQueue.io.enq.fire && wQueue.io.enq.bits._last

      connectedMasters.zipWithIndex.foreach { case (midx, arbiterInput) =>
        val wreq     = io.upstream(midx).aw
        val ain      = arb.io.in(arbiterInput)
        val routeBit = connectedSlavesByMaster(midx).indexOf(sidx)
        ain.valid := wreq.valid && routeMatches(midx, sidx, wreq.bits) && wSlvOrderVec(midx).io.enq.ready
        ain.bits  := wreq.bits
        if (mstSize > 1) {
          ain.bits.id := Cat(midx.U(extraIdBits.W), wreq.bits.id.asTypeOf(UInt(mstMaxIdBits.W)))
        }
        awDnStrmRdyMat(midx)(sidx) := ain.ready && routeMatches(midx, sidx, wreq.bits)
        wDnStrmRdyMat(midx)(sidx) := wQueue.io.enq.ready &&
          recordQueue.io.deq.valid && recordQueue.io.deq.bits(arbiterInput) &&
          wSlvOrderVec(midx).io.deq.valid && wSlvOrderVec(midx).io.deq.bits(routeBit)
        when(wreq.valid) {
          assert(PopCount(awDnStrmRdyMat(midx)) <= 1.U, s"AW channel downstream ready mat matrix! @ master $midx row $sidx")
        }
        when(io.upstream(midx).w.valid) {
          assert(PopCount(wDnStrmRdyMat(midx)) <= 1.U, s"W channel downstream ready mat matrix! @ master $midx row $sidx")
        }
      }
    }

    for (midx <- mstParams.indices) {
      wSlvOrderVec(midx).io.enq.bits := VecInit(
        connectedSlavesByMaster(midx).map { slave =>
          routeMatches(midx, slave, io.upstream(midx).aw.bits)
        }
      ).asUInt
      wSlvOrderVec(midx).io.enq.valid := io.upstream(midx).aw.valid && Cat(awDnStrmRdyMat(midx)).orR
      wSlvOrderVec(midx).io.deq.ready := io.upstream(midx).w.fire && io.upstream(midx).w.bits._last
      io.upstream(midx).aw.ready      := io.upstream(midx).aw.valid && Cat(awDnStrmRdyMat(midx)).orR && wSlvOrderVec(midx).io.enq.ready
      io.upstream(midx).w.ready       := io.upstream(midx).w.valid && Cat(wDnStrmRdyMat(midx)).orR
    }
  }

  private def readReqConn(): Unit = {
    val arDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    arDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(arDnStrmRdyMat)
    arDnStrmRdyMat.suggestName("arDnStrmRdyMat")

    for (sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val arQueue           = Module(new FastQueue(new ARFlit(slvParams(sidx)), size = 2))
      val arb = Module(new OneStageConditionArbiter(new ARFlit(slvParams(sidx)), connectedMasters.size, axSelFunc))
      arb.suggestName(s"ar_arb_$sidx")
      arQueue.suggestName(s"ar_q_$sidx")
      io.downstream(sidx).ar <> arQueue.io.deq
      arQueue.io.enq         <> arb.io.out

      connectedMasters.zipWithIndex.foreach { case (midx, arbiterInput) =>
        val rreq = io.upstream(midx).ar
        val ain  = arb.io.in(arbiterInput)
        ain.valid := rreq.valid && routeMatches(midx, sidx, rreq.bits)
        ain.bits  := rreq.bits
        if (mstSize > 1) {
          ain.bits.id := Cat(midx.U(extraIdBits.W), rreq.bits.id.asTypeOf(UInt(mstMaxIdBits.W)))
        }
        arDnStrmRdyMat(midx)(sidx) := ain.ready && routeMatches(midx, sidx, rreq.bits)
        when(rreq.valid) {
          assert(PopCount(arDnStrmRdyMat(midx)) <= 1.U, s"AR channel downstream ready matrix error! @ master $midx row $sidx")
        }
      }
    }

    for (midx <- mstParams.indices) {
      io.upstream(midx).ar.ready := io.upstream(midx).ar.valid && Cat(arDnStrmRdyMat(midx)).orR
    }
  }

  private def writeRespConn(): Unit = {
    val bUpStrmRdyMat = Wire(Vec(slvSize, Vec(mstSize, Bool())))
    bUpStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(bUpStrmRdyMat)
    bUpStrmRdyMat.suggestName("bUpStrmRdyMat")

    for (midx <- mstParams.indices) {
      val connectedSlaves = connectedSlavesByMaster(midx)
      val bQueue           = Module(new FastQueue(new BFlit(mstParams(midx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(new ResetRRArbiter(new BFlit(mstParams(midx)), connectedSlaves.size))
      }
      bQueue.suggestName(s"b_q_$midx")
      arb.suggestName(s"b_arb_$midx")
      io.upstream(midx).b <> bQueue.io.deq
      bQueue.io.enq       <> arb.io.out

      connectedSlaves.zipWithIndex.foreach { case (sidx, arbiterInput) =>
        val wresp      = io.downstream(sidx).b
        val ain        = arb.io.in(arbiterInput)
        val correctMst = if (mstSize > 1) wresp.bits.id(extraBitsRange._1, extraBitsRange._2) === midx.U else true.B
        ain.valid   := wresp.valid && correctMst
        ain.bits    := wresp.bits
        ain.bits.id := wresp.bits.id(mstParams(midx).idBits - 1, 0)
        bUpStrmRdyMat(sidx)(midx) := ain.ready && correctMst
        when(wresp.valid) {
          assert(PopCount(bUpStrmRdyMat(sidx)) <= 1.U, s"B channel upstream ready matrix error! @ slave $sidx row $midx")
        }
      }
    }

    for (sidx <- slvParams.indices) {
      io.downstream(sidx).b.ready := io.downstream(sidx).b.valid && Cat(bUpStrmRdyMat(sidx)).orR
    }
  }

  private def readRespConn(): Unit = {
    val rUpStrmRdyMat = Wire(Vec(slvSize, Vec(mstSize, Bool())))
    rUpStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(rUpStrmRdyMat)
    rUpStrmRdyMat.suggestName("rUpStrmRdyMat")

    for (midx <- mstParams.indices) {
      val connectedSlaves = connectedSlavesByMaster(midx)
      val rQueue           = Module(new FastQueue(new RFlit(mstParams(midx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(new ResetRRArbiter(new RFlit(mstParams(midx)), connectedSlaves.size))
      }
      rQueue.suggestName(s"r_q_$midx")
      arb.suggestName(s"r_arb_$midx")
      io.upstream(midx).r <> rQueue.io.deq
      rQueue.io.enq       <> arb.io.out

      connectedSlaves.zipWithIndex.foreach { case (sidx, arbiterInput) =>
        val rdata      = io.downstream(sidx).r
        val ain        = arb.io.in(arbiterInput)
        val correctMst = if (mstSize > 1) rdata.bits.id(extraBitsRange._1, extraBitsRange._2) === midx.U else true.B
        ain.valid     := rdata.valid && correctMst
        ain.bits      := rdata.bits
        ain.bits.data := rdata.bits.data(mstParams(midx).dataBits - 1, 0)
        ain.bits.id   := rdata.bits.id(mstParams(midx).idBits - 1, 0)
        rUpStrmRdyMat(sidx)(midx) := ain.ready && correctMst
        when(rdata.valid) {
          assert(PopCount(rUpStrmRdyMat(sidx)) <= 1.U, s"R channel upstream ready matrix error! @ slave $sidx row $midx")
        }
      }
    }

    for (sidx <- slvParams.indices) {
      io.downstream(sidx).r.ready := io.downstream(sidx).r.valid && Cat(rUpStrmRdyMat(sidx)).orR
    }
  }

  def initialize(): Unit = {
    mstParams.foreach(m => require(m.dataBits == dataBits))
    io
    writeReqConn()
    readReqConn()
    writeRespConn()
    readRespConn()
  }
}
