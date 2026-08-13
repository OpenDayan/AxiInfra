// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._
import xs.utils.ResetRRArbiter
import xs.utils.queue.FastQueue

abstract class BaseAxiXbar(
  mstParams: Seq[AxiParams],
  memParams: Seq[PortParams],
  connectivity: Seq[Seq[Boolean]] = Seq.empty
) extends Module {
  def slvMatchersSeq: Seq[UInt => Bool]
  def addrMatchSlvs(addr: UInt): UInt = {
    val hits: Vec[Bool] = VecInit(memParams.map {port =>
      port.addr.test(addr)  
    })
    hits.asUInt
  }
  private lazy val _slvP = AxiSlvParamsCalc(mstParams)
  private lazy val dataBits = _slvP.dataBits
  private lazy val mstMaxIdBits = mstParams.map(_.idBits).max
  private lazy val extraIdBits = log2Ceil(mstParams.length)
  private lazy val slvIdBits = mstMaxIdBits + extraIdBits
  private lazy val slvParams = Seq.fill(slvMatchersSeq.length)(_slvP.copy())
  private lazy val extraBitsRange = (slvIdBits - 1, mstMaxIdBits)
  private lazy val mstSize = mstParams.length
  private lazy val slvSize = slvParams.length
  private val routeConnectivity =
    if (connectivity.isEmpty) {
      Seq.fill(mstParams.size, memParams.size)(true)
    } else {
      connectivity
    }
  require(
    routeConnectivity.size == mstParams.size,
    s"AXI connectivity needs ${mstParams.size} master rows, got ${routeConnectivity.size}"
  )
  routeConnectivity.zipWithIndex.foreach { case (routes, master) =>
    require(
      routes.size == memParams.size,
      s"AXI connectivity row $master needs ${memParams.size} slaves, got ${routes.size}"
    )
    require(routes.contains(true), s"AXI master $master has no slave")
  }
  private val connectedMastersBySlave = memParams.indices.map { slave =>
    mstParams.indices.filter(master => routeConnectivity(master)(slave))
  }
  connectedMastersBySlave.zipWithIndex.foreach { case (masters, slave) =>
    require(masters.nonEmpty, s"AXI slave $slave has no master")
  }
  private val connectedSlavesByMaster = mstParams.indices.map { master =>
    memParams.indices.filter(slave => routeConnectivity(master)(slave))
  }
  private val decErrHandlers = mstParams.map(params => Module(new DecErrHandler(params)))
  private val decErrRHandlers = mstParams.map(params => Module(new DecErrRHandler(params)))

  lazy val io = IO(new Bundle {
    val upstream = MixedVec(mstParams.map(params => Flipped(new AxiBundle(params))))
    val downstream = MixedVec(slvParams.map(params => new AxiBundle(params)))
  })

  private def writeReqConn(): Unit = {
    val awDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    val wDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    awDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    wDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    val wSlvOrderVec = mstParams.indices.map { master =>
      Module(
        new Queue(UInt(connectedSlavesByMaster(master).size.W), 8)
      )
    }
    dontTouch(awDnStrmRdyMat)
    dontTouch(wDnStrmRdyMat)
    awDnStrmRdyMat.suggestName("awDnStrmRdyMat")
    wDnStrmRdyMat.suggestName("wDnStrmRdyMat")
    for(sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val recordQueue = Module(
        new FastQueue(UInt(connectedMasters.size.W), size = 16)
      )
      val awQueue     = Module(new FastQueue(new AWFlit(slvParams(sidx)), size = 2))
      val wQueue      = Module(new FastQueue(new WFlit(slvParams(sidx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(
          new ResetRRArbiter(
            new AWFlit(slvParams(sidx)),
            connectedMasters.size
          )
        )
      }
      recordQueue.suggestName(s"aw_rq_$sidx")
      arb.suggestName(s"aw_arb_$sidx")
      awQueue.suggestName(s"aw_q_$sidx")
      wQueue.suggestName(s"w_q_$sidx")
      io.downstream(sidx).aw <> awQueue.io.deq
      io.downstream(sidx).w <> wQueue.io.deq

      val record = if(mstSize > 1) {
        val source = arb.io.out.bits.id(extraBitsRange._1, extraBitsRange._2)
        VecInit(connectedMasters.map(master => source === master.U)).asUInt
      } else {
        1.U(1.W)
      }

      arb.io.out.ready := awQueue.io.enq.ready && recordQueue.io.enq.ready
      recordQueue.io.enq.valid := arb.io.out.valid && awQueue.io.enq.ready
      awQueue.io.enq.valid := arb.io.out.valid && recordQueue.io.enq.ready

      recordQueue.io.enq.bits := record
      awQueue.io.enq.bits := arb.io.out.bits
      val wSelV = WireInit(
        Mux1H(
          recordQueue.io.deq.bits,
          connectedMasters.map(master => io.upstream(master).w.valid)
        )
      )
      wSelV.suggestName(s"w_sel_vld_$sidx")
      dontTouch(wSelV)
      val selectedWriteReady = Mux1H(
        recordQueue.io.deq.bits,
        connectedMasters.map(master => wDnStrmRdyMat(master)(sidx))
      )
      wQueue.io.enq.valid :=
        recordQueue.io.deq.valid && wSelV && selectedWriteReady
      wQueue.io.enq.bits := Mux1H(
        recordQueue.io.deq.bits,
        connectedMasters.map(master => io.upstream(master).w.bits)
      )
      wQueue.io.enq.bits.last := Mux1H(
        recordQueue.io.deq.bits,
        connectedMasters.map { master =>
          val upstream = io.upstream(master)
          if(upstream.w.bits.last.getWidth == 0) 1.U else upstream.w.bits.last
        }
      )
      recordQueue.io.deq.ready := wQueue.io.enq.fire && wQueue.io.enq.bits._last

      connectedMasters.zipWithIndex.foreach { case (midx, arbiterInput) =>
        val wreq = io.upstream(midx).aw
        val ain = arb.io.in(arbiterInput)
        val routeBit = connectedSlavesByMaster(midx).indexOf(sidx)
        ain.valid := wreq.valid && slvMatchersSeq(sidx)(wreq.bits.addr) && wSlvOrderVec(midx).io.enq.ready
        ain.bits := wreq.bits
        if(mstSize > 1) ain.bits.id := Cat(midx.U(extraIdBits.W), wreq.bits.id.asTypeOf(UInt(mstMaxIdBits.W)))
        awDnStrmRdyMat(midx)(sidx) := ain.ready && slvMatchersSeq(sidx)(wreq.bits.addr)
        wDnStrmRdyMat(midx)(sidx) := wQueue.io.enq.ready && recordQueue.io.deq.valid && recordQueue.io.deq.bits(arbiterInput) && wSlvOrderVec(midx).io.deq.valid && wSlvOrderVec(midx).io.deq.bits(routeBit)
        when(wreq.valid) {
          assert(PopCount(awDnStrmRdyMat(midx)) <= 1.U, s"AW channel downstream ready mat matrix! @ master $midx row $sidx")
        }
        when(io.upstream(midx).w.valid) {
          assert(PopCount(wDnStrmRdyMat(midx)) <= 1.U, s"W channel downstream ready mat matrix! @ master $midx row $sidx")
        }
      }
    }
    for(midx <- mstParams.indices) {
      val wreq = io.upstream(midx).aw
      val matchedSlaves = addrMatchSlvs(wreq.bits.addr)
      val decErr = decErrHandlers(midx)
      val blockedHit = memParams.indices.map(slave =>
        matchedSlaves(slave) && !routeConnectivity(midx)(slave).B
      ).reduce(_ || _)
      val normalHasPendingAW = wSlvOrderVec(midx).io.deq.valid
      wSlvOrderVec(midx).io.enq.bits := VecInit(
        connectedSlavesByMaster(midx).map(slave => matchedSlaves(slave))
      ).asUInt
      wSlvOrderVec(midx).io.enq.valid := wreq.valid && Cat(awDnStrmRdyMat(midx)).orR
      wSlvOrderVec(midx).io.deq.ready := io.upstream(midx).w.fire && io.upstream(midx).w.bits._last
      decErr.io.aw.valid := wreq.valid && blockedHit
      decErr.io.aw.bits := wreq.bits
      decErr.io.w.valid := io.upstream(midx).w.valid && !normalHasPendingAW
      decErr.io.w.bits := io.upstream(midx).w.bits
      io.upstream(midx).aw.ready :=
        (wreq.valid && Cat(awDnStrmRdyMat(midx)).orR && wSlvOrderVec(midx).io.enq.ready) ||
          (decErr.io.aw.ready && blockedHit && wreq.valid)
      io.upstream(midx).w.ready :=
        (io.upstream(midx).w.valid && Cat(wDnStrmRdyMat(midx)).orR) ||
          (decErr.io.w.ready && !normalHasPendingAW)
    }
  }

  private def readReqConn(): Unit = {
    val arDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    arDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(arDnStrmRdyMat)
    arDnStrmRdyMat.suggestName("arDnStrmRdyMat")
    for(sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val arQueue = Module(new FastQueue(new ARFlit(slvParams(sidx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(
          new ResetRRArbiter(
            new ARFlit(slvParams(sidx)),
            connectedMasters.size
          )
        )
      }
      arb.suggestName(s"ar_arb_$sidx")
      arQueue.suggestName(s"ar_q_$sidx")
      io.downstream(sidx).ar <> arQueue.io.deq
      arQueue.io.enq <> arb.io.out

      connectedMasters.zipWithIndex.foreach { case (midx, arbiterInput) =>
        val rreq = io.upstream(midx).ar
        val ain = arb.io.in(arbiterInput)
        ain.valid := rreq.valid && slvMatchersSeq(sidx)(rreq.bits.addr)
        ain.bits := rreq.bits
        if(mstSize > 1) ain.bits.id := Cat(midx.U(extraIdBits.W), rreq.bits.id.asTypeOf(UInt(mstMaxIdBits.W)))
        arDnStrmRdyMat(midx)(sidx) := ain.ready && slvMatchersSeq(sidx)(rreq.bits.addr)
        when(rreq.valid) {
          assert(PopCount(arDnStrmRdyMat(midx)) <= 1.U, s"AR channel downstream ready matrix error! @ master $midx row $sidx")
        }
      }
    }
    for(midx <- mstParams.indices) {
      val rreq = io.upstream(midx).ar
      val matchedSlaves = addrMatchSlvs(rreq.bits.addr)
      val decErrR = decErrRHandlers(midx)
      val blockedHit = memParams.indices.map(slave =>
        matchedSlaves(slave) && !routeConnectivity(midx)(slave).B
      ).reduce(_ || _)
      decErrR.io.ar.valid := rreq.valid && blockedHit
      decErrR.io.ar.bits := rreq.bits
      io.upstream(midx).ar.ready :=
        (rreq.valid && Cat(arDnStrmRdyMat(midx)).orR) ||
          (decErrR.io.ar.ready && blockedHit && rreq.valid)
    }
  }

  private def writeRespConn(): Unit = {
    val bUpStrmRdyMat = Wire(Vec(slvSize, Vec(mstSize, Bool())))
    bUpStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(bUpStrmRdyMat)
    bUpStrmRdyMat.suggestName("bUpStrmRdyMat")
    for(midx <- mstParams.indices) {
      val connectedSlaves = connectedSlavesByMaster(midx)
      val bQueue = Module(new FastQueue(new BFlit(mstParams(midx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(
          new ResetRRArbiter(
            new BFlit(mstParams(midx)),
            connectedSlaves.size + 1
          )
        )
      }
      bQueue.suggestName(s"b_q_$midx")
      arb.suggestName(s"b_arb_$midx")
      io.upstream(midx).b <> bQueue.io.deq
      bQueue.io.enq <> arb.io.out

      connectedSlaves.zipWithIndex.foreach { case (sidx, arbiterInput) =>
        val wresp = io.downstream(sidx).b
        val ain = arb.io.in(arbiterInput)
        val correctMst = if(mstSize > 1) wresp.bits.id(extraBitsRange._1, extraBitsRange._2) === midx.U else true.B
        ain.valid := wresp.valid && correctMst
        ain.bits := wresp.bits
        ain.bits.id := wresp.bits.id(mstParams(midx).idBits - 1, 0)
        bUpStrmRdyMat(sidx)(midx) := ain.ready && correctMst
        when(wresp.valid) {
          assert(PopCount(bUpStrmRdyMat(sidx)) <= 1.U, s"B channel upstream ready matrix error! @ slave $sidx row $midx")
        }
      }
      arb.io.in(connectedSlaves.size) <> decErrHandlers(midx).io.b
    }
    for(sidx <- slvParams.indices) {
      io.downstream(sidx).b.ready := io.downstream(sidx).b.valid && Cat(bUpStrmRdyMat(sidx)).orR
    }
  }

  private def readRespConn(): Unit = {
    val rUpStrmRdyMat = Wire(Vec(slvSize, Vec(mstSize, Bool())))
    rUpStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(rUpStrmRdyMat)
    rUpStrmRdyMat.suggestName("rUpStrmRdyMat")
    for(midx <- mstParams.indices) {
      val connectedSlaves = connectedSlavesByMaster(midx)
      val rQueue = Module(new FastQueue(new RFlit(mstParams(midx)), size = 2))
      val arb = withReset(reset.asAsyncReset) {
        Module(
          new ResetRRArbiter(
            new RFlit(mstParams(midx)),
            connectedSlaves.size + 1
          )
        )
      }
      rQueue.suggestName(s"r_queue_$midx")
      arb.suggestName(s"r_arb_$midx")
      io.upstream(midx).r <> rQueue.io.deq
      rQueue.io.enq <> arb.io.out

      connectedSlaves.zipWithIndex.foreach { case (sidx, arbiterInput) =>
        val rdata = io.downstream(sidx).r
        val ain = arb.io.in(arbiterInput)
        val correctMst = if(mstSize > 1) rdata.bits.id(extraBitsRange._1, extraBitsRange._2) === midx.U else true.B
        ain.valid := rdata.valid && correctMst
        ain.bits := rdata.bits
        ain.bits.data := rdata.bits.data(mstParams(midx).dataBits - 1, 0)
        ain.bits.id := rdata.bits.id(mstParams(midx).idBits - 1, 0)
        rUpStrmRdyMat(sidx)(midx) := ain.ready && correctMst
        when(rdata.valid) {
          assert(PopCount(rUpStrmRdyMat(sidx)) <= 1.U, s"R channel upstream ready matrix error! @ slave $sidx row $midx")
        }
      }
      arb.io.in(connectedSlaves.size) <> decErrRHandlers(midx).io.r
    }
    for(sidx <- slvParams.indices) {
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
