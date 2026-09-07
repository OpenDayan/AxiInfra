// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._
import xs.utils.ResetRRArbiter
import xs.utils.queue.FastQueue

/** ID-transparent routing. Routes are one-hot; scheduling state belongs to the
  * caller. W always follows the actual accepted AW input, independently of R/B.
  */
class BaseAxiRouter[S <: Data](
  mstParams: Seq[AxiParams],
  slvParams: Seq[AxiParams],
  scheduleGen: S,
  forward: (Int, AXFlit, S) => UInt,
  reverse: (Int, UInt) => UInt,
  connectivity: Seq[Seq[Boolean]] = Seq.empty,
  axSelect: (AXFlit, AXFlit) => Bool = (self, other) => self.qos.andR || !other.qos.andR
) extends Module {
  require(mstParams.nonEmpty && slvParams.nonEmpty)
  require((mstParams ++ slvParams).map(_.idBits).distinct.size == 1,
    "BaseAxiRouter never widens or truncates IDs")
  require((mstParams ++ slvParams).map(_.dataBits).distinct.size == 1)
  private val mstSize = mstParams.length
  private val slvSize = slvParams.length
  private val routeConnectivity = {
    val routes = if (connectivity.isEmpty) Seq.fill(mstSize, slvSize)(true) else connectivity
    require(routes.size == mstSize && routes.forall(_.size == slvSize))
    require(routes.forall(_.contains(true)) && slvParams.indices.forall(s => routes.exists(_(s))))
    routes
  }
  private val connectedMastersBySlave = slvParams.indices.map { slave =>
    mstParams.indices.filter(master => routeConnectivity(master)(slave))
  }
  private val connectedSlavesByMaster = mstParams.indices.map { master =>
    slvParams.indices.filter(slave => routeConnectivity(master)(slave))
  }

  val io = IO(new Bundle {
    val upstream = MixedVec(mstParams.map(params => Flipped(new AxiBundle(params))))
    val downstream = MixedVec(slvParams.map(params => new AxiBundle(params)))
    val awSchedule = Input(scheduleGen.cloneType)
    val arSchedule = Input(scheduleGen.cloneType)
    val awAdmit = Output(Vec(mstSize, Bool()))
  })

  private def selectRoutes[T <: AXFlit](requests: Seq[DecoupledIO[T]], schedule: S): Seq[UInt] =
    requests.zipWithIndex.map { case (request, master) =>
      val route = forward(master, request.bits, schedule)
      require(route.getWidth == slvSize)
      when(request.valid) {
        assert(PopCount(route) <= 1.U, "AXI forward route must be one-hot or stalled")
        assert((route & ~VecInit(routeConnectivity(master).map(_.B)).asUInt) === 0.U,
          "AXI forward route selects a disconnected target")
      }
      route
    }

  private def responseRoutes[T <: Data](ports: Seq[DecoupledIO[T]], ids: Seq[UInt]): Seq[UInt] =
    ports.zip(ids).zipWithIndex.map { case ((port, id), slave) =>
      val route = reverse(slave, id)
      require(route.getWidth == mstSize)
      when(port.valid) {
        assert(PopCount(route) === 1.U, "AXI response must have exactly one destination")
        assert((route & ~VecInit(routeConnectivity.map(_(slave).B)).asUInt) === 0.U,
          "AXI response selects a disconnected source")
      }
      route
    }
  private val bRoutes = responseRoutes(io.downstream.map(_.b).toSeq, io.downstream.map(_.b.bits.id).toSeq)
  private val rRoutes = responseRoutes(io.downstream.map(_.r).toSeq, io.downstream.map(_.r.bits.id).toSeq)

  private def writeReqConn(): Unit = {
    val awDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    val wDnStrmRdyMat  = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    awDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    wDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    val wSlvOrderVec = mstParams.indices.map { master =>
      Module(new FastQueue(UInt(connectedSlavesByMaster(master).size.W), 8))
    }
    io.awAdmit := VecInit(wSlvOrderVec.map(_.io.enq.ready))
    val routes = selectRoutes(io.upstream.map(_.aw).toSeq, io.awSchedule)
    dontTouch(awDnStrmRdyMat)
    dontTouch(wDnStrmRdyMat)
    awDnStrmRdyMat.suggestName("awDnStrmRdyMat")
    wDnStrmRdyMat.suggestName("wDnStrmRdyMat")

    for (sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val recordQueue       = Module(new FastQueue(UInt(connectedMasters.size.W), size = 16))
      val awQueue           = Module(new FastQueue(new AWFlit(slvParams(sidx)), size = 2))
      val wQueue            = Module(new FastQueue(new WFlit(slvParams(sidx)), size = 2))
      val arb = Module(new OneStageConditionArbiter(new AWFlit(slvParams(sidx)), connectedMasters.size, axSelect))
      recordQueue.suggestName(s"aw_rq_$sidx")
      arb.suggestName(s"aw_arb_$sidx")
      awQueue.suggestName(s"aw_q_$sidx")
      wQueue.suggestName(s"w_q_$sidx")
      io.downstream(sidx).aw <> awQueue.io.deq
      io.downstream(sidx).w  <> wQueue.io.deq

      arb.io.out.ready         := awQueue.io.enq.ready && recordQueue.io.enq.ready
      recordQueue.io.enq.valid := arb.io.out.valid && awQueue.io.enq.ready
      awQueue.io.enq.valid     := arb.io.out.valid && recordQueue.io.enq.ready

      // W follows the actual AW source, even when several sources share R/B IDs.
      val record = UIntToOH(arb.io.chosen, connectedMasters.size)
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
        ain.valid := wreq.valid && routes(midx)(sidx) && wSlvOrderVec(midx).io.enq.ready
        ain.bits  := wreq.bits
        awDnStrmRdyMat(midx)(sidx) := ain.ready && routes(midx)(sidx)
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
          routes(midx)(slave)
        }
      ).asUInt
      wSlvOrderVec(midx).io.enq.valid := io.upstream(midx).aw.valid && Cat(awDnStrmRdyMat(midx)).orR
      wSlvOrderVec(midx).io.deq.ready := io.upstream(midx).w.fire && io.upstream(midx).w.bits._last
      io.upstream(midx).aw.ready      := io.upstream(midx).aw.valid && Cat(awDnStrmRdyMat(midx)).orR && wSlvOrderVec(midx).io.enq.ready
      io.upstream(midx).w.ready       := io.upstream(midx).w.valid && Cat(wDnStrmRdyMat(midx)).orR
    }
  }

  private def readReqConn(): Unit = {
    val routes = selectRoutes(io.upstream.map(_.ar).toSeq, io.arSchedule)
    val arDnStrmRdyMat = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    arDnStrmRdyMat.foreach(_.foreach(_ := false.B))
    dontTouch(arDnStrmRdyMat)
    arDnStrmRdyMat.suggestName("arDnStrmRdyMat")

    for (sidx <- slvParams.indices) {
      val connectedMasters = connectedMastersBySlave(sidx)
      val arQueue           = Module(new FastQueue(new ARFlit(slvParams(sidx)), size = 2))
      val arb = Module(new OneStageConditionArbiter(new ARFlit(slvParams(sidx)), connectedMasters.size, axSelect))
      arb.suggestName(s"ar_arb_$sidx")
      arQueue.suggestName(s"ar_q_$sidx")
      io.downstream(sidx).ar <> arQueue.io.deq
      arQueue.io.enq         <> arb.io.out

      connectedMasters.zipWithIndex.foreach { case (midx, arbiterInput) =>
        val rreq = io.upstream(midx).ar
        val ain  = arb.io.in(arbiterInput)
        ain.valid := rreq.valid && routes(midx)(sidx)
        ain.bits  := rreq.bits
        arDnStrmRdyMat(midx)(sidx) := ain.ready && routes(midx)(sidx)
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
        val correctMst = bRoutes(sidx)(midx)
        ain.valid   := wresp.valid && correctMst
        ain.bits    := wresp.bits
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
        val correctMst = rRoutes(sidx)(midx)
        ain.valid     := rdata.valid && correctMst
        ain.bits      := rdata.bits
        ain.bits.data := rdata.bits.data(mstParams(midx).dataBits - 1, 0)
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

  writeReqConn()
  readReqConn()
  writeRespConn()
  readRespConn()
}
