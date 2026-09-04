// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._
import chisel3.experimental.noPrefix

/** AXI narrow-to-wide converter with multi-beat INCR burst merging.
  *
  * Single-beat and non-INCR bursts keep their original address attributes and
  * only receive lane conversion. Multi-beat INCR bursts are emitted at the
  * full downstream data width. The conversion and beat-steering rules follow
  * pulp-platform/axi's axi_dw_upsizer; WRAP passthrough and unconditional INCR
  * conversion are intentional interface-policy differences.
  */
class AxiNarrowToWideV2(mstParams: AxiParams, slvParams: AxiParams, buffer: Int) extends Module {
  override val desiredName = s"AxiNarrowToWideV2_${mstParams.dataBits}To${slvParams.dataBits}"

  val io = IO(new Bundle {
    val mst = Flipped(new AxiBundle(mstParams))
    val slv = new AxiBundle(slvParams)
  })

  private val narrowBits  = mstParams.dataBits
  private val wideBits    = slvParams.dataBits
  private val narrowBytes = narrowBits / 8
  private val wideBytes   = wideBits / 8
  private val ratio       = wideBits / narrowBits
  private val narrowSize  = log2Ceil(narrowBytes)
  private val wideSize    = log2Ceil(wideBytes)
  private val addrBits    = mstParams.addrBits
  private val countBits   = mstParams.lenBits + 1
  private val nidBits     = log2Ceil(buffer + 1)

  require(buffer >= 1)
  require(narrowBits < wideBits, "AxiNarrowToWideV2 requires a strictly wider slave data bus")
  require(wideBits % narrowBits == 0, "AxiNarrowToWideV2 requires an integral width ratio")
  require(
    isPow2(narrowBytes) && isPow2(wideBytes),
    "AxiNarrowToWideV2 requires power-of-two byte widths"
  )
  require(mstParams.addrBits == slvParams.addrBits)
  require(mstParams.idBits == slvParams.idBits)
  require(mstParams.userBits == slvParams.userBits)
  require(mstParams.lenBits == slvParams.lenBits)
  require(mstParams.sizeBits == slvParams.sizeBits)
  require(mstParams.burstBits == slvParams.burstBits)
  require(mstParams.cacheBits == slvParams.cacheBits)
  require(mstParams.lockBits == slvParams.lockBits)
  require(mstParams.qosBits == slvParams.qosBits)
  require(mstParams.regionBits == slvParams.regionBits)
  require(mstParams.lastBits == slvParams.lastBits && mstParams.lastBits > 0)
  require(mstParams.hasAtop == slvParams.hasAtop)
  require(mstParams.hasPoison == slvParams.hasPoison)
  require(!mstParams.hasPoison || narrowBits >= 64)
  require(wideSize < (1 << mstParams.sizeBits), "AXSIZE cannot encode the wide data bus size")

  private def resizeToAddr(in: UInt): UInt = {
    val out = Wire(UInt(addrBits.W))
    out := in
    out
  }

  private def bytesPerBeat(size: UInt): UInt = {
    val shifted = 1.U((addrBits + 1).W) << size
    shifted(addrBits - 1, 0)
  }

  private def alignToSize(addr: UInt, size: UInt): UInt =
    addr & ~(bytesPerBeat(size) - 1.U)

  private def alignToWide(addr: UInt): UInt =
    addr & (~(wideBytes - 1).U(addrBits.W))

  private def nextBeatAddr(addr: UInt, size: UInt, len: UInt, burst: UInt): UInt = {
    val incremented = alignToSize(addr, size) + bytesPerBeat(size)
    val burstBytes  = resizeToAddr(resizeToAddr(len +& 1.U) * bytesPerBeat(size))
    val wrapMask    = burstBytes - 1.U
    MuxLookup(burst, addr)(Seq(
      AxiComputeFunction.FIX  -> addr,
      AxiComputeFunction.INCR -> incremented,
      AxiComputeFunction.WRAP -> ((addr & ~wrapMask) | (incremented & wrapMask))
    ))
  }

  private def isUpsized(ax: AXFlit): Bool =
    ax.burst === AxiComputeFunction.INCR && ax.len =/= 0.U

  private def mergedLen(ax: AXFlit): UInt = {
    val lastBeatOffset = resizeToAddr(resizeToAddr(ax.len) * bytesPerBeat(ax.size))
    val lastBeatAddr   = alignToSize(ax.addr, ax.size) + lastBeatOffset
    (alignToWide(lastBeatAddr) - alignToWide(ax.addr)) >> wideSize
  }

  private def laneOf(addr: UInt): UInt =
    addr(wideSize - 1, narrowSize)

  private def narrowTransferMask(addr: UInt, size: UInt): UInt = {
    val offset = addr(narrowSize - 1, 0)
    VecInit.tabulate(narrowBytes) { i =>
      i.U >= offset && (i.U - offset) < bytesPerBeat(size)
    }.asUInt
  }

  private class WriteInfo extends Bundle {
    val addr    = UInt(addrBits.W)
    val len     = UInt(mstParams.lenBits.W)
    val size    = UInt(mstParams.sizeBits.W)
    val burst   = UInt(mstParams.burstBits.W)
    val upsize  = Bool()
    val outLen  = UInt(slvParams.lenBits.W)
  }

  private class ReadInfo extends Bundle {
    val valid         = Bool()
    val id            = UInt(mstParams.idBits.W)
    val addr          = UInt(addrBits.W)
    val len           = UInt(mstParams.lenBits.W)
    val size          = UInt(mstParams.sizeBits.W)
    val burst         = UInt(mstParams.burstBits.W)
    val upsize        = Bool()
    val beatsLeft     = UInt(countBits.W)
    val wideBeatsLeft = UInt(countBits.W)
    val nid           = UInt(nidBits.W)
  }

  // Read tracking is declared before AW/AR so a read-returning ATOP can reserve
  // an entry atomically with its AW handshake.
  private val readInfo  = RegInit(VecInit(Seq.fill(buffer)(0.U.asTypeOf(new ReadInfo))))
  private val readValid = VecInit(readInfo.map(_.valid)).asUInt
  private val awFreeOH  = PriorityEncoderOH(~readValid)
  private val awFree    = !readValid.andR

  private val rHit = VecInit(readInfo.map { entry =>
    entry.valid && entry.nid === 0.U && entry.id === io.slv.r.bits.id
  })
  private val rHitOH    = rHit.asUInt
  private val rHitValid = rHitOH.orR
  private val rInfo     = Mux1H(rHitOH, readInfo)
  private val rNextAddr = nextBeatAddr(rInfo.addr, rInfo.size, rInfo.len, rInfo.burst)
  private val rLast     = rInfo.beatsLeft === 1.U
  private val rReleaseWide = !rInfo.upsize || rLast ||
    alignToWide(rNextAddr) =/= alignToWide(rInfo.addr)

  private val rTransferMask = narrowTransferMask(rInfo.addr, rInfo.size)
  private val rDataMask     = FillInterleaved(8, rTransferMask)
  private val rDataLanes    = io.slv.r.bits.data.asTypeOf(Vec(ratio, UInt(narrowBits.W)))
  io.mst.r.valid       := io.slv.r.valid && rHitValid
  io.mst.r.bits.id     := io.slv.r.bits.id
  io.mst.r.bits.data   := rDataLanes(laneOf(rInfo.addr)) & rDataMask
  io.mst.r.bits.resp   := io.slv.r.bits.resp
  io.mst.r.bits.last   := rLast
  io.mst.r.bits.user   := io.slv.r.bits.user
  io.slv.r.ready       := rHitValid && io.mst.r.ready && rReleaseWide

  if (mstParams.hasPoison) {
    val rPoisonLanes = io.slv.r.bits.poison.asTypeOf(Vec(ratio, UInt(mstParams.poisonBits.W)))
    val rPoisonMask = VecInit.tabulate(mstParams.poisonBits) { i =>
      rTransferMask(8 * i + 7, 8 * i).orR
    }.asUInt
    io.mst.r.bits.poison := rPoisonLanes(laneOf(rInfo.addr)) & rPoisonMask
  } else {
    io.mst.r.bits.poison := 0.U
  }

  private val rComplete = io.mst.r.fire && rLast

  // AW request conversion and write-order tracking.
  private val writeInfoQ = Module(new Queue(new WriteInfo, buffer))
  private val awUpsize    = isUpsized(io.mst.aw.bits)
  private val awOutLen    = Mux(awUpsize, mergedLen(io.mst.aw.bits), io.mst.aw.bits.len)
  private val awReturnsR  = if (mstParams.hasAtop) io.mst.aw.bits.atop(5) else false.B
  private val awCanAccept = writeInfoQ.io.enq.ready && (!awReturnsR || awFree)

  io.slv.aw.valid      := io.mst.aw.valid && awCanAccept
  io.slv.aw.bits       := io.mst.aw.bits
  io.slv.aw.bits.size  := Mux(awUpsize, wideSize.U, io.mst.aw.bits.size)
  io.slv.aw.bits.len   := awOutLen
  io.mst.aw.ready      := io.slv.aw.ready && awCanAccept

  writeInfoQ.io.enq.valid      := io.mst.aw.valid && io.slv.aw.ready && (!awReturnsR || awFree)
  writeInfoQ.io.enq.bits.addr  := io.mst.aw.bits.addr
  writeInfoQ.io.enq.bits.len   := io.mst.aw.bits.len
  writeInfoQ.io.enq.bits.size  := io.mst.aw.bits.size
  writeInfoQ.io.enq.bits.burst := io.mst.aw.bits.burst
  writeInfoQ.io.enq.bits.upsize := awUpsize
  writeInfoQ.io.enq.bits.outLen := awOutLen

  private val awTrackFire = io.mst.aw.fire && awReturnsR
  private val arFreeMask  = (~readValid) & ~Mux(awTrackFire, awFreeOH, 0.U(buffer.W))
  private val arFreeOH    = PriorityEncoderOH(arFreeMask)
  private val arFree      = arFreeMask.orR

  // AR request conversion. Entry allocation and downstream acceptance happen
  // in the same handshake, so no response can exist without routing state.
  private val arUpsize = isUpsized(io.mst.ar.bits)
  private val arOutLen = Mux(arUpsize, mergedLen(io.mst.ar.bits), io.mst.ar.bits.len)

  io.slv.ar.valid      := io.mst.ar.valid && arFree
  io.slv.ar.bits       := io.mst.ar.bits
  io.slv.ar.bits.size  := Mux(arUpsize, wideSize.U, io.mst.ar.bits.size)
  io.slv.ar.bits.len   := arOutLen
  io.mst.ar.ready      := io.slv.ar.ready && arFree

  private val arTrackFire = io.mst.ar.fire

  private def liveSameId(id: UInt): UInt = PopCount(VecInit(readInfo.zipWithIndex.map { case (entry, i) =>
    entry.valid && entry.id === id && !(rComplete && rHitOH(i))
  }))

  private val awNid = liveSameId(io.mst.aw.bits.id)
  private val arNid = liveSameId(io.mst.ar.bits.id) +
    (awTrackFire && io.mst.aw.bits.id === io.mst.ar.bits.id)

  for (i <- readInfo.indices) noPrefix {
    val allocAw = awTrackFire && awFreeOH(i)
    val allocAr = arTrackFire && arFreeOH(i)
    when(allocAw) {
      readInfo(i).valid         := true.B
      readInfo(i).id            := io.mst.aw.bits.id
      readInfo(i).addr          := io.mst.aw.bits.addr
      readInfo(i).len           := 0.U
      readInfo(i).size          := io.mst.aw.bits.size
      readInfo(i).burst         := io.mst.aw.bits.burst
      readInfo(i).upsize        := false.B
      readInfo(i).beatsLeft     := 1.U
      readInfo(i).wideBeatsLeft := 1.U
      readInfo(i).nid           := awNid
    }.elsewhen(allocAr) {
      readInfo(i).valid         := true.B
      readInfo(i).id            := io.mst.ar.bits.id
      readInfo(i).addr          := io.mst.ar.bits.addr
      readInfo(i).len           := io.mst.ar.bits.len
      readInfo(i).size          := io.mst.ar.bits.size
      readInfo(i).burst         := io.mst.ar.bits.burst
      readInfo(i).upsize        := arUpsize
      readInfo(i).beatsLeft     := io.mst.ar.bits.len +& 1.U
      readInfo(i).wideBeatsLeft := arOutLen +& 1.U
      readInfo(i).nid           := arNid
    }.otherwise {
      when(io.mst.r.fire && rHitOH(i)) {
        when(rLast) {
          readInfo(i).valid := false.B
        }.otherwise {
          readInfo(i).addr      := rNextAddr
          readInfo(i).beatsLeft := readInfo(i).beatsLeft - 1.U
          when(rReleaseWide) {
            readInfo(i).wideBeatsLeft := readInfo(i).wideBeatsLeft - 1.U
          }
        }
      }
      when(rComplete && readInfo(i).valid && readInfo(i).id === rInfo.id && !rHitOH(i)) {
        assert(readInfo(i).nid =/= 0.U)
        readInfo(i).nid := readInfo(i).nid - 1.U
      }
    }
  }

  when(io.mst.aw.fire) {
    assert(io.mst.aw.bits.size <= narrowSize.U, "AxiNarrowToWideV2 input AWSIZE exceeds the narrow data bus")
  }
  when(io.mst.ar.fire) {
    assert(io.mst.ar.bits.size <= narrowSize.U, "AxiNarrowToWideV2 input ARSIZE exceeds the narrow data bus")
  }
  when(awTrackFire) {
    assert(io.mst.aw.bits.len === 0.U, "read-returning ATOP must be single-beat")
  }
  when(io.slv.r.valid) {
    assert(PopCount(rHit) <= 1.U, "multiple oldest read entries match one RID")
  }
  when(io.slv.r.fire) {
    assert(rHitValid, "downstream R has no tracked request")
    assert(io.slv.r.bits._last === (rInfo.wideBeatsLeft === 1.U), "downstream RLAST mismatch")
  }

  // One active write transaction owns the accumulator. A completed wide beat
  // must leave before another narrow beat can modify it.
  private val wActive       = RegInit(false.B)
  private val wAddr         = Reg(UInt(addrBits.W))
  private val wLen          = Reg(UInt(mstParams.lenBits.W))
  private val wSize         = Reg(UInt(mstParams.sizeBits.W))
  private val wBurst        = Reg(UInt(mstParams.burstBits.W))
  private val wUpsize       = Reg(Bool())
  private val wBeatsLeft    = Reg(UInt(countBits.W))
  private val wOutBeatsLeft = Reg(UInt(countBits.W))

  private val wDataReg   = RegInit(0.U(wideBits.W))
  private val wStrbReg   = RegInit(0.U(wideBytes.W))
  private val wUserReg   = RegInit(0.U(slvParams.userBits.W))
  private val wPoisonReg = RegInit(0.U(slvParams.poisonBits.W))
  private val wOutValid  = RegInit(false.B)
  private val wOutLast   = RegInit(false.B)

  writeInfoQ.io.deq.ready := !wActive
  when(writeInfoQ.io.deq.fire) {
    wActive       := true.B
    wAddr         := writeInfoQ.io.deq.bits.addr
    wLen          := writeInfoQ.io.deq.bits.len
    wSize         := writeInfoQ.io.deq.bits.size
    wBurst        := writeInfoQ.io.deq.bits.burst
    wUpsize       := writeInfoQ.io.deq.bits.upsize
    wBeatsLeft    := writeInfoQ.io.deq.bits.len +& 1.U
    wOutBeatsLeft := writeInfoQ.io.deq.bits.outLen +& 1.U
    wDataReg      := 0.U
    wStrbReg      := 0.U
    wUserReg      := 0.U
    wPoisonReg    := 0.U
  }

  private val wLane = laneOf(wAddr)
  private val wPlacedData = VecInit.tabulate(ratio) { i =>
    Mux(wLane === i.U, io.mst.w.bits.data, 0.U)
  }.asUInt
  private val wTransferMask = narrowTransferMask(wAddr, wSize)
  private val wPlacedTransferMask = VecInit.tabulate(ratio) { i =>
    Mux(wLane === i.U, wTransferMask, 0.U)
  }.asUInt
  private val wPlacedStrb = VecInit.tabulate(ratio) { i =>
    Mux(wLane === i.U, io.mst.w.bits.strb, 0.U)
  }.asUInt & wPlacedTransferMask
  private val wDataMask   = FillInterleaved(8, wPlacedTransferMask)
  private val wMergedData = (wDataReg & ~wDataMask) | (wPlacedData & wDataMask)
  private val wMergedStrb = wStrbReg | wPlacedStrb

  private val wPlacedPoison = if (mstParams.hasPoison) {
    val validPoison = VecInit.tabulate(mstParams.poisonBits) { i =>
      io.mst.w.bits.poison(i) &&
        (io.mst.w.bits.strb & wTransferMask)(8 * i + 7, 8 * i).orR
    }.asUInt
    VecInit.tabulate(ratio) { i =>
      Mux(wLane === i.U, validPoison, 0.U)
    }.asUInt
  } else {
    0.U(0.W)
  }
  private val wMergedPoison = wPoisonReg | wPlacedPoison
  private val wNextAddr     = nextBeatAddr(wAddr, wSize, wLen, wBurst)
  private val wInputLast    = wBeatsLeft === 1.U
  private val wFlush = !wUpsize || wInputLast ||
    alignToWide(wNextAddr) =/= alignToWide(wAddr)

  io.mst.w.ready       := wActive && !wOutValid
  io.slv.w.valid       := wOutValid
  io.slv.w.bits.data   := wDataReg
  io.slv.w.bits.strb   := wStrbReg
  io.slv.w.bits.last   := wOutLast
  io.slv.w.bits.user   := wUserReg
  io.slv.w.bits.poison := wPoisonReg

  when(io.mst.w.fire) {
    assert(io.mst.w.bits._last === wInputLast, "upstream WLAST mismatch")
    assert(wOutBeatsLeft =/= 0.U)
    wDataReg   := wMergedData
    wStrbReg   := wMergedStrb
    wUserReg   := io.mst.w.bits.user
    wPoisonReg := wMergedPoison
    when(wFlush) {
      wOutValid := true.B
      wOutLast  := wOutBeatsLeft === 1.U
    }
    when(!wInputLast) {
      wAddr      := wNextAddr
      wBeatsLeft := wBeatsLeft - 1.U
    }
  }

  when(io.slv.w.fire) {
    wOutValid  := false.B
    wDataReg   := 0.U
    wStrbReg   := 0.U
    wUserReg   := 0.U
    wPoisonReg := 0.U
    when(wOutLast) {
      wActive := false.B
    }.otherwise {
      wOutBeatsLeft := wOutBeatsLeft - 1.U
    }
  }

  when(io.slv.w.fire) {
    assert(wActive)
  }

  // B does not change shape or ordering.
  io.mst.b <> io.slv.b
}
