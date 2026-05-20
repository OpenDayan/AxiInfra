package lmss.axi

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers

class AxiWideToNarrowSpec extends AnyFlatSpec with Matchers with ChiselSim {
  behavior of "AxiWideToNarrow"

  private val mstParams = AxiParams(
    addrBits = 32,
    idBits = 2,
    userBits = 1,
    dataBits = 64
  )
  private val slvParams = mstParams.copy(dataBits = 32)
  private val id10MstParams = mstParams.copy(idBits = 10)
  private val id10SlvParams = id10MstParams.copy(dataBits = 32)

  private case class AwStim(
    addr: BigInt,
    id: BigInt,
    len: Int = 0,
    size: Int = 2,
    burst: Int = 1,
    cache: Int = 0
  )
  private case class WStim(
    data: BigInt,
    strb: BigInt = 0xff,
    last: Boolean = true
  )
  private case class BStim(id: BigInt, resp: Int = 0)
  private case class CycleStim(
    mstAw: Option[AwStim] = None,
    mstW: Option[WStim] = None,
    mstBReady: Boolean = true,
    slvAwReady: Boolean = true,
    slvWReady: Boolean = true,
    slvB: Option[BStim] = None
  )

  private def aw(addr: BigInt, id: BigInt, len: Int = 0, size: Int = 2): Option[AwStim] =
    Some(AwStim(addr = addr, id = id, len = len, size = size))

  private def w(data: BigInt, strb: BigInt = 0xff, last: Boolean = true): Option[WStim] =
    Some(WStim(data = data, strb = strb, last = last))

  private def b(id: BigInt, resp: Int = 0): Option[BStim] =
    Some(BStim(id = id, resp = resp))

  private def idleInputs(dut: AxiWideToNarrow): Unit = {
    dut.io.mst.aw.valid.poke(false.B)
    dut.io.mst.aw.bits.id.poke(0.U)
    dut.io.mst.aw.bits.addr.poke(0.U)
    dut.io.mst.aw.bits.len.poke(0.U)
    dut.io.mst.aw.bits.size.poke(3.U)
    dut.io.mst.aw.bits.burst.poke(1.U)
    dut.io.mst.aw.bits.lock.poke(0.U)
    dut.io.mst.aw.bits.cache.poke(0.U)
    dut.io.mst.aw.bits.prot.poke(0.U)
    dut.io.mst.aw.bits.qos.poke(0.U)
    dut.io.mst.aw.bits.region.poke(0.U)
    dut.io.mst.aw.bits.user.poke(0.U)

    dut.io.mst.ar.valid.poke(false.B)
    dut.io.mst.ar.bits.id.poke(0.U)
    dut.io.mst.ar.bits.addr.poke(0.U)
    dut.io.mst.ar.bits.len.poke(0.U)
    dut.io.mst.ar.bits.size.poke(3.U)
    dut.io.mst.ar.bits.burst.poke(1.U)
    dut.io.mst.ar.bits.lock.poke(0.U)
    dut.io.mst.ar.bits.cache.poke(0.U)
    dut.io.mst.ar.bits.prot.poke(0.U)
    dut.io.mst.ar.bits.qos.poke(0.U)
    dut.io.mst.ar.bits.region.poke(0.U)
    dut.io.mst.ar.bits.user.poke(0.U)

    dut.io.mst.w.valid.poke(false.B)
    dut.io.mst.w.bits.data.poke(0.U)
    dut.io.mst.w.bits.strb.poke(0.U)
    dut.io.mst.w.bits.last.poke(0.U)
    dut.io.mst.w.bits.user.poke(0.U)
    dut.io.mst.b.ready.poke(false.B)
    dut.io.mst.r.ready.poke(false.B)

    dut.io.slv.aw.ready.poke(false.B)
    dut.io.slv.ar.ready.poke(false.B)
    dut.io.slv.w.ready.poke(false.B)
    dut.io.slv.b.valid.poke(false.B)
    dut.io.slv.b.bits.id.poke(0.U)
    dut.io.slv.b.bits.resp.poke(0.U)
    dut.io.slv.b.bits.user.poke(0.U)
    dut.io.slv.r.valid.poke(false.B)
    dut.io.slv.r.bits.id.poke(0.U)
    dut.io.slv.r.bits.data.poke(0.U)
    dut.io.slv.r.bits.resp.poke(0.U)
    dut.io.slv.r.bits.last.poke(0.U)
    dut.io.slv.r.bits.user.poke(0.U)
  }

  private def driveMstAw(dut: AxiWideToNarrow, aw: Option[AwStim]): Unit = {
    dut.io.mst.aw.valid.poke(aw.nonEmpty.B)
    aw.foreach { a =>
      dut.io.mst.aw.bits.id.poke(a.id.U)
      dut.io.mst.aw.bits.addr.poke(a.addr.U)
      dut.io.mst.aw.bits.len.poke(a.len.U)
      dut.io.mst.aw.bits.size.poke(a.size.U)
      dut.io.mst.aw.bits.burst.poke(a.burst.U)
      dut.io.mst.aw.bits.cache.poke(a.cache.U)
    }
  }

  private def driveMstW(dut: AxiWideToNarrow, w: Option[WStim]): Unit = {
    dut.io.mst.w.valid.poke(w.nonEmpty.B)
    w.foreach { beat =>
      dut.io.mst.w.bits.data.poke(beat.data.U)
      dut.io.mst.w.bits.strb.poke(beat.strb.U)
      dut.io.mst.w.bits.last.poke(beat.last.B)
      dut.io.mst.w.bits.user.poke(0.U)
    }
  }

  private def driveSlvB(dut: AxiWideToNarrow, b: Option[BStim]): Unit = {
    dut.io.slv.b.valid.poke(b.nonEmpty.B)
    b.foreach { resp =>
      dut.io.slv.b.bits.id.poke(resp.id.U)
      dut.io.slv.b.bits.resp.poke(resp.resp.U)
      dut.io.slv.b.bits.user.poke(0.U)
    }
  }

  private def observeSlvAw(dut: AxiWideToNarrow): Option[(BigInt, BigInt)] = {
    val fire = dut.io.slv.aw.valid.peek().litToBoolean &&
      dut.io.slv.aw.ready.peek().litToBoolean
    Option.when(fire) {
      dut.io.slv.aw.bits.addr.peek().litValue -> dut.io.slv.aw.bits.id.peek().litValue
    }
  }

  private def driveCycle(dut: AxiWideToNarrow, stim: CycleStim): Option[(BigInt, BigInt)] = {
    driveMstAw(dut, stim.mstAw)
    driveMstW(dut, stim.mstW)
    driveSlvB(dut, stim.slvB)
    dut.io.mst.b.ready.poke(stim.mstBReady.B)
    dut.io.slv.aw.ready.poke(stim.slvAwReady.B)
    dut.io.slv.w.ready.poke(stim.slvWReady.B)

    val observed = observeSlvAw(dut)
    dut.clock.step()
    observed
  }

  private def clearWriteStimulus(dut: AxiWideToNarrow): Unit = {
    driveMstAw(dut, None)
    driveMstW(dut, None)
    driveSlvB(dut, None)
    dut.io.mst.b.ready.poke(true.B)
    dut.io.slv.aw.ready.poke(true.B)
    dut.io.slv.w.ready.poke(true.B)
  }

  private def runStimulus(
    dut: AxiWideToNarrow,
    stim: Seq[CycleStim],
    drainCycles: Int = 16
  ): Seq[(BigInt, BigInt)] = {
    val seen = scala.collection.mutable.ArrayBuffer.empty[(BigInt, BigInt)]
    stim.foreach { s =>
      seen ++= driveCycle(dut, s)
    }
    clearWriteStimulus(dut)
    for (_ <- 0 until drainCycles) {
      seen ++= observeSlvAw(dut)
      dut.clock.step()
    }
    seen.toSeq
  }

  private def waitForSlvAwValid(
      dut: AxiWideToNarrow,
      cycles: Int = 16
  ): Unit = {
    var left = cycles
    while (left > 0 && !dut.io.slv.aw.valid.peek().litToBoolean) {
      dut.clock.step()
      left -= 1
    }
    dut.io.slv.aw.valid.expect(true.B)
  }

  it should "hold downstream AW valid until the slave accepts it" in {
    simulate(new AxiWideToNarrow(mstParams, slvParams, buffer = 4)) { dut =>
      idleInputs(dut)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      dut.io.mst.aw.valid.poke(true.B)
      dut.io.mst.aw.bits.id.poke(1.U)
      dut.io.mst.aw.bits.addr.poke(0x40.U)
      dut.io.mst.aw.bits.len.poke(0.U)
      dut.io.mst.aw.bits.size.poke(3.U)
      dut.io.mst.aw.bits.burst.poke(1.U)
      dut.io.mst.aw.ready.expect(true.B)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      dut.io.slv.aw.ready.poke(false.B)
      waitForSlvAwValid(dut)
      dut.clock.step(3)
      dut.io.slv.aw.valid.expect(true.B)

      dut.io.slv.aw.ready.poke(true.B)
      dut.io.slv.aw.valid.expect(true.B)
      dut.io.slv.aw.bits.id.expect(1.U)
      dut.io.slv.aw.bits.addr.expect(0x40.U)
      dut.io.slv.aw.bits.len.expect(1.U)
      dut.io.slv.aw.bits.size.expect(2.U)
      dut.clock.step()
    }
  }

  it should "forward consecutive single-beat AWs with 10-bit IDs while both sides are ready" in {
    simulate(new AxiWideToNarrow(id10MstParams, id10SlvParams, buffer = 4)) { dut =>
      idleInputs(dut)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      dut.io.slv.aw.ready.poke(true.B)
      dut.io.slv.w.ready.poke(true.B)
      dut.io.mst.b.ready.poke(true.B)

      val expectedAw = Seq(
        BigInt(0x20004) -> BigInt(0x090),
        BigInt(0x20008) -> BigInt(0x110),
        BigInt(0x2000c) -> BigInt(0x190),
        BigInt(0x20004) -> BigInt(0x090)
      )

      val stim = Seq(
        CycleStim(mstAw = aw(addr = 0x20004, id = 0x090)), //  0
        CycleStim(mstW = w(data = 0x1000)), //  1
        CycleStim(mstW = w(data = 0x1000)), //  2
        CycleStim(mstAw = aw(addr = 0x20008, id = 0x110), mstW = w(data = 0x1000), slvAwReady = false), //  3
        CycleStim(mstW = w(data = 0x1000), slvAwReady = false), //  4
        CycleStim(), //  5
        CycleStim(slvAwReady = false, slvWReady = false, slvB = b(id = 0x090)), //  6
        CycleStim(mstAw = aw(addr = 0x2000c, id = 0x190)), //  7
        CycleStim(mstW = w(data = 0x1000), slvB = b(id = 0x110)), //  8
        CycleStim(), //  9
        CycleStim(), // 10
        CycleStim(slvB = b(id = 0x190)), // 11
        CycleStim(), // 12
        CycleStim(), // 13
        CycleStim(), // 14
        CycleStim(), // 15
        CycleStim(), // 16
        CycleStim(), // 17
        CycleStim(mstAw = aw(addr = 0x20004, id = 0x090)), // 18
        CycleStim(mstW = w(data = 0x4000)) // 19
      )

      runStimulus(dut, stim) should be(expectedAw)
    }
  }
}
