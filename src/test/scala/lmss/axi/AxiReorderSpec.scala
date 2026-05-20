package lmss.axi

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers

class AxiReorderSpec extends AnyFlatSpec with Matchers with ChiselSim {
  behavior of "AxiReorder"

  private val axiParams = AxiParams(
    addrBits = 32,
    idBits = 10,
    userBits = 1,
    dataBits = 64
  )

  private def idleInputs(dut: AxiReorder): Unit = {
    dut.io.mst.aw.valid.poke(false.B)
    dut.io.mst.aw.bits.id.poke(0.U)
    dut.io.mst.aw.bits.addr.poke(0.U)
    dut.io.mst.aw.bits.len.poke(0.U)
    dut.io.mst.aw.bits.size.poke(2.U)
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
    dut.io.mst.ar.bits.size.poke(2.U)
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

  it should "forward different 10-bit write IDs and delay a repeated ID until prior B" in {
    simulate(new AxiReorder(axiParams, buffer = 8)) { dut =>
      idleInputs(dut)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      dut.io.slv.aw.ready.poke(true.B)
      dut.io.slv.w.ready.poke(true.B)
      dut.io.mst.b.ready.poke(true.B)

      val reqs = Seq(
        BigInt(0x20004) -> BigInt(0x090),
        BigInt(0x20008) -> BigInt(0x110),
        BigInt(0x2000c) -> BigInt(0x190),
        BigInt(0x20004) -> BigInt(0x090)
      )
      val seenAddrs = scala.collection.mutable.ArrayBuffer.empty[BigInt]
      var sent = 0
      var sentW = 0

      for (_ <- 0 until 24) {
        if (sent < reqs.length) {
          val (addr, id) = reqs(sent)
          dut.io.mst.aw.valid.poke(true.B)
          dut.io.mst.aw.bits.id.poke(id.U)
          dut.io.mst.aw.bits.addr.poke(addr.U)
          dut.io.mst.aw.bits.len.poke(0.U)
          dut.io.mst.aw.bits.size.poke(2.U)
          dut.io.mst.aw.bits.burst.poke(1.U)
          dut.io.mst.aw.bits.cache.poke(0.U)
        } else {
          dut.io.mst.aw.valid.poke(false.B)
        }
        if (sentW < sent) {
          dut.io.mst.w.valid.poke(true.B)
          dut.io.mst.w.bits.data.poke(sentW.U)
          dut.io.mst.w.bits.strb.poke("hff".U)
          dut.io.mst.w.bits.last.poke(1.U)
          dut.io.mst.w.bits.user.poke(0.U)
        } else {
          dut.io.mst.w.valid.poke(false.B)
        }

        if (dut.io.mst.aw.valid.peek().litToBoolean && dut.io.mst.aw.ready.peek().litToBoolean) {
          sent += 1
        }
        if (dut.io.mst.w.valid.peek().litToBoolean && dut.io.mst.w.ready.peek().litToBoolean) {
          sentW += 1
        }
        if (dut.io.slv.aw.valid.peek().litToBoolean && dut.io.slv.aw.ready.peek().litToBoolean) {
          seenAddrs += dut.io.slv.aw.bits.addr.peek().litValue
        }
        dut.clock.step()
      }

      dut.io.mst.aw.valid.poke(false.B)
      dut.io.mst.w.valid.poke(false.B)
      sent should be (reqs.length)
      seenAddrs.toSeq should be (reqs.take(3).map(_._1))

      dut.io.slv.b.valid.poke(true.B)
      dut.io.slv.b.bits.id.poke(0.U)
      dut.io.slv.b.bits.resp.poke(0.U)
      dut.io.slv.b.bits.user.poke(0.U)
      dut.io.mst.b.valid.expect(true.B)
      dut.io.mst.b.bits.id.expect(0x090.U)
      dut.clock.step()
      dut.io.slv.b.valid.poke(false.B)

      dut.io.slv.aw.valid.expect(true.B)
      dut.io.slv.aw.bits.addr.expect(0x20004.U)
      dut.clock.step()

      for (((_, id), entry) <- reqs.drop(1).zipWithIndex) {
        dut.io.slv.b.valid.poke(true.B)
        dut.io.slv.b.bits.id.poke((entry + 1).U)
        dut.io.slv.b.bits.resp.poke(0.U)
        dut.io.slv.b.bits.user.poke(0.U)
        dut.io.mst.b.valid.expect(true.B)
        dut.io.mst.b.bits.id.expect(id.U)
        dut.clock.step()
      }
    }
  }
}
