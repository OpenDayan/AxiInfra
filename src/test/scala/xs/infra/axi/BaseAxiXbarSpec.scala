package xs.infra.axi

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec

private class StaticConnectivityXbar extends BaseAxiXbar(
  mstParams = Seq.fill(2)(AxiParams(addrBits = 16, idBits = 2, userBits = 1, dataBits = 64)),
  connectivity = Seq(
    Seq(true, false),
    Seq(false, true)
  )
) with RequireAsyncReset {
  override val slvMatchersSeq: Seq[AXFlit => Bool] = Seq(
    ax => !ax.addr(8),
    ax => ax.addr(8)
  )

  initialize()
}

private class DefaultConnectivityXbar extends BaseAxiXbar(
  mstParams = Seq.fill(2)(AxiParams(addrBits = 16, idBits = 2, userBits = 1, dataBits = 64)),
  connectivity = Seq(
    Seq(true, true),
    Seq(false, true)
  )
) with RequireAsyncReset {
  override val slvMatchersSeq: Seq[AXFlit => Bool] = Seq(
    ax => !ax.addr(8),
    _ => false.B
  )
  override val defaultSlave = Some(1)

  initialize()
}

class BaseAxiXbarSpec extends AnyFlatSpec with ChiselSim {
  behavior of "BaseAxiXbar static connectivity"

  private def pokeAx(ax: AXFlit, addr: Int): Unit = {
    ax.id.poke(0.U)
    ax.addr.poke(addr.U)
    ax.len.poke(0.U)
    ax.size.poke(3.U)
    ax.burst.poke(1.U)
    ax.lock.poke(0.U)
    ax.cache.poke(0.U)
    ax.prot.poke(0.U)
    ax.qos.poke(0.U)
    ax.region.poke(0.U)
    ax.user.poke(0.U)
  }

  private def idleInputs(dut: BaseAxiXbar): Unit = {
    dut.io.upstream.foreach { upstream =>
      upstream.aw.valid.poke(false.B)
      pokeAx(upstream.aw.bits, 0)
      upstream.ar.valid.poke(false.B)
      pokeAx(upstream.ar.bits, 0)
      upstream.w.valid.poke(false.B)
      upstream.w.bits.data.poke(0.U)
      upstream.w.bits.strb.poke(0.U)
      upstream.w.bits.last.poke(0.U)
      upstream.w.bits.user.poke(0.U)
      upstream.b.ready.poke(true.B)
      upstream.r.ready.poke(true.B)
    }
    dut.io.downstream.foreach { downstream =>
      downstream.aw.ready.poke(true.B)
      downstream.ar.ready.poke(true.B)
      downstream.w.ready.poke(true.B)
      downstream.b.valid.poke(false.B)
      downstream.b.bits.id.poke(0.U)
      downstream.b.bits.resp.poke(0.U)
      downstream.b.bits.user.poke(0.U)
      downstream.r.valid.poke(false.B)
      downstream.r.bits.id.poke(0.U)
      downstream.r.bits.data.poke(0.U)
      downstream.r.bits.resp.poke(0.U)
      downstream.r.bits.last.poke(0.U)
      downstream.r.bits.user.poke(0.U)
    }
  }

  it should "accept requests only for statically connected slaves" in {
    simulate(new StaticConnectivityXbar) { dut =>
      idleInputs(dut)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      val master0 = dut.io.upstream(0)
      master0.aw.valid.poke(true.B)
      pokeAx(master0.aw.bits, 0x100)
      master0.aw.ready.expect(false.B)
      master0.ar.valid.poke(true.B)
      pokeAx(master0.ar.bits, 0x100)
      master0.ar.ready.expect(false.B)

      pokeAx(master0.aw.bits, 0x000)
      master0.aw.ready.expect(true.B)
      pokeAx(master0.ar.bits, 0x000)
      master0.ar.ready.expect(true.B)

      master0.aw.valid.poke(false.B)
      master0.ar.valid.poke(false.B)
      val master1 = dut.io.upstream(1)
      master1.aw.valid.poke(true.B)
      pokeAx(master1.aw.bits, 0x100)
      master1.aw.ready.expect(true.B)
      master1.ar.valid.poke(true.B)
      pokeAx(master1.ar.bits, 0x100)
      master1.ar.ready.expect(true.B)
    }
  }

  it should "route a disconnected explicit match to the default slave" in {
    simulate(new DefaultConnectivityXbar) { dut =>
      idleInputs(dut)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)

      val master = dut.io.upstream(1)
      master.aw.valid.poke(true.B)
      pokeAx(master.aw.bits, 0x000)
      master.aw.ready.expect(true.B)
      dut.clock.step()
      master.aw.valid.poke(false.B)
      dut.io.downstream(0).aw.valid.expect(false.B)
      dut.io.downstream(1).aw.valid.expect(true.B)

      master.ar.valid.poke(true.B)
      pokeAx(master.ar.bits, 0x000)
      master.ar.ready.expect(true.B)
      dut.clock.step()
      master.ar.valid.poke(false.B)
      dut.io.downstream(0).ar.valid.expect(false.B)
      dut.io.downstream(1).ar.valid.expect(true.B)
    }
  }
}
