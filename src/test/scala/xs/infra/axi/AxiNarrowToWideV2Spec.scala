package xs.infra.axi

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers

import scala.util.Random

class AxiNarrowToWideV2Spec extends AnyFlatSpec with Matchers with ChiselSim {
  behavior of "AxiNarrowToWideV2"

  private val narrowParams = AxiParams(
    addrBits = 32,
    idBits = 2,
    userBits = 2,
    dataBits = 256
  )
  private val wideParams = narrowParams.copy(dataBits = 512)
  private val fullNarrowStrb = (BigInt(1) << 32) - 1
  private val legacyNarrowParams = AxiParams(
    addrBits = 32,
    idBits = 2,
    userBits = 1,
    dataBits = 32
  )
  private val legacyWideParams = legacyNarrowParams.copy(dataBits = 64)

  private def idle(dut: AxiNarrowToWideV2, hasPoison: Boolean = false, hasAtop: Boolean = false): Unit = {
    dut.io.mst.aw.valid.poke(false.B)
    dut.io.mst.aw.bits.id.poke(0.U)
    dut.io.mst.aw.bits.addr.poke(0.U)
    dut.io.mst.aw.bits.len.poke(0.U)
    dut.io.mst.aw.bits.size.poke(5.U)
    dut.io.mst.aw.bits.burst.poke(1.U)
    dut.io.mst.aw.bits.lock.poke(0.U)
    dut.io.mst.aw.bits.cache.poke(0.U)
    dut.io.mst.aw.bits.prot.poke(0.U)
    dut.io.mst.aw.bits.qos.poke(0.U)
    dut.io.mst.aw.bits.region.poke(0.U)
    dut.io.mst.aw.bits.user.poke(0.U)
    if (hasAtop) dut.io.mst.aw.bits.atop.poke(0.U)

    dut.io.mst.ar.valid.poke(false.B)
    dut.io.mst.ar.bits.id.poke(0.U)
    dut.io.mst.ar.bits.addr.poke(0.U)
    dut.io.mst.ar.bits.len.poke(0.U)
    dut.io.mst.ar.bits.size.poke(5.U)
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
    dut.io.mst.w.bits.last.poke(false.B)
    dut.io.mst.w.bits.user.poke(0.U)
    if (hasPoison) dut.io.mst.w.bits.poison.poke(0.U)
    dut.io.mst.b.ready.poke(true.B)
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
    dut.io.slv.r.bits.last.poke(false.B)
    dut.io.slv.r.bits.user.poke(0.U)
    if (hasPoison) dut.io.slv.r.bits.poison.poke(0.U)
  }

  private def reset(dut: AxiNarrowToWideV2): Unit = {
    dut.reset.poke(true.B)
    dut.clock.step(2)
    dut.reset.poke(false.B)
  }

  private def pokeAw(
    dut: AxiNarrowToWideV2,
    addr: BigInt,
    len: Int,
    size: Int = 5,
    burst: Int = 1,
    id: Int = 0,
    valid: Boolean = true
  ): Unit = {
    dut.io.mst.aw.valid.poke(valid.B)
    dut.io.mst.aw.bits.id.poke(id.U)
    dut.io.mst.aw.bits.addr.poke(addr.U)
    dut.io.mst.aw.bits.len.poke(len.U)
    dut.io.mst.aw.bits.size.poke(size.U)
    dut.io.mst.aw.bits.burst.poke(burst.U)
  }

  private def pokeAr(
    dut: AxiNarrowToWideV2,
    addr: BigInt,
    len: Int,
    size: Int = 5,
    burst: Int = 1,
    id: Int = 0,
    valid: Boolean = true
  ): Unit = {
    dut.io.mst.ar.valid.poke(valid.B)
    dut.io.mst.ar.bits.id.poke(id.U)
    dut.io.mst.ar.bits.addr.poke(addr.U)
    dut.io.mst.ar.bits.len.poke(len.U)
    dut.io.mst.ar.bits.size.poke(size.U)
    dut.io.mst.ar.bits.burst.poke(burst.U)
  }

  private def pokeW(
    dut: AxiNarrowToWideV2,
    data: BigInt,
    strb: BigInt,
    last: Boolean,
    user: Int = 0,
    valid: Boolean = true,
    poison: Option[BigInt] = None
  ): Unit = {
    dut.io.mst.w.valid.poke(valid.B)
    dut.io.mst.w.bits.data.poke(data.U)
    dut.io.mst.w.bits.strb.poke(strb.U)
    dut.io.mst.w.bits.last.poke(last.B)
    dut.io.mst.w.bits.user.poke(user.U)
    poison.foreach(p => dut.io.mst.w.bits.poison.poke(p.U))
  }

  private def waitForWReady(dut: AxiNarrowToWideV2, limit: Int = 16): Unit = {
    var cycles = 0
    while (!dut.io.mst.w.ready.peek().litToBoolean && cycles < limit) {
      dut.clock.step()
      cycles += 1
    }
    dut.io.mst.w.ready.expect(true.B)
  }

  private def sendAr(
    dut: AxiNarrowToWideV2,
    addr: BigInt,
    len: Int,
    size: Int = 5,
    burst: Int = 1,
    id: Int = 0
  ): Unit = {
    pokeAr(dut, addr, len, size, burst, id)
    dut.io.slv.ar.valid.expect(true.B)
    dut.io.slv.ar.bits.addr.expect(addr.U)
    dut.io.mst.ar.ready.expect(true.B)
    dut.clock.step()
    dut.io.mst.ar.valid.poke(false.B)
  }

  it should "merge two aligned 256-bit beats into one 512-bit beat" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)

      val lower = BigInt("00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff", 16)
      val upper = BigInt("ffeeddccbbaa99887766554433221100ffeeddccbbaa99887766554433221100", 16)

      pokeAw(dut, addr = 0, len = 1)
      dut.io.slv.aw.valid.expect(true.B)
      dut.io.slv.aw.bits.addr.expect(0.U)
      dut.io.slv.aw.bits.size.expect(6.U)
      dut.io.slv.aw.bits.len.expect(0.U)
      dut.io.mst.aw.ready.expect(false.B)
      dut.clock.step()

      dut.io.slv.aw.ready.poke(true.B)
      dut.io.mst.aw.ready.expect(true.B)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      waitForWReady(dut)
      pokeW(dut, lower, fullNarrowStrb, last = false, user = 1)
      dut.clock.step()
      dut.io.slv.w.valid.expect(false.B)

      pokeW(dut, upper, fullNarrowStrb, last = true, user = 2)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)

      dut.io.slv.w.valid.expect(true.B)
      dut.io.slv.w.bits.data.expect(((upper << 256) | lower).U)
      dut.io.slv.w.bits.strb.expect(((BigInt(1) << 64) - 1).U)
      dut.io.slv.w.bits.last.expect(true.B)
      dut.io.slv.w.bits.user.expect(2.U)
      dut.io.mst.w.ready.expect(false.B)

      dut.clock.step(2)
      dut.io.slv.w.valid.expect(true.B)
      dut.io.slv.w.ready.poke(true.B)
      dut.clock.step()
      dut.io.slv.w.valid.expect(false.B)
    }
  }

  it should "keep a single high-half transfer narrow" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 2)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.aw.ready.poke(true.B)

      val data = BigInt("deadbeef" * 8, 16)
      pokeAw(dut, addr = 0x20, len = 0)
      dut.io.slv.aw.bits.addr.expect(0x20.U)
      dut.io.slv.aw.bits.size.expect(5.U)
      dut.io.slv.aw.bits.len.expect(0.U)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      waitForWReady(dut)
      pokeW(dut, data, fullNarrowStrb, last = true)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)

      dut.io.slv.w.valid.expect(true.B)
      dut.io.slv.w.bits.data.expect((data << 256).U)
      dut.io.slv.w.bits.strb.expect((fullNarrowStrb << 32).U)
      dut.io.slv.w.bits.last.expect(true.B)
    }
  }

  it should "keep multi-beat FIXED and WRAP request attributes unchanged" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 2)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.aw.ready.poke(true.B)
      dut.io.slv.ar.ready.poke(true.B)

      pokeAw(dut, addr = 0x20, len = 1, burst = 0)
      dut.io.slv.aw.bits.addr.expect(0x20.U)
      dut.io.slv.aw.bits.size.expect(5.U)
      dut.io.slv.aw.bits.len.expect(1.U)
      dut.io.slv.aw.bits.burst.expect(0.U)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      val first  = BigInt("1a" * 32, 16)
      val second = BigInt("2b" * 32, 16)
      waitForWReady(dut)
      pokeW(dut, first, fullNarrowStrb, last = false)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)
      dut.io.slv.w.bits.data.expect((first << 256).U)
      dut.io.slv.w.bits.last.expect(false.B)
      dut.io.slv.w.ready.poke(true.B)
      dut.clock.step()

      waitForWReady(dut)
      pokeW(dut, second, fullNarrowStrb, last = true)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)
      dut.io.slv.w.bits.data.expect((second << 256).U)
      dut.io.slv.w.bits.last.expect(true.B)

      pokeAr(dut, addr = 0x60, len = 3, burst = 2)
      dut.io.slv.ar.bits.addr.expect(0x60.U)
      dut.io.slv.ar.bits.size.expect(5.U)
      dut.io.slv.ar.bits.len.expect(3.U)
      dut.io.slv.ar.bits.burst.expect(2.U)
    }
  }

  it should "flush partial first and last wide words with the correct strobes" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 2)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.aw.ready.poke(true.B)

      val beat0 = BigInt("10" * 32, 16)
      val beat1 = BigInt("21" * 32, 16)
      val beat2 = BigInt("32" * 32, 16)
      val low16 = (BigInt(1) << 128) - 1
      val high16 = low16 << 128

      pokeAw(dut, addr = 0x30, len = 2, size = 4)
      dut.io.slv.aw.bits.addr.expect(0x30.U)
      dut.io.slv.aw.bits.size.expect(6.U)
      dut.io.slv.aw.bits.len.expect(1.U)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      waitForWReady(dut)
      pokeW(dut, beat0, strb = BigInt("ffff0000", 16), last = false)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)
      dut.io.slv.w.valid.expect(true.B)
      dut.io.slv.w.bits.strb.expect((BigInt("ffff0000", 16) << 32).U)
      dut.io.slv.w.bits.data.expect(((beat0 & high16) << 256).U)
      dut.io.slv.w.bits.last.expect(false.B)
      dut.io.slv.w.ready.poke(true.B)
      dut.clock.step()

      waitForWReady(dut)
      pokeW(dut, beat1, strb = BigInt("0000ffff", 16), last = false)
      dut.clock.step()
      dut.io.slv.w.valid.expect(false.B)
      pokeW(dut, beat2, strb = BigInt("ffff0000", 16), last = true)
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)

      dut.io.slv.w.valid.expect(true.B)
      dut.io.slv.w.bits.strb.expect(fullNarrowStrb.U)
      dut.io.slv.w.bits.data.expect(((beat1 & low16) | (beat2 & high16)).U)
      dut.io.slv.w.bits.last.expect(true.B)
    }
  }

  it should "split a wide R beat and hold RREADY until its final narrow beat" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.ar.ready.poke(true.B)

      val lower = BigInt("44" * 32, 16)
      val upper = BigInt("bb" * 32, 16)
      sendAr(dut, addr = 0, len = 1, id = 2)
      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(2.U)
      dut.io.slv.r.bits.data.poke(((upper << 256) | lower).U)
      dut.io.slv.r.bits.resp.poke(2.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.slv.r.bits.user.poke(3.U)

      dut.io.mst.r.valid.expect(true.B)
      dut.io.mst.r.bits.data.expect(lower.U)
      dut.io.mst.r.bits.last.expect(false.B)
      dut.io.mst.r.bits.resp.expect(2.U)
      dut.io.mst.r.bits.user.expect(3.U)
      dut.io.slv.r.ready.expect(false.B)

      dut.io.mst.r.ready.poke(true.B)
      dut.io.slv.r.ready.expect(false.B)
      dut.clock.step()
      dut.io.mst.r.ready.poke(false.B)
      dut.io.mst.r.bits.data.expect(upper.U)
      dut.io.mst.r.bits.last.expect(true.B)
      dut.io.slv.r.ready.expect(false.B)
      dut.clock.step(2)

      dut.io.mst.r.ready.poke(true.B)
      dut.io.slv.r.ready.expect(true.B)
      dut.clock.step()
      dut.io.slv.r.valid.poke(false.B)
      dut.io.mst.r.valid.expect(false.B)
    }
  }

  it should "steer only the requested bytes for partial read beats" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 2)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.ar.ready.poke(true.B)
      dut.io.mst.r.ready.poke(true.B)
      sendAr(dut, addr = 0x30, len = 2, size = 4)

      val low16  = (BigInt(1) << 128) - 1
      val high16 = low16 << 128
      val first  = BigInt("21" * 64, 16)
      val second = BigInt("43" * 64, 16)

      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(0.U)
      dut.io.slv.r.bits.data.poke(first.U)
      dut.io.slv.r.bits.resp.poke(0.U)
      dut.io.slv.r.bits.last.poke(false.B)
      dut.io.mst.r.bits.data.expect((BigInt("21" * 16, 16) << 128).U)
      dut.io.mst.r.bits.last.expect(false.B)
      dut.io.slv.r.ready.expect(true.B)
      dut.clock.step()

      dut.io.slv.r.bits.data.poke(second.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.mst.r.bits.data.expect((second & low16).U)
      dut.io.slv.r.ready.expect(false.B)
      dut.clock.step()
      dut.io.mst.r.bits.data.expect((second & high16).U)
      dut.io.mst.r.bits.last.expect(true.B)
      dut.io.slv.r.ready.expect(true.B)
    }
  }

  it should "preserve same-ID order while allowing other IDs to respond" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.ar.ready.poke(true.B)
      dut.io.mst.r.ready.poke(true.B)

      sendAr(dut, addr = 0x00, len = 0, id = 0)
      sendAr(dut, addr = 0x20, len = 0, id = 0)
      sendAr(dut, addr = 0x20, len = 0, id = 1)

      val lower = BigInt("11" * 32, 16)
      val upper = BigInt("ee" * 32, 16)
      val wide  = (upper << 256) | lower

      def returnBeat(id: Int, expected: BigInt): Unit = {
        dut.io.slv.r.valid.poke(true.B)
        dut.io.slv.r.bits.id.poke(id.U)
        dut.io.slv.r.bits.data.poke(wide.U)
        dut.io.slv.r.bits.resp.poke(0.U)
        dut.io.slv.r.bits.last.poke(true.B)
        dut.io.mst.r.valid.expect(true.B)
        dut.io.mst.r.bits.data.expect(expected.U)
        dut.clock.step()
        dut.io.slv.r.valid.poke(false.B)
      }

      returnBeat(id = 1, expected = upper)
      returnBeat(id = 0, expected = lower)
      returnBeat(id = 0, expected = upper)
    }
  }

  it should "retain the legacy different-ID queued-lane regression coverage" in {
    simulate(new AxiNarrowToWideV2(legacyNarrowParams, legacyWideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.ar.ready.poke(true.B)

      sendAr(dut, addr = 0x0, len = 0, size = 2, id = 0)
      sendAr(dut, addr = 0x4, len = 0, size = 2, id = 1)

      val firstLower  = BigInt("01020304", 16)
      val firstUpper  = BigInt("aabbccdd", 16)
      val secondLower = BigInt("11223344", 16)
      val secondUpper = BigInt("55667788", 16)

      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(0.U)
      dut.io.slv.r.bits.data.poke(((firstUpper << 32) | firstLower).U)
      dut.io.slv.r.bits.resp.poke(0.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.mst.r.ready.poke(false.B)
      dut.io.mst.r.valid.expect(true.B)
      dut.io.mst.r.bits.id.expect(0.U)
      dut.io.mst.r.bits.data.expect(firstLower.U(32.W))
      dut.io.slv.r.ready.expect(false.B)
      dut.clock.step(2)

      dut.io.mst.r.ready.poke(true.B)
      dut.io.slv.r.ready.expect(true.B)
      dut.clock.step()

      dut.io.slv.r.bits.id.poke(1.U)
      dut.io.slv.r.bits.data.poke(((secondUpper << 32) | secondLower).U)
      dut.io.mst.r.valid.expect(true.B)
      dut.io.mst.r.bits.id.expect(1.U)
      dut.io.mst.r.bits.data.expect(secondUpper.U(32.W))
    }
  }

  it should "retain the legacy oldest same-ID read regression coverage" in {
    simulate(new AxiNarrowToWideV2(legacyNarrowParams, legacyWideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)
      dut.io.slv.ar.ready.poke(true.B)
      dut.io.mst.r.ready.poke(true.B)

      sendAr(dut, addr = 0x0, len = 0, size = 2, id = 0)
      sendAr(dut, addr = 0x4, len = 0, size = 2, id = 0)

      val firstLower  = BigInt("01020304", 16)
      val firstUpper  = BigInt("aabbccdd", 16)
      val secondLower = BigInt("11223344", 16)
      val secondUpper = BigInt("55667788", 16)

      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(0.U)
      dut.io.slv.r.bits.data.poke(((firstUpper << 32) | firstLower).U)
      dut.io.slv.r.bits.resp.poke(0.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.mst.r.bits.data.expect(firstLower.U(32.W))
      dut.clock.step()

      dut.io.slv.r.bits.data.poke(((secondUpper << 32) | secondLower).U)
      dut.io.mst.r.bits.data.expect(secondUpper.U(32.W))
      dut.clock.step()
    }
  }

  it should "survive randomized AW W AR and R backpressure" in {
    simulate(new AxiNarrowToWideV2(narrowParams, wideParams, buffer = 4)) { dut =>
      idle(dut)
      reset(dut)
      val random = new Random(0x4e32574dL)

      pokeAw(dut, addr = 0, len = 3, id = 1)
      var awCycles = 0
      var awDone   = false
      while (!awDone && awCycles < 100) {
        dut.io.slv.aw.ready.poke(random.nextBoolean().B)
        dut.io.slv.aw.bits.addr.expect(0.U)
        dut.io.slv.aw.bits.size.expect(6.U)
        dut.io.slv.aw.bits.len.expect(1.U)
        awDone = dut.io.mst.aw.ready.peek().litToBoolean
        dut.clock.step()
        awCycles += 1
      }
      awDone shouldBe true
      dut.io.mst.aw.valid.poke(false.B)

      val inW = Seq.tabulate(4) { i => BigInt(i + 1) * ((BigInt(1) << 256) - 1) / 5 }
      val outW = Seq(
        (inW(1) << 256) | inW(0),
        (inW(3) << 256) | inW(2)
      )
      var wIn     = 0
      var wOut    = 0
      var wCycles = 0
      while ((wIn < inW.size || wOut < outW.size) && wCycles < 300) {
        if (wIn < inW.size) {
          pokeW(
            dut,
            data = inW(wIn),
            strb = fullNarrowStrb,
            last = wIn == inW.size - 1,
            user = wIn & 3
          )
        } else {
          dut.io.mst.w.valid.poke(false.B)
        }
        dut.io.slv.w.ready.poke(random.nextBoolean().B)

        val inFire = dut.io.mst.w.valid.peek().litToBoolean &&
          dut.io.mst.w.ready.peek().litToBoolean
        if (dut.io.slv.w.valid.peek().litToBoolean) {
          dut.io.slv.w.bits.data.expect(outW(wOut).U)
          dut.io.slv.w.bits.strb.expect(((BigInt(1) << 64) - 1).U)
          dut.io.slv.w.bits.last.expect((wOut == outW.size - 1).B)
          dut.io.slv.w.bits.user.expect(((2 * wOut + 1) & 3).U)
        }
        val outFire = dut.io.slv.w.valid.peek().litToBoolean &&
          dut.io.slv.w.ready.peek().litToBoolean
        dut.clock.step()
        if (inFire) wIn += 1
        if (outFire) wOut += 1
        wCycles += 1
      }
      wIn shouldBe inW.size
      wOut shouldBe outW.size
      dut.io.mst.w.valid.poke(false.B)
      dut.io.slv.w.ready.poke(false.B)

      pokeAr(dut, addr = 0, len = 3, id = 2)
      var arCycles = 0
      var arDone   = false
      while (!arDone && arCycles < 100) {
        dut.io.slv.ar.ready.poke(random.nextBoolean().B)
        dut.io.slv.ar.bits.addr.expect(0.U)
        dut.io.slv.ar.bits.size.expect(6.U)
        dut.io.slv.ar.bits.len.expect(1.U)
        arDone = dut.io.mst.ar.ready.peek().litToBoolean
        dut.clock.step()
        arCycles += 1
      }
      arDone shouldBe true
      dut.io.mst.ar.valid.poke(false.B)

      val outR = Seq.tabulate(4) { i => BigInt("10" * 31 + f"${i + 1}%02x", 16) }
      val inR = Seq(
        (outR(1) << 256) | outR(0),
        (outR(3) << 256) | outR(2)
      )
      var rIn     = 0
      var rOut    = 0
      var rCycles = 0
      while ((rIn < inR.size || rOut < outR.size) && rCycles < 300) {
        if (rIn < inR.size) {
          dut.io.slv.r.valid.poke(true.B)
          dut.io.slv.r.bits.id.poke(2.U)
          dut.io.slv.r.bits.data.poke(inR(rIn).U)
          dut.io.slv.r.bits.resp.poke((rIn + 1).U)
          dut.io.slv.r.bits.last.poke((rIn == inR.size - 1).B)
          dut.io.slv.r.bits.user.poke(rIn.U)
        } else {
          dut.io.slv.r.valid.poke(false.B)
        }
        dut.io.mst.r.ready.poke(random.nextBoolean().B)

        if (dut.io.mst.r.valid.peek().litToBoolean) {
          dut.io.mst.r.bits.id.expect(2.U)
          dut.io.mst.r.bits.data.expect(outR(rOut).U)
          dut.io.mst.r.bits.resp.expect((rIn + 1).U)
          dut.io.mst.r.bits.last.expect((rOut == outR.size - 1).B)
        }
        val outFire = dut.io.mst.r.valid.peek().litToBoolean &&
          dut.io.mst.r.ready.peek().litToBoolean
        val inFire = dut.io.slv.r.valid.peek().litToBoolean &&
          dut.io.slv.r.ready.peek().litToBoolean
        dut.clock.step()
        if (outFire) rOut += 1
        if (inFire) rIn += 1
        rCycles += 1
      }
      rIn shouldBe inR.size
      rOut shouldBe outR.size
    }
  }

  it should "map WPOISON and RPOISON by 64-bit lane" in {
    val poisonNarrow = narrowParams.copy(hasPoison = true)
    val poisonWide   = wideParams.copy(hasPoison = true)
    simulate(new AxiNarrowToWideV2(poisonNarrow, poisonWide, buffer = 2)) { dut =>
      idle(dut, hasPoison = true)
      reset(dut)
      dut.io.slv.aw.ready.poke(true.B)
      dut.io.slv.ar.ready.poke(true.B)

      pokeAw(dut, addr = 0, len = 1)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)
      waitForWReady(dut)
      pokeW(dut, BigInt("aa" * 32, 16), fullNarrowStrb, last = false, poison = Some(0x5))
      dut.clock.step()
      pokeW(dut, BigInt("55" * 32, 16), fullNarrowStrb, last = true, poison = Some(0xa))
      dut.clock.step()
      dut.io.mst.w.valid.poke(false.B)
      dut.io.slv.w.bits.poison.expect(0xa5.U)

      sendAr(dut, addr = 0, len = 1)
      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(0.U)
      dut.io.slv.r.bits.data.poke(0.U)
      dut.io.slv.r.bits.resp.poke(0.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.slv.r.bits.poison.poke(0x3c.U)
      dut.io.mst.r.ready.poke(true.B)
      dut.io.mst.r.bits.poison.expect(0xc.U)
      dut.clock.step()
      dut.io.mst.r.bits.poison.expect(0x3.U)
      dut.io.slv.r.ready.expect(true.B)
    }
  }

  it should "track a read-returning ATOP through the read response path" in {
    val atopNarrow = narrowParams.copy(hasAtop = true)
    val atopWide   = wideParams.copy(hasAtop = true)
    simulate(new AxiNarrowToWideV2(atopNarrow, atopWide, buffer = 2)) { dut =>
      idle(dut, hasAtop = true)
      reset(dut)
      dut.io.slv.aw.ready.poke(true.B)
      dut.io.mst.aw.bits.atop.poke(0x20.U)
      pokeAw(dut, addr = 0x20, len = 0, id = 3)
      dut.clock.step()
      dut.io.mst.aw.valid.poke(false.B)

      val lower = BigInt("12" * 32, 16)
      val upper = BigInt("34" * 32, 16)
      dut.io.slv.r.valid.poke(true.B)
      dut.io.slv.r.bits.id.poke(3.U)
      dut.io.slv.r.bits.data.poke(((upper << 256) | lower).U)
      dut.io.slv.r.bits.resp.poke(0.U)
      dut.io.slv.r.bits.last.poke(true.B)
      dut.io.mst.r.ready.poke(true.B)
      dut.io.mst.r.valid.expect(true.B)
      dut.io.mst.r.bits.data.expect(upper.U)
      dut.io.mst.r.bits.last.expect(true.B)
    }
  }
}
