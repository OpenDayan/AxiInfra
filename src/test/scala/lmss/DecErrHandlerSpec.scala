package lmss

import chisel3._
import chiseltest._
import chiseltest.simulator.{WriteFstAnnotation, VerilatorBackendAnnotation}
import org.scalatest.flatspec.AnyFlatSpec
import lmss.axi._
import lmss.param._

class DecErrHandlerSpec extends AnyFlatSpec with ChiselScalatestTester {
  val mstParams = Seq(AxiParams(), AxiParams(), AxiParams())
  val memParams = Seq(
    PortParams(addr = AddressParams(base = 0x0000L, size = 0x1000L)),
    PortParams(addr = AddressParams(base = 0x1000L, size = 0x1000L)),
    PortParams(addr = AddressParams(base = 0x2000L, size = 0x1000L))
  )
  val slvMatchers: Seq[UInt => Bool] = memParams.map(_.addr.test)
  val connMatrix = Seq(
    Seq(true,  true,  false),  // master0: slave0✓ slave1✓ slave2✗
    Seq(true,  false, true),   // master1: slave0✓ slave1✗ slave2✓
    Seq(false, true,  true)    // master2: slave0✗ slave1✓ slave2✓
  )

  "DecErrHandler" should "assert aw.ready=true for blocked path (soft failure)" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>
      // master0 → slave2（被 connMatrix 拦截），aw.ready 应该为 true（软失败）
      dut.io.upstream(0).aw.valid.poke(true.B)
      dut.io.upstream(0).aw.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).aw.bits.id.poke(5.U)
      dut.io.upstream(0).aw.ready.expect(true.B)
    }
  }

  it should "return DECERR on B channel for blocked master0 accessing slave2" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>

      // Cycle 0: 发被拦截的 AW
      dut.io.upstream(0).aw.valid.poke(true.B)
      dut.io.upstream(0).aw.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).aw.bits.id.poke(5.U)
      dut.io.upstream(0).b.ready.poke(true.B)
      dut.io.upstream(0).aw.ready.expect(true.B)

      dut.clock.step()  // AW fire → sIdle→sDrain

      // Cycle 1: 发 W（单拍，last=1）
      dut.io.upstream(0).aw.valid.poke(false.B)
      dut.io.upstream(0).w.valid.poke(true.B)
      dut.io.upstream(0).w.bits.last.poke(1.U)
      dut.io.upstream(0).w.ready.expect(true.B)

      dut.clock.step()  // W fire → sDrain→sResp，B 进入 bQueue

      dut.io.upstream(0).w.valid.poke(false.B)

      dut.clock.step()  // 等 bQueue 输出

      // 检查 B 通道收到 DECERR
      dut.io.upstream(0).b.valid.expect(true.B)
      dut.io.upstream(0).b.bits.resp.expect(3.U)
      dut.io.upstream(0).b.bits.id.expect(5.U)
    }
  }

  it should "return DECERR for blocked master1 accessing slave1" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>

      dut.io.upstream(1).aw.valid.poke(true.B)
      dut.io.upstream(1).aw.bits.addr.poke(0x1000L.U)
      dut.io.upstream(1).aw.bits.id.poke(7.U)
      dut.io.upstream(1).b.ready.poke(true.B)
      dut.io.upstream(1).aw.ready.expect(true.B)

      dut.clock.step()

      dut.io.upstream(1).aw.valid.poke(false.B)
      dut.io.upstream(1).w.valid.poke(true.B)
      dut.io.upstream(1).w.bits.last.poke(1.U)
      dut.io.upstream(1).w.ready.expect(true.B)

      dut.clock.step()

      dut.io.upstream(1).w.valid.poke(false.B)

      dut.clock.step()

      dut.io.upstream(1).b.valid.expect(true.B)
      dut.io.upstream(1).b.bits.resp.expect(3.U)
      dut.io.upstream(1).b.bits.id.expect(7.U)
    }
  }

  it should "allow normal write to proceed while blocked write gets DECERR" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>

      // master0 发送被拦截的 AW → slave2
      dut.io.upstream(0).aw.valid.poke(true.B)
      dut.io.upstream(0).aw.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).aw.bits.id.poke(3.U)
      dut.io.upstream(0).b.ready.poke(true.B)
      // aw.ready 应该为 true（DecErrHandler 接受）
      dut.io.upstream(0).aw.ready.expect(true.B)
      // master1 同时发送允许的 AW → slave2（connMatrix(1)(2)=true）
      dut.io.upstream(1).aw.valid.poke(true.B)
      dut.io.upstream(1).aw.bits.addr.poke(0x2000L.U)
      // master1 → slave2 是允许的，aw.ready 取决于仲裁器
      dut.io.upstream(1).aw.ready.expect(true.B)
    }
  }

  // ── 读通道测试 ──────────────────────────────────────────────────────────

  it should "assert ar.ready=true for blocked read path (soft failure)" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>
      // master0 → slave2 被拦截，ar.ready 应为 true（软失败）
      dut.io.upstream(0).ar.valid.poke(true.B)
      dut.io.upstream(0).ar.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).ar.bits.id.poke(5.U)
      dut.io.upstream(0).ar.bits.len.poke(0.U)
      dut.io.upstream(0).ar.ready.expect(true.B)
    }
  }

  it should "return DECERR on R channel for blocked read (single beat)" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>

      // Cycle 0: 发被拦截的 AR（len=0，单拍）
      dut.io.upstream(0).ar.valid.poke(true.B)
      dut.io.upstream(0).ar.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).ar.bits.id.poke(5.U)
      dut.io.upstream(0).ar.bits.len.poke(0.U)
      dut.io.upstream(0).r.ready.poke(true.B)
      dut.io.upstream(0).ar.ready.expect(true.B)

      dut.clock.step()  // AR fire → sIdle→sResp

      dut.io.upstream(0).ar.valid.poke(false.B)

      dut.clock.step()  // 等 R 输出

      // 检查 R 通道收到 DECERR
      dut.io.upstream(0).r.valid.expect(true.B)
      dut.io.upstream(0).r.bits.resp.expect(3.U)
      dut.io.upstream(0).r.bits.id.expect(5.U)
      dut.io.upstream(0).r.bits.last.expect(1.U)
    }
  }

  it should "return DECERR on R channel for blocked read (burst of 4 beats)" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>

      // 发被拦截的 AR（len=3，4拍 burst）
      dut.io.upstream(0).ar.valid.poke(true.B)
      dut.io.upstream(0).ar.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).ar.bits.id.poke(9.U)
      dut.io.upstream(0).ar.bits.len.poke(3.U)
      dut.io.upstream(0).r.ready.poke(true.B)
      dut.io.upstream(0).ar.ready.expect(true.B)

      dut.clock.step()
      dut.io.upstream(0).ar.valid.poke(false.B)

      // 接收4拍R，只有最后一拍 last=1
      for(beat <- 0 until 4) {
        dut.clock.step()
        dut.io.upstream(0).r.valid.expect(true.B)
        dut.io.upstream(0).r.bits.resp.expect(3.U)
        dut.io.upstream(0).r.bits.id.expect(9.U)
        if(beat == 3)
          dut.io.upstream(0).r.bits.last.expect(1.U)
        else
          dut.io.upstream(0).r.bits.last.expect(0.U)
      }
    }
  }

  // ── atop 字段透传测试 ────────────────────────────────────────────────────

  it should "transparently pass atop field to allowed slave" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>
      // master1 → slave2（允许），发带 atop 的 AW
      dut.io.upstream(1).aw.valid.poke(true.B)
      dut.io.upstream(1).aw.bits.addr.poke(0x2000L.U)
      dut.io.upstream(1).aw.bits.id.poke(2.U)
      dut.io.upstream(1).aw.bits.atop.poke(0x23.U)  // AtomicSwap 示例编码
      dut.io.upstream(1).aw.ready.expect(true.B)

      dut.clock.step()

      // downstream slave2 应收到相同的 atop
      dut.io.downstream(2).aw.valid.expect(true.B)
      dut.io.downstream(2).aw.bits.atop.expect(0x23.U)
    }
  }

  // ── 读写混合测试 ─────────────────────────────────────────────────────────

  it should "handle simultaneous blocked write and blocked read from same master" in {
    test(new LaomaXbar(mstParams, slvMatchers, memParams, connMatrix))
      .withAnnotations(Seq(WriteFstAnnotation, VerilatorBackendAnnotation)) { dut =>
      // master0 同时发被拦截的 AW 和 AR（都到 slave2）
      dut.io.upstream(0).aw.valid.poke(true.B)
      dut.io.upstream(0).aw.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).aw.bits.id.poke(1.U)
      dut.io.upstream(0).ar.valid.poke(true.B)
      dut.io.upstream(0).ar.bits.addr.poke(0x2000L.U)
      dut.io.upstream(0).ar.bits.id.poke(2.U)
      dut.io.upstream(0).ar.bits.len.poke(0.U)

      // 两个通道都应该被软失败接受
      dut.io.upstream(0).aw.ready.expect(true.B)
      dut.io.upstream(0).ar.ready.expect(true.B)
    }
  }
}
