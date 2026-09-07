package xs.infra.axi

import chisel3._
import chisel3.util._

/** Joint arbitration for interchangeable targets; stalled grants reserve their input. */
class MultiTargetArbiter[T <: Data](gen: T, inputCount: Int, outputCount: Int) extends Module {
  require(inputCount > 0 && outputCount > 0)
  private val indexBits = math.max(1, log2Ceil(inputCount))
  val io = IO(new Bundle {
    val in = Flipped(Vec(inputCount, Decoupled(gen)))
    val out = Vec(outputCount, Decoupled(gen))
    val grant = Output(Vec(outputCount, UInt(inputCount.W)))
  })
  private val origin = RegInit(0.U(indexBits.W))
  private val loneTarget = RegInit(0.U(math.max(1, log2Ceil(outputCount)).W))
  private val locked = RegInit(VecInit(Seq.fill(outputCount)(false.B)))
  private val heldInput = Reg(Vec(outputCount, UInt(indexBits.W)))
  private val heldLone = Reg(Vec(outputCount, Bool()))
  private val reserved = VecInit.tabulate(inputCount) { input =>
    (0 until outputCount).map(o => locked(o) && heldInput(o) === input.U).reduce(_ || _)
  }.asUInt
  private val candidates = VecInit(io.in.map(_.valid)).asUInt & ~reserved
  private val lone = PopCount(candidates) === 1.U && !locked.asUInt.orR
  private val indices = (0 until inputCount).map { offset =>
    val sum = origin +& offset.U
    Mux(sum >= inputCount.U, sum - inputCount.U, sum)(indexBits - 1, 0)
  }

  // Alternating scan directions retain two-target parallelism without duplicate grants.
  private var available = candidates
  for (output <- 0 until outputCount) {
    val order = if (output % 2 == 0) indices else indices.reverse
    val chosen = PriorityEncoderOH(VecInit(order.map(available(_))).asUInt)
    val fresh = Mux(chosen.orR && !locked(output) && (!lone || loneTarget === output.U),
      UIntToOH(Mux1H(chosen, order), inputCount), 0.U(inputCount.W))
    available = available & ~fresh
    io.grant(output) := Mux(locked(output), UIntToOH(heldInput(output), inputCount), fresh)
    io.out(output).valid := Mux1H(io.grant(output), io.in.map(_.valid))
    io.out(output).bits := Mux1H(io.grant(output), io.in.map(_.bits))
    when(io.out(output).fire) {
      locked(output) := false.B
    }.elsewhen(io.out(output).valid && !locked(output)) {
      locked(output) := true.B
      heldInput(output) := OHToUInt(fresh)
      heldLone(output) := PopCount(VecInit(io.in.map(_.valid))) === 1.U
    }
  }
  for (input <- 0 until inputCount) {
    io.in(input).ready := (0 until outputCount)
      .map(o => io.grant(o)(input) && io.out(o).ready).reduce(_ || _)
    assert(PopCount(VecInit(io.grant.map(_(input)))) <= 1.U)
  }
  private val advanceTarget = (0 until outputCount).map { output =>
    io.out(output).fire && Mux(locked(output), heldLone(output),
      PopCount(VecInit(io.in.map(_.valid))) === 1.U)
  }.reduce(_ || _)
  when(advanceTarget) {
    loneTarget := Mux(loneTarget === (outputCount - 1).U, 0.U, loneTarget + 1.U)
  }
  origin := Mux(origin === (inputCount - 1).U, 0.U, origin + 1.U)
}
