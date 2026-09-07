// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

/** Aligned prefix block; local ID bits are preserved, not transaction-remapped. */
case class AxiIdRange(base: BigInt, localBits: Int) {
  require(localBits >= 0 && base >= 0)
  val size: BigInt = BigInt(1) << localBits
  val end: BigInt = base + size
  require(base % size == 0)
  def contains(id: UInt): Bool = (id >> localBits) === (base >> localBits).U
  def contains(id: BigInt): Boolean = id >= base && id < end
}

/** Largest-first aligned packing is optimal for power-of-two prefix blocks.
  * Names retain their identity when port order or core count changes.
  */
case class AxiIdAllocation(sources: Seq[(String, Int)]) {
  require(sources.nonEmpty && sources.map(_._1).distinct.size == sources.size)
  require(sources.forall(_._2 >= 0))
  private val packed = sources.zipWithIndex.sortBy { case ((_, bits), index) => (-bits, index) }
    .foldLeft((BigInt(0), Map.empty[String, AxiIdRange])) { case ((base, ranges), ((name, bits), _)) =>
      val range = AxiIdRange(base, bits)
      (range.end, ranges + (name -> range))
    }
  val idBits: Int = math.max(1, (packed._1 - 1).bitLength)
  def apply(name: String): AxiIdRange = packed._2(name)
  val ranges: Seq[(String, AxiIdRange)] = sources.map { case (name, _) => name -> apply(name) }
}

/** None marks a port already carrying fabric IDs. Reverse routes are one-hot. */
case class AxiIdRouting(
  idBits: Int,
  tags: Seq[Option[AxiIdRange]],
  reverse: (Int, UInt) => UInt
)

object AxiIdRouting {
  def tagged(idBits: Int, ranges: Seq[AxiIdRange]): AxiIdRouting = {
    require(ranges.indices.forall(i => ranges.indices.forall(j =>
      i == j || ranges(i).end <= ranges(j).base || ranges(j).end <= ranges(i).base)))
    AxiIdRouting(idBits, ranges.map(Some(_)), (_, id) => VecInit(ranges.map(_.contains(id))).asUInt)
  }
}

/** Stateless entry-point ID assignment and response restoration, one lane per master. */
class BaseAxiTagger(mstParams: Seq[AxiParams], idBits: Int, tags: Seq[Option[AxiIdRange]]) extends Module {
  require(mstParams.nonEmpty && tags.size == mstParams.size)
  val io = IO(new Bundle {
    val upstream = MixedVec(mstParams.map(p => Flipped(new AxiBundle(p))))
    val downstream = MixedVec(mstParams.map(p => new AxiBundle(p.copy(idBits = idBits))))
  })
  io.downstream.zip(io.upstream).zip(tags).foreach { case ((out, in), tag) =>
    out <> in
    tag match {
      case Some(range) =>
        require(range.end <= (BigInt(1) << idBits))
        for ((target, source) <- Seq(out.aw -> in.aw, out.ar -> in.ar)) {
          target.bits.id := source.bits.id | range.base.U(idBits.W)
          when(source.valid) {
            assert((source.bits.id >> range.localBits) === 0.U, "AXI local ID exceeds its assigned prefix block")
          }
        }
        // Bundle widths restore the original ID after the Router selects its owner.
        in.r.bits.id := out.r.bits.id & (range.size - 1).U
        in.b.bits.id := out.b.bits.id & (range.size - 1).U
        when(out.r.valid) { assert(range.contains(out.r.bits.id), "R ID outside assigned prefix block") }
        when(out.b.valid) { assert(range.contains(out.b.bits.id), "B ID outside assigned prefix block") }
      case None => require(in.params.idBits == idBits, "Untagged AXI ports must already carry fabric IDs")
    }
  }
}
