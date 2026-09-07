// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

/** Conventional auto-tagged XBar wrapper; an explicit ID plan also supports
  * multilevel fabrics without adding a source tag at every hop.
  */
abstract class BaseAxiXbar(
  mstParams: Seq[AxiParams],
  connectivity: Seq[Seq[Boolean]] = Seq.empty
) extends Module {
  def slvMatchersSeq: Seq[AXFlit => Bool]
  def targetGroups: Seq[Seq[Int]] = Seq.empty
  def defaultSlave: Option[Int] = None
  def idRouting: Option[AxiIdRouting] = None
  protected def axSelFunc(self: AXFlit, other: AXFlit): Bool = self.qos.andR || !other.qos.andR

  private lazy val mstSize = mstParams.size
  private lazy val slvSize = slvMatchersSeq.size
  private lazy val ids = idRouting.getOrElse {
    val localBits = mstParams.map(_.idBits).max
    AxiIdRouting.tagged(localBits + log2Ceil(mstSize),
      mstParams.indices.map(i => AxiIdRange(BigInt(i) << localBits, localBits)))
  }
  private lazy val targetParams = AxiSlvParamsCalc(mstParams).copy(idBits = ids.idBits)
  private lazy val routes = {
    val matrix = if (connectivity.isEmpty) Seq.fill(mstSize, slvSize)(true) else connectivity
    require(matrix.size == mstSize && matrix.forall(_.size == slvSize))
    matrix
  }
  private def groupOf(slave: Int): Seq[Int] =
    targetGroups.find(_.contains(slave)).getOrElse(Seq(slave))
  private lazy val defaultTargets = defaultSlave.toSeq.flatMap(groupOf)
  private def matches(master: Int, slave: Int, ax: AXFlit): Bool =
    if (defaultTargets.contains(slave)) {
      !slvMatchersSeq.indices.filter(s => routes(master)(s) && !defaultTargets.contains(s))
        .map(slvMatchersSeq(_)(ax)).foldLeft(false.B)(_ || _)
    } else groupOf(slave).map(slvMatchersSeq(_)(ax)).reduce(_ || _)

  lazy val io = IO(new Bundle {
    val upstream = MixedVec(mstParams.map(p => Flipped(new AxiBundle(p))))
    val downstream = MixedVec(Seq.fill(slvSize)(new AxiBundle(targetParams)))
  })

  private def schedule[T <: AXFlit](requests: Seq[DecoupledIO[T]], admit: Seq[Bool]): Vec[UInt] = {
    val selected = Wire(Vec(mstSize, Vec(slvSize, Bool())))
    for (m <- mstParams.indices; s <- slvMatchersSeq.indices) {
      selected(m)(s) := routes(m)(s).B && matches(m, s, requests(m).bits)
    }
    for (group <- targetGroups) {
      val inputs = mstParams.indices.filter(m => routes(m)(group.head))
      val arb = Module(new MultiTargetArbiter(UInt(1.W), inputs.size, group.size))
      inputs.zipWithIndex.foreach { case (master, input) =>
        arb.io.in(input).valid := requests(master).valid && admit(master) &&
          matches(master, group.head, requests(master).bits)
        arb.io.in(input).bits := 0.U
      }
      group.zipWithIndex.foreach { case (slave, output) =>
        arb.io.out(output).ready := inputs.zipWithIndex.map { case (master, input) =>
          requests(master).ready && arb.io.grant(output)(input)
        }.reduce(_ || _)
        inputs.zipWithIndex.foreach { case (master, input) =>
          selected(master)(slave) := arb.io.grant(output)(input)
        }
      }
    }
    VecInit(selected.map(_.asUInt))
  }

  def initialize(): Unit = {
    require(mstParams.nonEmpty && slvSize > 0 && mstParams.forall(_.dataBits == targetParams.dataBits))
    require(targetGroups.flatten.distinct.size == targetGroups.flatten.size)
    targetGroups.foreach { group =>
      require(group.size > 1 && group.forall(slvMatchersSeq.indices.contains))
      require(group.map(s => routes.map(_(s))).distinct.size == 1,
        "Interchangeable targets must have identical connectivity")
    }
    defaultSlave.foreach { slave =>
      require(slvMatchersSeq.indices.contains(slave) && routes.forall(row => defaultTargets.forall(row(_))))
    }
    val tagger = Module(new BaseAxiTagger(mstParams, ids.idBits, ids.tags))
    val router = Module(new BaseAxiRouter(
      mstParams.map(_.copy(idBits = ids.idBits)), Seq.fill(slvSize)(targetParams),
      Vec(mstSize, UInt(slvSize.W)),
      (master: Int, _: AXFlit, selected: Vec[UInt]) => selected(master),
      ids.reverse, routes, axSelFunc
    ))
    tagger.io.upstream <> io.upstream
    router.io.upstream <> tagger.io.downstream
    io.downstream <> router.io.downstream
    router.io.awSchedule := schedule(router.io.upstream.map(_.aw).toSeq, router.io.awAdmit.toSeq)
    router.io.arSchedule := schedule(router.io.upstream.map(_.ar).toSeq, Seq.fill(mstSize)(true.B))
  }
}
