// SPDX-License-Identifier: MulanPSL-2.0
// Copyright (c) 2025-2026 RedRISC Technology Co. Ltd.

package xs.infra.axi

import chisel3._
import chisel3.util._

/** Address decode and optional multi-target allocation for one AX channel. */
class AxiRouteScheduler[T <: AXFlit](
  requestTypes: Seq[T],
  slvMatchers: Seq[AXFlit => Bool],
  connectivity: Seq[Seq[Boolean]],
  defaultSlave: Option[Int] = None,
  targetGroups: Seq[Seq[Int]] = Seq.empty
) extends Module {
  private val mstSize = requestTypes.size
  private val slvSize = slvMatchers.size
  require(mstSize > 0 && slvSize > 0)
  require(connectivity.size == mstSize && connectivity.forall(_.size == slvSize))
  require(targetGroups.flatten.distinct.size == targetGroups.flatten.size)
  for (group <- targetGroups) {
    require(group.size > 1 && group.forall(slvMatchers.indices.contains))
    require(group.map(s => connectivity.map(_(s))).distinct.size == 1,
      "Interchangeable targets must have identical connectivity")
  }
  private val groupsBySlave = slvMatchers.indices.map { slave =>
    targetGroups.find(_.contains(slave)).getOrElse(Seq(slave))
  }
  defaultSlave.foreach(slave => require(slvMatchers.indices.contains(slave)))
  private val defaultTargets = defaultSlave.toSeq.flatMap(groupsBySlave(_))
  require(connectivity.forall(row => defaultTargets.forall(row(_))))

  val io = IO(new Bundle {
    val requests = MixedVec(requestTypes.map(gen => Flipped(Valid(gen))))
    val admit = Input(Vec(mstSize, Bool()))
    // Feedback from the Router's address input, not the external target port.
    val requestReady = Input(Vec(mstSize, Bool()))
    val selected = Output(Vec(mstSize, UInt(slvSize.W)))
  })

  private val matches = Wire(Vec(mstSize, Vec(slvSize, Bool())))
  for (master <- requestTypes.indices) {
    val hits = VecInit(slvMatchers.map(_(io.requests(master).bits)))
    val explicitTargets = slvMatchers.indices.filter { slave =>
      connectivity(master)(slave) && !defaultTargets.contains(slave)
    }
    val defaultMatch = !explicitTargets.map(hits(_)).foldLeft(false.B)(_ || _)
    for (slave <- slvMatchers.indices) {
      val hit = if (defaultTargets.contains(slave)) defaultMatch
        else groupsBySlave(slave).map(hits(_)).reduce(_ || _)
      matches(master)(slave) := connectivity(master)(slave).B && hit
    }
  }

  private val selected = WireInit(matches)
  // Ordinary targets use only the decode above; groups own arbitration state.
  for (group <- targetGroups) {
    val inputs = requestTypes.indices.filter(master => connectivity(master)(group.head))
    val arb = Module(new MultiTargetArbiter(UInt(1.W), inputs.size, group.size))
    inputs.zipWithIndex.foreach { case (master, input) =>
      arb.io.in(input).valid := io.requests(master).valid && io.admit(master) && matches(master)(group.head)
      arb.io.in(input).bits := 0.U
    }
    group.zipWithIndex.foreach { case (slave, output) =>
      arb.io.out(output).ready := inputs.zipWithIndex.map { case (master, input) =>
        io.requestReady(master) && arb.io.grant(output)(input)
      }.reduce(_ || _)
      inputs.zipWithIndex.foreach { case (master, input) =>
        selected(master)(slave) := arb.io.grant(output)(input)
      }
    }
  }
  io.selected := VecInit(selected.map(_.asUInt))
}
